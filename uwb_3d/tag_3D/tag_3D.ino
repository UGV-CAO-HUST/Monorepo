#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "dw3000.h"

// --- CẤU HÌNH HỆ THỐNG MẠNG UWB ---
#define NET_PAN_ID          0xDECA
#define TAG_ID              0x01      // ID định danh của Tag này (tương ứng chỉ số tag i = 0)
#define MASTER_ANCHOR_ID    0xA0      // ID của Anchor phát Beacon đồng bộ

#define FUNC_POLL           0xE0
#define FUNC_RESPONSE       0xE1
#define FUNC_REPORT         0xE2
#define FUNC_BEACON         0xE3
#define FUNC_CONFIG_REQUEST 0xE6
#define FUNC_CONFIG         0xE7
#define FUNC_RESET_COORDS   0xEC
#define FUNC_RESET_ACK      0xED

// Cấu hình 4 Anchor 3D và giới hạn tối đa mở rộng
#define NUM_ANCHORS         4
#define MAX_ANCHORS         8
#define MAX_TAGS            8
#define TAG_SLOT_START_MS   550
#define SLOT_DURATION_MS    150
#define CONFIG_VERSION      2
#define CONFIG_HEADER_LEN   14
#define RX_BUFFER_LEN       96
#define RANGE_HISTORY_SIZE  10

static_assert(sizeof(float) == 4, "Coordinate protocol requires 32-bit floats");

// Định nghĩa cấu trúc tọa độ không gian 3D
struct Point3D {
    float x;
    float y;
    float z;
};

// Tọa độ được nhận từ Master Anchor; chúng dùng hệ quy chiếu tương đối của Anchor.
Point3D anchors[MAX_ANCHORS] = {};
uint8_t configured_anchor_count = 0;
bool anchor_config_ready = false;

// Khai báo chân phần cứng DW3000 trên board Makerfabs ESP32 UWB
const uint8_t PIN_RST = DW3000_PIN_RST;
const uint8_t PIN_IRQ = DW3000_PIN_IRQ;
const uint8_t PIN_SS  = DW3000_PIN_CS;

static dwt_config_t config = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9,
    1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

#define TX_ANT_DLY          16385
#define RX_ANT_DLY          16385
#define SPEED_OF_LIGHT      299702547.0

// Bản tin Poll phát đi từ Tag
static uint8_t tx_poll_msg[] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    0xFF, 0xFF,
    (uint8_t)TAG_ID, (uint8_t)(TAG_ID >> 8),
    FUNC_POLL,
    0, 0
};

// Bản tin Report tổng hợp gửi về Visualizer
static uint8_t tx_report_msg[11 + MAX_ANCHORS * 2 + 2] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    0xFF, 0xFF,
    (uint8_t)TAG_ID, (uint8_t)(TAG_ID >> 8),
    FUNC_REPORT,
    0
};

static uint8_t rx_buffer[RX_BUFFER_LEN];
static uint32_t status_reg = 0;
static uint8_t frame_seq_nb = 0;
static uint32_t last_beacon_rx_ms = 0;
static bool synced = false;

// Ma trận khoảng cách [chỉ số tag i][chỉ số anchor j] (đơn vị: mét, -1.0f nếu không hợp lệ)
float dist_matrix[MAX_TAGS][MAX_ANCHORS];
bool valid_matrix[MAX_TAGS][MAX_ANCHORS];

// Ma trận tọa độ theo chỉ số tag i: pos_matrix[i] = (x, y, z)
Point3D pos_matrix[MAX_TAGS];
bool pos_valid[MAX_TAGS];

static float filtered_distances[MAX_ANCHORS] = {};
static bool distance_filter_ready[MAX_ANCHORS] = {};
static float raw_distances[MAX_ANCHORS] = {};
static float range_history[MAX_ANCHORS][RANGE_HISTORY_SIZE] = {};
static uint8_t range_history_count[MAX_ANCHORS] = {};
static uint8_t range_history_next[MAX_ANCHORS] = {};
static Point3D filtered_position = { NAN, NAN, NAN };
static Point3D previous_raw_position = { NAN, NAN, NAN };
static bool position_filter_ready = false;
static uint32_t previous_position_ms = 0;
static uint16_t reset_request_id = 0;

extern dwt_txconfig_t txconfig_options;

static uint16_t read_u16_le(const uint8_t *data) {
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static float read_float32_le(const uint8_t *data) {
    uint32_t bits = (uint32_t)data[0] |
                    ((uint32_t)data[1] << 8) |
                    ((uint32_t)data[2] << 16) |
                    ((uint32_t)data[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

// Chuyển tag_ref (VD: 0x01 -> 0, hoặc trực tiếp chỉ số 0..7) thành chỉ số hàng i
static int resolveTagIndex(uint16_t tag_ref) {
    if ((tag_ref & 0xF0) == 0x00 && tag_ref >= 0x01 && tag_ref <= MAX_TAGS) {
        return (int)(tag_ref - 1);
    }
    if (tag_ref < MAX_TAGS) {
        return (int)tag_ref;
    }
    return -1;
}

// Chuyển anc_ref (VD: 0xA0 -> 0, hoặc trực tiếp chỉ số 0..7) thành chỉ số cột j
static int resolveAnchorIndex(uint16_t anc_ref) {
    if ((anc_ref & 0xF0) == 0xA0) {
        int j = (int)(anc_ref & 0x0F);
        return (j < MAX_ANCHORS) ? j : -1;
    }
    if (anc_ref < MAX_ANCHORS) {
        return (int)anc_ref;
    }
    return -1;
}

// =========================================================================
// 1. HÀM `dist(i, j)`: TRẢ VỀ KHOẢNG CÁCH GIỮA TAG CHỈ SỐ i VÀ ANCHOR CHỈ SỐ j
// =========================================================================
float dist(uint16_t i, uint16_t j) {
    int tidx = resolveTagIndex(i);
    int aidx = resolveAnchorIndex(j);
    if (tidx < 0 || aidx < 0) return -1.0f;
    if (aidx >= configured_anchor_count) return -1.0f;
    if (!valid_matrix[tidx][aidx]) return -1.0f;
    return dist_matrix[tidx][aidx];
}

// =========================================================================
// 2. HÀM `pos(i)`: TRẢ VỀ TỌA ĐỘ (x, y, z) CỦA TAG CHỈ SỐ i
// =========================================================================
Point3D pos(uint16_t i) {
    int tidx = resolveTagIndex(i);
    if (tidx >= 0 && tidx < MAX_TAGS && pos_valid[tidx]) {
        return pos_matrix[tidx];
    }
    Point3D invalid = { NAN, NAN, NAN };
    return invalid;
}

static void resetMeasurementFilters() {
    for (uint8_t i = 0; i < MAX_ANCHORS; i++) {
        filtered_distances[i] = -1.0f;
        distance_filter_ready[i] = false;
        raw_distances[i] = NAN;
        range_history_count[i] = 0;
        range_history_next[i] = 0;
    }
    filtered_position = { NAN, NAN, NAN };
    previous_raw_position = { NAN, NAN, NAN };
    position_filter_ready = false;
    previous_position_ms = 0;
}

static void resetTagMeasurements() {
    anchor_config_ready = false;
    configured_anchor_count = 0;
    synced = false;
    for (uint8_t i = 0; i < MAX_TAGS; i++) {
        pos_valid[i] = false;
        pos_matrix[i] = { NAN, NAN, NAN };
        for (uint8_t j = 0; j < MAX_ANCHORS; j++) {
            valid_matrix[i][j] = false;
            dist_matrix[i][j] = -1.0f;
        }
    }
    resetMeasurementFilters();
}

static float smoothDistance(uint8_t anchor_index, float measured) {
    if (!distance_filter_ready[anchor_index]) {
        filtered_distances[anchor_index] = measured;
        distance_filter_ready[anchor_index] = true;
        return measured;
    }

    const float change = fabsf(measured - filtered_distances[anchor_index]);
    const float alpha = 0.20f + fminf(0.55f, change * 0.55f);
    filtered_distances[anchor_index] +=
        alpha * (measured - filtered_distances[anchor_index]);
    return filtered_distances[anchor_index];
}

static Point3D smoothPosition(const Point3D &measured, uint32_t now_ms) {
    if (!position_filter_ready) {
        filtered_position = measured;
        previous_raw_position = measured;
        previous_position_ms = now_ms;
        position_filter_ready = true;
        return filtered_position;
    }

    const float dt = fmaxf((now_ms - previous_position_ms) / 1000.0f, 0.1f);
    const float dx_raw = measured.x - previous_raw_position.x;
    const float dy_raw = measured.y - previous_raw_position.y;
    const float dz_raw = measured.z - previous_raw_position.z;
    const float speed = sqrtf(dx_raw * dx_raw + dy_raw * dy_raw +
                              dz_raw * dz_raw) / dt;
    const float alpha = 0.20f + 0.55f * fminf(speed / 1.2f, 1.0f);

    filtered_position.x += alpha * (measured.x - filtered_position.x);
    filtered_position.y += alpha * (measured.y - filtered_position.y);
    filtered_position.z += alpha * (measured.z - filtered_position.z);
    previous_raw_position = measured;
    previous_position_ms = now_ms;
    return filtered_position;
}

static void recordRawDistance(uint8_t anchor_index, float measured) {
    raw_distances[anchor_index] = measured;
    range_history[anchor_index][range_history_next[anchor_index]] = measured;
    range_history_next[anchor_index] =
        (range_history_next[anchor_index] + 1) % RANGE_HISTORY_SIZE;
    if (range_history_count[anchor_index] < RANGE_HISTORY_SIZE) {
        range_history_count[anchor_index]++;
    }
}

static void getRangeHistoryStats(uint8_t anchor_index, float &peak_to_peak,
                                 float &standard_deviation) {
    const uint8_t count = range_history_count[anchor_index];
    if (count < 2) {
        peak_to_peak = NAN;
        standard_deviation = NAN;
        return;
    }

    float minimum = range_history[anchor_index][0];
    float maximum = minimum;
    float sum = 0.0f;
    for (uint8_t i = 0; i < count; i++) {
        const float value = range_history[anchor_index][i];
        minimum = fminf(minimum, value);
        maximum = fmaxf(maximum, value);
        sum += value;
    }
    const float mean = sum / count;
    float squared_error_sum = 0.0f;
    for (uint8_t i = 0; i < count; i++) {
        const float error = range_history[anchor_index][i] - mean;
        squared_error_sum += error * error;
    }
    peak_to_peak = maximum - minimum;
    standard_deviation = sqrtf(squared_error_sum / count);
}

static void printMeasurementValue(float value) {
    if (isfinite(value)) {
        Serial.print(value, 3);
    } else {
        Serial.print("N/A");
    }
}

static void printErrorReport(uint8_t tidx, bool position_valid_this_cycle,
                             const Point3D &raw_position) {
    Serial.print("\n--- DO LECH KHOANG CACH (m), chu ky ");
    Serial.print(millis());
    Serial.println(" ---");
    Serial.println(
        "Anchor\tDo tho\tDa loc\t|Tho-loc|\tP-P/10\tSD/10");
    for (uint8_t j = 0; j < NUM_ANCHORS; j++) {
        float peak_to_peak, standard_deviation;
        getRangeHistoryStats(j, peak_to_peak, standard_deviation);

        Serial.print("A"); Serial.print(j);
        Serial.print('\t');
        printMeasurementValue(valid_matrix[tidx][j] ? raw_distances[j] : NAN);
        Serial.print('\t');
        printMeasurementValue(valid_matrix[tidx][j] ? dist_matrix[tidx][j] : NAN);
        Serial.print('\t');
        printMeasurementValue(valid_matrix[tidx][j]
            ? fabsf(raw_distances[j] - dist_matrix[tidx][j]) : NAN);
        Serial.print('\t');
        printMeasurementValue(peak_to_peak);
        Serial.print('\t');
        printMeasurementValue(standard_deviation);
        Serial.println();
    }

    const Point3D filtered = position_valid_this_cycle
        ? pos_matrix[tidx] : Point3D{NAN, NAN, NAN};
    const float dx = position_valid_this_cycle
        ? fabsf(raw_position.x - filtered.x) : NAN;
    const float dy = position_valid_this_cycle
        ? fabsf(raw_position.y - filtered.y) : NAN;
    const float dz = position_valid_this_cycle
        ? fabsf(raw_position.z - filtered.z) : NAN;
    const float position_delta = position_valid_this_cycle
        ? sqrtf(dx * dx + dy * dy + dz * dz) : NAN;

    Serial.println("--- DO LECH TOA DO 3D (m) ---");
    Serial.print("Tho:    [");
    printMeasurementValue(position_valid_this_cycle ? raw_position.x : NAN);
    Serial.print(", ");
    printMeasurementValue(position_valid_this_cycle ? raw_position.y : NAN);
    Serial.print(", ");
    printMeasurementValue(position_valid_this_cycle ? raw_position.z : NAN);
    Serial.println("]");
    Serial.print("Da loc: [");
    printMeasurementValue(filtered.x);
    Serial.print(", ");
    printMeasurementValue(filtered.y);
    Serial.print(", ");
    printMeasurementValue(filtered.z);
    Serial.println("]");
    Serial.print("Do lech: |dx|=");
    printMeasurementValue(dx);
    Serial.print(", |dy|=");
    printMeasurementValue(dy);
    Serial.print(", |dz|=");
    printMeasurementValue(dz);
    Serial.print(", tong 3D=");
    printMeasurementValue(position_delta);
    Serial.println();
}

static void requestAnchorConfiguration() {
    uint8_t sequence = frame_seq_nb++;
    uint8_t request[] = {
        0x41, 0x88, sequence,
        (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
        (uint8_t)MASTER_ANCHOR_ID, (uint8_t)(MASTER_ANCHOR_ID >> 8),
        (uint8_t)TAG_ID, (uint8_t)(TAG_ID >> 8),
        FUNC_CONFIG_REQUEST,
        0, 0
    };

    dwt_forcetrxoff();
    dwt_write32bitreg(SYS_STATUS_ID,
                      SYS_STATUS_TXFRS_BIT_MASK |
                      SYS_STATUS_RXFCG_BIT_MASK |
                      SYS_STATUS_ALL_RX_TO |
                      SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(sizeof(request), request, 0);
    dwt_writetxfctrl(sizeof(request), 0, 0);
    if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS) {
        Serial.println("Config request TX failed");
        return;
    }

    uint32_t tx_start = millis();
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
        if (millis() - tx_start >= 100) {
            Serial.println("Config request TX timeout");
            dwt_forcetrxoff();
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
            return;
        }
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);

    uint32_t response_wait_start = millis();
    while (millis() - response_wait_start < 250) {
        dwt_forcetrxoff();
        dwt_write32bitreg(SYS_STATUS_ID,
                          SYS_STATUS_RXFCG_BIT_MASK |
                          SYS_STATUS_ALL_RX_TO |
                          SYS_STATUS_ALL_RX_ERR);
        dwt_setrxtimeout(30000);
        if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
            Serial.println("Config response RX enable failed");
            return;
        }

        uint32_t rx_start = millis();
        while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
                 (SYS_STATUS_RXFCG_BIT_MASK |
                  SYS_STATUS_ALL_RX_TO |
                  SYS_STATUS_ALL_RX_ERR))) {
            if (millis() - rx_start >= 40) {
                dwt_forcetrxoff();
                break;
            }
        }

        if (!(status_reg & SYS_STATUS_RXFCG_BIT_MASK)) {
            dwt_write32bitreg(SYS_STATUS_ID,
                              SYS_STATUS_ALL_RX_TO |
                              SYS_STATUS_ALL_RX_ERR);
            continue;
        }

        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
        uint32_t frame_length = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        if (frame_length < FCS_LEN) {
            continue;
        }
        uint16_t data_length = frame_length - FCS_LEN;
        if (data_length < CONFIG_HEADER_LEN ||
            data_length > sizeof(rx_buffer)) {
            continue;
        }
        dwt_readrxdata(rx_buffer, data_length, 0);

        if (read_u16_le(&rx_buffer[3]) != NET_PAN_ID ||
            read_u16_le(&rx_buffer[5]) != TAG_ID ||
            read_u16_le(&rx_buffer[7]) != MASTER_ANCHOR_ID ||
            rx_buffer[9] != FUNC_CONFIG ||
            rx_buffer[2] != sequence ||
            rx_buffer[10] != CONFIG_VERSION) {
            continue;
        }

        uint8_t count = rx_buffer[12];
        if (rx_buffer[11] != 1 ||
            count < 4 ||
            count > MAX_ANCHORS ||
            rx_buffer[13] != 3 ||
            data_length < CONFIG_HEADER_LEN + count * 12) {
            anchor_config_ready = false;
            configured_anchor_count = 0;
            Serial.println("Anchor coordinates not ready");
            return;
        }

        for (int i = 0; i < count; i++) {
            const uint8_t *p = &rx_buffer[CONFIG_HEADER_LEN + i * 12];
            float x = read_float32_le(&p[0]);
            float y = read_float32_le(&p[4]);
            float z = read_float32_le(&p[8]);
            if (!isfinite(x) || !isfinite(y) || !isfinite(z)) {
                anchor_config_ready = false;
                configured_anchor_count = 0;
                Serial.println("Invalid anchor coordinates");
                return;
            }
            anchors[i].x = x;
            anchors[i].y = y;
            anchors[i].z = z;
        }

        configured_anchor_count = count;
        anchor_config_ready = true;
        resetMeasurementFilters();
        for (uint8_t i = 0; i < MAX_TAGS; i++) {
            pos_valid[i] = false;
        }
        Serial.print("Anchor coordinates received: ");
        Serial.println(count);
        for (int i = 0; i < configured_anchor_count; i++) {
            Serial.print("  A");
            Serial.print(i);
            Serial.print(" = (");
            Serial.print(anchors[i].x, 3);
            Serial.print(", ");
            Serial.print(anchors[i].y, 3);
            Serial.print(", ");
            Serial.print(anchors[i].z, 3);
            Serial.println(") m");
        }
        return;
    }

    Serial.println("Anchor config response timeout");
}

static bool transmitCoordinateResetRequest(uint16_t request_id) {
    uint8_t request[] = {
        0x41, 0x88, frame_seq_nb++,
        (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
        0xFF, 0xFF,
        (uint8_t)TAG_ID, (uint8_t)(TAG_ID >> 8),
        FUNC_RESET_COORDS,
        CONFIG_VERSION,
        (uint8_t)request_id, (uint8_t)(request_id >> 8)
    };

    dwt_forcetrxoff();
    dwt_write32bitreg(SYS_STATUS_ID,
                      SYS_STATUS_TXFRS_BIT_MASK |
                      SYS_STATUS_RXFCG_BIT_MASK |
                      SYS_STATUS_ALL_RX_TO |
                      SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(sizeof(request), request, 0);
    dwt_writetxfctrl(sizeof(request), 0, 0);
    if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS) {
        return false;
    }

    const uint32_t tx_start = millis();
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {
        if (millis() - tx_start >= 100) {
            dwt_forcetrxoff();
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
            return false;
        }
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    return true;
}

static void receiveResetAcknowledgements(uint16_t request_id,
                                         uint8_t &acknowledgement_mask) {
    const uint32_t listen_start = millis();
    while (millis() - listen_start < 80) {
        dwt_forcetrxoff();
        dwt_write32bitreg(SYS_STATUS_ID,
                          SYS_STATUS_RXFCG_BIT_MASK |
                          SYS_STATUS_ALL_RX_TO |
                          SYS_STATUS_ALL_RX_ERR);
        dwt_setrxtimeout(20000);
        if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
            Serial.println("Reset ACK RX enable failed");
            return;
        }

        const uint32_t rx_start = millis();
        while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
                 (SYS_STATUS_RXFCG_BIT_MASK |
                  SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {
            if (millis() - rx_start >= 30) break;
        }

        if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
            const uint32_t frame_length =
                dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
            if (frame_length >= FCS_LEN) {
                const uint32_t data_length = frame_length - FCS_LEN;
                if (data_length >= 14 && data_length <= sizeof(rx_buffer)) {
                    dwt_readrxdata(rx_buffer, data_length, 0);
                    const uint16_t source = read_u16_le(&rx_buffer[7]);
                    if (read_u16_le(&rx_buffer[3]) == NET_PAN_ID &&
                        read_u16_le(&rx_buffer[5]) == TAG_ID &&
                        source >= 0xA0 && source <= 0xA3 &&
                        rx_buffer[9] == FUNC_RESET_ACK &&
                        rx_buffer[10] == CONFIG_VERSION &&
                        rx_buffer[11] == (uint8_t)(source - 0xA0) &&
                        read_u16_le(&rx_buffer[12]) == request_id) {
                        acknowledgement_mask |=
                            (uint8_t)(1U << (source - 0xA0));
                    }
                }
            }
        } else {
            dwt_write32bitreg(SYS_STATUS_ID,
                              SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        }
    }
    dwt_forcetrxoff();
}

static void sendCoordinateResetRequest() {
    reset_request_id++;
    if (reset_request_id == 0) reset_request_id++;
    const uint16_t request_id = reset_request_id;
    uint8_t acknowledgement_mask = 0;
    bool local_state_reset = false;

    Serial.println("Broadcasting reset; waiting for anchor acknowledgements...");
    for (uint8_t attempt = 0; attempt < 100 &&
         acknowledgement_mask != 0x0F; attempt++) {
        if (!transmitCoordinateResetRequest(request_id)) {
            Serial.println("Coordinate reset request TX failed; retrying");
        } else if (!local_state_reset) {
            resetTagMeasurements();
            local_state_reset = true;
        }

        receiveResetAcknowledgements(request_id, acknowledgement_mask);
        if ((attempt % 10) == 9) {
            Serial.print("Reset ACK mask: 0x");
            Serial.println(acknowledgement_mask, HEX);
        }
        if (acknowledgement_mask != 0x0F) delay(170);
    }

    if (acknowledgement_mask == 0x0F) {
        Serial.println("All four anchors acknowledged reset; A0 will recalibrate.");
    } else {
        Serial.print("Reset incomplete; missing anchor ACK mask 0x");
        Serial.println((uint8_t)(0x0F & ~acknowledgement_mask), HEX);
    }
}

static void serviceSerialCommands() {
    while (Serial.available()) {
        const char command = (char)Serial.read();
        if (command == 'r' || command == 'R') {
            sendCoordinateResetRequest();
        } else if (command == 'c' || command == 'C') {
            requestAnchorConfiguration();
        }
    }
}

// =========================================================================
// 3. CÔNG THỨC HỆ TỌA ĐỘ 3D (MULTILATERATION - LEAST SQUARES + GAUSS-NEWTON)
// =========================================================================
bool calculateMultilateration(uint8_t tidx, Point3D &resultPos) {
    if (tidx >= MAX_TAGS || !anchor_config_ready || configured_anchor_count < 4) {
        return false;
    }

    int valid_idx[MAX_ANCHORS];
    int count = 0;

    for (int j = 0; j < configured_anchor_count; j++) {
        float d = dist(tidx, j);
        if (d > 0.01f && isfinite(d)) {
            valid_idx[count++] = j;
        }
    }

    if (count < 4) {
        return false;
    }

    int ref = valid_idx[0];
    float x0 = anchors[ref].x;
    float y0 = anchors[ref].y;
    float z0 = anchors[ref].z;
    float d0 = dist(tidx, ref);

    // Hệ phương trình tuyến tính bình phương tối thiểu: (A^T A) p = A^T b
    float normal[3][4] = {};
    for (int k = 1; k < count; k++) {
        int idx = valid_idx[k];
        float xi = anchors[idx].x;
        float yi = anchors[idx].y;
        float zi = anchors[idx].z;
        float di = dist(tidx, idx);

        float a[3] = {
            2.0f * (xi - x0),
            2.0f * (yi - y0),
            2.0f * (zi - z0)
        };
        float b = (d0 * d0) - (di * di) - (x0 * x0) - (y0 * y0) - (z0 * z0)
                + (xi * xi) + (yi * yi) + (zi * zi);

        for (int r = 0; r < 3; r++) {
            for (int c = 0; c < 3; c++) {
                normal[r][c] += a[r] * a[c];
            }
            normal[r][3] += a[r] * b;
        }
    }

    // Khử Gauss có chọn trụ từng phần cho hệ 3x3
    for (int col = 0; col < 3; col++) {
        int pivot = col;
        for (int row = col + 1; row < 3; row++) {
            if (fabsf(normal[row][col]) > fabsf(normal[pivot][col])) {
                pivot = row;
            }
        }
        if (fabsf(normal[pivot][col]) < 1e-6f) {
            return false;
        }
        if (pivot != col) {
            for (int c = col; c < 4; c++) {
                float tmp = normal[col][c];
                normal[col][c] = normal[pivot][c];
                normal[pivot][c] = tmp;
            }
        }
        float divisor = normal[col][col];
        for (int c = col; c < 4; c++) {
            normal[col][c] /= divisor;
        }
        for (int row = 0; row < 3; row++) {
            if (row == col) continue;
            float factor = normal[row][col];
            for (int c = col; c < 4; c++) {
                normal[row][c] -= factor * normal[col][c];
            }
        }
    }

    resultPos.x = normal[0][3];
    resultPos.y = normal[1][3];
    resultPos.z = normal[2][3];

    // Tinh chỉnh phi tuyến Gauss-Newton
    for (int iter = 0; iter < 15; iter++) {
        float H[3][4] = {};

        for (int k = 0; k < count; k++) {
            int idx = valid_idx[k];
            float dx = resultPos.x - anchors[idx].x;
            float dy = resultPos.y - anchors[idx].y;
            float dz = resultPos.z - anchors[idx].z;

            float predicted = sqrtf(dx * dx + dy * dy + dz * dz);
            if (predicted < 1e-6f) {
                return false;
            }

            float measured = dist(tidx, idx);
            float error = predicted - measured;

            float J[3] = {
                dx / predicted,
                dy / predicted,
                dz / predicted
            };

            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) {
                    H[r][c] += J[r] * J[c];
                }
                H[r][3] -= J[r] * error;
            }
        }

        bool singular = false;
        for (int col = 0; col < 3; col++) {
            int pivot = col;
            for (int row = col + 1; row < 3; row++) {
                if (fabsf(H[row][col]) > fabsf(H[pivot][col])) {
                    pivot = row;
                }
            }
            if (fabsf(H[pivot][col]) < 1e-8f) {
                singular = true;
                break;
            }
            if (pivot != col) {
                for (int c = col; c < 4; c++) {
                    float tmp = H[col][c];
                    H[col][c] = H[pivot][c];
                    H[pivot][c] = tmp;
                }
            }
            float divisor = H[col][col];
            for (int c = col; c < 4; c++) {
                H[col][c] /= divisor;
            }
            for (int row = 0; row < 3; row++) {
                if (row == col) continue;
                float factor = H[row][col];
                for (int c = col; c < 4; c++) {
                    H[row][c] -= factor * H[col][c];
                }
            }
        }

        if (singular) {
            return false;
        }

        float dx = H[0][3];
        float dy = H[1][3];
        float dz = H[2][3];

        resultPos.x += dx;
        resultPos.y += dy;
        resultPos.z += dz;

        if (sqrtf(dx * dx + dy * dy + dz * dz) < 0.0001f) {
            break;
        }
    }

    bool ok = isfinite(resultPos.x) && isfinite(resultPos.y) && isfinite(resultPos.z);
    if (ok) {
        pos_matrix[tidx] = resultPos;
        pos_valid[tidx] = true;
    }
    return ok;
}

// =========================================================================
// 4. IN MA TRẬN KHOẢNG CÁCH VÀ MA TRẬN TỌA ĐỘ RA MÀN HÌNH
// =========================================================================
void printResultMatrices(uint8_t active_tidx) {
    uint8_t cols = anchor_config_ready ? configured_anchor_count : NUM_ANCHORS;

    Serial.println("\n--- MA TRAN KHOANG CACH dist[i][j] (m) ---");
    Serial.print("Tag\\Anc");
    for (uint8_t j = 0; j < cols; j++) {
        Serial.print("\tA");
        Serial.print(j);
    }
    Serial.println();

    for (uint8_t i = 0; i < MAX_TAGS; i++) {
        bool has_data = false;
        for (uint8_t j = 0; j < cols; j++) {
            if (valid_matrix[i][j]) {
                has_data = true;
                break;
            }
        }
        if (!has_data && i != active_tidx) continue;

        Serial.print("T");
        Serial.print(i);
        for (uint8_t j = 0; j < cols; j++) {
            Serial.print("\t");
            float d = dist(i, j);
            if (d >= 0.0f) {
                Serial.print(d, 3);
            } else {
                Serial.print("N/A");
            }
        }
        Serial.println();
    }

    Serial.println("--- MA TRAN TOA DO pos[i] = (X, Y, Z) (m) ---");
    for (uint8_t i = 0; i < MAX_TAGS; i++) {
        if (!pos_valid[i] && i != active_tidx) continue;
        Point3D p = pos(i);
        Serial.print("T");
        Serial.print(i);
        if (isfinite(p.x) && isfinite(p.y) && isfinite(p.z)) {
            Serial.print(": [");
            Serial.print(p.x, 3);
            Serial.print(", ");
            Serial.print(p.y, 3);
            Serial.print(", ");
            Serial.print(p.z, 3);
            Serial.println("]");
        } else {
            Serial.println(": [N/A, N/A, N/A]");
        }
    }
    Serial.println("---------------------------------------------\n");
}

void setup() {
    Serial.begin(115200);
    const uint32_t boot_nonce = micros();
    reset_request_id = (uint16_t)(boot_nonce ^ (boot_nonce >> 16) ^
                                  ((uint32_t)TAG_ID << 8));

    for (int i = 0; i < MAX_TAGS; i++) {
        pos_valid[i] = false;
        pos_matrix[i] = { NAN, NAN, NAN };
        for (int j = 0; j < MAX_ANCHORS; j++) {
            valid_matrix[i][j] = false;
            dist_matrix[i][j] = -1.0f;
        }
    }

    spiBegin(PIN_IRQ, PIN_RST);
    spiSelect(PIN_SS);
    delay(2);

    dwt_softreset();
    delay(200);

    while (!dwt_checkidlerc()) {
        Serial.println("IDLE FAILED");
        while (100);
    }

    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
        Serial.println("INIT FAILED");
        while (100);
    }

    dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);

    if (dwt_configure(&config)) {
        Serial.println("CONFIG FAILED");
        while (100);
    }

    dwt_configuretxrf(&txconfig_options);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    Serial.println("Tag ready; anchor coordinates will be requested from A0.");
    Serial.println("Send 'r' in Serial Monitor to reset and await all anchor ACKs.");
    Serial.println("Send 'c' in Serial Monitor to request anchor coordinates again.");
}

void performRangingCycle() {
    int tidx_signed = resolveTagIndex(TAG_ID);
    if (tidx_signed < 0) return;
    uint8_t my_tidx = (uint8_t)tidx_signed;

    uint8_t anchor_count = anchor_config_ready ? configured_anchor_count : NUM_ANCHORS;
    for (int j = 0; j < MAX_ANCHORS; j++) {
        valid_matrix[my_tidx][j] = false;
        dist_matrix[my_tidx][j] = -1.0f;
        raw_distances[j] = NAN;
    }
    pos_valid[my_tidx] = false;
    uint8_t report_mask = 0;

    // Gửi gói tin Poll broadcast tới toàn bộ các Anchor
    tx_poll_msg[2] = frame_seq_nb++;
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
    dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);
    dwt_starttx(DWT_START_TX_IMMEDIATE);

    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {}
    uint64_t poll_tx_ts = get_tx_timestamp_u64();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);

    // Lắng nghe phản hồi Response từ các Anchor theo khe thời gian trễ
    uint32_t listen_start = millis();
    while (millis() - listen_start < (anchor_count * 6 + 10)) {
        dwt_setrxtimeout(6000);
        dwt_rxenable(DWT_START_RX_IMMEDIATE);

        while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
                 (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {}

        if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
            uint64_t resp_rx_ts = get_rx_timestamp_u64();
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);

            uint32_t rx_frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
            if (rx_frame_len >= FCS_LEN) {
                uint32_t frame_len = rx_frame_len - FCS_LEN;
                if (frame_len < 18 || frame_len > sizeof(rx_buffer)) {
                    continue;
                }
                dwt_readrxdata(rx_buffer, frame_len, 0);
                uint16_t pan_id = rx_buffer[3] | (rx_buffer[4] << 8);
                uint8_t func_code = rx_buffer[9];

                if (pan_id == NET_PAN_ID &&
                    func_code == FUNC_RESPONSE &&
                    read_u16_le(&rx_buffer[5]) == TAG_ID &&
                    rx_buffer[2] == tx_poll_msg[2]) {
                    uint16_t anc_id = rx_buffer[7] | (rx_buffer[8] << 8);
                    uint8_t aidx = anc_id & 0x0F;

                    if (aidx < anchor_count) {
                        uint32_t poll_rx_ts_anc, resp_tx_ts_anc;
                        resp_msg_get_ts(&rx_buffer[10], &poll_rx_ts_anc);
                        resp_msg_get_ts(&rx_buffer[14], &resp_tx_ts_anc);

                        int32_t rtd_init = resp_rx_ts - poll_tx_ts;
                        int32_t rtd_resp = resp_tx_ts_anc - poll_rx_ts_anc;
                        float clockOffsetRatio = ((float)dwt_readclockoffset()) / (uint32_t)(1 << 26);

                        double tof = ((rtd_init - rtd_resp * (1.0 - clockOffsetRatio)) / 2.0) * DWT_TIME_UNITS;
                        double calc_dist = tof * SPEED_OF_LIGHT;

                        if (calc_dist > 0.0 && calc_dist < 100.0) {
                            recordRawDistance(aidx, (float)calc_dist);
                            dist_matrix[my_tidx][aidx] =
                                smoothDistance(aidx, (float)calc_dist);
                            valid_matrix[my_tidx][aidx] = true;
                            report_mask |= (1 << aidx);
                        }
                    }
                }
            }
        } else {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        }
    }

    // Gửi bản tin Report dữ liệu thô ra ngoài để trực quan hóa
    tx_report_msg[2] = frame_seq_nb;
    tx_report_msg[10] = report_mask;
    for (int j = 0; j < MAX_ANCHORS; j++) {
        int16_t dist_cm = valid_matrix[my_tidx][j] ? (int16_t)(dist_matrix[my_tidx][j] * 100.0f) : -1;
        tx_report_msg[11 + j * 2] = (uint8_t)(dist_cm & 0xFF);
        tx_report_msg[11 + j * 2 + 1] = (uint8_t)((dist_cm >> 8) & 0xFF);
    }
    dwt_writetxdata(sizeof(tx_report_msg), tx_report_msg, 0);
    dwt_writetxfctrl(sizeof(tx_report_msg), 0, 0);
    dwt_starttx(DWT_START_TX_IMMEDIATE);
    while (!(dwt_read32bitreg(SYS_STATUS_ID) & SYS_STATUS_TXFRS_BIT_MASK)) {}
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);

    // Tính tọa độ 3D và xuất ma trận kết quả
    Point3D tagPos = { NAN, NAN, NAN };
    bool position_valid_this_cycle =
        calculateMultilateration(my_tidx, tagPos);
    if (!position_valid_this_cycle) {
        Serial.println("POS -> Khong du anchor hop le (< 4) hoac hinh hoc 3D suy bien");
    } else {
        pos_matrix[my_tidx] = smoothPosition(tagPos, millis());
    }
    printErrorReport(my_tidx, position_valid_this_cycle, tagPos);
    printResultMatrices(my_tidx);
}

void loop() {
    serviceSerialCommands();

    // Chờ nhận bản tin Beacon đồng bộ từ Master Anchor (0xA0)
    dwt_setrxtimeout(50000);
    dwt_rxenable(DWT_START_RX_IMMEDIATE);

    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) &
             (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR))) {}

    if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
        uint32_t frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        if (frame_len >= FCS_LEN && frame_len - FCS_LEN <= sizeof(rx_buffer)) {
            uint16_t data_len = frame_len - FCS_LEN;
            dwt_readrxdata(rx_buffer, data_len, 0);
            uint16_t pan_id = rx_buffer[3] | (rx_buffer[4] << 8);
            if (data_len >= 10 && pan_id == NET_PAN_ID &&
                rx_buffer[9] == FUNC_BEACON &&
                read_u16_le(&rx_buffer[7]) == MASTER_ANCHOR_ID) {
                last_beacon_rx_ms = millis();
                synced = true;
                if (!anchor_config_ready) {
                    requestAnchorConfiguration();
                }
            }
        }
    } else {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    }

    if (synced) {
        uint32_t elapsed = millis() - last_beacon_rx_ms;
        uint32_t my_slot_start = TAG_SLOT_START_MS;

        if (elapsed >= my_slot_start && elapsed < my_slot_start + SLOT_DURATION_MS) {
            performRangingCycle();
            synced = false;
        }
    }

    serviceSerialCommands();
}