#include <Arduino.h>
#include <math.h>
#include <string.h>
#include "dw3000.h"

// Firmware dung chung cho A0..A3. Moi file chi khac ANCHOR_INDEX.
#define ANCHOR_INDEX             0                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                          
#define ANCHOR_ID                (0xA0 + ANCHOR_INDEX)
#define MASTER_ANCHOR_INDEX      0
#define MASTER_ANCHOR_ID         0xA0

#define NET_PAN_ID               0xDECA
#define FUNC_POLL                0xE0
#define FUNC_RESPONSE            0xE1
#define FUNC_REPORT              0xE2
#define FUNC_BEACON              0xE3
#define FUNC_ANCHOR_POLL         0xE4
#define FUNC_ANCHOR_RESPONSE    0xE5
#define FUNC_CONFIG_REQUEST      0xE6
#define FUNC_CONFIG              0xE7
#define FUNC_PAIR_REQUEST        0xE8
#define FUNC_PAIR_REPORT         0xE9
#define FUNC_PAIR_STORE          0xEA
#define FUNC_PAIR_STORE_ACK      0xEB
#define FUNC_RESET_COORDS        0xEC
#define FUNC_RESET_ACK           0xED

#define NUM_ANCHORS              4
#define MAX_ANCHORS              8
#define TDMA_FRAME_MS            1400
#define BEACON_START_DELAY_MS    5000
#define BEACON_INTERVAL_MS       TDMA_FRAME_MS
#define RANGE_TARGET_SAMPLES     60
#define RANGE_MAX_ATTEMPTS       180
#define RANGE_MIN_VALID_SAMPLES  45
#define RANGE_INTER_SAMPLE_DELAY_MS 12
#define RANGE_MAX_STD_M          0.06f
#define CALIBRATION_RETRY_MS     1500
#define PAIR_RETRY_MS            1500
#define STORE_RETRY_MS           500
#define PAIR_REQUEST_RETRIES     3
#define PAIR_RESPONSE_TIMEOUT_MS 120
#define RX_POLL_TIMEOUT_UUS      10000
#define TAG_RESPONSE_DELAY_UUS(index) (2000 + (index) * 5000)
#define RANGE_RESPONSE_DELAY_UUS 2000
#define RANGE_RESPONSE_TIMEOUT_UUS 8000
#define TAG_SLOT_START_MS        550

#define RX_BUF_LEN               96
#define CONFIG_VERSION           2
#define CONFIG_HEADER_LEN        14
#define CONFIG_COORD_BYTES       12
#define PAIR_REQUEST_LEN         13
#define PAIR_REPORT_LEN          23
#define PAIR_STORE_LEN           23
#define PAIR_STORE_ACK_LEN       15

static_assert(ANCHOR_INDEX < NUM_ANCHORS, "ANCHOR_INDEX must be 0..3");
static_assert(sizeof(float) == 4, "Coordinate protocol requires 32-bit floats");

const uint8_t PIN_RST = DW3000_PIN_RST;
const uint8_t PIN_IRQ = DW3000_PIN_IRQ;
const uint8_t PIN_SS  = DW3000_PIN_CS;

static dwt_config_t config = {
    5, DWT_PLEN_128, DWT_PAC8, 9, 9,
    1, DWT_BR_6M8, DWT_PHRMODE_STD, DWT_PHRRATE_STD,
    (129 + 8 - 8), DWT_STS_MODE_OFF, DWT_STS_LEN_64, DWT_PDOA_M0
};

#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385
#define SPEED_OF_LIGHT 299702547.0
#define RESP_POLL_RX_TS_IDX 10
#define RESP_TX_TS_IDX 14
#define BEACON_SEQ_IDX 10
#define BEACON_FRAME_IDX 11
#define BEACON_SLOT_IDX 13

static uint8_t tx_resp_msg[] = {
    0x41, 0x88, 0,
    0, 0, 0, 0, 0, 0,
    FUNC_RESPONSE,
    0, 0, 0, 0, 0, 0, 0, 0
};

static uint8_t tx_beacon_msg[] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    0, 0, 0, 0,
    FUNC_BEACON,
    0,
    0, 0,
    0, 0,
    0, 0
};

static uint8_t tx_anchor_poll_msg[] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    0, 0, 0, 0,
    FUNC_ANCHOR_POLL
};

static uint8_t tx_pair_request_msg[PAIR_REQUEST_LEN] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    0, 0, 0, 0,
    FUNC_PAIR_REQUEST,
    CONFIG_VERSION, 0, 0
};

static uint8_t tx_pair_report_msg[PAIR_REPORT_LEN] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    0, 0, 0, 0,
    FUNC_PAIR_REPORT,
    CONFIG_VERSION, 0, 0, 0,
    0, 0, 0, 0,
    0, 0, 0, 0,
    0
};

static uint8_t tx_pair_store_msg[PAIR_STORE_LEN] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    0, 0, 0, 0,
    FUNC_PAIR_STORE,
    CONFIG_VERSION, 0, 0, 1,
    0, 0, 0, 0,
    0, 0, 0, 0,
    0
};

static uint8_t tx_pair_store_ack_msg[PAIR_STORE_ACK_LEN] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    0, 0, 0, 0,
    FUNC_PAIR_STORE_ACK,
    CONFIG_VERSION, 0, 0, 0, 0
};

static uint8_t tx_config_msg[CONFIG_HEADER_LEN + MAX_ANCHORS * CONFIG_COORD_BYTES] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    0, 0, (uint8_t)ANCHOR_ID, (uint8_t)(ANCHOR_ID >> 8),
    FUNC_CONFIG
};

static uint8_t rx_buffer[RX_BUF_LEN];
static uint32_t status_reg = 0;
static uint64_t last_rx_timestamp = 0;
static uint8_t frame_sequence = 0;
static uint8_t pair_sequence = 0;
static uint8_t beacon_sequence = 0;
static uint32_t last_beacon_tx_ms = 0;
static uint32_t next_calibration_attempt_ms = 0;
static uint32_t next_pair_measure_ms[NUM_ANCHORS][NUM_ANCHORS] = {};
static uint32_t next_pair_store_ms[NUM_ANCHORS][NUM_ANCHORS] = {};
static uint16_t last_reset_request_id = 0;
static bool has_reset_request_id = false;

struct PairData {
    float distance_m;
    float std_dev_m;
    uint8_t sample_count;
    bool valid;
    bool peer_stored;
};

static PairData pair_data[NUM_ANCHORS][NUM_ANCHORS];
static float anchor_coordinates[MAX_ANCHORS][3] = {};
static bool coordinates_ready = false;

extern dwt_txconfig_t txconfig_options;

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static void write_u16_le(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void write_float32_le(uint8_t *data, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    data[0] = (uint8_t)bits;
    data[1] = (uint8_t)(bits >> 8);
    data[2] = (uint8_t)(bits >> 16);
    data[3] = (uint8_t)(bits >> 24);
}

static float read_float32_le(const uint8_t *data)
{
    uint32_t bits = (uint32_t)data[0] |
                    ((uint32_t)data[1] << 8) |
                    ((uint32_t)data[2] << 16) |
                    ((uint32_t)data[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static bool wait_for_status(uint32_t mask, uint32_t timeout_ms)
{
    const uint32_t start = millis();
    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) & mask)) {
        if (millis() - start >= timeout_ms) return false;
    }
    return true;
}

static bool transmit_immediate(const uint8_t *frame, uint16_t length,
                               bool ranging_frame)
{
    dwt_forcetrxoff();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK |
                      SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO |
                      SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(length, (uint8_t *)frame, 0);
    dwt_writetxfctrl(length + FCS_LEN, 0, ranging_frame ? 1 : 0);
    if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS) return false;
    if (!wait_for_status(SYS_STATUS_TXFRS_BIT_MASK, 30)) {
        dwt_forcetrxoff();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
        return false;
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    return true;
}

static void send_beacon(void)
{
    tx_beacon_msg[2] = beacon_sequence++;
    write_u16_le(&tx_beacon_msg[11], TDMA_FRAME_MS);
    write_u16_le(&tx_beacon_msg[13], TAG_SLOT_START_MS);
    if (!transmit_immediate(tx_beacon_msg, sizeof(tx_beacon_msg), false)) {
        Serial.println("A0: Beacon TX failed");
    }
    last_beacon_tx_ms = millis();
}

static void send_delayed_response(uint8_t function_code, uint16_t destination,
                                  uint64_t poll_rx_timestamp, uint32_t delay_uus)
{
    const uint32_t delayed_tx_time =
        (poll_rx_timestamp + ((uint64_t)delay_uus * UUS_TO_DWT_TIME)) >> 8;
    dwt_setdelayedtrxtime(delayed_tx_time);
    const uint64_t response_tx_timestamp =
        (((uint64_t)(delayed_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

    tx_resp_msg[2] = rx_buffer[2];
    tx_resp_msg[3] = rx_buffer[3];
    tx_resp_msg[4] = rx_buffer[4];
    write_u16_le(&tx_resp_msg[5], destination);
    write_u16_le(&tx_resp_msg[7], ANCHOR_ID);
    tx_resp_msg[9] = function_code;
    resp_msg_set_ts(&tx_resp_msg[RESP_POLL_RX_TS_IDX], poll_rx_timestamp);
    resp_msg_set_ts(&tx_resp_msg[RESP_TX_TS_IDX], response_tx_timestamp);

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK |
                      SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(sizeof(tx_resp_msg), tx_resp_msg, 0);
    dwt_writetxfctrl(sizeof(tx_resp_msg) + FCS_LEN, 0, 1);
    if (dwt_starttx(DWT_START_TX_DELAYED) == DWT_SUCCESS) {
        if (!wait_for_status(SYS_STATUS_TXFRS_BIT_MASK, 30)) {
            Serial.println("Delayed response TX timeout");
            dwt_forcetrxoff();
        }
    } else {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO |
                          SYS_STATUS_ALL_RX_ERR | SYS_STATUS_TXFRS_BIT_MASK);
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
}

static void handle_tag_poll(void)
{
    const uint16_t destination = read_u16_le(&rx_buffer[5]);
    if (destination != 0xFFFF && destination != ANCHOR_ID) return;
    send_delayed_response(FUNC_RESPONSE, read_u16_le(&rx_buffer[7]),
                          last_rx_timestamp, TAG_RESPONSE_DELAY_UUS(ANCHOR_INDEX));
}

static void handle_anchor_poll(void)
{
    const uint16_t destination = read_u16_le(&rx_buffer[5]);
    const uint16_t source = read_u16_le(&rx_buffer[7]);
    if (destination != ANCHOR_ID || source < 0xA0 ||
        source >= 0xA0 + NUM_ANCHORS || source == ANCHOR_ID) return;
    send_delayed_response(FUNC_ANCHOR_RESPONSE, source,
                          last_rx_timestamp, RANGE_RESPONSE_DELAY_UUS);
}

static void store_pair(uint8_t first, uint8_t second, float distance_m,
                       float std_dev_m, uint8_t sample_count, bool peer_stored)
{
    if (first >= NUM_ANCHORS || second >= NUM_ANCHORS || first == second) return;
    PairData value = {distance_m, std_dev_m, sample_count, true, peer_stored};
    pair_data[first][second] = value;
    pair_data[second][first] = value;
}

static bool measure_anchor_pair_once(uint8_t first, uint8_t second,
                                     float &distance_m)
{
    tx_anchor_poll_msg[2] = pair_sequence++;
    write_u16_le(&tx_anchor_poll_msg[5], (uint16_t)(0xA0 + second));
    write_u16_le(&tx_anchor_poll_msg[7], (uint16_t)(0xA0 + first));

    dwt_forcetrxoff();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK |
                      SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO |
                      SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(sizeof(tx_anchor_poll_msg), tx_anchor_poll_msg, 0);
    dwt_writetxfctrl(sizeof(tx_anchor_poll_msg) + FCS_LEN, 0, 1);
    if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS ||
        !wait_for_status(SYS_STATUS_TXFRS_BIT_MASK, 30)) {
        dwt_forcetrxoff();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
        return false;
    }

    const uint64_t poll_tx_timestamp = get_tx_timestamp_u64();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_setrxtimeout(RANGE_RESPONSE_TIMEOUT_UUS);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) return false;

    if (!wait_for_status(SYS_STATUS_RXFCG_BIT_MASK |
                         SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR, 30) ||
        !(status_reg & SYS_STATUS_RXFCG_BIT_MASK)) {
        dwt_forcetrxoff();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO |
                          SYS_STATUS_ALL_RX_ERR);
        return false;
    }

    const uint64_t response_rx_timestamp = get_rx_timestamp_u64();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
    const uint32_t frame_length = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
    if (frame_length < FCS_LEN + sizeof(tx_resp_msg)) return false;
    const uint32_t data_length = frame_length - FCS_LEN;
    if (data_length > sizeof(rx_buffer)) return false;
    dwt_readrxdata(rx_buffer, data_length, 0);

    if (read_u16_le(&rx_buffer[3]) != NET_PAN_ID ||
        read_u16_le(&rx_buffer[5]) != (uint16_t)(0xA0 + first) ||
        read_u16_le(&rx_buffer[7]) != (uint16_t)(0xA0 + second) ||
        rx_buffer[2] != tx_anchor_poll_msg[2] ||
        rx_buffer[9] != FUNC_ANCHOR_RESPONSE) return false;

    uint32_t remote_poll_rx_timestamp = 0;
    uint32_t remote_response_tx_timestamp = 0;
    resp_msg_get_ts(&rx_buffer[RESP_POLL_RX_TS_IDX], &remote_poll_rx_timestamp);
    resp_msg_get_ts(&rx_buffer[RESP_TX_TS_IDX], &remote_response_tx_timestamp);

    const int32_t round_trip_init = (int32_t)(response_rx_timestamp - poll_tx_timestamp);
    const int32_t round_trip_response =
        (int32_t)(remote_response_tx_timestamp - remote_poll_rx_timestamp);
    const float clock_offset_ratio =
        ((float)dwt_readclockoffset()) / (uint32_t)(1UL << 26);
    const double time_of_flight =
        ((round_trip_init - round_trip_response * (1.0 - clock_offset_ratio)) / 2.0) *
        DWT_TIME_UNITS;
    const double calculated_distance = time_of_flight * SPEED_OF_LIGHT;

    if (!isfinite(calculated_distance) ||
        !(calculated_distance > 0.05 && calculated_distance < 100.0)) return false;
    distance_m = (float)calculated_distance;
    return true;
}

static void sort_float_array(float *values, uint8_t count)
{
    for (uint8_t i = 1; i < count; i++) {
        const float value = values[i];
        int j = (int)i - 1;
        while (j >= 0 && values[j] > value) {
            values[j + 1] = values[j];
            j--;
        }
        values[j + 1] = value;
    }
}

static float median_sorted(const float *values, uint8_t count)
{
    if (!count) return NAN;
    if (count & 1) return values[count / 2];
    return 0.5f * (values[count / 2 - 1] + values[count / 2]);
}

static bool measure_anchor_pair_stable(uint8_t first, uint8_t second,
                                       float &distance_m, float &std_dev_m,
                                       uint8_t &valid_samples)
{
    float samples[RANGE_TARGET_SAMPLES];
    uint8_t sample_count = 0;
    uint8_t attempts = 0;
    const uint32_t start_ms = millis();

    for (; attempts < RANGE_MAX_ATTEMPTS && sample_count < RANGE_TARGET_SAMPLES;
         attempts++) {
        float sample;
        if (measure_anchor_pair_once(first, second, sample)) {
            samples[sample_count++] = sample;
        }
        delay(RANGE_INTER_SAMPLE_DELAY_MS);
    }

    Serial.print("A"); Serial.print(first);
    Serial.print("-A"); Serial.print(second);
    Serial.print(": collected "); Serial.print(sample_count);
    Serial.print("/"); Serial.print(RANGE_TARGET_SAMPLES);
    Serial.print(" valid samples in "); Serial.print(attempts);
    Serial.print(" attempts; elapsed = ");
    Serial.print(millis() - start_ms); Serial.println(" ms");

    if (sample_count < RANGE_MIN_VALID_SAMPLES) return false;

    float sorted[RANGE_TARGET_SAMPLES];
    for (uint8_t i = 0; i < sample_count; i++) sorted[i] = samples[i];
    sort_float_array(sorted, sample_count);
    const float median = median_sorted(sorted, sample_count);

    float deviations[RANGE_TARGET_SAMPLES];
    for (uint8_t i = 0; i < sample_count; i++)
        deviations[i] = fabsf(samples[i] - median);
    sort_float_array(deviations, sample_count);
    const float mad = median_sorted(deviations, sample_count);
    const float inlier_limit = fmaxf(0.05f, 3.0f * 1.4826f * mad);

    float sum = 0.0f;
    valid_samples = 0;
    for (uint8_t i = 0; i < sample_count; i++) {
        if (fabsf(samples[i] - median) <= inlier_limit) {
            sum += samples[i];
            valid_samples++;
        }
    }
    if (valid_samples < RANGE_MIN_VALID_SAMPLES) return false;

    distance_m = sum / valid_samples;
    float variance = 0.0f;
    for (uint8_t i = 0; i < sample_count; i++) {
        if (fabsf(samples[i] - median) <= inlier_limit) {
            const float error = samples[i] - distance_m;
            variance += error * error;
        }
    }
    std_dev_m = sqrtf(variance / valid_samples);
    if (!isfinite(distance_m) || !isfinite(std_dev_m) ||
        std_dev_m > RANGE_MAX_STD_M) return false;

    Serial.print("A"); Serial.print(first);
    Serial.print("-A"); Serial.print(second);
    Serial.print(" = "); Serial.print(distance_m, 3);
    Serial.print(" m, std = "); Serial.print(std_dev_m, 3);
    Serial.print(" m, inliers = "); Serial.println(valid_samples);
    return true;
}

static bool send_pair_store(uint8_t first, uint8_t second)
{
    PairData &record = pair_data[first][second];
    const uint8_t sequence = frame_sequence++;
    tx_pair_store_msg[2] = sequence;
    write_u16_le(&tx_pair_store_msg[5], (uint16_t)(0xA0 + second));
    write_u16_le(&tx_pair_store_msg[7], ANCHOR_ID);
    tx_pair_store_msg[10] = CONFIG_VERSION;
    tx_pair_store_msg[11] = first;
    tx_pair_store_msg[12] = second;
    tx_pair_store_msg[13] = record.valid ? 1 : 0;
    write_float32_le(&tx_pair_store_msg[14], record.distance_m);
    write_float32_le(&tx_pair_store_msg[18], record.std_dev_m);
    tx_pair_store_msg[22] = record.sample_count;

    if (!transmit_immediate(tx_pair_store_msg, sizeof(tx_pair_store_msg), false))
        return false;

    dwt_forcetrxoff();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK |
                      SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    dwt_setrxtimeout(50000);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) return false;

    const uint32_t start_ms = millis();
    while (millis() - start_ms < 100) {
        if (!wait_for_status(SYS_STATUS_RXFCG_BIT_MASK |
                             SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR, 25))
            break;
        if (!(status_reg & SYS_STATUS_RXFCG_BIT_MASK)) {
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO |
                              SYS_STATUS_ALL_RX_ERR);
            break;
        }
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
        const uint32_t frame_length = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        if (frame_length >= FCS_LEN + PAIR_STORE_ACK_LEN) {
            const uint32_t data_length = frame_length - FCS_LEN;
            if (data_length <= sizeof(rx_buffer)) {
                dwt_readrxdata(rx_buffer, data_length, 0);
                if (read_u16_le(&rx_buffer[3]) == NET_PAN_ID &&
                    read_u16_le(&rx_buffer[5]) == ANCHOR_ID &&
                    read_u16_le(&rx_buffer[7]) == (uint16_t)(0xA0 + second) &&
                    rx_buffer[9] == FUNC_PAIR_STORE_ACK &&
                    rx_buffer[2] == sequence &&
                    rx_buffer[10] == CONFIG_VERSION &&
                    rx_buffer[11] == first && rx_buffer[12] == second &&
                    rx_buffer[13] == 1) {
                    dwt_forcetrxoff();
                    return true;
                }
            }
        }
        dwt_setrxtimeout(20000);
        dwt_rxenable(DWT_START_RX_IMMEDIATE);
    }
    dwt_forcetrxoff();
    return false;
}

static void send_pair_store_ack(uint8_t sequence, uint8_t first,
                                uint8_t second, bool accepted, uint8_t samples)
{
    tx_pair_store_ack_msg[2] = sequence;
    write_u16_le(&tx_pair_store_ack_msg[5], (uint16_t)(0xA0 + first));
    write_u16_le(&tx_pair_store_ack_msg[7], ANCHOR_ID);
    tx_pair_store_ack_msg[10] = CONFIG_VERSION;
    tx_pair_store_ack_msg[11] = first;
    tx_pair_store_ack_msg[12] = second;
    tx_pair_store_ack_msg[13] = accepted ? 1 : 0;
    tx_pair_store_ack_msg[14] = samples;
    delay(5);
    if (!transmit_immediate(tx_pair_store_ack_msg,
                            sizeof(tx_pair_store_ack_msg), false)) {
        Serial.println("PAIR_STORE ACK TX failed");
    }
}

static void handle_pair_store(void)
{
    const uint16_t destination = read_u16_le(&rx_buffer[5]);
    const uint16_t source = read_u16_le(&rx_buffer[7]);
    const uint8_t first = rx_buffer[11];
    const uint8_t second = rx_buffer[12];
    bool accepted = false;
    uint8_t samples = 0;

    if (destination == ANCHOR_ID && source == (uint16_t)(0xA0 + first) &&
        first < NUM_ANCHORS && second == ANCHOR_INDEX &&
        first != second && rx_buffer[10] == CONFIG_VERSION &&
        rx_buffer[13] == 1) {
        const float distance_m = read_float32_le(&rx_buffer[14]);
        const float std_dev_m = read_float32_le(&rx_buffer[18]);
        samples = rx_buffer[22];
        if (isfinite(distance_m) && isfinite(std_dev_m) &&
            distance_m > 0.05f && distance_m < 100.0f &&
            std_dev_m >= 0.0f && std_dev_m <= RANGE_MAX_STD_M &&
            samples >= RANGE_MIN_VALID_SAMPLES) {
            store_pair(first, second, distance_m, std_dev_m, samples, true);
            accepted = true;
            Serial.print("A"); Serial.print(ANCHOR_INDEX);
            Serial.print(" stored A"); Serial.print(first);
            Serial.print("-A"); Serial.print(second);
            Serial.print(" = "); Serial.print(distance_m, 3);
            Serial.print(" m, std = "); Serial.println(std_dev_m, 3);
        }
    }
    send_pair_store_ack(rx_buffer[2], first, second, accepted, samples);
}

static void send_pair_report(uint8_t sequence, uint8_t first, uint8_t second)
{
    PairData record = {};
    if (first < NUM_ANCHORS && second < NUM_ANCHORS)
        record = pair_data[first][second];

    tx_pair_report_msg[2] = sequence;
    write_u16_le(&tx_pair_report_msg[5], MASTER_ANCHOR_ID);
    write_u16_le(&tx_pair_report_msg[7], ANCHOR_ID);
    tx_pair_report_msg[10] = CONFIG_VERSION;
    tx_pair_report_msg[11] = first;
    tx_pair_report_msg[12] = second;
    tx_pair_report_msg[13] = record.valid ? 1 : 0;
    write_float32_le(&tx_pair_report_msg[14], record.valid ? record.distance_m : -1.0f);
    write_float32_le(&tx_pair_report_msg[18], record.valid ? record.std_dev_m : -1.0f);
    tx_pair_report_msg[22] = record.valid ? record.sample_count : 0;
    delay(5);
    if (!transmit_immediate(tx_pair_report_msg, sizeof(tx_pair_report_msg), false))
        Serial.println("PAIR_REPORT TX failed");
}

static void handle_pair_request(void)
{
    const uint16_t destination = read_u16_le(&rx_buffer[5]);
    const uint16_t source = read_u16_le(&rx_buffer[7]);
    const uint8_t first = rx_buffer[11];
    const uint8_t second = rx_buffer[12];
    if (destination != ANCHOR_ID || source != MASTER_ANCHOR_ID ||
        rx_buffer[10] != CONFIG_VERSION || first != ANCHOR_INDEX ||
        second <= first || second >= NUM_ANCHORS) return;
    send_pair_report(rx_buffer[2], first, second);
}

static bool request_pair_report(uint8_t owner, uint8_t first, uint8_t second,
                                float &distance_m, float &std_dev_m,
                                uint8_t &sample_count)
{
    const uint16_t owner_id = (uint16_t)(0xA0 + owner);
    for (uint8_t retry = 0; retry < PAIR_REQUEST_RETRIES; retry++) {
        const uint8_t sequence = frame_sequence++;
        tx_pair_request_msg[2] = sequence;
        write_u16_le(&tx_pair_request_msg[5], owner_id);
        write_u16_le(&tx_pair_request_msg[7], MASTER_ANCHOR_ID);
        tx_pair_request_msg[10] = CONFIG_VERSION;
        tx_pair_request_msg[11] = first;
        tx_pair_request_msg[12] = second;

        if (!transmit_immediate(tx_pair_request_msg,
                                sizeof(tx_pair_request_msg), false)) continue;

        dwt_forcetrxoff();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK |
                          SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
        dwt_setrxtimeout(30000);
        if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) continue;
        const uint32_t start_ms = millis();

        while (millis() - start_ms < PAIR_RESPONSE_TIMEOUT_MS) {
            if (!wait_for_status(SYS_STATUS_RXFCG_BIT_MASK |
                                 SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR, 35))
                break;
            if (!(status_reg & SYS_STATUS_RXFCG_BIT_MASK)) {
                dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO |
                                  SYS_STATUS_ALL_RX_ERR);
                break;
            }
            dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
            const uint32_t frame_length = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
            if (frame_length >= FCS_LEN + PAIR_REPORT_LEN) {
                const uint32_t data_length = frame_length - FCS_LEN;
                if (data_length <= sizeof(rx_buffer)) {
                    dwt_readrxdata(rx_buffer, data_length, 0);
                    if (read_u16_le(&rx_buffer[3]) == NET_PAN_ID &&
                        read_u16_le(&rx_buffer[5]) == MASTER_ANCHOR_ID &&
                        read_u16_le(&rx_buffer[7]) == owner_id &&
                        rx_buffer[9] == FUNC_PAIR_REPORT &&
                        rx_buffer[2] == sequence &&
                        rx_buffer[10] == CONFIG_VERSION &&
                        rx_buffer[11] == first && rx_buffer[12] == second &&
                        rx_buffer[13] == 1) {
                        const float received_distance = read_float32_le(&rx_buffer[14]);
                        const float received_std = read_float32_le(&rx_buffer[18]);
                        const uint8_t received_count = rx_buffer[22];
                        if (isfinite(received_distance) && isfinite(received_std) &&
                            received_distance > 0.05f && received_distance < 100.0f &&
                            received_std >= 0.0f && received_std <= RANGE_MAX_STD_M &&
                            received_count >= RANGE_MIN_VALID_SAMPLES) {
                            distance_m = received_distance;
                            std_dev_m = received_std;
                            sample_count = received_count;
                            store_pair(first, second, distance_m, std_dev_m,
                                       sample_count, true);
                            dwt_forcetrxoff();
                            Serial.print("Received A"); Serial.print(first);
                            Serial.print("-A"); Serial.print(second);
                            Serial.print(" from A"); Serial.print(owner);
                            Serial.print(": "); Serial.print(distance_m, 3);
                            Serial.print(" m, std = "); Serial.println(std_dev_m, 3);
                            return true;
                        }
                    }
                }
            }
            dwt_setrxtimeout(30000);
            dwt_rxenable(DWT_START_RX_IMMEDIATE);
        }
        dwt_forcetrxoff();
        Serial.print("A0: waiting pair report A"); Serial.print(first);
        Serial.print("-A"); Serial.print(second);
        Serial.print(" retry "); Serial.println(retry + 1);
        delay(30);
    }
    return false;
}

static void send_configuration(uint16_t tag_id)
{
    const uint16_t packet_length = CONFIG_HEADER_LEN + NUM_ANCHORS * CONFIG_COORD_BYTES;
    tx_config_msg[2] = rx_buffer[2];
    write_u16_le(&tx_config_msg[5], tag_id);
    write_u16_le(&tx_config_msg[7], ANCHOR_ID);
    tx_config_msg[9] = FUNC_CONFIG;
    tx_config_msg[10] = CONFIG_VERSION;
    tx_config_msg[11] = coordinates_ready ? 1 : 0;
    tx_config_msg[12] = coordinates_ready ? NUM_ANCHORS : 0;
    tx_config_msg[13] = 3; // dimension = 3D

    if (coordinates_ready) {
        for (uint8_t i = 0; i < NUM_ANCHORS; i++) {
            uint8_t *p = &tx_config_msg[CONFIG_HEADER_LEN + i * CONFIG_COORD_BYTES];
            write_float32_le(&p[0], anchor_coordinates[i][0]);
            write_float32_le(&p[4], anchor_coordinates[i][1]);
            write_float32_le(&p[8], anchor_coordinates[i][2]);
        }
    }
    if (!transmit_immediate(tx_config_msg, packet_length, false))
        Serial.println("A0: coordinate configuration TX failed");
}

static void handle_config_request(void)
{
    const uint16_t destination = read_u16_le(&rx_buffer[5]);
    const uint16_t tag_id = read_u16_le(&rx_buffer[7]);
    if (destination != MASTER_ANCHOR_ID && destination != 0xFFFF) return;
    send_configuration(tag_id);
}

static bool discover_coordinates_3d(void)
{
    for (uint8_t i = 0; i < NUM_ANCHORS; i++) {
        for (uint8_t j = i + 1; j < NUM_ANCHORS; j++) {
            if (!pair_data[i][j].valid) return false;
        }
    }

    const float d01 = pair_data[0][1].distance_m;
    const float d02 = pair_data[0][2].distance_m;
    const float d12 = pair_data[1][2].distance_m;
    const float d03 = pair_data[0][3].distance_m;
    const float d13 = pair_data[1][3].distance_m;
    const float d23 = pair_data[2][3].distance_m;

    if (d01 <= 0.01f || d02 <= 0.01f || d12 <= 0.01f ||
        d03 <= 0.01f || d13 <= 0.01f || d23 <= 0.01f) return false;
    if (d01 + d02 <= d12 || d01 + d12 <= d02 || d02 + d12 <= d01)
        return false;

    anchor_coordinates[0][0] = 0.0f;
    anchor_coordinates[0][1] = 0.0f;
    anchor_coordinates[0][2] = 0.0f;
    anchor_coordinates[1][0] = d01;
    anchor_coordinates[1][1] = 0.0f;
    anchor_coordinates[1][2] = 0.0f;

    const float x2 = (d01*d01 + d02*d02 - d12*d12) / (2.0f*d01);
    const float y2_sq = d02*d02 - x2*x2;
    if (!isfinite(x2) || !isfinite(y2_sq) || y2_sq <= 1e-5f) return false;
    const float y2 = sqrtf(y2_sq);
    anchor_coordinates[2][0] = x2;
    anchor_coordinates[2][1] = y2;
    anchor_coordinates[2][2] = 0.0f;

    // A3 duoc dat ve phia z duong cua mat phang A0-A1-A2.
    const float x3 = (d03*d03 + d01*d01 - d13*d13) / (2.0f*d01);
    const float projection = (d02*d02 + d03*d03 - d23*d23) / 2.0f;
    const float y3 = (projection - x2*x3) / y2;
    const float z3_sq = d03*d03 - x3*x3 - y3*y3;
    if (!isfinite(x3) || !isfinite(y3) || !isfinite(z3_sq) || z3_sq <= 1e-5f)
        return false;

    anchor_coordinates[3][0] = x3;
    anchor_coordinates[3][1] = y3;
    anchor_coordinates[3][2] = sqrtf(z3_sq);

    // Kiem tra lai 6 canh tu toa do vua tinh.
    for (uint8_t i = 0; i < NUM_ANCHORS; i++) {
        for (uint8_t j = i + 1; j < NUM_ANCHORS; j++) {
            const float dx = anchor_coordinates[i][0] - anchor_coordinates[j][0];
            const float dy = anchor_coordinates[i][1] - anchor_coordinates[j][1];
            const float dz = anchor_coordinates[i][2] - anchor_coordinates[j][2];
            const float reconstructed = sqrtf(dx*dx + dy*dy + dz*dz);
            const float measured = pair_data[i][j].distance_m;
            if (!isfinite(reconstructed) || fabsf(reconstructed - measured) > 0.15f) {
                Serial.print("3D geometry check failed for A"); Serial.print(i);
                Serial.print("-A"); Serial.println(j);
                return false;
            }
        }
    }
    coordinates_ready = true;
    return true;
}

static void service_a0_calibration(void)
{
    if (coordinates_ready || (int32_t)(millis() - next_calibration_attempt_ms) < 0)
        return;

    Serial.println("=== A0: START 3D ANCHOR CALIBRATION ===");
    bool ok = true;
    const uint8_t targets[] = {1, 2, 3};
    for (uint8_t i = 0; i < 3; i++) {
        const uint8_t target = targets[i];
        float distance_m = -1.0f, std_dev_m = -1.0f;
        uint8_t sample_count = 0;
        if (measure_anchor_pair_stable(0, target, distance_m,
                                       std_dev_m, sample_count)) {
            store_pair(0, target, distance_m, std_dev_m, sample_count, true);
        } else {
            Serial.print("A0-A"); Serial.print(target);
            Serial.println(": ranging failed quality check");
            ok = false;
        }
    }

    float d = -1.0f, s = -1.0f;
    uint8_t n = 0;
    if (!request_pair_report(1, 1, 2, d, s, n)) ok = false;
    if (!request_pair_report(1, 1, 3, d, s, n)) ok = false;
    if (!request_pair_report(2, 2, 3, d, s, n)) ok = false;

    if (ok && discover_coordinates_3d()) {
        Serial.println("=== 3D COORDINATE CALIBRATION SUCCESS ===");
        for (uint8_t a = 0; a < NUM_ANCHORS; a++) {
            Serial.print("A"); Serial.print(a); Serial.print(" = (");
            Serial.print(anchor_coordinates[a][0], 3); Serial.print(", ");
            Serial.print(anchor_coordinates[a][1], 3); Serial.print(", ");
            Serial.print(anchor_coordinates[a][2], 3); Serial.println(") m");
        }
        Serial.println("Pairwise distance reconstruction:");
        for (uint8_t i = 0; i < NUM_ANCHORS; i++) {
            for (uint8_t j = i + 1; j < NUM_ANCHORS; j++) {
                const float dx = anchor_coordinates[i][0] -
                                 anchor_coordinates[j][0];
                const float dy = anchor_coordinates[i][1] -
                                 anchor_coordinates[j][1];
                const float dz = anchor_coordinates[i][2] -
                                 anchor_coordinates[j][2];
                const float predicted_m = sqrtf(dx * dx + dy * dy + dz * dz);
                const float measured_m = pair_data[i][j].distance_m;

                Serial.print("d"); Serial.print(i); Serial.print(j);
                Serial.print(": measured=");
                Serial.print(measured_m, 4);
                Serial.print(" m, predicted=");
                Serial.print(predicted_m, 4);
                Serial.print(" m, error(pred-meas)=");
                Serial.print(predicted_m - measured_m, 4);
                Serial.print(" m, std=");
                Serial.print(pair_data[i][j].std_dev_m, 4);
                Serial.println(" m");
            }
        }
        return;
    }

    coordinates_ready = false;
    for (uint8_t i = 0; i < NUM_ANCHORS; i++) {
        for (uint8_t j = i + 1; j < NUM_ANCHORS; j++) {
            if (i == 0 || (i == 1 && j == 2) || (i == 1 && j == 3) ||
                (i == 2 && j == 3)) {
                pair_data[i][j].valid = false;
                pair_data[j][i].valid = false;
            }
        }
    }
    Serial.println("A0: 3D calibration failed; retrying missing/unstable edges.");
    next_calibration_attempt_ms = millis() + CALIBRATION_RETRY_MS;
}

static void service_local_pair_measurements(void)
{
#if ANCHOR_INDEX == 1
    const uint8_t local_pairs[][2] = {{1, 2}, {1, 3}};
    const uint8_t pair_count = 2;
#elif ANCHOR_INDEX == 2
    const uint8_t local_pairs[][2] = {{2, 3}};
    const uint8_t pair_count = 1;
#else
    return;
#endif

#if (ANCHOR_INDEX == 1) || (ANCHOR_INDEX == 2)
    for (uint8_t p = 0; p < pair_count; p++) {
        const uint8_t first = local_pairs[p][0];
        const uint8_t second = local_pairs[p][1];
        PairData &record = pair_data[first][second];

        if (!record.valid && (int32_t)(millis() - next_pair_measure_ms[first][second]) >= 0) {
            Serial.print("A"); Serial.print(first); Serial.print(": start ranging A");
            Serial.println(second);
            float distance_m = -1.0f, std_dev_m = -1.0f;
            uint8_t sample_count = 0;
            if (measure_anchor_pair_stable(first, second, distance_m,
                                           std_dev_m, sample_count)) {
                store_pair(first, second, distance_m, std_dev_m, sample_count, false);
                next_pair_store_ms[first][second] = 0;
            } else {
                next_pair_measure_ms[first][second] = millis() + PAIR_RETRY_MS;
                Serial.print("A"); Serial.print(first);
                Serial.print("-A"); Serial.print(second);
                Serial.println(": ranging failed; retry later");
                continue;
            }
        }

        if (record.valid && !record.peer_stored &&
            (int32_t)(millis() - next_pair_store_ms[first][second]) >= 0) {
            Serial.print("A"); Serial.print(first); Serial.print(": storing A");
            Serial.print(first); Serial.print("-A"); Serial.print(second);
            Serial.print(" on A"); Serial.println(second);
            if (send_pair_store(first, second)) {
                record.peer_stored = true;
                pair_data[second][first].peer_stored = true;
                Serial.print("A"); Serial.print(second);
                Serial.println(" acknowledged pair storage");
            } else {
                next_pair_store_ms[first][second] = millis() + STORE_RETRY_MS;
                Serial.println("PAIR_STORE ACK timeout; will retry");
            }
        }
    }
#endif
}

static void reset_calibration_state(void)
{
    const uint32_t reset_ms = millis();
    uint32_t peer_measure_delay_ms = 0;
#if ANCHOR_INDEX == 1
    peer_measure_delay_ms = 6000;
#elif ANCHOR_INDEX == 2
    peer_measure_delay_ms = 250;
#endif

    for (uint8_t i = 0; i < NUM_ANCHORS; i++) {
        for (uint8_t j = 0; j < NUM_ANCHORS; j++) {
            pair_data[i][j].distance_m = -1.0f;
            pair_data[i][j].std_dev_m = -1.0f;
            pair_data[i][j].sample_count = 0;
            pair_data[i][j].valid = false;
            pair_data[i][j].peer_stored = false;
            next_pair_measure_ms[i][j] = reset_ms + peer_measure_delay_ms;
            next_pair_store_ms[i][j] = 0;
        }
    }

    coordinates_ready = false;
    last_beacon_tx_ms = 0;
    next_calibration_attempt_ms = reset_ms +
        (ANCHOR_INDEX == MASTER_ANCHOR_INDEX ? 12000UL : 200UL);
    Serial.println("Coordinate reset received; clearing ranges and recalibrating.");
}

static void send_reset_ack(uint16_t destination, uint16_t request_id)
{
    uint8_t response[] = {
        0x41, 0x88, frame_sequence++,
        (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
        (uint8_t)destination, (uint8_t)(destination >> 8),
        (uint8_t)ANCHOR_ID, (uint8_t)(ANCHOR_ID >> 8),
        FUNC_RESET_ACK,
        CONFIG_VERSION,
        ANCHOR_INDEX,
        (uint8_t)request_id, (uint8_t)(request_id >> 8)
    };

    delayMicroseconds((uint32_t)ANCHOR_INDEX * 5000UL);
    if (!transmit_immediate(response, sizeof(response), false)) {
        Serial.println("Coordinate reset ACK TX failed");
    }
}

static void process_received_frame(uint16_t data_length)
{
    if (data_length < 10 || read_u16_le(&rx_buffer[3]) != NET_PAN_ID) return;
    switch (rx_buffer[9]) {
    case FUNC_POLL:
        handle_tag_poll();
        break;
    case FUNC_ANCHOR_POLL:
        handle_anchor_poll();
        break;
    case FUNC_PAIR_STORE:
        if (data_length >= PAIR_STORE_LEN) handle_pair_store();
        break;
    case FUNC_PAIR_REQUEST:
        if (data_length >= PAIR_REQUEST_LEN) handle_pair_request();
        break;
    case FUNC_CONFIG_REQUEST:
        if (ANCHOR_INDEX == MASTER_ANCHOR_INDEX) handle_config_request();
        break;
    case FUNC_RESET_COORDS:
        if (data_length >= 14 &&
            read_u16_le(&rx_buffer[5]) == 0xFFFF &&
            read_u16_le(&rx_buffer[7]) == 0x0001 &&
            rx_buffer[10] == CONFIG_VERSION) {
            const uint16_t request_id = read_u16_le(&rx_buffer[12]);
            send_reset_ack(read_u16_le(&rx_buffer[7]), request_id);
            if (!has_reset_request_id || request_id != last_reset_request_id) {
                last_reset_request_id = request_id;
                has_reset_request_id = true;
                reset_calibration_state();
            }
        }
        break;
    default:
        break;
    }
}

void setup()
{
    Serial.begin(115200);
    for (uint8_t i = 0; i < NUM_ANCHORS; i++) {
        for (uint8_t j = 0; j < NUM_ANCHORS; j++) {
            pair_data[i][j].distance_m = -1.0f;
            pair_data[i][j].std_dev_m = -1.0f;
            pair_data[i][j].sample_count = 0;
            pair_data[i][j].valid = false;
            pair_data[i][j].peer_stored = false;
        }
    }

    tx_resp_msg[7] = (uint8_t)ANCHOR_ID;
    tx_resp_msg[8] = (uint8_t)(ANCHOR_ID >> 8);
    tx_anchor_poll_msg[3] = (uint8_t)NET_PAN_ID;
    tx_anchor_poll_msg[4] = (uint8_t)(NET_PAN_ID >> 8);
    tx_beacon_msg[3] = (uint8_t)NET_PAN_ID;
    tx_beacon_msg[4] = (uint8_t)(NET_PAN_ID >> 8);
    tx_beacon_msg[7] = (uint8_t)ANCHOR_ID;
    tx_beacon_msg[8] = (uint8_t)(ANCHOR_ID >> 8);
    tx_config_msg[3] = (uint8_t)NET_PAN_ID;
    tx_config_msg[4] = (uint8_t)(NET_PAN_ID >> 8);

    spiBegin(PIN_IRQ, PIN_RST);
    spiSelect(PIN_SS);
    delay(200);
    dwt_softreset();
    delay(200);
    while (!dwt_checkidlerc()) {
        Serial.println("IDLE FAILED");
        delay(100);
    }
    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
        Serial.println("DWM3000 INIT FAILED");
        while (1) delay(100);
    }
    dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);
    if (dwt_configure(&config)) {
        Serial.println("DWM3000 CONFIG FAILED");
        while (1) delay(100);
    }
    dwt_configuretxrf(&txconfig_options);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    Serial.print("Anchor ready: 0x"); Serial.println(ANCHOR_ID, HEX);
#if ANCHOR_INDEX == 0
    Serial.println("Role: A0 master / 3D calibration (six anchor distances)");
    Serial.println("A0 will range A1/A2/A3 and request d12, d13, d23.");
    next_calibration_attempt_ms = millis() + 500;
#elif ANCHOR_INDEX == 1
    Serial.println("Role: A1 initiator for A1-A2 and A1-A3");
#elif ANCHOR_INDEX == 2
    Serial.println("Role: A2 initiator for A2-A3");
#elif ANCHOR_INDEX == 3
    Serial.println("Role: A3 responder / stores peerwise ranges");
#endif
}

void loop()
{
#if ANCHOR_INDEX == 0
    if (coordinates_ready && millis() >= BEACON_START_DELAY_MS &&
        millis() - last_beacon_tx_ms >= BEACON_INTERVAL_MS) {
        send_beacon();
    }
    service_a0_calibration();
#else
    service_local_pair_measurements();
#endif

    dwt_setrxtimeout(RX_POLL_TIMEOUT_UUS);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) return;
    if (!wait_for_status(SYS_STATUS_RXFCG_BIT_MASK |
                         SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR, 20)) {
        dwt_forcetrxoff();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO |
                          SYS_STATUS_ALL_RX_ERR);
        return;
    }

    if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
        last_rx_timestamp = get_rx_timestamp_u64();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
        const uint32_t frame_length = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        if (frame_length >= FCS_LEN) {
            const uint32_t data_length = frame_length - FCS_LEN;
            if (data_length <= sizeof(rx_buffer)) {
                dwt_readrxdata(rx_buffer, data_length, 0);
                process_received_frame((uint16_t)data_length);
            }
        }
    } else {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO |
                          SYS_STATUS_ALL_RX_ERR);
    }
}
