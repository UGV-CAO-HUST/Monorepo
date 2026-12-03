#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "dw3000.h"

#define NET_PAN_ID              0xDECA
#define TAG_ID                  0x0001
#define TEST_ANCHOR_ID          0x00A1
#define FUNC_POLL               0xE0
#define FUNC_RESPONSE           0xE1
#define FUNC_FINAL              0xE2
#define FUNC_RANGE_RESULT       0xE3
#define SAMPLE_COUNT            500
#define MAX_ATTEMPTS            1200
#define RX_BUFFER_LEN           96
#define FINAL_TX_DELAY_UUS      3000
#define SPEED_OF_LIGHT          299702547.0
#define RESP_POLL_RX_TS_IDX     10
#define RESP_TX_TS_IDX          14
#define FINAL_POLL_TX_TS_IDX    10
#define FINAL_RESP_RX_TS_IDX    14
#define FINAL_TX_TS_IDX         18
#define RESULT_STATUS_IDX       10
#define RESULT_FINAL_RX_TS_IDX  11
#define RESULT_DISTANCE_IDX     15
#define RANGE_RESULT_LEN        19

static_assert(sizeof(float) == 4, "Range-result protocol requires 32-bit floats");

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

static uint8_t tx_poll_msg[] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    (uint8_t)TEST_ANCHOR_ID, (uint8_t)(TEST_ANCHOR_ID >> 8),
    (uint8_t)TAG_ID, (uint8_t)(TAG_ID >> 8),
    FUNC_POLL,
    0, 0
};

static uint8_t tx_final_msg[] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    (uint8_t)TEST_ANCHOR_ID, (uint8_t)(TEST_ANCHOR_ID >> 8),
    (uint8_t)TAG_ID, (uint8_t)(TAG_ID >> 8),
    FUNC_FINAL,
    0, 0, 0, 0,
    0, 0, 0, 0,
    0, 0, 0, 0
};

static uint8_t rx_buffer[RX_BUFFER_LEN];
static uint8_t frame_sequence = 0;
static uint32_t status_reg = 0;
extern dwt_txconfig_t txconfig_options;

static uint16_t read_u16_le(const uint8_t *data)
{
    return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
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

static bool calculate_ds_distance(uint32_t poll_tx_tag,
                                  uint32_t poll_rx_anchor,
                                  uint32_t response_tx_anchor,
                                  uint32_t response_rx_tag,
                                  uint32_t final_tx_tag,
                                  uint32_t final_rx_anchor,
                                  float &distance_m)
{
    const int32_t round_trip_tag =
        (int32_t)(response_rx_tag - poll_tx_tag);
    const int32_t reply_delay_anchor =
        (int32_t)(response_tx_anchor - poll_rx_anchor);
    const int32_t reply_delay_tag =
        (int32_t)(final_tx_tag - response_rx_tag);
    const int32_t round_trip_anchor =
        (int32_t)(final_rx_anchor - response_tx_anchor);
    const double denominator = (double)round_trip_tag + reply_delay_anchor +
                               reply_delay_tag + round_trip_anchor;
    if (denominator <= 0.0) return false;

    const double numerator = (double)round_trip_tag * round_trip_anchor -
                             (double)reply_delay_anchor * reply_delay_tag;
    const double time_of_flight_ticks = numerator / denominator;
    const double measured_m = time_of_flight_ticks *
                              DWT_TIME_UNITS * SPEED_OF_LIGHT;
    if (!isfinite(measured_m) || measured_m <= 0.0 || measured_m >= 100.0)
        return false;
    distance_m = (float)measured_m;
    return true;
}

static bool wait_for_status(uint32_t mask, uint32_t timeout_ms)
{
    const uint32_t start_ms = millis();
    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) & mask)) {
        if (millis() - start_ms >= timeout_ms) return false;
    }
    return true;
}

static bool measure_once(float &tag_distance_m, bool &tag_valid,
                         float &anchor_distance_m, bool &anchor_valid)
{
    tag_valid = false;
    anchor_valid = false;
    tx_poll_msg[2] = frame_sequence++;
    dwt_forcetrxoff();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK |
                      SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO |
                      SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
    dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);
    if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS ||
        !wait_for_status(SYS_STATUS_TXFRS_BIT_MASK, 30)) {
        dwt_forcetrxoff();
        return false;
    }

    const uint32_t poll_tx_timestamp = (uint32_t)get_tx_timestamp_u64();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_setrxtimeout(20000);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) return false;

    if (!wait_for_status(SYS_STATUS_RXFCG_BIT_MASK |
                         SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR, 40) ||
        !(status_reg & SYS_STATUS_RXFCG_BIT_MASK)) {
        dwt_forcetrxoff();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO |
                          SYS_STATUS_ALL_RX_ERR);
        return false;
    }

    const uint64_t response_rx_timestamp_full = get_rx_timestamp_u64();
    const uint32_t response_rx_timestamp =
        (uint32_t)response_rx_timestamp_full;
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
    const uint32_t frame_length = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
    if (frame_length < FCS_LEN + 18) return false;
    const uint32_t data_length = frame_length - FCS_LEN;
    if (data_length > sizeof(rx_buffer)) return false;
    dwt_readrxdata(rx_buffer, data_length, 0);

    if (read_u16_le(&rx_buffer[3]) != NET_PAN_ID ||
        read_u16_le(&rx_buffer[5]) != TAG_ID ||
        read_u16_le(&rx_buffer[7]) != TEST_ANCHOR_ID ||
        rx_buffer[2] != tx_poll_msg[2] ||
        rx_buffer[9] != FUNC_RESPONSE) {
        return false;
    }

    uint32_t poll_rx_timestamp = 0;
    uint32_t response_tx_timestamp = 0;
    resp_msg_get_ts(&rx_buffer[RESP_POLL_RX_TS_IDX], &poll_rx_timestamp);
    resp_msg_get_ts(&rx_buffer[RESP_TX_TS_IDX], &response_tx_timestamp);

    const uint32_t delayed_tx_time =
        (response_rx_timestamp_full +
         ((uint64_t)FINAL_TX_DELAY_UUS * UUS_TO_DWT_TIME)) >> 8;
    dwt_setdelayedtrxtime(delayed_tx_time);
    const uint32_t predicted_final_tx_timestamp =
        (uint32_t)((((uint64_t)(delayed_tx_time & 0xFFFFFFFEUL)) << 8) +
                   TX_ANT_DLY);

    tx_final_msg[2] = tx_poll_msg[2];
    resp_msg_set_ts(&tx_final_msg[FINAL_POLL_TX_TS_IDX], poll_tx_timestamp);
    resp_msg_set_ts(&tx_final_msg[FINAL_RESP_RX_TS_IDX],
                    response_rx_timestamp);
    resp_msg_set_ts(&tx_final_msg[FINAL_TX_TS_IDX],
                    predicted_final_tx_timestamp);

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK |
                      SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO |
                      SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(sizeof(tx_final_msg), tx_final_msg, 0);
    dwt_writetxfctrl(sizeof(tx_final_msg) + FCS_LEN, 0, 1);
    if (dwt_starttx(DWT_START_TX_DELAYED) != DWT_SUCCESS ||
        !wait_for_status(SYS_STATUS_TXFRS_BIT_MASK, 30)) {
        dwt_forcetrxoff();
        return false;
    }

    const uint32_t final_tx_timestamp = (uint32_t)get_tx_timestamp_u64();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_setrxtimeout(20000);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) return false;
    if (!wait_for_status(SYS_STATUS_RXFCG_BIT_MASK |
                         SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR, 40) ||
        !(status_reg & SYS_STATUS_RXFCG_BIT_MASK)) {
        dwt_forcetrxoff();
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO |
                          SYS_STATUS_ALL_RX_ERR);
        return false;
    }

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
    const uint32_t result_frame_length =
        dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
    if (result_frame_length < FCS_LEN + RANGE_RESULT_LEN) return false;
    const uint32_t result_data_length = result_frame_length - FCS_LEN;
    if (result_data_length > sizeof(rx_buffer)) return false;
    dwt_readrxdata(rx_buffer, result_data_length, 0);

    if (read_u16_le(&rx_buffer[3]) != NET_PAN_ID ||
        read_u16_le(&rx_buffer[5]) != TAG_ID ||
        read_u16_le(&rx_buffer[7]) != TEST_ANCHOR_ID ||
        rx_buffer[2] != tx_poll_msg[2] ||
        rx_buffer[9] != FUNC_RANGE_RESULT) {
        return false;
    }

    uint32_t final_rx_timestamp = 0;
    resp_msg_get_ts(&rx_buffer[RESULT_FINAL_RX_TS_IDX], &final_rx_timestamp);
    tag_valid = calculate_ds_distance(
        poll_tx_timestamp, poll_rx_timestamp, response_tx_timestamp,
        response_rx_timestamp, final_tx_timestamp, final_rx_timestamp,
        tag_distance_m);

    anchor_valid = rx_buffer[RESULT_STATUS_IDX] == 1;
    if (anchor_valid) {
        anchor_distance_m = read_float32_le(&rx_buffer[RESULT_DISTANCE_IDX]);
        anchor_valid = isfinite(anchor_distance_m) &&
                       anchor_distance_m > 0.0f &&
                       anchor_distance_m < 100.0f;
    }
    return true;
}

struct ErrorStatistics {
    uint16_t count;
    double mean_error;
    double m2;
    double squared_error_sum;
};

static void add_error_sample(ErrorStatistics &stats, float measured_m,
                             float reference_m)
{
    const double error_m = measured_m - reference_m;
    stats.count++;
    const double delta = error_m - stats.mean_error;
    stats.mean_error += delta / stats.count;
    stats.m2 += delta * (error_m - stats.mean_error);
    stats.squared_error_sum += error_m * error_m;
}

static void print_error_statistics(const char *label,
                                   const ErrorStatistics &stats,
                                   float reference_m)
{
    Serial.println();
    Serial.print("--- "); Serial.print(label); Serial.println(" ---");
    Serial.print("Reference distance (m): ");
    Serial.println(reference_m, 4);
    Serial.print("Valid samples: ");
    Serial.print(stats.count); Serial.print('/'); Serial.println(SAMPLE_COUNT);
    if (stats.count == 0) {
        Serial.println("No valid samples; statistics unavailable.");
        return;
    }
    Serial.print("Mean error / bias (m): ");
    Serial.println(stats.mean_error, 5);
    Serial.print("Standard deviation (population, m): ");
    Serial.println(sqrt(stats.m2 / stats.count), 5);
    Serial.print("RMSE (m): ");
    Serial.println(sqrt(stats.squared_error_sum / stats.count), 5);
    if (stats.count < SAMPLE_COUNT) {
        Serial.println("INCOMPLETE: fewer than 500 valid samples.");
    } else {
        Serial.println("Test complete.");
    }
}

static void run_distance_test(float reference_m)
{
    uint16_t attempts = 0;
    ErrorStatistics tag_stats = {};
    ErrorStatistics anchor_stats = {};

    Serial.println("attempt,tag_sample,tag_m,tag_error_m,anchor_sample,anchor_m,anchor_error_m");
    while ((tag_stats.count < SAMPLE_COUNT ||
            anchor_stats.count < SAMPLE_COUNT) &&
           attempts < MAX_ATTEMPTS) {
        attempts++;
        float tag_distance_m = NAN;
        float anchor_distance_m = NAN;
        bool tag_valid = false;
        bool anchor_valid = false;
        if (measure_once(tag_distance_m, tag_valid,
                         anchor_distance_m, anchor_valid)) {
            Serial.print(attempts);
            Serial.print(',');
            if (tag_valid && tag_stats.count < SAMPLE_COUNT) {
                add_error_sample(tag_stats, tag_distance_m, reference_m);
                Serial.print(tag_stats.count);
                Serial.print(','); Serial.print(tag_distance_m, 4);
                Serial.print(',');
                Serial.print(tag_distance_m - reference_m, 4);
            } else {
                Serial.print("N/A,N/A,N/A");
            }

            Serial.print(',');
            if (anchor_valid && anchor_stats.count < SAMPLE_COUNT) {
                add_error_sample(anchor_stats, anchor_distance_m, reference_m);
                Serial.print(anchor_stats.count);
                Serial.print(','); Serial.print(anchor_distance_m, 4);
                Serial.print(',');
                Serial.print(anchor_distance_m - reference_m, 4);
            } else {
                Serial.print("N/A,N/A,N/A");
            }
            Serial.println();
        } else {
            Serial.print("# no complete DS-TWR exchange, attempt ");
            Serial.println(attempts);
        }
        delay(10);
    }

    print_error_statistics("TAG-CALCULATED DS-TWR", tag_stats, reference_m);
    print_error_statistics("ANCHOR-REPORTED DS-TWR", anchor_stats, reference_m);
}

static void handle_serial_line(const char *line)
{
    float reference_m;
    char extra;
    if (sscanf(line, "m %f %c", &reference_m, &extra) != 1 ||
        !isfinite(reference_m) || reference_m <= 0.0f ||
        reference_m > 100.0f) {
        Serial.println("Invalid command. Use: m <known_distance_m> (example: m 0.5)");
        return;
    }
    Serial.print("Starting 500-sample test at ");
    Serial.print(reference_m, 3);
    Serial.println(" m; keep the two modules stationary.");
    run_distance_test(reference_m);
}

void setup()
{
    Serial.begin(115200);
    spiBegin(PIN_IRQ, PIN_RST);
    spiSelect(PIN_SS);
    delay(200);
    dwt_softreset();
    delay(200);

    while (!dwt_checkidlerc()) {
        Serial.println("DW3000 IDLE FAILED");
        delay(500);
    }
    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
        Serial.println("DW3000 INIT FAILED");
        while (true) delay(1000);
    }
    dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);
    if (dwt_configure(&config)) {
        Serial.println("DW3000 CONFIG FAILED");
        while (true) delay(1000);
    }

    dwt_configuretxrf(&txconfig_options);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);

    Serial.println("Standalone two-module DS-TWR Tag ready.");
    Serial.println("Tag computes range independently; Anchor reports its own range.");
    Serial.println("Open Serial Monitor at 115200 baud; send m 0.5, m 1.0, etc.");
    Serial.println("Set line ending to Newline or Both NL & CR.");
}

void loop()
{
    static char line[40];
    static uint8_t length = 0;
    static bool overflow = false;

    while (Serial.available()) {
        const char input = (char)Serial.read();
        if (input == '\r' || input == '\n') {
            if (overflow) {
                Serial.println("Command too long; discarded.");
            } else if (length > 0) {
                line[length] = '\0';
                handle_serial_line(line);
            }
            length = 0;
            overflow = false;
        } else if (!overflow) {
            if (length < sizeof(line) - 1) {
                line[length++] = input;
            } else {
                overflow = true;
                length = 0;
            }
        }
    }
}
