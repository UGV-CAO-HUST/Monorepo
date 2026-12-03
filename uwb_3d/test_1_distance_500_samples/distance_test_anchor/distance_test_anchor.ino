#include <Arduino.h>
#include <string.h>
#include "dw3000.h"

#define NET_PAN_ID              0xDECA
#define TAG_ID                  0x0001
#define ANCHOR_ID               0x00A1
#define FUNC_POLL               0xE0
#define FUNC_RESPONSE           0xE1
#define FUNC_FINAL              0xE2
#define FUNC_RANGE_RESULT       0xE3
#define TAG_RESPONSE_DELAY_UUS  3000
#define RX_BUFFER_LEN           96
#define RESP_POLL_RX_TS_IDX     10
#define RESP_TX_TS_IDX          14
#define FINAL_POLL_TX_TS_IDX    10
#define FINAL_RESP_RX_TS_IDX    14
#define FINAL_TX_TS_IDX         18
#define FINAL_FRAME_LEN         22
#define RESULT_STATUS_IDX       10
#define RESULT_FINAL_RX_TS_IDX  11
#define RESULT_DISTANCE_IDX     15
#define RANGE_RESULT_LEN        19
#define SPEED_OF_LIGHT          299702547.0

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

static uint8_t tx_response_msg[] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    (uint8_t)TAG_ID, (uint8_t)(TAG_ID >> 8),
    (uint8_t)ANCHOR_ID, (uint8_t)(ANCHOR_ID >> 8),
    FUNC_RESPONSE,
    0, 0, 0, 0,
    0, 0, 0, 0
};

static uint8_t tx_range_result_msg[] = {
    0x41, 0x88, 0,
    (uint8_t)NET_PAN_ID, (uint8_t)(NET_PAN_ID >> 8),
    (uint8_t)TAG_ID, (uint8_t)(TAG_ID >> 8),
    (uint8_t)ANCHOR_ID, (uint8_t)(ANCHOR_ID >> 8),
    FUNC_RANGE_RESULT,
    0,
    0, 0, 0, 0,
    0, 0, 0, 0
};

static uint8_t rx_buffer[RX_BUFFER_LEN];
static uint32_t status_reg = 0;
static uint64_t poll_rx_timestamp = 0;
static uint8_t last_poll_sequence = 0;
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

static void read_timestamp(const uint8_t *data, uint32_t &timestamp)
{
    resp_msg_get_ts(data, &timestamp);
}

static bool wait_for_status(uint32_t mask, uint32_t timeout_ms)
{
    const uint32_t start_ms = millis();
    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) & mask)) {
        if (millis() - start_ms >= timeout_ms) return false;
    }
    return true;
}

static void send_response()
{
    const uint32_t delayed_tx_time =
        (poll_rx_timestamp +
         ((uint64_t)TAG_RESPONSE_DELAY_UUS * UUS_TO_DWT_TIME)) >> 8;
    dwt_setdelayedtrxtime(delayed_tx_time);
    const uint64_t response_tx_timestamp =
        (((uint64_t)(delayed_tx_time & 0xFFFFFFFEUL)) << 8) + TX_ANT_DLY;

    tx_response_msg[2] = rx_buffer[2];
    write_u16_le(&tx_response_msg[5], read_u16_le(&rx_buffer[7]));
    write_u16_le(&tx_response_msg[7], ANCHOR_ID);
    resp_msg_set_ts(&tx_response_msg[RESP_POLL_RX_TS_IDX],
                    poll_rx_timestamp);
    resp_msg_set_ts(&tx_response_msg[RESP_TX_TS_IDX],
                    response_tx_timestamp);

    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK |
                      SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(sizeof(tx_response_msg), tx_response_msg, 0);
    dwt_writetxfctrl(sizeof(tx_response_msg) + FCS_LEN, 0, 1);
    if (dwt_starttx(DWT_START_TX_DELAYED) == DWT_SUCCESS) {
        if (!wait_for_status(SYS_STATUS_TXFRS_BIT_MASK, 30)) {
            Serial.println("Response TX timeout");
            dwt_forcetrxoff();
        }
    } else {
        Serial.println("Delayed response TX failed; check tag distance.");
        dwt_forcetrxoff();
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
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

static void send_range_result(bool valid, float distance_m,
                              uint32_t final_rx_timestamp)
{
    tx_range_result_msg[2] = rx_buffer[2];
    tx_range_result_msg[RESULT_STATUS_IDX] = valid ? 1 : 0;
    resp_msg_set_ts(&tx_range_result_msg[RESULT_FINAL_RX_TS_IDX],
                    final_rx_timestamp);
    write_float32_le(&tx_range_result_msg[RESULT_DISTANCE_IDX],
                     valid ? distance_m : 0.0f);

    dwt_forcetrxoff();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK |
                      SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO |
                      SYS_STATUS_ALL_RX_ERR);
    dwt_writetxdata(sizeof(tx_range_result_msg), tx_range_result_msg, 0);
    dwt_writetxfctrl(sizeof(tx_range_result_msg) + FCS_LEN, 0, 1);
    if (dwt_starttx(DWT_START_TX_IMMEDIATE) != DWT_SUCCESS ||
        !wait_for_status(SYS_STATUS_TXFRS_BIT_MASK, 30)) {
        Serial.println("Range-result TX failed");
        dwt_forcetrxoff();
        return;
    }
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
}

static void process_received_frame(uint16_t data_length)
{
    if (data_length < 10 || read_u16_le(&rx_buffer[3]) != NET_PAN_ID ||
        read_u16_le(&rx_buffer[5]) != ANCHOR_ID ||
        read_u16_le(&rx_buffer[7]) != TAG_ID) return;

    if (rx_buffer[9] == FUNC_POLL) {
        last_poll_sequence = rx_buffer[2];
        send_response();
        return;
    }

    if (rx_buffer[9] != FUNC_FINAL || data_length < FINAL_FRAME_LEN ||
        rx_buffer[2] != last_poll_sequence) {
        return;
    }

    uint32_t poll_tx_tag = 0;
    uint32_t response_rx_tag = 0;
    uint32_t final_tx_tag = 0;
    read_timestamp(&rx_buffer[FINAL_POLL_TX_TS_IDX], poll_tx_tag);
    read_timestamp(&rx_buffer[FINAL_RESP_RX_TS_IDX], response_rx_tag);
    read_timestamp(&rx_buffer[FINAL_TX_TS_IDX], final_tx_tag);
    const uint32_t final_rx_anchor = (uint32_t)poll_rx_timestamp;
    uint32_t poll_rx_anchor = 0;
    uint32_t response_tx_anchor = 0;
    resp_msg_get_ts(&tx_response_msg[RESP_POLL_RX_TS_IDX],
                    &poll_rx_anchor);
    resp_msg_get_ts(&tx_response_msg[RESP_TX_TS_IDX],
                    &response_tx_anchor);

    float anchor_distance_m = 0.0f;
    const bool valid = calculate_ds_distance(
        poll_tx_tag, poll_rx_anchor, response_tx_anchor,
        response_rx_tag, final_tx_tag, final_rx_anchor, anchor_distance_m);
    if (valid) {
        Serial.print("Anchor DS-TWR result: ");
        Serial.print(anchor_distance_m, 4);
        Serial.println(" m");
    } else {
        Serial.println("Anchor DS-TWR result invalid");
    }
    send_range_result(valid, anchor_distance_m, final_rx_anchor);
}

void setup()
{
    Serial.begin(115200);
    tx_response_msg[3] = (uint8_t)NET_PAN_ID;
    tx_response_msg[4] = (uint8_t)(NET_PAN_ID >> 8);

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
    Serial.println("Standalone distance-test Anchor A1 ready; waiting for Tag.");
}

void loop()
{
    dwt_forcetrxoff();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK |
                      SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    dwt_setrxtimeout(0);
    if (dwt_rxenable(DWT_START_RX_IMMEDIATE) != DWT_SUCCESS) {
        delay(2);
        return;
    }

    if (!wait_for_status(SYS_STATUS_RXFCG_BIT_MASK |
                         SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR, 50)) {
        dwt_forcetrxoff();
        return;
    }

    if (!(status_reg & SYS_STATUS_RXFCG_BIT_MASK)) {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO |
                          SYS_STATUS_ALL_RX_ERR);
        return;
    }

    poll_rx_timestamp = get_rx_timestamp_u64();
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
    const uint32_t frame_length = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
    if (frame_length < FCS_LEN) return;
    const uint32_t data_length = frame_length - FCS_LEN;
    if (data_length > sizeof(rx_buffer)) return;
    dwt_readrxdata(rx_buffer, data_length, 0);
    process_received_frame((uint16_t)data_length);
}
