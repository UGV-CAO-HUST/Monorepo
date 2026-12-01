#include "tusb.h"
#include "stm32h7xx_hal.h"

/* TinyUSB example VID/PID for a lab CDC device. */
static const tusb_desc_device_t device = {
    .bLength = sizeof(tusb_desc_device_t), .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200, .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON, .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = 64, .idVendor = 0xcafe, .idProduct = 0x4001,
    .bcdDevice = 0x0100, .iManufacturer = 1, .iProduct = 2,
    .iSerialNumber = 3, .bNumConfigurations = 1,
};
static const uint8_t config[] = {
    TUD_CONFIG_DESCRIPTOR(1, 2, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN, 0, 100),
    TUD_CDC_DESCRIPTOR(0, 0, 0x81, 8, 0x02, 0x82, 64)
};

const uint8_t *tud_descriptor_device_cb(void) { return (const uint8_t *)&device; }
const uint8_t *tud_descriptor_configuration_cb(uint8_t index)
{
    return index == 0 ? config : NULL;
}
const uint16_t *tud_descriptor_string_cb(uint8_t index, uint16_t language)
{
    (void)language;
    static uint16_t out[32];
    unsigned length = 0;
    if (index == 0) {
        out[1] = 0x0409;
        length = 1;
    } else if (index == 3) {
        const uint32_t uid[] = {HAL_GetUIDw0(), HAL_GetUIDw1(), HAL_GetUIDw2()};
        for (unsigned i = 0; i < 3; ++i)
            for (int shift = 28; shift >= 0; shift -= 4)
                out[++length] = "0123456789ABCDEF"[(uid[i] >> shift) & 15U];
    } else {
        if (index > 2) return NULL;
        const char *s = index == 1 ? "UGV" : "UGV IMU";
        while (*s) out[++length] = (uint8_t)*s++;
    }
    out[0] = (TUSB_DESC_STRING << 8) | (2 + 2 * length);
    return out;
}
