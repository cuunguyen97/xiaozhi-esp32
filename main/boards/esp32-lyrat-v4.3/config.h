#ifndef ESP32_LYRAT_V43_CONFIG_H_
#define ESP32_LYRAT_V43_CONFIG_H_

#include <driver/gpio.h>
#include <driver/i2c_master.h>

// ES8388 on ESP32-LyraT V4.3 supports full-duplex capture/playback.
// Xiaozhi's current ES8388 path expects identical input/output rates.
#define AUDIO_INPUT_SAMPLE_RATE  24000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000

// ESP32 I2S0 <-> ES8388
#define AUDIO_I2S_GPIO_MCLK GPIO_NUM_0
#define AUDIO_I2S_GPIO_BCLK GPIO_NUM_5
#define AUDIO_I2S_GPIO_WS   GPIO_NUM_25
#define AUDIO_I2S_GPIO_DOUT GPIO_NUM_26
#define AUDIO_I2S_GPIO_DIN  GPIO_NUM_35

// I2C control bus for ES8388
#define AUDIO_CODEC_I2C_PORT    I2C_NUM_0
#define AUDIO_CODEC_I2C_SDA_PIN GPIO_NUM_18
#define AUDIO_CODEC_I2C_SCL_PIN GPIO_NUM_23
// Địa chỉ 7-bit dùng bởi API I2C native của ESP-IDF.
#define AUDIO_CODEC_ES8388_I2C_ADDR_7BIT 0x10

// esp_codec_dev sử dụng địa chỉ dạng 8-bit và tự dịch phải một bit.
#define AUDIO_CODEC_ES8388_CODEC_ADDR \
    (AUDIO_CODEC_ES8388_I2C_ADDR_7BIT << 1)  // 0x20
// Speaker power-amplifier enable
#define AUDIO_CODEC_PA_PIN GPIO_NUM_21

// On-board controls
#define REC_BUTTON_GPIO  GPIO_NUM_36
#define MODE_BUTTON_GPIO GPIO_NUM_39

// On-board green indicator LED
#define STATUS_LED_GPIO        GPIO_NUM_22
#define STATUS_LED_ACTIVE_HIGH true

#endif  // ESP32_LYRAT_V43_CONFIG_H_
