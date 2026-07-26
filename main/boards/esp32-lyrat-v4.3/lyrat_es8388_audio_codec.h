#ifndef LYRAT_ES8388_AUDIO_CODEC_H_
#define LYRAT_ES8388_AUDIO_CODEC_H_

#include "audio_codec.h"

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/i2s_std.h>
#include <esp_codec_dev.h>
#include <esp_codec_dev_defaults.h>
#include <mutex>

// Board-local ES8388 codec implementation.
// It follows Xiaozhi's current ES8388 driver behavior, with one essential
// LyraT correction: ES8388 is configured as I2S slave while ESP32 is master.
class LyraTEs8388AudioCodec : public AudioCodec {
public:
    LyraTEs8388AudioCodec(void* i2c_master_handle,
                         i2c_port_t i2c_port,
                         int input_sample_rate,
                         int output_sample_rate,
                         gpio_num_t mclk,
                         gpio_num_t bclk,
                         gpio_num_t ws,
                         gpio_num_t dout,
                         gpio_num_t din,
                         gpio_num_t pa_pin,
                         uint8_t es8388_addr,
                         bool input_reference = false);
    ~LyraTEs8388AudioCodec() override;

    void SetOutputVolume(int volume) override;
    void EnableInput(bool enable) override;
    void EnableOutput(bool enable) override;

private:
    void CreateDuplexChannels(gpio_num_t mclk,
                              gpio_num_t bclk,
                              gpio_num_t ws,
                              gpio_num_t dout,
                              gpio_num_t din);
    int Read(int16_t* dest, int samples) override;
    int Write(const int16_t* data, int samples) override;

    const audio_codec_data_if_t* data_if_ = nullptr;
    const audio_codec_ctrl_if_t* ctrl_if_ = nullptr;
    const audio_codec_if_t* codec_if_ = nullptr;
    const audio_codec_gpio_if_t* gpio_if_ = nullptr;
    esp_codec_dev_handle_t output_dev_ = nullptr;
    esp_codec_dev_handle_t input_dev_ = nullptr;
    bool output_device_opened_ = false;
    gpio_num_t pa_pin_ = GPIO_NUM_NC;
    std::mutex data_if_mutex_;
};

#endif  // LYRAT_ES8388_AUDIO_CODEC_H_
