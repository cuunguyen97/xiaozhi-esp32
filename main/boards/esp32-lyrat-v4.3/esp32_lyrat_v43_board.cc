#include "wifi_board.h"
#include "lyrat_es8388_audio_codec.h"
#include "application.h"
#include "button.h"
#include "config.h"
#include "led/led.h"

#include <iot_button.h>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_err.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char* TAG = "Esp32LyraTV43";

static button_handle_t CreateLyraTButton(gpio_num_t gpio,
                                         uint16_t long_press_time = 0) {
    button_config_t button_config = {
        .long_press_time = long_press_time,
        .short_press_time = 0,
    };
    button_gpio_config_t gpio_config = {
        .gpio_num = gpio,
        .active_level = 0,
        .enable_power_save = false,
        // GPIO36/GPIO39 have no internal pull resistors. LyraT provides the
        // required external biasing, so the generic Button pull-up must be off.
        .disable_pull = true,
    };
    button_handle_t handle = nullptr;
    ESP_ERROR_CHECK(iot_button_new_gpio_device(
        &button_config, &gpio_config, &handle));
    return handle;
}

class LyraTStatusLed : public Led {
public:
    LyraTStatusLed(gpio_num_t gpio, bool active_high)
        : gpio_(gpio), active_high_(active_high) {
        gpio_config_t config = {};
        config.pin_bit_mask = 1ULL << gpio_;
        config.mode = GPIO_MODE_OUTPUT;
        config.pull_up_en = GPIO_PULLUP_DISABLE;
        config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        config.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&config));
        Set(false);
    }

    void OnStateChanged() override {
        const auto state = Application::GetInstance().GetDeviceState();
        switch (state) {
            case kDeviceStateStarting:
            case kDeviceStateWifiConfiguring:
            case kDeviceStateConnecting:
            case kDeviceStateListening:
            case kDeviceStateSpeaking:
            case kDeviceStateUpgrading:
            case kDeviceStateActivating:
            case kDeviceStateAudioTesting:
                Set(true);
                break;
            default:
                Set(false);
                break;
        }
    }

private:
    void Set(bool on) {
        const int level = (on == active_high_) ? 1 : 0;
        gpio_set_level(gpio_, level);
    }

    gpio_num_t gpio_;
    bool active_high_;
};

class Esp32LyraTV43Board : public WifiBoard {
public:
    Esp32LyraTV43Board()
        : rec_button_(CreateLyraTButton(REC_BUTTON_GPIO)),
          mode_button_(CreateLyraTButton(MODE_BUTTON_GPIO, 1500)),
          status_led_(STATUS_LED_GPIO, STATUS_LED_ACTIVE_HIGH) {
        InitializeI2c();
        InitializeButtons();
        ESP_LOGI(TAG, "ESP32-LyraT V4.3 board initialized");
    }

    AudioCodec* GetAudioCodec() override {
        WaitForAudioCodec();

        static LyraTEs8388AudioCodec audio_codec(
            codec_i2c_bus_,
            AUDIO_CODEC_I2C_PORT,
            AUDIO_INPUT_SAMPLE_RATE,
            AUDIO_OUTPUT_SAMPLE_RATE,
            AUDIO_I2S_GPIO_MCLK,
            AUDIO_I2S_GPIO_BCLK,
            AUDIO_I2S_GPIO_WS,
            AUDIO_I2S_GPIO_DOUT,
            AUDIO_I2S_GPIO_DIN,
            AUDIO_CODEC_PA_PIN,

            // esp_codec_dev expects the 8-bit address 0x20.
            AUDIO_CODEC_ES8388_CODEC_ADDR,

            true);
        return &audio_codec;
    }

    Led* GetLed() override {
        return &status_led_;
    }

private:
    void WaitForAudioCodec() {
        if (audio_codec_detected_) {
            return;
        }

        uint32_t attempt = 0;

        while (true) {
            const esp_err_t err = i2c_master_probe(
                codec_i2c_bus_,
                AUDIO_CODEC_ES8388_I2C_ADDR_7BIT,
                100
            );

            if (err == ESP_OK) {
                audio_codec_detected_ = true;

                ESP_LOGI(
                    TAG,
                    "ES8388 detected at I2C address 0x%02X",
                    AUDIO_CODEC_ES8388_I2C_ADDR_7BIT
                );

                return;
            }

            if ((attempt++ % 5U) == 0U) {
                ESP_LOGE(
                    TAG,
                    "ES8388 not detected at 0x%02X: %s",
                    AUDIO_CODEC_ES8388_I2C_ADDR_7BIT,
                    esp_err_to_name(err)
                );
            }

            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    void InitializeI2c() {
        i2c_master_bus_config_t bus_config = {};
        bus_config.i2c_port = AUDIO_CODEC_I2C_PORT;
        bus_config.sda_io_num = AUDIO_CODEC_I2C_SDA_PIN;
        bus_config.scl_io_num = AUDIO_CODEC_I2C_SCL_PIN;
        bus_config.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_config.glitch_ignore_cnt = 7;
        bus_config.intr_priority = 0;
        bus_config.trans_queue_depth = 0;
        bus_config.flags.enable_internal_pullup = true;
        ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &codec_i2c_bus_));
    }

    void InitializeButtons() {
        auto& app = Application::GetInstance();

        // MODE: toggle voice interaction; hold for Wi-Fi provisioning mode.
        mode_button_.OnClick([&app]() {
            if (app.GetDeviceState() == kDeviceStateStarting) {
                return;
            }
            app.ToggleChatState();
        });
        mode_button_.OnLongPress([this]() {
            EnterWifiConfigMode();
        });

        // REC is push-to-talk: press to listen, release to stop.
        rec_button_.OnPressDown([&app]() {
            if (app.GetDeviceState() != kDeviceStateStarting) {
                app.StartListening();
            }
        });
        rec_button_.OnPressUp([&app]() {
            if (app.GetDeviceState() != kDeviceStateStarting) {
                app.StopListening();
            }
        });
    }

    i2c_master_bus_handle_t codec_i2c_bus_ = nullptr;
    bool audio_codec_detected_ = false;
    Button rec_button_;
    Button mode_button_;
    LyraTStatusLed status_led_;
};

DECLARE_BOARD(Esp32LyraTV43Board);