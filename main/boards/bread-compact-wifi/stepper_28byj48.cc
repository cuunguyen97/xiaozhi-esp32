#include "stepper_28byj48.h"

#include <esp_log.h>

namespace {
constexpr const char* TAG = "Stepper28BYJ48";

// Half-step sequence for ULN2003 IN1, IN2, IN3, IN4.
constexpr uint8_t kHalfStepSequence[8][4] = {
    {1, 0, 0, 0},
    {1, 1, 0, 0},
    {0, 1, 0, 0},
    {0, 1, 1, 0},
    {0, 0, 1, 0},
    {0, 0, 1, 1},
    {0, 0, 0, 1},
    {1, 0, 0, 1},
};
}  // namespace

Stepper28Byj48::Stepper28Byj48(gpio_num_t in1,
                               gpio_num_t in2,
                               gpio_num_t in3,
                               gpio_num_t in4,
                               bool reversed)
    : pins_{in1, in2, in3, in4}, reversed_(reversed) {}

esp_err_t Stepper28Byj48::Initialize() {
    uint64_t pin_mask = 0;

    for (gpio_num_t pin : pins_) {
        if (pin == GPIO_NUM_NC || pin < GPIO_NUM_0) {
            ESP_LOGE(TAG, "Invalid GPIO in motor configuration");
            return ESP_ERR_INVALID_ARG;
        }
        pin_mask |= (1ULL << static_cast<uint32_t>(pin));
    }

    gpio_config_t config = {};
    config.pin_bit_mask = pin_mask;
    config.mode = GPIO_MODE_OUTPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_DISABLE;
    config.intr_type = GPIO_INTR_DISABLE;

    esp_err_t err = gpio_config(&config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config failed: %s", esp_err_to_name(err));
        return err;
    }

    Release();
    return ESP_OK;
}

void Stepper28Byj48::Step(int direction) {
    if (direction == 0) {
        return;
    }

    const int logical_direction = direction > 0 ? 1 : -1;
    const int physical_direction = reversed_ ? -logical_direction : logical_direction;

    if (!energized_.load(std::memory_order_relaxed)) {
        // Select a suitable first phase according to the requested direction.
        phase_index_ = physical_direction > 0 ? 0 : 7;
    } else {
        phase_index_ += physical_direction;
        if (phase_index_ >= 8) {
            phase_index_ = 0;
        } else if (phase_index_ < 0) {
            phase_index_ = 7;
        }
    }

    ApplyPhase(static_cast<uint8_t>(phase_index_));
    energized_.store(true, std::memory_order_relaxed);
    position_.fetch_add(logical_direction, std::memory_order_relaxed);
}

void Stepper28Byj48::Release() {
    for (gpio_num_t pin : pins_) {
        gpio_set_level(pin, 0);
    }
    energized_.store(false, std::memory_order_relaxed);
}

bool Stepper28Byj48::IsEnergized() const {
    return energized_.load(std::memory_order_relaxed);
}

int32_t Stepper28Byj48::Position() const {
    return position_.load(std::memory_order_relaxed);
}

void Stepper28Byj48::ResetPosition() {
    position_.store(0, std::memory_order_relaxed);
}

void Stepper28Byj48::ApplyPhase(uint8_t phase_index) {
    phase_index &= 0x07;
    for (size_t i = 0; i < 4; ++i) {
        gpio_set_level(pins_[i], kHalfStepSequence[phase_index][i]);
    }
}
