#ifndef STEPPER_28BYJ48_H
#define STEPPER_28BYJ48_H

#include <atomic>
#include <cstdint>

#include <driver/gpio.h>
#include <esp_err.h>

class Stepper28Byj48 {
public:
    Stepper28Byj48(gpio_num_t in1,
                   gpio_num_t in2,
                   gpio_num_t in3,
                   gpio_num_t in4,
                   bool reversed = false);

    esp_err_t Initialize();

    // direction > 0: move one logical half-step forward
    // direction < 0: move one logical half-step backward
    void Step(int direction);

    // Disable all four ULN2003 inputs.
    void Release();

    bool IsEnergized() const;
    int32_t Position() const;
    void ResetPosition();

private:
    void ApplyPhase(uint8_t phase_index);

    gpio_num_t pins_[4];
    bool reversed_;
    int8_t phase_index_ = 0;
    std::atomic<bool> energized_{false};
    std::atomic<int32_t> position_{0};
};

#endif  // STEPPER_28BYJ48_H
