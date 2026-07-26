#ifndef DUAL_MOTOR_CONTROLLER_H
#define DUAL_MOTOR_CONTROLLER_H

#include "stepper_28byj48.h"

#include <atomic>
#include <cstdint>
#include <string>

#include <esp_err.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>

class DualMotorController {
public:
    DualMotorController(gpio_num_t left_in1,
                        gpio_num_t left_in2,
                        gpio_num_t left_in3,
                        gpio_num_t left_in4,
                        bool left_reversed,
                        gpio_num_t right_in1,
                        gpio_num_t right_in2,
                        gpio_num_t right_in3,
                        gpio_num_t right_in4,
                        bool right_reversed);

    esp_err_t Initialize();
    void RegisterMcpTools();

    // Non-blocking. A new command replaces the current movement.
    bool MoveSteps(int32_t left_steps,
                   int32_t right_steps,
                   uint32_t interval_ms,
                   bool release_after_move = true);

    // Stop motion but retain the current energized phase for holding torque.
    bool Stop();

    // Stop motion and switch all motor coils off.
    bool Release();

    std::string GetStateJson() const;

private:
    enum class CommandType : uint8_t {
        kMove,
        kStop,
        kRelease,
        kResetPosition,
    };

    struct Command {
        CommandType type = CommandType::kStop;
        int32_t left_steps = 0;
        int32_t right_steps = 0;
        uint32_t interval_ms = 3;
        bool release_after_move = true;
    };

    static constexpr uint32_t kNotifyCommand = (1UL << 0);
    static constexpr uint32_t kNotifyStep = (1UL << 1);

    static void TaskEntry(void* arg);
    static void TimerCallback(void* arg);

    void TaskLoop();
    void ProcessCommand(const Command& command);
    void StepOnce();
    void StopTimer();
    bool StartTimer(uint32_t interval_ms);
    bool SendCommand(const Command& command);
    void ReleaseOutputs();

    Stepper28Byj48 left_motor_;
    Stepper28Byj48 right_motor_;

    QueueHandle_t command_queue_ = nullptr;
    TaskHandle_t task_handle_ = nullptr;
    esp_timer_handle_t step_timer_ = nullptr;

    // Worker-task-owned movement state.
    int32_t left_remaining_work_ = 0;
    int32_t right_remaining_work_ = 0;
    int left_direction_work_ = 0;
    int right_direction_work_ = 0;
    bool release_after_move_work_ = true;

    // Lock-free status snapshot for MCP callbacks.
    std::atomic<bool> initialized_{false};
    std::atomic<bool> moving_{false};
    std::atomic<bool> holding_{false};
    std::atomic<int32_t> left_remaining_{0};
    std::atomic<int32_t> right_remaining_{0};
    std::atomic<uint32_t> interval_ms_{0};

    bool tools_registered_ = false;
};

#endif  // DUAL_MOTOR_CONTROLLER_H
