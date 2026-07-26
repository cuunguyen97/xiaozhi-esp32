#include "dual_motor_controller.h"

#include "config.h"
#include "mcp_server.h"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <limits>

#include <esp_log.h>

namespace {
constexpr const char* TAG = "DualMotor";
constexpr int32_t kMaximumAbsoluteSteps = 1000000;

int32_t AbsoluteSteps(int32_t value) {
    const int64_t wide_value = static_cast<int64_t>(value);
    const int64_t absolute_value = wide_value < 0 ? -wide_value : wide_value;
    return static_cast<int32_t>(absolute_value);
}

std::string ToLowerAscii(std::string value) {
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char ch) {
        return static_cast<char>(std::tolower(ch));
    });
    return value;
}
}  // namespace

DualMotorController::DualMotorController(gpio_num_t left_in1,
                                         gpio_num_t left_in2,
                                         gpio_num_t left_in3,
                                         gpio_num_t left_in4,
                                         bool left_reversed,
                                         gpio_num_t right_in1,
                                         gpio_num_t right_in2,
                                         gpio_num_t right_in3,
                                         gpio_num_t right_in4,
                                         bool right_reversed)
    : left_motor_(left_in1, left_in2, left_in3, left_in4, left_reversed),
      right_motor_(right_in1, right_in2, right_in3, right_in4, right_reversed) {}

esp_err_t DualMotorController::Initialize() {
    if (initialized_.load(std::memory_order_acquire)) {
        return ESP_OK;
    }

    esp_err_t err = left_motor_.Initialize();
    if (err != ESP_OK) {
        return err;
    }

    err = right_motor_.Initialize();
    if (err != ESP_OK) {
        left_motor_.Release();
        return err;
    }

    // Length 1 is intentional: the latest command replaces an older pending command.
    command_queue_ = xQueueCreate(1, sizeof(Command));
    if (command_queue_ == nullptr) {
        ESP_LOGE(TAG, "Failed to create command queue");
        ReleaseOutputs();
        return ESP_ERR_NO_MEM;
    }

    esp_timer_create_args_t timer_args = {};
    timer_args.callback = &DualMotorController::TimerCallback;
    timer_args.arg = this;
    timer_args.dispatch_method = ESP_TIMER_TASK;
    timer_args.name = "dual_stepper";

    err = esp_timer_create(&timer_args, &step_timer_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_timer_create failed: %s", esp_err_to_name(err));
        vQueueDelete(command_queue_);
        command_queue_ = nullptr;
        ReleaseOutputs();
        return err;
    }

    BaseType_t task_result = xTaskCreate(
        &DualMotorController::TaskEntry,
        "dual_stepper",
        4096,
        this,
        4,
        &task_handle_);

    if (task_result != pdPASS) {
        ESP_LOGE(TAG, "Failed to create motor task");
        esp_timer_delete(step_timer_);
        step_timer_ = nullptr;
        vQueueDelete(command_queue_);
        command_queue_ = nullptr;
        ReleaseOutputs();
        return ESP_ERR_NO_MEM;
    }

    initialized_.store(true, std::memory_order_release);
    ESP_LOGI(TAG, "Dual 28BYJ-48 controller initialized");
    return ESP_OK;
}

bool DualMotorController::MoveSteps(int32_t left_steps,
                                    int32_t right_steps,
                                    uint32_t interval_ms,
                                    bool release_after_move) {
    if (left_steps < -kMaximumAbsoluteSteps || left_steps > kMaximumAbsoluteSteps ||
        right_steps < -kMaximumAbsoluteSteps || right_steps > kMaximumAbsoluteSteps) {
        ESP_LOGE(TAG, "Step count is outside the supported range");
        return false;
    }

    if (interval_ms < 2 || interval_ms > 1000) {
        ESP_LOGE(TAG, "interval_ms must be between 2 and 1000");
        return false;
    }

    Command command;
    command.type = CommandType::kMove;
    command.left_steps = left_steps;
    command.right_steps = right_steps;
    command.interval_ms = interval_ms;
    command.release_after_move = release_after_move;
    return SendCommand(command);
}

bool DualMotorController::Stop() {
    Command command;
    command.type = CommandType::kStop;
    return SendCommand(command);
}

bool DualMotorController::Release() {
    Command command;
    command.type = CommandType::kRelease;
    return SendCommand(command);
}

std::string DualMotorController::GetStateJson() const {
    char buffer[384];
    std::snprintf(
        buffer,
        sizeof(buffer),
        "{\"initialized\":%s,\"moving\":%s,\"holding\":%s,"
        "\"left_position\":%ld,\"right_position\":%ld,"
        "\"left_remaining\":%ld,\"right_remaining\":%ld,"
        "\"interval_ms\":%lu}",
        initialized_.load(std::memory_order_relaxed) ? "true" : "false",
        moving_.load(std::memory_order_relaxed) ? "true" : "false",
        holding_.load(std::memory_order_relaxed) ? "true" : "false",
        static_cast<long>(left_motor_.Position()),
        static_cast<long>(right_motor_.Position()),
        static_cast<long>(left_remaining_.load(std::memory_order_relaxed)),
        static_cast<long>(right_remaining_.load(std::memory_order_relaxed)),
        static_cast<unsigned long>(interval_ms_.load(std::memory_order_relaxed)));
    return std::string(buffer);
}

void DualMotorController::RegisterMcpTools() {
    if (tools_registered_) {
        return;
    }
    tools_registered_ = true;

    auto& mcp_server = McpServer::GetInstance();

    mcp_server.AddTool(
        "self.motor.get_state",
        "Get the state, position and remaining steps of both 28BYJ-48 motors.",
        PropertyList(),
        [this](const PropertyList&) -> ReturnValue {
            return GetStateJson();
        });

    mcp_server.AddTool(
        "self.motor.move_steps",
        "Move both motors asynchronously by signed half-step counts. Positive is logical forward; negative is logical backward. A new command replaces the current movement.",
        PropertyList({
            Property("left_steps", kPropertyTypeInteger, -MOTOR_MAX_COMMAND_STEPS, MOTOR_MAX_COMMAND_STEPS),
            Property("right_steps", kPropertyTypeInteger, -MOTOR_MAX_COMMAND_STEPS, MOTOR_MAX_COMMAND_STEPS),
            Property("interval_ms", kPropertyTypeInteger, MOTOR_DEFAULT_INTERVAL_MS, 2, 20),
            Property("release_after_move", kPropertyTypeBoolean, true),
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            return MoveSteps(
                properties["left_steps"].value<int>(),
                properties["right_steps"].value<int>(),
                static_cast<uint32_t>(properties["interval_ms"].value<int>()),
                properties["release_after_move"].value<bool>());
        });

    mcp_server.AddTool(
        "self.robot.move",
        "Move the two-wheel robot. action must be forward, backward, turn_left or turn_right. steps is the number of motor half-steps.",
        PropertyList({
            Property("action", kPropertyTypeString),
            Property("steps", kPropertyTypeInteger, MOTOR_DEFAULT_MOVE_STEPS, 1, MOTOR_MAX_COMMAND_STEPS),
            Property("interval_ms", kPropertyTypeInteger, MOTOR_DEFAULT_INTERVAL_MS, 2, 20),
            Property("release_after_move", kPropertyTypeBoolean, true),
        }),
        [this](const PropertyList& properties) -> ReturnValue {
            const std::string action = ToLowerAscii(properties["action"].value<std::string>());
            const int32_t steps = properties["steps"].value<int>();
            const uint32_t interval_ms = static_cast<uint32_t>(properties["interval_ms"].value<int>());
            const bool release_after_move = properties["release_after_move"].value<bool>();

            int32_t left_steps = 0;
            int32_t right_steps = 0;

            if (action == "forward" || action == "tien") {
                left_steps = steps;
                right_steps = steps;
            } else if (action == "backward" || action == "lui") {
                left_steps = -steps;
                right_steps = -steps;
            } else if (action == "turn_left" || action == "left" || action == "re_trai") {
                left_steps = -steps;
                right_steps = steps;
            } else if (action == "turn_right" || action == "right" || action == "re_phai") {
                left_steps = steps;
                right_steps = -steps;
            } else {
                return std::string("Unsupported action. Use forward, backward, turn_left or turn_right.");
            }

            return MoveSteps(left_steps, right_steps, interval_ms, release_after_move);
        });

    mcp_server.AddTool(
        "self.motor.stop",
        "Stop both motors immediately and retain holding torque.",
        PropertyList(),
        [this](const PropertyList&) -> ReturnValue {
            return Stop();
        });

    mcp_server.AddTool(
        "self.motor.release",
        "Stop both motors and switch all ULN2003 outputs off.",
        PropertyList(),
        [this](const PropertyList&) -> ReturnValue {
            return Release();
        });

    mcp_server.AddTool(
        "self.motor.reset_position",
        "Reset the software step positions to zero. This does not physically move the motors.",
        PropertyList(),
        [this](const PropertyList&) -> ReturnValue {
            Command command;
            command.type = CommandType::kResetPosition;
            return SendCommand(command);
        });
}

void DualMotorController::TaskEntry(void* arg) {
    auto* controller = static_cast<DualMotorController*>(arg);
    controller->TaskLoop();
}

void DualMotorController::TimerCallback(void* arg) {
    auto* controller = static_cast<DualMotorController*>(arg);
    TaskHandle_t task_handle = controller->task_handle_;
    if (task_handle != nullptr) {
        xTaskNotify(task_handle, kNotifyStep, eSetBits);
    }
}

void DualMotorController::TaskLoop() {
    while (true) {
        uint32_t notification_bits = 0;
        xTaskNotifyWait(0, std::numeric_limits<uint32_t>::max(), &notification_bits, portMAX_DELAY);

        if ((notification_bits & kNotifyCommand) != 0) {
            Command command;
            // Queue length is one; drain it so the newest pending command is used.
            if (xQueueReceive(command_queue_, &command, 0) == pdTRUE) {
                ProcessCommand(command);
            }
        }

        if ((notification_bits & kNotifyStep) != 0 &&
            moving_.load(std::memory_order_relaxed)) {
            StepOnce();
        }
    }
}

void DualMotorController::ProcessCommand(const Command& command) {
    switch (command.type) {
        case CommandType::kMove: {
            StopTimer();

            left_direction_work_ = command.left_steps > 0 ? 1 : (command.left_steps < 0 ? -1 : 0);
            right_direction_work_ = command.right_steps > 0 ? 1 : (command.right_steps < 0 ? -1 : 0);
            left_remaining_work_ = AbsoluteSteps(command.left_steps);
            right_remaining_work_ = AbsoluteSteps(command.right_steps);
            release_after_move_work_ = command.release_after_move;

            left_remaining_.store(left_remaining_work_, std::memory_order_relaxed);
            right_remaining_.store(right_remaining_work_, std::memory_order_relaxed);
            interval_ms_.store(command.interval_ms, std::memory_order_relaxed);

            if (left_remaining_work_ == 0 && right_remaining_work_ == 0) {
                moving_.store(false, std::memory_order_relaxed);
                if (release_after_move_work_) {
                    ReleaseOutputs();
                }
                return;
            }

            moving_.store(true, std::memory_order_relaxed);
            holding_.store(left_motor_.IsEnergized() || right_motor_.IsEnergized(),
                           std::memory_order_relaxed);

            if (!StartTimer(command.interval_ms)) {
                moving_.store(false, std::memory_order_relaxed);
                left_remaining_work_ = 0;
                right_remaining_work_ = 0;
                left_remaining_.store(0, std::memory_order_relaxed);
                right_remaining_.store(0, std::memory_order_relaxed);
                ReleaseOutputs();
            }
            break;
        }

        case CommandType::kStop:
            StopTimer();
            moving_.store(false, std::memory_order_relaxed);
            left_remaining_work_ = 0;
            right_remaining_work_ = 0;
            left_remaining_.store(0, std::memory_order_relaxed);
            right_remaining_.store(0, std::memory_order_relaxed);
            holding_.store(left_motor_.IsEnergized() || right_motor_.IsEnergized(),
                           std::memory_order_relaxed);
            break;

        case CommandType::kRelease:
            StopTimer();
            moving_.store(false, std::memory_order_relaxed);
            left_remaining_work_ = 0;
            right_remaining_work_ = 0;
            left_remaining_.store(0, std::memory_order_relaxed);
            right_remaining_.store(0, std::memory_order_relaxed);
            ReleaseOutputs();
            break;

        case CommandType::kResetPosition:
            left_motor_.ResetPosition();
            right_motor_.ResetPosition();
            break;
    }
}

void DualMotorController::StepOnce() {
    if (left_remaining_work_ > 0) {
        left_motor_.Step(left_direction_work_);
        --left_remaining_work_;
        left_remaining_.store(left_remaining_work_, std::memory_order_relaxed);
    }

    if (right_remaining_work_ > 0) {
        right_motor_.Step(right_direction_work_);
        --right_remaining_work_;
        right_remaining_.store(right_remaining_work_, std::memory_order_relaxed);
    }

    holding_.store(left_motor_.IsEnergized() || right_motor_.IsEnergized(),
                   std::memory_order_relaxed);

    if (left_remaining_work_ == 0 && right_remaining_work_ == 0) {
        StopTimer();
        moving_.store(false, std::memory_order_relaxed);

        if (release_after_move_work_) {
            ReleaseOutputs();
        }
    }
}

void DualMotorController::StopTimer() {
    if (step_timer_ != nullptr && esp_timer_is_active(step_timer_)) {
        const esp_err_t err = esp_timer_stop(step_timer_);
        if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "esp_timer_stop failed: %s", esp_err_to_name(err));
        }
    }
}

bool DualMotorController::StartTimer(uint32_t interval_ms) {
    if (step_timer_ == nullptr) {
        return false;
    }

    const uint64_t interval_us = static_cast<uint64_t>(interval_ms) * 1000ULL;
    const esp_err_t err = esp_timer_start_periodic(step_timer_, interval_us);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_timer_start_periodic failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

bool DualMotorController::SendCommand(const Command& command) {
    if (!initialized_.load(std::memory_order_acquire) ||
        command_queue_ == nullptr || task_handle_ == nullptr) {
        ESP_LOGE(TAG, "Motor controller is not initialized");
        return false;
    }

    if (xQueueOverwrite(command_queue_, &command) != pdPASS) {
        ESP_LOGE(TAG, "Failed to queue motor command");
        return false;
    }

    if (xTaskNotify(task_handle_, kNotifyCommand, eSetBits) != pdPASS) {
        ESP_LOGE(TAG, "Failed to notify motor task");
        return false;
    }

    return true;
}

void DualMotorController::ReleaseOutputs() {
    left_motor_.Release();
    right_motor_.Release();
    holding_.store(false, std::memory_order_relaxed);
}
