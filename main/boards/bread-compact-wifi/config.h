#ifndef _BOARD_CONFIG_H_
#define _BOARD_CONFIG_H_

#include <driver/gpio.h>

#define AUDIO_INPUT_SAMPLE_RATE  16000
#define AUDIO_OUTPUT_SAMPLE_RATE 24000

// If Duplex I2S is used, comment out the following line.
#define AUDIO_I2S_METHOD_SIMPLEX

#ifdef AUDIO_I2S_METHOD_SIMPLEX
#define AUDIO_I2S_MIC_GPIO_WS   GPIO_NUM_4
#define AUDIO_I2S_MIC_GPIO_SCK  GPIO_NUM_5
#define AUDIO_I2S_MIC_GPIO_DIN  GPIO_NUM_6
#define AUDIO_I2S_SPK_GPIO_DOUT GPIO_NUM_7
#define AUDIO_I2S_SPK_GPIO_BCLK GPIO_NUM_15
#define AUDIO_I2S_SPK_GPIO_LRCK GPIO_NUM_16
#else
#define AUDIO_I2S_GPIO_WS   GPIO_NUM_4
#define AUDIO_I2S_GPIO_BCLK GPIO_NUM_5
#define AUDIO_I2S_GPIO_DIN  GPIO_NUM_6
#define AUDIO_I2S_GPIO_DOUT GPIO_NUM_7
#endif

#define BUILTIN_LED_GPIO        GPIO_NUM_48
#define BOOT_BUTTON_GPIO        GPIO_NUM_0
#define TOUCH_BUTTON_GPIO       GPIO_NUM_47
#define VOLUME_UP_BUTTON_GPIO   GPIO_NUM_40
#define VOLUME_DOWN_BUTTON_GPIO GPIO_NUM_39

#define DISPLAY_SDA_PIN GPIO_NUM_41
#define DISPLAY_SCL_PIN GPIO_NUM_42
#define DISPLAY_WIDTH   128

#if CONFIG_OLED_SSD1306_128X32
#define DISPLAY_HEIGHT 32
#elif CONFIG_OLED_SSD1306_128X64
#define DISPLAY_HEIGHT 64
#elif CONFIG_OLED_SH1106_128X64
#define DISPLAY_HEIGHT 64
#define SH1106
#else
#error "OLED display type is not selected"
#endif

#define DISPLAY_MIRROR_X true
#define DISPLAY_MIRROR_Y true

// Existing MCP lamp test output.
#define LAMP_GPIO GPIO_NUM_18

// -----------------------------------------------------------------------------
// Two 28BYJ-48 motors, each driven by one ULN2003/ULN2003AN board.
// Verify that these GPIOs are physically exposed on your ESP32-S3 board.
// -----------------------------------------------------------------------------
#define MOTOR_LEFT_IN1_GPIO  GPIO_NUM_8
#define MOTOR_LEFT_IN2_GPIO  GPIO_NUM_9
#define MOTOR_LEFT_IN3_GPIO  GPIO_NUM_10
#define MOTOR_LEFT_IN4_GPIO  GPIO_NUM_11

#define MOTOR_RIGHT_IN1_GPIO GPIO_NUM_12
#define MOTOR_RIGHT_IN2_GPIO GPIO_NUM_13
#define MOTOR_RIGHT_IN3_GPIO GPIO_NUM_14
#define MOTOR_RIGHT_IN4_GPIO GPIO_NUM_17

// If a wheel rotates opposite to the expected logical direction, change its
// corresponding value between true and false.
#define MOTOR_LEFT_REVERSED  false
#define MOTOR_RIGHT_REVERSED true

// Half-step timing and MCP command limits.
#define MOTOR_DEFAULT_INTERVAL_MS 3
#define MOTOR_DEFAULT_MOVE_STEPS  512
#define MOTOR_MAX_COMMAND_STEPS   8192

#endif  // _BOARD_CONFIG_H_
