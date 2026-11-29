#pragma once
#include "driver/gpio.h"
#include "driver/uart.h"             // UART_NUM_2

// TTGO T8 (LilyGO) pin map. ESP32 GPIO is heavily multiplexed and the T8
// reserves pins for SD, PSRAM, and flash; this map is deliberately
// conflict-free for the Pong UART.

// The pin map is selected by chip: the same firmware tree builds for the
// TTGO T8 (ESP32-D0WD) and for ESP32-S3 boards (set IDF_TARGET=esp32s3).

#if defined(CONFIG_IDF_TARGET_ESP32)
    // --- TTGO T8, ESP32-D0WD ---

    // Pong radio: UART2 @ 3 Mbaud, 8N1, static RTS
    #define PONG_UART_PORT   UART_NUM_2
    #define PONG_UART_BAUD   3000000
    #define PONG_RX_GPIO     GPIO_NUM_35   // input-only; NO internal pull, Pong must drive idle-high
    #define PONG_TX_GPIO     GPIO_NUM_33   // RTC GPIO, free output
    #define PONG_RTS_GPIO    GPIO_NUM_32   // RTC GPIO; static level, NOT HW flow control

    // GPS: UART1 @ 9600 baud (auto-detect)
    #define GPS_UART_PORT    UART_NUM_1
    #define GPS_RX_GPIO      GPIO_NUM_34   // input-only
    #define GPS_TX_GPIO      GPIO_NUM_4    // config commands

    // Reserved by hardware, do NOT reuse
    //   GPIO16/17 = PSRAM data (uart_set_pin silently strands a UART here)
    //   GPIO6-11  = internal flash
    //   GPIO14/15/2 (+13) = microSD SDMMC 1-bit, if the slot is populated
    //   strapping pins: 0, 2, 5, 12, 15  (avoid for new outputs; GPIO4 is free)

#elif defined(CONFIG_IDF_TARGET_ESP32S3)
    // --- ESP32-S3 dev board (Freenove ESP32-S3) ---

    // Pong radio: UART2 @ 3 Mbaud, 8N1, static RTS
    #define PONG_UART_PORT   UART_NUM_2
    #define PONG_UART_BAUD   3000000
    #define PONG_RX_GPIO     GPIO_NUM_10
    #define PONG_TX_GPIO     GPIO_NUM_11   // Pong is RX-only; reserved
    #define PONG_RTS_GPIO    GPIO_NUM_7    // static level, NOT HW flow control

    // GPS: UART1 @ 9600 baud (auto-detect)
    #define GPS_UART_PORT    UART_NUM_1
    #define GPS_RX_GPIO      GPIO_NUM_8
    #define GPS_TX_GPIO      GPIO_NUM_9

    // Reserved by hardware, do NOT reuse
    //   GPIO26-32 = flash (and 33-37 with octal flash/PSRAM)
    //   strapping pins: 0, 3, 45, 46

#else
    #error "Unsupported ESP32 variant: add a pin map for your chip in pins.h"
#endif

// --- Console: UART0 (USB-serial bridge); leave alone ---
//   TX=GPIO1  RX=GPIO3

// --- I2C for future milestones (M3/M4: GPS aux / IMU / OLED); same on both chips ---
#define I2C_SDA_GPIO     GPIO_NUM_21
#define I2C_SCL_GPIO     GPIO_NUM_22
