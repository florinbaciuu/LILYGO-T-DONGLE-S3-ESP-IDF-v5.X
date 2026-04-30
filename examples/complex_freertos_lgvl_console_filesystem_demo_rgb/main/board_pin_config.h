/**
 * @file      product_pins.h
 * @author    Baciu Aurel Florin
 * @brief     Product specific pin definitions for the Lilygo T DONGLE S3 development board. 
 * @license   MIT
 * @copyright Copyright (c) 2025 Baciu Aurel Florin
 * @date      2025-07-01
 *
 */

// (ESP32-S3 , ESP-IDF , C++17 , FreeRTOS)

#pragma once
#ifndef __PRODUCT_PINS_H__
#define __PRODUCT_PINS_H__

#include <sdkconfig.h>

#define BOARD_NONE_PIN (-1)

#define BOARD_RGB_DIN_PIN (40)
#define BOARD_RGB_CLK_PIN (39)

#define LED_DI_PIN (40)
#define LED_CI_PIN (39)

#define SDMMC_D0_PIN (14)
#define SDMMC_D1_PIN (17)
#define SDMMC_D2_PIN (21)
#define SDMMC_D3_PIN (18)
#define SDMMC_CLK_PIN (12)
#define SDMMC_CMD_PIN (16)

#define USB_DN_PIN (19)
#define USB_DP_PIN (20)

#define TFT_CS_PIN (4)
#define TFT_SDA_PIN (3)
#define TFT_SCL_PIN (5)
#define TFT_DC_PIN (2)
#define TFT_RES_PIN (1)

#define TFT_LED_BACKLIGHT_PIN (38)


#endif /* #ifndef __PRODUCT_PINS_H__ */