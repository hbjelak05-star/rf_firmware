#pragma once
#include <stdint.h>
#include <stddef.h>
#include "driver/gpio.h"
#include "esp_err.h"

#define CC1101_MOSI_PIN  GPIO_NUM_23
#define CC1101_MISO_PIN  GPIO_NUM_19
#define CC1101_SCLK_PIN  GPIO_NUM_18
#define CC1101_CS_PIN    GPIO_NUM_5
#define CC1101_GDO0_PIN  GPIO_NUM_17
#define CC1101_GDO2_PIN  GPIO_NUM_16
#define CC1101_EN_PIN    GPIO_NUM_21

#define CC1101_FRAME_LEN 35

esp_err_t cc1101_init(void);
esp_err_t cc1101_set_sync(uint8_t hi, uint8_t lo);
esp_err_t cc1101_send(const uint8_t *data, size_t len);
esp_err_t cc1101_receive(uint8_t *frame, int8_t *rssi_dbm, uint32_t timeout_ms);
esp_err_t cc1101_start_rx(void);
esp_err_t cc1101_read_rssi(int8_t *rssi_dbm);
esp_err_t cc1101_set_frequency_mhz(double mhz);                