#pragma once
#include <stdbool.h>
#include "driver/gpio.h"
#include "esp_err.h"

#define LED_BLUE_PIN GPIO_NUM_33
#define LED_GREEN_PIN GPIO_NUM_25
#define LED_RED_PIN GPIO_NUM_26

void led_init(void);

void blue_led_on(void);
void blue_led_off(void);
void blue_led_toggle(void);

void green_led_on(void);
void green_led_off(void);
void green_led_toggle(void);

void red_led_on(void);
void red_led_off(void);
void red_led_toggle(void);