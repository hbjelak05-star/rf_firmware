#pragma once
#include <stdbool.h>
#include "driver/gpio.h"
#include "esp_err.h"

#define BUTTON_PIN GPIO_NUM_27

void button_init(void);
bool button_pressed(void);
