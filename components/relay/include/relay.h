#pragma once
#include "driver/gpio.h"

#define RELAY_PIN GPIO_NUM_13  

void relay_init(void);
void relay_on(void);
void relay_off(void);
