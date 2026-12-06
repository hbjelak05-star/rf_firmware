#pragma once
#include "driver/gpio.h"

#define NTC_PIN GPIO_NUM_36

void ntc_init(void);
int ntc_raw(void);
double ntc_temp(void);        