#include "relay.h"

void relay_init(void)
{
    gpio_config_t io_conf = {
        .pin_bit_mask = 1ULL << RELAY_PIN,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_set_level(RELAY_PIN, 0);   
    gpio_config(&io_conf);
    gpio_set_level(RELAY_PIN, 0);
}

void relay_on(void)  { gpio_set_level(RELAY_PIN, 1); }
void relay_off(void) { gpio_set_level(RELAY_PIN, 0); }