#include "led.h"

static bool blue_led_state=false;
static bool green_led_state=false;
static bool red_led_state=false;

void led_init(void){
    gpio_config_t blue_conf = {
        .pin_bit_mask = (1ULL << LED_BLUE_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config_t green_conf = {
        .pin_bit_mask = (1ULL << LED_GREEN_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config_t red_conf = {
        .pin_bit_mask = (1ULL << LED_RED_PIN),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    gpio_config(&blue_conf);
    gpio_config(&green_conf);
    gpio_config(&red_conf);

    gpio_set_level(LED_BLUE_PIN, 0);
    gpio_set_level(LED_GREEN_PIN, 0);
    gpio_set_level(LED_RED_PIN, 0);
}

void blue_led_on(void){
    blue_led_state=true;
    gpio_set_level(LED_BLUE_PIN, 1);
}
void blue_led_off(void){
    blue_led_state=false;
    gpio_set_level(LED_BLUE_PIN, 0);
}
void blue_led_toggle(void){
    blue_led_state = !blue_led_state;
    gpio_set_level(LED_BLUE_PIN, blue_led_state);
}


void green_led_on(void){
    green_led_state=true;
    gpio_set_level(LED_GREEN_PIN, 1);
}
void green_led_off(void){
    green_led_state=false;
    gpio_set_level(LED_GREEN_PIN, 0);
}
void green_led_toggle(void){
    green_led_state = !green_led_state;
    gpio_set_level(LED_GREEN_PIN, green_led_state);
}


void red_led_on(void){
    red_led_state=true;
    gpio_set_level(LED_RED_PIN, 1);
}
void red_led_off(void){
    red_led_state=false;
    gpio_set_level(LED_RED_PIN, 0);
}
void red_led_toggle(void){
    red_led_state = !red_led_state;
    gpio_set_level(LED_RED_PIN, red_led_state);
}