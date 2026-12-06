#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "led.h"
#include "button.h"
#include "cc1101.h"
#include "rf_protocol.h"

#define HOLD_MS            3000
#define CLICK_MAX_MS       600
#define DEBOUNCE_MS        30
#define DOUBLE_PRESS_MS    400
#define PAIR_REQ_PERIOD_MS 400
#define BLINK_MS           250
#define PAIR_FLASH_MS      300
#define CMD_REPEAT         2
#define RECEIVER_TIMEOUT_MS 4000
#define YELLOW_PERIOD_MS   1000
#define YELLOW_ON_MS       200

typedef enum {
    STATE_IDLE,
    STATE_PAIRING,
    STATE_CONTROL
} tx_state_t;

static const char *TAG = "tx";

static uint8_t tx_id[ID_LEN];
static uint8_t receivers[MAX_RECEIVERS][ID_LEN];
static uint32_t last_heard[MAX_RECEIVERS];
static int receiver_count = 0;
static tx_state_t state = STATE_IDLE;
static bool relay_state = false;
static uint32_t pair_flash_until = 0;

static uint32_t now_ms(void)
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

static int find_receiver(const uint8_t *id)
{
    for (int i = 0; i < receiver_count; i++) {
        if (memcmp(receivers[i], id, ID_LEN) == 0) {
            return i;
        }
    }
    return -1;
}

static bool any_receiver_lost(uint32_t now)
{
    for (int i = 0; i < receiver_count; i++) {
        if (now - last_heard[i] > RECEIVER_TIMEOUT_MS) {
            return true;
        }
    }
    return false;
}

static void send_frame(uint8_t type, const uint8_t *rx_id, uint8_t arg)
{
    uint8_t frame[PROTO_LEN] = {0};
    frame[PROTO_TYPE] = type;
    memcpy(&frame[PROTO_TX_ID], tx_id, ID_LEN);
    if (rx_id != NULL) {
        memcpy(&frame[PROTO_RX_ID], rx_id, ID_LEN);
    }
    frame[PROTO_ARG] = arg;
    cc1101_send(frame, sizeof(frame));
}

static void broadcast_relay(bool on)
{
    relay_state = on;
    for (int i = 0; i < CMD_REPEAT; i++) {
        send_frame(MSG_COMMAND, NULL, on ? 1 : 0);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    ESP_LOGI(TAG, "relay %s", on ? "ON" : "OFF");
}

static void handle_frame(const uint8_t *frame)
{
    if (memcmp(&frame[PROTO_TX_ID], tx_id, ID_LEN) != 0) {
        return;
    }

    const uint8_t *rx_id = &frame[PROTO_RX_ID];

    if (frame[PROTO_TYPE] == MSG_PAIR_ACK && state == STATE_PAIRING) {
        int index = find_receiver(rx_id);
        if (index < 0) {
            if (receiver_count >= MAX_RECEIVERS) {
                return;
            }
            index = receiver_count;
            memcpy(receivers[index], rx_id, ID_LEN);
            receiver_count++;
        }
        last_heard[index] = now_ms();
        send_frame(MSG_PAIR_CONFIRM, rx_id, 0);
        pair_flash_until = now_ms() + PAIR_FLASH_MS;
        ESP_LOGI(TAG, "receiver paired, total %d", receiver_count);
    } else if (frame[PROTO_TYPE] == MSG_STATUS) {
        int index = find_receiver(rx_id);
        if (index >= 0) {
            last_heard[index] = now_ms();
            send_frame(MSG_COMMAND, rx_id, relay_state ? 1 : 0);
        }
    }
}

static void update_button(uint32_t now)
{
    static bool down = false;
    static bool hold_done = false;
    static uint32_t changed_at = 0;
    static uint32_t down_since = 0;
    static uint32_t last_release = 0;
    static int clicks = 0;

    bool pressed = button_pressed();

    if (pressed != down && now - changed_at >= DEBOUNCE_MS) {
        changed_at = now;
        down = pressed;
        if (pressed) {
            down_since = now;
            hold_done = false;
        } else if (!hold_done && now - down_since <= CLICK_MAX_MS) {
            clicks++;
            last_release = now;
        } else {
            clicks = 0;
        }
    }

    if (down && !hold_done && now - down_since >= HOLD_MS) {
        hold_done = true;
        clicks = 0;
        if (state == STATE_PAIRING) {
            state = STATE_CONTROL;
            ESP_LOGI(TAG, "pairing mode off, all relays OFF");
            broadcast_relay(false);
        } else {
            state = STATE_PAIRING;
            ESP_LOGI(TAG, "pairing mode on");
        }
    }

    if (!down && clicks > 0 && now - last_release >= DOUBLE_PRESS_MS) {
        if (state == STATE_CONTROL) {
            broadcast_relay(clicks == 1);
        }
        clicks = 0;
    }
}

static void update_pairing_requests(uint32_t now)
{
    static uint32_t last_request = 0;

    if (state != STATE_PAIRING) {
        return;
    }
    if (now - last_request >= PAIR_REQ_PERIOD_MS) {
        last_request = now;
        send_frame(MSG_PAIR_REQ, NULL, 0);
    }
}

static void update_leds(uint32_t now)
{
    bool blue = false;
    bool green = false;
    bool red = false;
    bool blink = ((now / BLINK_MS) % 2) == 0;

    switch (state) {
    case STATE_IDLE:
        blue = true;
        break;
    case STATE_PAIRING:
        if ((int32_t)(pair_flash_until - now) > 0) {
            green = true;
        } else if (receiver_count >= MAX_RECEIVERS) {
            green = blink;
        } else {
            blue = blink;
        }
        break;
    case STATE_CONTROL:
            {
            bool purple = any_receiver_lost(now) && (now % YELLOW_PERIOD_MS) < YELLOW_ON_MS;
            green = relay_state && !purple;
            red = !relay_state || purple;
            blue = purple;
        }
        break;
    }

    if (blue) { blue_led_on(); } else { blue_led_off(); }
    if (green) { green_led_on(); } else { green_led_off(); }
    if (red) { red_led_on(); } else { red_led_off(); }
}

void app_main(void)
{
    led_init();
    button_init();
    ESP_ERROR_CHECK(cc1101_init());
    esp_read_mac(tx_id, ESP_MAC_WIFI_STA);

    ESP_LOGW(TAG, "transmitter firmware: single button v1");

    while (1) {
        uint32_t now = now_ms();

        update_button(now);
        update_pairing_requests(now);
        update_leds(now);

        uint8_t frame[CC1101_FRAME_LEN];
        if (cc1101_receive(frame, NULL, 20) == ESP_OK) {
            handle_frame(frame);
        }

        vTaskDelay(1);
    }
}