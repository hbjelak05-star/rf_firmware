#include <string.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "led.h"
#include "button.h"
#include "cc1101.h"
#include "relay.h"
#include "rf_protocol.h"

#define HOLD_MS          3000
#define DEBOUNCE_MS      30
#define BLINK_MS         250
#define STATUS_PERIOD_MS 1000
#define LOST_MISSES      3

typedef enum {
    STATE_IDLE,
    STATE_PAIRING,
    STATE_CONTROL
} rx_state_t;

static const char *TAG = "rx";

static uint8_t rx_id[ID_LEN];
static uint8_t paired_tx[ID_LEN];
static uint8_t pending_tx[ID_LEN];
static bool pending_valid = false;
static rx_state_t state = STATE_IDLE;
static bool relay_state = false;
static bool awaiting_reply = false;
static int missed_replies = 0;
static uint32_t last_status = 0;

static uint32_t now_ms(void)
{
    return xTaskGetTickCount() * portTICK_PERIOD_MS;
}

static void set_relay(bool on)
{
    relay_state = on;
    if (on) {
        relay_on();
    } else {
        relay_off();
    }
}

static bool is_broadcast(const uint8_t *id)
{
    for (int i = 0; i < ID_LEN; i++) {
        if (id[i] != 0) {
            return false;
        }
    }
    return true;
}

static void send_frame(uint8_t type, const uint8_t *target_tx, uint8_t arg)
{
    uint8_t frame[PROTO_LEN] = {0};
    frame[PROTO_TYPE] = type;
    if (target_tx != NULL) {
        memcpy(&frame[PROTO_TX_ID], target_tx, ID_LEN);
    }
    memcpy(&frame[PROTO_RX_ID], rx_id, ID_LEN);
    frame[PROTO_ARG] = arg;
    cc1101_send(frame, sizeof(frame));
}

static void enter_idle(void)
{
    set_relay(false);
    memset(paired_tx, 0, sizeof(paired_tx));
    pending_valid = false;
    awaiting_reply = false;
    missed_replies = 0;
    state = STATE_IDLE;
}

static void enter_pairing(void)
{
    set_relay(false);
    memset(paired_tx, 0, sizeof(paired_tx));
    pending_valid = false;
    awaiting_reply = false;
    missed_replies = 0;
    state = STATE_PAIRING;
}

static void enter_control(const uint8_t *tx)
{
    memcpy(paired_tx, tx, ID_LEN);
    pending_valid = false;
    set_relay(false);
    awaiting_reply = false;
    missed_replies = 0;
    last_status = now_ms();
    state = STATE_CONTROL;
}

static void handle_frame(const uint8_t *frame)
{
    uint8_t type = frame[PROTO_TYPE];
    const uint8_t *tx = &frame[PROTO_TX_ID];
    const uint8_t *rx = &frame[PROTO_RX_ID];

    if (state == STATE_PAIRING) {
        if (type == MSG_PAIR_REQ) {
            memcpy(pending_tx, tx, ID_LEN);
            pending_valid = true;
            send_frame(MSG_PAIR_ACK, pending_tx, 0);
        } else if (type == MSG_PAIR_CONFIRM && pending_valid &&
                   memcmp(tx, pending_tx, ID_LEN) == 0 &&
                   memcmp(rx, rx_id, ID_LEN) == 0) {
            enter_control(tx);
            ESP_LOGI(TAG, "paired, relay OFF");
        }
        return;
    }

    if (state == STATE_CONTROL) {
        if (memcmp(tx, paired_tx, ID_LEN) != 0) {
            return;
        }
        if (type == MSG_COMMAND && (is_broadcast(rx) || memcmp(rx, rx_id, ID_LEN) == 0)) {
            awaiting_reply = false;
            missed_replies = 0;
            bool on = frame[PROTO_ARG] != 0;
            if (on != relay_state) {
                set_relay(on);
                ESP_LOGI(TAG, "relay %s", on ? "ON" : "OFF");
            }
        }
    }
}

static void update_button(uint32_t now)
{
    static bool down = false;
    static bool hold_done = false;
    static uint32_t changed_at = 0;
    static uint32_t down_since = 0;

    bool pressed = button_pressed();

    if (pressed != down && now - changed_at >= DEBOUNCE_MS) {
        changed_at = now;
        down = pressed;
        if (pressed) {
            down_since = now;
            hold_done = false;
        }
    }

    if (down && !hold_done && now - down_since >= HOLD_MS) {
        hold_done = true;
        if (state == STATE_PAIRING) {
            enter_idle();
            ESP_LOGI(TAG, "pairing mode off");
        } else {
            enter_pairing();
            ESP_LOGI(TAG, "pairing mode on");
        }
    }
}

static void update_status(uint32_t now)
{
    if (state != STATE_CONTROL) {
        return;
    }
    if (now - last_status < STATUS_PERIOD_MS) {
        return;
    }
    last_status = now;

    if (awaiting_reply) {
        missed_replies++;
        if (missed_replies >= LOST_MISSES) {
            ESP_LOGW(TAG, "connection lost, relay OFF");
            enter_idle();
            return;
        }
    }
    awaiting_reply = true;
    send_frame(MSG_STATUS, paired_tx, relay_state ? 1 : 0);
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
        blue = blink;
        break;
    case STATE_CONTROL:
        green = relay_state;
        red = !relay_state;
        break;
    }

    if (blue) { blue_led_on(); } else { blue_led_off(); }
    if (green) { green_led_on(); } else { green_led_off(); }
    if (red) { red_led_on(); } else { red_led_off(); }
}

void app_main(void)
{
    led_init();
    blue_led_on();
    button_init();
    relay_init();
    relay_off();

    esp_err_t err = cc1101_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "cc1101_init failed: %s", esp_err_to_name(err));
        while (1) {
            red_led_toggle();
            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }
    esp_read_mac(rx_id, ESP_MAC_WIFI_STA);

    ESP_LOGW(TAG, "receiver firmware: v1");

    while (1) {
        uint32_t now = now_ms();

        update_button(now);
        update_status(now);
        update_leds(now);

        uint8_t frame[CC1101_FRAME_LEN];
        if (cc1101_receive(frame, NULL, 20) == ESP_OK) {
            handle_frame(frame);
        }

        vTaskDelay(1);
    }
}