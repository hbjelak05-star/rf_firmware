#include "cc1101.h"
#include <string.h>
#include "driver/spi_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "cc1101";
static spi_device_handle_t s_spi;

// Command strobes
#define CC_SRES   0x30
#define CC_SRX    0x34
#define CC_STX    0x35
#define CC_SIDLE  0x36
#define CC_SFRX   0x3A
#define CC_SFTX   0x3B
// Status registers (read with burst bit set)
#define CC_PARTNUM   0x30
#define CC_VERSION   0x31
#define CC_RSSI      0x34
#define CC_MARCSTATE 0x35
#define CC_TXBYTES   0x3A
#define CC_RXBYTES   0x3B
#define CC_PATABLE   0x3E
#define CC_FIFO      0x3F

#define MARC_IDLE 0x01

// Matches the known-working config: 868.0 MHz, GFSK, ~10 kBaud, fixed length 35,
// FEC on, 24 preamble bytes, sync word 'S' 'P'
static const uint8_t s_cfg[][2] = {
    {0x02, 0x06}, // IOCFG0: GDO0 = sync sent/received
    {0x03, 0x47}, // FIFOTHR
    {0x04, 0x53}, // SYNC1 'S'
    {0x05, 0x50}, // SYNC0 'P'
    {0x06, 0x23}, // PKTLEN = 35 (fixed)
    {0x07, 0x04}, // PKTCTRL1: append RSSI + LQI/CRC status
    {0x08, 0x04}, // PKTCTRL0: fixed length, CRC on
    {0x09, 0x00}, // ADDR
    {0x0A, 0x00}, // CHANNR
    {0x0B, 0x06}, // FSCTRL1
    {0x0C, 0x00}, // FSCTRL0
    {0x0D, 0x21}, // FREQ2 
    {0x0E, 0x62}, // FREQ1  > 868.0 MHz
    {0x0F, 0x76}, // FREQ0 /
    {0x10, 0xC8}, // MDMCFG4
    {0x11, 0x93}, // MDMCFG3 (~10 kBaud)
    {0x12, 0x13}, // MDMCFG2: GFSK, 30/32 sync bits
    {0x13, 0xF2}, // MDMCFG1: FEC on, 24 preamble bytes
    {0x14, 0xF8}, // MDMCFG0
    {0x15, 0x34}, // DEVIATN
    {0x17, 0x30}, // MCSM1: go to IDLE after RX/TX
    {0x18, 0x18}, // MCSM0: auto-calibrate IDLE->RX/TX
    {0x19, 0x16}, // FOCCFG
    {0x1A, 0x6C}, // BSCFG
    {0x1B, 0x43}, // AGCCTRL2
    {0x1C, 0x40}, // AGCCTRL1
    {0x1D, 0x91}, // AGCCTRL0
    {0x21, 0x56}, // FREND1
    {0x22, 0x10}, // FREND0
    {0x23, 0xE9}, // FSCAL3
    {0x24, 0x2A}, // FSCAL2
    {0x25, 0x00}, // FSCAL1
    {0x26, 0x1F}, // FSCAL0
    {0x2C, 0x81}, // TEST2
    {0x2D, 0x35}, // TEST1
    {0x2E, 0x09}, // TEST0
};

static bool wait_miso_low(uint32_t timeout_us)
{
    int64_t end = esp_timer_get_time() + timeout_us;
    while (gpio_get_level(CC1101_MISO_PIN)) {
        if (esp_timer_get_time() > end) {
            return false;
        }
    }
    return true;
}

static esp_err_t xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    gpio_set_level(CC1101_CS_PIN, 0);
    if (!wait_miso_low(2000)) {
        gpio_set_level(CC1101_CS_PIN, 1);
        return ESP_ERR_TIMEOUT;
    }
    esp_err_t err = spi_device_polling_transmit(s_spi, &t);
    gpio_set_level(CC1101_CS_PIN, 1);
    return err;
}

static esp_err_t strobe(uint8_t cmd)
{
    return xfer(&cmd, NULL, 1);
}

static esp_err_t write_reg(uint8_t addr, uint8_t val)
{
    uint8_t tx[2] = {addr, val};
    return xfer(tx, NULL, 2);
}

static esp_err_t read_status(uint8_t addr, uint8_t *val)
{
    uint8_t tx[2] = {addr | 0xC0, 0}, rx[2];
    esp_err_t err = xfer(tx, rx, 2);
    if (err == ESP_OK) {
        *val = rx[1];
    }
    return err;
}

esp_err_t cc1101_init(void)
{
    // RF_ENABLE (assumed active-high): switch the RF section on first
    gpio_config_t en = {
        .pin_bit_mask = 1ULL << CC1101_EN_PIN,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&en), TAG, "en gpio");
    gpio_set_level(CC1101_EN_PIN, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    gpio_config_t cs = {
        .pin_bit_mask = 1ULL << CC1101_CS_PIN,
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&cs), TAG, "cs gpio");
    gpio_set_level(CC1101_CS_PIN, 1);

    spi_bus_config_t bus = {
        .mosi_io_num = CC1101_MOSI_PIN,
        .miso_io_num = CC1101_MISO_PIN,
        .sclk_io_num = CC1101_SCLK_PIN,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 80,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_CH_AUTO), TAG, "bus");

    spi_device_interface_config_t dev = {
        .clock_speed_hz = 4 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = -1,   // CS handled manually
        .queue_size = 1,
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(SPI3_HOST, &dev, &s_spi), TAG, "add dev");

    // Power-on reset sequence from the datasheet
    gpio_set_level(CC1101_CS_PIN, 0);
    esp_rom_delay_us(10);
    gpio_set_level(CC1101_CS_PIN, 1);
    esp_rom_delay_us(50);
    ESP_RETURN_ON_ERROR(strobe(CC_SRES), TAG, "reset");
    vTaskDelay(pdMS_TO_TICKS(5));

    uint8_t partnum = 0xFF, version = 0xFF;
    ESP_RETURN_ON_ERROR(read_status(CC_PARTNUM, &partnum), TAG, "partnum");
    ESP_RETURN_ON_ERROR(read_status(CC_VERSION, &version), TAG, "version");
    ESP_LOGI(TAG, "PARTNUM=0x%02X VERSION=0x%02X", partnum, version);
    if (version == 0x00 || version == 0xFF) {
        ESP_LOGE(TAG, "CC1101 not responding, check wiring/power");
        return ESP_ERR_NOT_FOUND;
    }

    for (size_t i = 0; i < sizeof(s_cfg) / sizeof(s_cfg[0]); i++) {
        ESP_RETURN_ON_ERROR(write_reg(s_cfg[i][0], s_cfg[i][1]), TAG, "cfg");
    }
    // 0x50 = about 0 dBm at 868 MHz
    ESP_RETURN_ON_ERROR(write_reg(CC_PATABLE, 0x50), TAG, "patable");

    return strobe(CC_SIDLE);
}

esp_err_t cc1101_set_sync(uint8_t hi, uint8_t lo)
{
    ESP_RETURN_ON_ERROR(strobe(CC_SIDLE), TAG, "idle");
    ESP_RETURN_ON_ERROR(write_reg(0x04, hi), TAG, "sync1");
    return write_reg(0x05, lo);
}

esp_err_t cc1101_start_rx(void)
{
    ESP_RETURN_ON_ERROR(strobe(CC_SIDLE), TAG, "idle");
    ESP_RETURN_ON_ERROR(strobe(CC_SFRX), TAG, "flush");
    return strobe(CC_SRX);
}

esp_err_t cc1101_read_rssi(int8_t *rssi_dbm)
{
    uint8_t raw;
    ESP_RETURN_ON_ERROR(read_status(CC_RSSI, &raw), TAG, "rssi");
    int r = (raw >= 128) ? ((int)raw - 256) : (int)raw;
    *rssi_dbm = (int8_t)(r / 2 - 74);
    return ESP_OK;
}

esp_err_t cc1101_set_frequency_mhz(double mhz)
{
    uint32_t f = (uint32_t)(mhz * 1e6 * 65536.0 / 26e6 + 0.5);
    ESP_RETURN_ON_ERROR(strobe(CC_SIDLE), TAG, "idle");
    ESP_RETURN_ON_ERROR(write_reg(0x0D, (f >> 16) & 0xFF), TAG, "freq2");
    ESP_RETURN_ON_ERROR(write_reg(0x0E, (f >> 8) & 0xFF), TAG, "freq1");
    return write_reg(0x0F, f & 0xFF);
}

esp_err_t cc1101_send(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0 || len > CC1101_FRAME_LEN) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t tx[CC1101_FRAME_LEN + 1] = {0};
    tx[0] = CC_FIFO | 0x40;                 // burst write to TX FIFO
    memcpy(&tx[1], data, len);              // rest stays zero (padding)

    ESP_RETURN_ON_ERROR(strobe(CC_SIDLE), TAG, "idle");
    ESP_RETURN_ON_ERROR(strobe(CC_SFTX), TAG, "flush");
    ESP_RETURN_ON_ERROR(xfer(tx, NULL, sizeof(tx)), TAG, "fifo");
    ESP_RETURN_ON_ERROR(strobe(CC_STX), TAG, "tx");

    vTaskDelay(pdMS_TO_TICKS(10));          // let the radio leave IDLE (calibration)
    int64_t end = esp_timer_get_time() + 1000 * 1000;
    while (esp_timer_get_time() < end) {
        uint8_t st;
        ESP_RETURN_ON_ERROR(read_status(CC_MARCSTATE, &st), TAG, "marc");
        if ((st & 0x1F) == MARC_IDLE) {
            uint8_t txb;
            ESP_RETURN_ON_ERROR(read_status(CC_TXBYTES, &txb), TAG, "txbytes");
            if ((txb & 0x7F) == 0 && !(txb & 0x80)) {
                return ESP_OK;              // packet fully sent
            }
            strobe(CC_SFTX);                // data left in FIFO: TX never started
            return ESP_ERR_INVALID_STATE;   // (channel busy or underflow)
        }
        vTaskDelay(1);
    }
    strobe(CC_SIDLE);
    strobe(CC_SFTX);
    return ESP_ERR_TIMEOUT;
}

esp_err_t cc1101_receive(uint8_t *frame, int8_t *rssi_dbm, uint32_t timeout_ms)
{
    uint8_t rxb, state;
    ESP_RETURN_ON_ERROR(read_status(CC_RXBYTES, &rxb), TAG, "rxbytes");
    ESP_RETURN_ON_ERROR(read_status(CC_MARCSTATE, &state), TAG, "marc");

    // Start RX only if the radio is idle with nothing waiting; otherwise keep listening
    if ((state & 0x1F) == MARC_IDLE && (rxb & 0x7F) == 0 && !(rxb & 0x80)) {
        ESP_RETURN_ON_ERROR(cc1101_start_rx(), TAG, "rx");
    }

    int64_t end = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (esp_timer_get_time() < end) {
        ESP_RETURN_ON_ERROR(read_status(CC_RXBYTES, &rxb), TAG, "rxbytes");
        if (rxb & 0x80) {                   // overflow
            strobe(CC_SIDLE);
            strobe(CC_SFRX);
            return ESP_ERR_INVALID_STATE;
        }
        ESP_RETURN_ON_ERROR(read_status(CC_MARCSTATE, &state), TAG, "marc");

        // Fixed length: 35 data bytes + 2 appended status bytes (RSSI, LQI/CRC)
        if ((rxb & 0x7F) > 0 && (state & 0x1F) == MARC_IDLE) {
            uint8_t tx[CC1101_FRAME_LEN + 3] = {0}, rx[CC1101_FRAME_LEN + 3];
            tx[0] = CC_FIFO | 0xC0;         // burst read from RX FIFO
            ESP_RETURN_ON_ERROR(xfer(tx, rx, sizeof(tx)), TAG, "read fifo");

            uint8_t rssi_raw = rx[1 + CC1101_FRAME_LEN];
            uint8_t lqi_crc  = rx[2 + CC1101_FRAME_LEN];
            if (!(lqi_crc & 0x80)) {
                strobe(CC_SIDLE);           // drop the bad frame
                strobe(CC_SFRX);
                return ESP_ERR_INVALID_CRC;
            }
            memcpy(frame, &rx[1], CC1101_FRAME_LEN);
            if (rssi_dbm) {
                int r = (rssi_raw >= 128) ? ((int)rssi_raw - 256) : (int)rssi_raw;
                *rssi_dbm = (int8_t)(r / 2 - 74);
            }
            return ESP_OK;
        }
        vTaskDelay(1);
    }
    return ESP_ERR_TIMEOUT;                 // radio keeps listening
}