#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <stddef.h> 

#include "protocol/protocol.h"

#include "driver/spi_slave.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "esp_attr.h"

#define RCV_HOST    SPI2_HOST
#define PIN_HANDSHAKE GPIO_NUM_9
#define GPIO_MOSI GPIO_NUM_13
#define GPIO_MISO GPIO_NUM_12
#define GPIO_SCLK GPIO_NUM_10
#define GPIO_CS GPIO_NUM_11
#define HISTORY_SIZE 10

static void IRAM_ATTR post_setup_cb(spi_slave_transaction_t *t) {
    gpio_set_level(PIN_HANDSHAKE, 1);
}
static void IRAM_ATTR post_trans_cb(spi_slave_transaction_t *t) {
    gpio_set_level(PIN_HANDSHAKE, 0);
}

#define SPI_MAX_BYTES 64
#define TX_BUF_SIZE (sizeof(ReplyHeader) + HISTORY_SIZE * sizeof(Record))
#define MAX_REPLY_RECORDS ((SPI_MAX_BYTES - sizeof(ReplyHeader)) / sizeof(Record)) // 4
typedef enum { WAIT_REQUEST, SEND_REPLY } SpiState;

Record recs[HISTORY_SIZE];
static uint8_t records_count = 0;
static uint8_t records_head = 0; 

static WORD_ALIGNED_ATTR uint8_t rx_buf[SPI_MAX_BYTES];
static WORD_ALIGNED_ATTR uint8_t tx_buf[TX_BUF_SIZE];
static size_t tx_total;
static size_t tx_sent;
static spi_slave_transaction_t trans;
static SpiState state;

static void start_receive(void) {
    memset(rx_buf, 0, sizeof(rx_buf));
    trans = (spi_slave_transaction_t){
        .length = sizeof(Request) * 8,
        .rx_buffer = rx_buf,
    };
    state = WAIT_REQUEST;
    ESP_ERROR_CHECK(spi_slave_queue_trans(RCV_HOST, &trans, 0));
}

static void send_next_chunk(void) {
    size_t n = tx_total - tx_sent;
    if (n > SPI_MAX_BYTES) n = SPI_MAX_BYTES;

    trans = (spi_slave_transaction_t) {
        .length = n * 8,
        .tx_buffer = tx_buf + tx_sent,
    };
    tx_sent += n;
    state = SEND_REPLY;
    ESP_ERROR_CHECK(spi_slave_queue_trans(RCV_HOST, &trans, 0));
}

static void start_reply(const Request *req) {
    ReplyHeader h = { .magic = REPLY_MAGIC, .status = ST_OK };
    
    if (req->checksum != checksum(req, offsetof(Request, checksum))) {
        h.status = ST_BAD_REQUEST;
    } else if (req->cmd == CMD_GET_ALL) {
        h.count = records_count;
    } else if (req->cmd == CMD_GET_LAST) {
        if (req->count == 0 || req->count > records_count) {
            h.status = ST_BAD_REQUEST;
        } else {
            h.count = req->count;
        }
    } else {
        h.status = ST_UNKNOWN_CMD;
    }

    uint8_t *data = tx_buf + sizeof(h);
    for (uint8_t i = 0; i < h.count; i++) {
        uint8_t idx = (records_head + HISTORY_SIZE - h.count + i) % HISTORY_SIZE;
        memcpy(data + i * sizeof(Record), &recs[idx], sizeof(Record));
        printf("t=%lu ms temp=%d voltage=%.3f\n",
                (unsigned long)recs[idx].time_ms,
                recs[idx].temperature, recs[idx].voltage);
    }
    h.data_checksum = checksum(data, h.count * sizeof(Record));
    h.checksum = checksum(&h, offsetof(ReplyHeader, checksum));
    memcpy(tx_buf, &h, sizeof(h));

    tx_total = sizeof(h) + h.count * sizeof(Record);
    tx_sent = 0;
    send_next_chunk();
}

static int32_t rand_range(int32_t min, int32_t max) {
    return min + (int32_t)(esp_random() % (uint32_t)(max - min + 1));
}

static void add_random_record(void) {
    Record r = {0};
    r.time_ms = (uint32_t)(esp_timer_get_time() / 1000);
    r.temperature = (int16_t)rand_range(-1000, 3500);   // -10.00..35.00 °C, у сотих
    r.voltage = rand_range(3000, 4200) / 1000.0f;       // 3.000..4.200 В

    recs[records_head] = r;
    records_head = (records_head + 1) % HISTORY_SIZE;
    if (records_count < HISTORY_SIZE) records_count++;
}

void app_main(void) {
    spi_bus_config_t buscfg = {
        .mosi_io_num = GPIO_MOSI,
        .miso_io_num = GPIO_MISO,
        .sclk_io_num = GPIO_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
    };

    spi_slave_interface_config_t slvcfg = {
        .mode = 0,
        .spics_io_num = GPIO_CS,
        .queue_size = 3,
        .flags = 0,
        .post_setup_cb = post_setup_cb,
        .post_trans_cb = post_trans_cb
    };

    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_DISABLE,
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = BIT64(PIN_HANDSHAKE),
    };

    gpio_config(&io_conf);
    gpio_set_pull_mode(GPIO_MOSI, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(GPIO_SCLK, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(GPIO_CS, GPIO_PULLUP_ONLY);

    spi_slave_initialize(RCV_HOST, &buscfg, &slvcfg, SPI_DMA_DISABLED);
    start_receive();
    uint32_t last_measure = 0;

    while(1) {
        uint32_t now_ms = esp_timer_get_time() / 1000;

        if (now_ms - last_measure >= 1000) {
            last_measure = now_ms;
            add_random_record();
        }

        spi_slave_transaction_t *done;
        if (spi_slave_get_trans_result(RCV_HOST, &done, pdMS_TO_TICKS(10)) != ESP_OK) {
            continue;
        }

        if (state == WAIT_REQUEST) {
            Request req;
            memcpy(&req, rx_buf, sizeof(req));
            if (done->trans_len == sizeof(req) * 8 && req.magic == REQ_MAGIC) {
                start_reply(&req);
            } else {
                start_receive();
            }
        } else if (tx_sent < tx_total) {
            send_next_chunk();
        } else {
            start_receive();
        }
    }
}