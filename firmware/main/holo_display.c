/* ST7789 240x240 panel driver for HoloCubic over VSPI (SPI3).
 *
 * Pin map (HoloCubic TFT_eSPI Setup24_ST7789.h):
 *   MOSI=23  SCLK=18  CS=none  DC=2  RST=4  BL=5 (active low)
 * This panel only works with SPI mode 3 (TFT_eSPI forces SPI_MODE3 for
 * ST7789: "Some ST7789 boards do not work with Mode 0"). The panel is mounted
 * mirrored: MADCTL = MX|BGR (0x48), matching TFT_eSPI rotation 4. Pixels are
 * sent MSB first (RGB565 big-endian). */
#include "holo_display.h"

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define PIN_MOSI 23
#define PIN_SCLK 18
#define PIN_DC   2
#define PIN_RST  4
#define PIN_BL   5

#define LCD_HOST SPI3_HOST
#define LCD_SPI_HZ (60 * 1000 * 1000)

static spi_device_handle_t s_spi;
static uint8_t s_dma[8192] __attribute__((aligned(4))); /* 4096 px batch */
static bool s_inited;

/* Small transfers use the inline TX FIFO, larger ones use DMA. */
static void spi_stream(const void *data, size_t bytes) {
    const uint8_t *p = data;
    while (bytes) {
        spi_transaction_t t = {0};
        if (bytes <= 4) {
            t.flags = SPI_TRANS_USE_TXDATA;
            t.length = bytes * 8;
            memcpy(t.tx_data, p, bytes);
            spi_device_polling_transmit(s_spi, &t);
            break;
        }
        size_t chunk = bytes > sizeof(s_dma) ? sizeof(s_dma) : bytes;
        memcpy(s_dma, p, chunk);
        t.length = chunk * 8;
        t.tx_buffer = s_dma;
        spi_device_polling_transmit(s_spi, &t);
        p += chunk;
        bytes -= chunk;
    }
}

static void lcd_cmd(uint8_t cmd) {
    gpio_set_level(PIN_DC, 0);
    spi_stream(&cmd, 1);
}

static void lcd_data(const void *data, size_t bytes) {
    gpio_set_level(PIN_DC, 1);
    spi_stream(data, bytes);
}

static void lcd_cmd_data(uint8_t cmd, const void *data, size_t bytes) {
    lcd_cmd(cmd);
    if (bytes) lcd_data(data, bytes);
}

static void delay_ms(int ms) { vTaskDelay(pdMS_TO_TICKS(ms)); }

void holo_display_init(void) {
    if (s_inited) return;
    s_inited = true;
    gpio_config_t out = {
        .pin_bit_mask = (1ULL << PIN_DC) | (1ULL << PIN_RST) | (1ULL << PIN_BL),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = 0,
        .pull_down_en = 0,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&out);
    gpio_set_level(PIN_BL, 1); /* backlight off until the panel is ready */
    gpio_set_level(PIN_DC, 1);
    gpio_set_level(PIN_RST, 1);
    delay_ms(10);
    gpio_set_level(PIN_RST, 0);
    delay_ms(20);
    gpio_set_level(PIN_RST, 1);
    delay_ms(150);

    spi_bus_config_t bus = {
        .mosi_io_num = PIN_MOSI,
        .miso_io_num = -1,
        .sclk_io_num = PIN_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = sizeof(s_dma),
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LCD_HOST, &bus, SPI_DMA_CH_AUTO));
    spi_device_interface_config_t dev = {
        .clock_speed_hz = LCD_SPI_HZ,
        .mode = 3, /* ST7789 on this panel requires SPI mode 3 */
        .spics_io_num = -1,
        .queue_size = 1,
        .flags = SPI_DEVICE_NO_DUMMY,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(LCD_HOST, &dev, &s_spi));

    lcd_cmd(0x11); /* SLPOUT */
    delay_ms(120);
    lcd_cmd(0x13); /* NORON */

    const uint8_t madctl = 0x08; /* BGR, no mirror (MX removed) */
    lcd_cmd_data(0x36, &madctl, 1);

    const uint8_t b6[] = {0x0A, 0x82};
    lcd_cmd_data(0xB6, b6, sizeof(b6));
    const uint8_t colmod = 0x55; /* 16-bit RGB565 */
    lcd_cmd_data(0x3A, &colmod, 1);
    delay_ms(10);
    const uint8_t ramctrl[] = {0x00, 0xC0};
    lcd_cmd_data(0xB0, ramctrl, sizeof(ramctrl));
    const uint8_t porctrl[] = {0x0c, 0x0c, 0x00, 0x33, 0x33};
    lcd_cmd_data(0xB2, porctrl, sizeof(porctrl));
    const uint8_t gctrl = 0x04;
    lcd_cmd_data(0xB7, &gctrl, 1);
    const uint8_t vcoms = 0x30;
    lcd_cmd_data(0xBB, &vcoms, 1);
    const uint8_t lcmctrl = 0x0C;
    lcd_cmd_data(0xC0, &lcmctrl, 1);
    const uint8_t vdvrh = 0x01;
    lcd_cmd_data(0xC2, &vdvrh, 1);
    const uint8_t vrhs = 0x06;
    lcd_cmd_data(0xC3, &vrhs, 1);
    const uint8_t vdvs = 0x29;
    lcd_cmd_data(0xC4, &vdvs, 1);
    const uint8_t frctr2 = 0x0F;
    lcd_cmd_data(0xC6, &frctr2, 1);
    const uint8_t pwctrl[] = {0xa4, 0xa1};
    lcd_cmd_data(0xD0, pwctrl, sizeof(pwctrl));
    const uint8_t pgamma[] = {0xD0, 0x08, 0x11, 0x08, 0x0C, 0x15, 0x39,
                              0x33, 0x50, 0x36, 0x13, 0x14, 0x29, 0x2D};
    lcd_cmd_data(0xE0, pgamma, sizeof(pgamma));
    const uint8_t ngamma[] = {0xD0, 0x08, 0x10, 0x08, 0x06, 0x06, 0x39,
                              0x44, 0x51, 0x0B, 0x16, 0x14, 0x2F, 0x31};
    lcd_cmd_data(0xE1, ngamma, sizeof(ngamma));

    lcd_cmd(0x21); /* INVON, required by this panel */
    lcd_cmd(0x29); /* DISPON */
    delay_ms(20);

    gpio_set_level(PIN_BL, 0); /* active-low backlight on */
}

void holo_display_set_window(int x, int y, int w, int h) {
    if (w <= 0 || h <= 0) return;
    int x1 = x + w - 1, y1 = y + h - 1;
    const uint8_t caset[] = {x >> 8, x & 0xff, x1 >> 8, x1 & 0xff};
    const uint8_t raset[] = {y >> 8, y & 0xff, y1 >> 8, y1 & 0xff};
    lcd_cmd_data(0x2A, caset, 4);
    lcd_cmd_data(0x2B, raset, 4);
    lcd_cmd(0x2C); /* RAMWR */
}

void holo_display_write(const void *data, size_t bytes) { lcd_data(data, bytes); }

void holo_display_write_pixels(const uint16_t *px, size_t count) {
    gpio_set_level(PIN_DC, 1);
    while (count) {
        size_t n = count > sizeof(s_dma) / 2 ? sizeof(s_dma) / 2 : count;
        for (size_t i = 0; i < n; i++) {
            uint16_t c = px[i];
            s_dma[2 * i] = c >> 8;
            s_dma[2 * i + 1] = c & 0xff;
        }
        spi_transaction_t t = {0};
        t.length = n * 16;
        t.tx_buffer = s_dma;
        spi_device_polling_transmit(s_spi, &t);
        px += n;
        count -= n;
    }
}
