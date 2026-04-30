#include <stdio.h>
#include <string.h>

extern "C" {
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "esp_log.h"
#include "esp_timer.h"

#include "driver/spi_master.h"
#include "driver/gpio.h"

#include "lvgl.h"
}

static const char* TAG = "TDONGLE_LVGL";

// =========================
// T-Dongle S3 (Display) ST7735 pins (din schema ta)
// =========================
#define PIN_TFT_CS   4
#define PIN_TFT_MOSI 3
#define PIN_TFT_SCLK 5
#define PIN_TFT_DC   2
#define PIN_TFT_RST  1
#define PIN_TFT_BL   38

// =========================
// Display config
// =========================
#define DISP_HOR_RES 160
#define DISP_VER_RES 80

// partial buffer (lines)
#define BUF_LINES 40

static spi_device_handle_t s_spi  = NULL;
static lv_display_t*       s_disp = NULL;

static uint8_t s_buf1[DISP_HOR_RES * BUF_LINES * 2];
static uint8_t s_buf2[DISP_HOR_RES * BUF_LINES * 2];

static SemaphoreHandle_t s_lvgl_mutex;

// =======================================================
// SPI low-level
// =======================================================
static void lcd_send_cmd(uint8_t cmd) {
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));

    gpio_set_level((gpio_num_t) PIN_TFT_DC, 0);

    t.length    = 8;
    t.tx_buffer = &cmd;

    ESP_ERROR_CHECK(spi_device_transmit(s_spi, &t));
}

static void lcd_send_data(const void* data, int len) {
    if (len <= 0)
        return;

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));

    gpio_set_level((gpio_num_t) PIN_TFT_DC, 1);

    t.length    = len * 8;
    t.tx_buffer = data;

    ESP_ERROR_CHECK(spi_device_transmit(s_spi, &t));
}

static void lcd_reset(void) {
    gpio_set_level((gpio_num_t) PIN_TFT_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(50));
    gpio_set_level((gpio_num_t) PIN_TFT_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(120));
}

// =======================================================
// ST7735 init (minimal)
// =======================================================
static void lcd_init_st7735(void) {
    lcd_reset();

    lcd_send_cmd(0x01);  // SWRESET
    vTaskDelay(pdMS_TO_TICKS(150));

    lcd_send_cmd(0x11);  // SLPOUT
    vTaskDelay(pdMS_TO_TICKS(120));

    // Color mode: 16-bit (RGB565)
    uint8_t colmod = 0x05;
    lcd_send_cmd(0x3A);
    lcd_send_data(&colmod, 1);

    // MADCTL: rotatie / ordine RGB
    // Daca ecranul e negru sau culori ciudate, schimbam asta.

    uint8_t madctl = 0xA0;
    lcd_send_cmd(0x36);
    lcd_send_data(&madctl, 1);

    lcd_send_cmd(0x29);  // DISPON
    vTaskDelay(pdMS_TO_TICKS(20));
}

static void lcd_set_window(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2) {
    // Offset tipic ST7735 80x160 (mini)
    const uint16_t X_OFFSET = 1;
    const uint16_t Y_OFFSET = 26;

    x1 += X_OFFSET;
    x2 += X_OFFSET;
    y1 += Y_OFFSET;
    y2 += Y_OFFSET;

    uint8_t data[4];

    lcd_send_cmd(0x2A);  // CASET
    data[0] = (x1 >> 8) & 0xFF;
    data[1] = x1 & 0xFF;
    data[2] = (x2 >> 8) & 0xFF;
    data[3] = x2 & 0xFF;
    lcd_send_data(data, 4);

    lcd_send_cmd(0x2B);  // RASET
    data[0] = (y1 >> 8) & 0xFF;
    data[1] = y1 & 0xFF;
    data[2] = (y2 >> 8) & 0xFF;
    data[3] = y2 & 0xFF;
    lcd_send_data(data, 4);

    lcd_send_cmd(0x2C);  // RAMWR
}

static inline uint16_t rgb565_swap_rb(uint16_t c) {
    uint16_t r = (c >> 11) & 0x1F;
    uint16_t g = (c >> 5) & 0x3F;
    uint16_t b = (c >> 0) & 0x1F;
    return (b << 11) | (g << 5) | (r << 0);
}

static void lcd_fill_color(uint16_t color565) {
    lcd_set_window(0, 0, DISP_HOR_RES - 1, DISP_VER_RES - 1);
    uint16_t c = rgb565_swap_rb(color565);
    uint8_t line[DISP_HOR_RES * 2];
    for (int i = 0; i < DISP_HOR_RES; i++) {
        line[i * 2 + 0] = (c >> 0) & 0xFF;  // LO
        line[i * 2 + 1] = (c >> 8) & 0xFF;  // HI
    }
    for (int y = 0; y < DISP_VER_RES; y++) {
        lcd_send_data(line, sizeof(line));
    }
}

// =======================================================
// LVGL flush callback
// =======================================================
static void lvgl_flush_cb(lv_display_t* disp, const lv_area_t* area, uint8_t* px_map) {
    int32_t x1 = area->x1;
    int32_t y1 = area->y1;
    int32_t x2 = area->x2;
    int32_t y2 = area->y2;

    // Unele ST7735 au offset intern (depinde de modul)
    // Daca imaginea e mutata/taiata, modificam aici.
    const int32_t x_offset = 0;
    const int32_t y_offset = 0;

    x1 += x_offset;
    x2 += x_offset;
    y1 += y_offset;
    y2 += y_offset;

    lcd_set_window((uint16_t) x1, (uint16_t) y1, (uint16_t) x2, (uint16_t) y2);

    int32_t w   = (x2 - x1 + 1);
    int32_t h   = (y2 - y1 + 1);
    int32_t len = w * h * 2;  // RGB565

    lcd_send_data(px_map, len);

    lv_display_flush_ready(disp);
}

// =======================================================
// LVGL tasks
// =======================================================
static void lvgl_tick_task(void* arg) {
    (void) arg;
    while (1) {
        lv_tick_inc(1);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

static void lvgl_task(void* arg) {
    (void) arg;
    while (1) {
        if (xSemaphoreTakeRecursive(s_lvgl_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            lv_timer_handler();
            xSemaphoreGiveRecursive(s_lvgl_mutex);
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

// =======================================================
// UI
// =======================================================
static void ui_create(void) {
    lv_obj_t* label = lv_label_create(lv_screen_active());
    lv_label_set_text(label, "LVGL OK\nT-Dongle S3");
    lv_obj_center(label);

    lv_obj_set_style_text_font(label, &lv_font_montserrat_14, 0);
}

// =======================================================
// Init SPI + GPIO (C++ safe, fara warnings)
// =======================================================
static void lcd_spi_init(void) {
    // GPIO outputs
    gpio_config_t io;
    memset(&io, 0, sizeof(io));

    io.pin_bit_mask = (1ULL << PIN_TFT_DC) | (1ULL << PIN_TFT_RST) | (1ULL << PIN_TFT_BL);

    io.mode         = GPIO_MODE_OUTPUT;
    io.pull_up_en   = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type    = GPIO_INTR_DISABLE;

    ESP_ERROR_CHECK(gpio_config(&io));

    // Backlight ON
    gpio_set_level((gpio_num_t) PIN_TFT_BL, 0);

    // SPI bus config
    spi_bus_config_t buscfg;
    memset(&buscfg, 0, sizeof(buscfg));

    buscfg.mosi_io_num   = PIN_TFT_MOSI;
    buscfg.miso_io_num   = -1;
    buscfg.sclk_io_num   = PIN_TFT_SCLK;
    buscfg.quadwp_io_num = -1;
    buscfg.quadhd_io_num = -1;

    // campuri noi in IDF -> setate safe
    buscfg.data4_io_num    = -1;
    buscfg.data5_io_num    = -1;
    buscfg.data6_io_num    = -1;
    buscfg.data7_io_num    = -1;

    buscfg.max_transfer_sz = DISP_HOR_RES * BUF_LINES * 2 + 8;
    buscfg.intr_flags      = 0;

    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    // SPI device config
    spi_device_interface_config_t devcfg;
    memset(&devcfg, 0, sizeof(devcfg));

    devcfg.clock_speed_hz = 40 * 1000 * 1000;
    devcfg.mode           = 0;
    devcfg.spics_io_num   = PIN_TFT_CS;
    devcfg.queue_size     = 1;

    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &s_spi));
}

// =======================================================
// app_main
// =======================================================
extern "C" void app_main(void) {
    esp_log_level_set("*", ESP_LOG_INFO);

    ESP_LOGI(TAG, "Init SPI...");
    lcd_spi_init();

    ESP_LOGI(TAG, "Init ST7735...");
    lcd_init_st7735();

    lcd_fill_color(0xF800);  // rosu
    vTaskDelay(pdMS_TO_TICKS(300));
    lcd_fill_color(0x07E0);  // verde
    vTaskDelay(pdMS_TO_TICKS(300));
    lcd_fill_color(0x001F);  // albastru
    vTaskDelay(pdMS_TO_TICKS(300));

    ESP_LOGI(TAG, "Init LVGL...");
    lv_init();

    s_lvgl_mutex = xSemaphoreCreateRecursiveMutex();

    s_disp       = lv_display_create(DISP_HOR_RES, DISP_VER_RES);
    lv_display_set_flush_cb(s_disp, lvgl_flush_cb);
    lv_display_set_color_format(s_disp, LV_COLOR_FORMAT_RGB565);

    lv_display_set_buffers(
        s_disp,
        s_buf1,
        s_buf2,
        sizeof(s_buf1),
        LV_DISPLAY_RENDER_MODE_PARTIAL);

    if (xSemaphoreTakeRecursive(s_lvgl_mutex, pdMS_TO_TICKS(1000)) == pdTRUE) {
        ui_create();
        xSemaphoreGiveRecursive(s_lvgl_mutex);
    }

    xTaskCreate(lvgl_tick_task, "lv_tick", 4096, NULL, 10, NULL);
    xTaskCreate(lvgl_task, "lvgl", 8192, NULL, 8, NULL);

    ESP_LOGI(TAG, "DONE. Daca tot e ok, vezi text pe ecran.");
}
