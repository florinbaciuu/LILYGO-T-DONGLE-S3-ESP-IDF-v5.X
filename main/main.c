#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_lcd_panel_interface.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "lvgl.h"

#include "board_pin_config.h"
#include "esp_lcd_st7735.h"
#include "filesystem.h"
#include "cli.h"

static const char* TAG = "TDONGLE_ST7735_LVGL";

// =========================
// Pini T-Dongle S3 Display
// =========================
#define PIN_TFT_CS   4
#define PIN_TFT_MOSI 3
#define PIN_TFT_SCLK 5
#define PIN_TFT_DC   2
#define PIN_TFT_RST  1
#define PIN_TFT_BL   38

#define LED_DI_PIN (40)
#define LED_CI_PIN (39)

static inline void apa102_delay(void) {
    __asm__ __volatile__("nop;nop;nop;nop;nop;");
}

static void apa102_send_bit(int data_pin, int clk_pin, int bit) {
    gpio_set_level((gpio_num_t) data_pin, bit);
    gpio_set_level((gpio_num_t) clk_pin, 1);
    apa102_delay();
    gpio_set_level((gpio_num_t) clk_pin, 0);
    apa102_delay();
}

static void apa102_send_byte(int data_pin, int clk_pin, uint8_t b) {
    for (int i = 7; i >= 0; i--) {
        apa102_send_bit(data_pin, clk_pin, (b >> i) & 1);
    }
}

static void apa102_start_frame(int data_pin, int clk_pin) {
    for (int i = 0; i < 4; i++)
        apa102_send_byte(data_pin, clk_pin, 0x00);
}

static void apa102_end_frame(int data_pin, int clk_pin) {
    for (int i = 0; i < 4; i++)
        apa102_send_byte(data_pin, clk_pin, 0xFF);
}

static void apa102_set_rgb(int data_pin, int clk_pin, uint8_t r, uint8_t g, uint8_t b, uint8_t brightness) {
    if (brightness > 31)
        brightness = 31;

    apa102_start_frame(data_pin, clk_pin);

    apa102_send_byte(data_pin, clk_pin, 0xE0 | brightness);
    apa102_send_byte(data_pin, clk_pin, b);
    apa102_send_byte(data_pin, clk_pin, g);
    apa102_send_byte(data_pin, clk_pin, r);

    apa102_end_frame(data_pin, clk_pin);
}

static void status_led_init(void) {
    gpio_config_t io = {};
    io.mode          = GPIO_MODE_OUTPUT;
    io.pin_bit_mask  = (1ULL << LED_DI_PIN) | (1ULL << LED_CI_PIN);
    io.pull_up_en    = GPIO_PULLUP_DISABLE;
    io.pull_down_en  = GPIO_PULLDOWN_DISABLE;
    io.intr_type     = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&io));

    gpio_set_level((gpio_num_t) LED_CI_PIN, 0);
    gpio_set_level((gpio_num_t) LED_DI_PIN, 0);
}

static void status_led_boot_blink(void) {
    apa102_set_rgb(LED_DI_PIN, LED_CI_PIN, 255, 0, 0, 32);
    vTaskDelay(pdMS_TO_TICKS(300));
    apa102_set_rgb(LED_DI_PIN, LED_CI_PIN, 0, 0, 0, 0);
    vTaskDelay(pdMS_TO_TICKS(80));

    apa102_set_rgb(LED_DI_PIN, LED_CI_PIN, 0, 255, 0, 31);
    vTaskDelay(pdMS_TO_TICKS(300));
    apa102_set_rgb(LED_DI_PIN, LED_CI_PIN, 0, 0, 0, 0);
    vTaskDelay(pdMS_TO_TICKS(80));

    apa102_set_rgb(LED_DI_PIN, LED_CI_PIN, 0, 0, 255, 31);
    vTaskDelay(pdMS_TO_TICKS(600));
    apa102_set_rgb(LED_DI_PIN, LED_CI_PIN, 0, 0, 0, 0);
}

// =========================
// Rezolutie (T-Dongle S3 Display)
// =========================
#define DISP_HOR_RES 160
#define DISP_VER_RES 80

// partial buffer
#define BUF_LINES 20

// =========================
// LVGL
// =========================
static lv_display_t*     s_disp       = NULL;
static SemaphoreHandle_t s_lvgl_mutex = NULL;

// Buffer LVGL (RGB565)
static uint8_t s_buf1[DISP_HOR_RES * BUF_LINES * 2];
static uint8_t s_buf2[DISP_HOR_RES * BUF_LINES * 2];

// =========================
// ESP_LCD handles
// =========================
static esp_lcd_panel_handle_t s_panel = NULL;

// -------------------------------------------------------
// Backlight ON/OFF
// -------------------------------------------------------
static void backlight_init_on(void) {
    gpio_config_t io = {0};
    io.mode          = GPIO_MODE_OUTPUT;
    io.pin_bit_mask  = (1ULL << PIN_TFT_BL);
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(PIN_TFT_BL, 0);  // la tine BL pare active-low (0 = ON)
}

// -------------------------------------------------------
// LVGL flush -> esp_lcd_panel_draw_bitmap
// -------------------------------------------------------
static void lvgl_flush_cb(lv_display_t* disp, const lv_area_t* area, uint8_t* px_map) {
    int32_t x1 = area->x1;
    int32_t y1 = area->y1;
    int32_t x2 = area->x2;
    int32_t y2 = area->y2;
    esp_lcd_panel_draw_bitmap(s_panel, x1, y1, x2 + 1, y2 + 1, px_map);
    lv_display_flush_ready(disp);
}

// -------------------------------------------------------
// LVGL tick/task
// -------------------------------------------------------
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

// -------------------------------------------------------
// UI simplu
// -------------------------------------------------------
static lv_obj_t*   s_label_heap      = NULL;
static lv_obj_t*   s_bar_heap        = NULL;
static lv_timer_t* s_heap_timer      = NULL;
static size_t      s_heap_total_boot = 0;

static void heap_timer_cb(lv_timer_t* t) {
    (void) t;

    size_t total_heap = heap_caps_get_total_size(MALLOC_CAP_8BIT);
    size_t free_heap  = heap_caps_get_free_size(MALLOC_CAP_8BIT);
    size_t min_heap   = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);

    int pct           = 0;
    if (total_heap > 0) {
        pct = (int) ((free_heap * 100) / total_heap);
        if (pct < 0)
            pct = 0;
        if (pct > 100)
            pct = 100;
    }

    if (s_bar_heap)
        lv_bar_set_value(s_bar_heap, pct, LV_ANIM_OFF);

    if (s_label_heap) {
        size_t used_heap = total_heap - free_heap;

        char buf[200];
        snprintf(buf, sizeof(buf), "HEAP: %u / %u KB\nUSED: %u KB\nMIN:  %u KB\nFREE: %d%%", (unsigned) (free_heap / 1024), (unsigned) (total_heap / 1024), (unsigned) (used_heap / 1024), (unsigned) (min_heap / 1024), pct);

        lv_label_set_text(s_label_heap, buf);
    }

    // optional: culoare dinamica
    lv_color_t c = lv_color_hex(0x00FF66);  // verde
    if (pct < 50)
        c = lv_color_hex(0xFFCC00);  // galben
    if (pct < 30)
        c = lv_color_hex(0xFF0033);  // rosu
    if (s_bar_heap)
        lv_obj_set_style_bg_color(s_bar_heap, c, LV_PART_INDICATOR);
}

static void ui_create(void) {
    lv_obj_t* scr = lv_screen_active();

    // fundal
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101018), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    // progress bar heap
    s_bar_heap = lv_bar_create(scr);
    lv_obj_set_size(s_bar_heap, 150, 12);
    lv_obj_align(s_bar_heap, LV_ALIGN_TOP_MID, 0, 2);
    lv_bar_set_range(s_bar_heap, 0, 100);
    lv_bar_set_value(s_bar_heap, 100, LV_ANIM_OFF);

    // stil bar
    lv_obj_set_style_bg_color(s_bar_heap, lv_color_hex(0x2A2A35), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(s_bar_heap, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_radius(s_bar_heap, 6, LV_PART_MAIN);

    lv_obj_set_style_bg_color(s_bar_heap, lv_color_hex(0x00FF66), LV_PART_INDICATOR);
    lv_obj_set_style_bg_opa(s_bar_heap, LV_OPA_COVER, LV_PART_INDICATOR);
    lv_obj_set_style_radius(s_bar_heap, 6, LV_PART_INDICATOR);

    // label info
    s_label_heap = lv_label_create(scr);
    lv_obj_set_style_text_color(s_label_heap, lv_color_hex(0xFFFFFF), 0);
    lv_obj_set_style_text_font(s_label_heap, &lv_font_montserrat_8, 0);
    lv_label_set_text(s_label_heap, "HEAP...");
    lv_obj_align(s_label_heap, LV_ALIGN_TOP_LEFT, 6, 18);

    // timer refresh la 500ms
    s_heap_timer = lv_timer_create(heap_timer_cb, 500, NULL);
    heap_timer_cb(NULL);  // update imediat
}

// -------------------------------------------------------
// Init esp_lcd SPI + panel ST7735
// -------------------------------------------------------
static void lcd_init_esp_lcd(void) {
    backlight_init_on();

    // 1) bus SPI
    spi_bus_config_t buscfg = {
        .mosi_io_num     = PIN_TFT_MOSI,
        .miso_io_num     = -1,
        .sclk_io_num     = PIN_TFT_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = DISP_HOR_RES * BUF_LINES * 2 + 8,
    };

    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    // 2) IO handle pentru LCD (SPI + DC)
    esp_lcd_panel_io_handle_t io_handle     = NULL;

    esp_lcd_panel_io_spi_config_t io_config = {
        .dc_gpio_num         = PIN_TFT_DC,
        .cs_gpio_num         = PIN_TFT_CS,
        .pclk_hz             = 40 * 1000 * 1000,
        .lcd_cmd_bits        = 8,
        .lcd_param_bits      = 8,
        .spi_mode            = 0,
        .trans_queue_depth   = 10,
        .on_color_trans_done = NULL,
        .user_ctx            = NULL,
        .flags               = {
                          .dc_low_on_data = 0,
                          .lsb_first      = 0,
        },
    };

    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t) SPI2_HOST, &io_config, &io_handle));

    // 3) panel config
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = PIN_TFT_RST,
        .color_space    = ESP_LCD_COLOR_SPACE_RGB,  // important pt ST7735
        .bits_per_pixel = 16,
    };

    ESP_ERROR_CHECK(esp_lcd_new_panel_st7735(io_handle, &panel_config, &s_panel));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(s_panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(s_panel));

    // offset-ul tau (din testele anterioare)
    ESP_ERROR_CHECK(esp_lcd_panel_set_gap(s_panel, 1, 26));

    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(s_panel, true));

    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(s_panel, true));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(s_panel, true, false));

    ESP_LOGI(TAG, "ST7735 init done");
}

// -------------------------------------------------------
// app_main
// -------------------------------------------------------
void app_main(void) {
    esp_log_level_set("*", ESP_LOG_INFO);

    status_led_init();
    status_led_boot_blink();

    gpio_config_t io = {};
    io.mode          = GPIO_MODE_OUTPUT;
    io.pin_bit_mask  = (1ULL << LED_DI_PIN) | (1ULL << LED_CI_PIN);
    gpio_config(&io);
    gpio_set_level((gpio_num_t) LED_DI_PIN, 0);
    gpio_set_level((gpio_num_t) LED_CI_PIN, 0);

    // ESP_LOGI(TAG, "Init LCD (esp_lcd + st7735 driver)...");
    lcd_init_esp_lcd();

    // ESP_LOGI(TAG, "Init LVGL...");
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

    init_filesystem_sys();
    Start_ESP32_CLI();

    xTaskCreate(lvgl_tick_task, "lv_tick", 2048, NULL, 10, NULL);
    xTaskCreate(lvgl_task, "lvgl", 4096, NULL, 8, NULL);

    // ESP_LOGI(TAG, "DONE.");
}
