#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "esp_camera.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"

#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define CAM_WIDTH          320
#define CAM_HEIGHT         240

#define LCD_WIDTH          240
#define LCD_HEIGHT         240
#define PREVIEW_Y_OFFSET   30   // 4:3 preview centered on 240x240 LCD
#define PREVIEW_HEIGHT     180
#define STRIP_HEIGHT       60
#define LCD_PCLK_HZ        (60 * 1000 * 1000)

#define LCD_SCLK           21
#define LCD_MOSI           47
#define LCD_DC             43
#define LCD_CS             44
#define LCD_BL             48
#define LCD_BL_ON          0    // active-low

#define BUTTON_ADC_UNIT    ADC_UNIT_1
#define BUTTON_ADC_CHANNEL ADC_CHANNEL_0
#define BUTTON_BOOT_GPIO   GPIO_NUM_0

static const char *TAG = "MINI_CAMERA";

static esp_lcd_panel_handle_t lcd;
static SemaphoreHandle_t lcd_done;
static uint16_t *lcd_buffers[2];
static uint16_t src_x_lut[LCD_WIDTH];
static uint16_t src_y_lut[PREVIEW_HEIGHT];

typedef enum {
    KEY_NONE = 0,
    KEY_MENU,
    KEY_PLAY,
    KEY_DOWN,
    KEY_UP,
    KEY_BOOT
} camera_key_t;

static adc_oneshot_unit_handle_t button_adc;
static adc_cali_handle_t button_cali;

// initialize camera sensor (320x240 RGB565 in PSRAM)
static void init_camera(void)
{
    camera_config_t config = {
        .pin_pwdn = -1,
        .pin_reset = -1,
        .pin_xclk = 15,
        .pin_sccb_sda = 4,
        .pin_sccb_scl = 5,
        .pin_d0 = 11,
        .pin_d1 = 9,
        .pin_d2 = 8,
        .pin_d3 = 10,
        .pin_d4 = 12,
        .pin_d5 = 18,
        .pin_d6 = 17,
        .pin_d7 = 16,
        .pin_vsync = 6,
        .pin_href = 7,
        .pin_pclk = 13,
        .xclk_freq_hz = 20000000,
        .ledc_timer = LEDC_TIMER_0,
        .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_RGB565,
        .frame_size = FRAMESIZE_QVGA,
        .fb_count = 3,
        .fb_location = CAMERA_FB_IN_PSRAM,
        .grab_mode = CAMERA_GRAB_LATEST
    };

    ESP_ERROR_CHECK(esp_camera_init(&config));

    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor != NULL) {
        sensor->set_vflip(sensor, 1);
    }

    ESP_LOGI(TAG, "Camera initialized");
}

// SPI DMA transfer done callback
static bool lcd_transfer_done(
    esp_lcd_panel_io_handle_t io,
    esp_lcd_panel_io_event_data_t *event,
    void *user_ctx)
{
    BaseType_t task_woken = pdFALSE;
    xSemaphoreGiveFromISR(lcd_done, &task_woken);
    return task_woken == pdTRUE;
}

// initialize SPI3, ST7789 LCD, backlight, DMA buffers and scaling LUTs
static void init_lcd(void)
{
    lcd_done = xSemaphoreCreateCounting(2, 0);
    ESP_ERROR_CHECK(lcd_done ? ESP_OK : ESP_ERR_NO_MEM);

    spi_bus_config_t bus_config = {
        .sclk_io_num = LCD_SCLK,
        .mosi_io_num = LCD_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LCD_WIDTH * STRIP_HEIGHT * sizeof(uint16_t)
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI3_HOST, &bus_config, SPI_DMA_CH_AUTO));

    esp_lcd_panel_io_handle_t io;
    esp_lcd_panel_io_spi_config_t io_config = {
        .dc_gpio_num = LCD_DC,
        .cs_gpio_num = LCD_CS,
        .pclk_hz = LCD_PCLK_HZ,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
        .spi_mode = 0,
        .trans_queue_depth = 2,
        .on_color_trans_done = lcd_transfer_done
    };
    ESP_ERROR_CHECK(
        esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)SPI3_HOST, &io_config, &io)
    );

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = -1,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .data_endian = LCD_RGB_DATA_ENDIAN_BIG, // matches camera RGB565 byte order
        .bits_per_pixel = 16
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io, &panel_config, &lcd));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(lcd));
    ESP_ERROR_CHECK(esp_lcd_panel_init(lcd));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(lcd, true));
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(lcd, false));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(lcd, false, false));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(lcd, true));

    ESP_ERROR_CHECK(gpio_set_direction(LCD_BL, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(LCD_BL, LCD_BL_ON));

    // Double-buffered DMA strip buffers
    size_t strip_bytes = LCD_WIDTH * STRIP_HEIGHT * sizeof(uint16_t);
    lcd_buffers[0] = heap_caps_malloc(strip_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    lcd_buffers[1] = heap_caps_malloc(strip_bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    ESP_ERROR_CHECK((lcd_buffers[0] && lcd_buffers[1]) ? ESP_OK : ESP_ERR_NO_MEM);

    // Precompute 320x240 -> 240x180 nearest-neighbor lookup tables
    for (int x = 0; x < LCD_WIDTH; x++) {
        src_x_lut[x] = (uint16_t)((x * CAM_WIDTH) / LCD_WIDTH);
    }
    for (int y = 0; y < PREVIEW_HEIGHT; y++) {
        src_y_lut[y] = (uint16_t)((y * CAM_HEIGHT) / PREVIEW_HEIGHT);
    }

    // Clear full screen once for top/bottom black borders
    memset(lcd_buffers[0], 0, strip_bytes);
    for (int top = 0; top < LCD_HEIGHT; top += STRIP_HEIGHT) {
        ESP_ERROR_CHECK(
            esp_lcd_panel_draw_bitmap(lcd, 0, top, LCD_WIDTH, top + STRIP_HEIGHT, lcd_buffers[0])
        );
        xSemaphoreTake(lcd_done, portMAX_DELAY);
    }

    ESP_LOGI(TAG, "LCD initialized");
}

// convert button enum to name
static const char *key_to_string(camera_key_t key)
{
    switch (key) {
        case KEY_MENU: return "MENU";
        case KEY_PLAY: return "PLAY";
        case KEY_DOWN: return "DOWN";
        case KEY_UP:   return "UP";
        case KEY_BOOT: return "BOOT";
        default:       return "NONE";
    }
}

// read BOOT GPIO and ADC button ladder
static camera_key_t read_button(int *out_mv)
{
    if (out_mv != NULL) {
        *out_mv = 0;
    }

    if (gpio_get_level(BUTTON_BOOT_GPIO) == 0) {
        return KEY_BOOT;
    }

    int raw = 0;
    int mv = 0;
    if (adc_oneshot_read(button_adc, BUTTON_ADC_CHANNEL, &raw) != ESP_OK) {
        return KEY_NONE;
    }
    if (adc_cali_raw_to_voltage(button_cali, raw, &mv) != ESP_OK) {
        return KEY_NONE;
    }

    if (out_mv != NULL) {
        *out_mv = mv;
    }

    // ESP32-S3-EYE resistor ladder voltages (mV)
    if (abs(mv - 2410) < 150) return KEY_MENU;
    if (abs(mv - 1980) < 150) return KEY_PLAY;
    if (abs(mv - 820)  < 150) return KEY_DOWN;
    if (abs(mv - 380)  < 150) return KEY_UP;

    return KEY_NONE;
}

// poll buttons with debounce and log press/release events
static void button_task(void *arg)
{
    camera_key_t previous = KEY_NONE;
    camera_key_t stable = KEY_NONE;
    int samples = 0;

    while (true) {
        int mv = 0;
        camera_key_t key = read_button(&mv);

        if (key == previous) {
            if (samples < 3) {
                samples++;
            }
        } else {
            samples = 0;
            previous = key;
        }

        if (samples >= 2 && key != stable) {
            camera_key_t old_stable = stable;
            stable = key;

            if (stable != KEY_NONE) {
                if (stable == KEY_BOOT) {
                    ESP_LOGI(TAG, "Button PRESSED: BOOT");
                } else {
                    ESP_LOGI(TAG, "Button PRESSED: %s (%d mV)", key_to_string(stable), mv);
                }
            } else if (old_stable != KEY_NONE) {
                ESP_LOGI(TAG, "Button RELEASED: %s", key_to_string(old_stable));
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// initialize GPIO 0 (BOOT), ADC1_CH0 buttons and start button task
static void init_buttons(void)
{
    gpio_config_t boot_cfg = {
        .pin_bit_mask = (1ULL << BUTTON_BOOT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    ESP_ERROR_CHECK(gpio_config(&boot_cfg));

    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = BUTTON_ADC_UNIT
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_config, &button_adc));

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(button_adc, BUTTON_ADC_CHANNEL, &channel_config));

    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = BUTTON_ADC_UNIT,
        .chan = BUTTON_ADC_CHANNEL,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };
    ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&cali_config, &button_cali));

    BaseType_t result = xTaskCreate(button_task, "ButtonTask", 4096, NULL, 3, NULL);
    ESP_ERROR_CHECK(result == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    ESP_LOGI(TAG, "Buttons initialized");
}

// downscale 320x240 RGB565 frame to 240x180 and send to LCD via DMA strips
static void display_rgb565_qvga(const uint16_t *src)
{
    int buf_idx = 0;
    int in_flight = 0;

    for (int py = 0; py < PREVIEW_HEIGHT; py += STRIP_HEIGHT) {
        if (in_flight == 2) {
            xSemaphoreTake(lcd_done, portMAX_DELAY);
            in_flight--;
        }

        uint16_t *dst_buf = lcd_buffers[buf_idx];

        for (int row = 0; row < STRIP_HEIGHT; row++) {
            const uint16_t *src_row = src + ((size_t)src_y_lut[py + row] * CAM_WIDTH);
            uint16_t *dst_row = dst_buf + ((size_t)row * LCD_WIDTH);

            for (int x = 0; x < LCD_WIDTH; x++) {
                dst_row[x] = src_row[src_x_lut[x]];
            }
        }

        int lcd_top = PREVIEW_Y_OFFSET + py;
        ESP_ERROR_CHECK(
            esp_lcd_panel_draw_bitmap(lcd, 0, lcd_top, LCD_WIDTH, lcd_top + STRIP_HEIGHT, dst_buf)
        );

        in_flight++;
        buf_idx ^= 1;
    }

    while (in_flight > 0) {
        xSemaphoreTake(lcd_done, portMAX_DELAY);
        in_flight--;
    }
}

// main entry point and live preview loop
void app_main(void)
{
    init_lcd();
    init_buttons();
    init_camera();

    ESP_LOGI(TAG, "Live preview started");

    while (true) {
        camera_fb_t *frame = esp_camera_fb_get();
        if (frame == NULL) {
            ESP_LOGE(TAG, "Camera capture failed");
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (frame->format == PIXFORMAT_RGB565 &&
            frame->width == CAM_WIDTH &&
            frame->height == CAM_HEIGHT) {
            display_rgb565_qvga((const uint16_t *)frame->buf);
        }

        esp_camera_fb_return(frame);
    }
}
