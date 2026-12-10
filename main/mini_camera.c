
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <dirent.h>
#include <sys/stat.h>
#include <errno.h>

#include "esp_camera.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "jpeg_decoder.h"

#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"

#include "esp_vfs_fat.h"
#include "sdmmc_cmd.h"
#include "driver/sdmmc_host.h"
#include "driver/gpio.h"
#include "driver/spi_master.h"

#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"


// ==================================================
// CONFIGURATION
// ==================================================

#define SD_PATH "/sdcard"

#define LCD_WIDTH 240
#define LCD_HEIGHT 240
#define STRIP_HEIGHT 60

#define LCD_SCLK 21
#define LCD_MOSI 47
#define LCD_DC   43
#define LCD_CS   44
#define LCD_BL   48

#define LCD_BL_ON 0

#define MAX_PHOTO_SIZE (1024 * 1024)

static const char *TAG = "MINI_CAMERA";


// ==================================================
// GLOBAL VARIABLES
// ==================================================

static esp_lcd_panel_handle_t lcd;
static SemaphoreHandle_t lcd_done;

static uint16_t *decoded;
static uint16_t *lcd_buffer;

static bool sd_ready = false;
static bool gallery_mode = false;

static int photo_number = 1;
static int current_photo = 0;


// ==================================================
// BUTTON VARIABLES
// ==================================================

typedef enum {
    KEY_NONE,
    KEY_MENU,
    KEY_PLAY,
    KEY_DOWN,
    KEY_UP
} camera_key_t;

static adc_oneshot_unit_handle_t button_adc;
static adc_cali_handle_t button_cali;

static QueueHandle_t button_queue;


// ==================================================
// 1. CAMERA INITIALIZATION
// ==================================================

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

        .pixel_format = PIXFORMAT_JPEG,
        .frame_size = FRAMESIZE_VGA,

        .jpeg_quality = 12,
        .fb_count = 2,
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


// ==================================================
// 2. LCD INITIALIZATION
// ==================================================

static bool lcd_transfer_done(
    esp_lcd_panel_io_handle_t io,
    esp_lcd_panel_io_event_data_t *event,
    void *user_ctx)
{
    BaseType_t task_woken = pdFALSE;

    xSemaphoreGiveFromISR(lcd_done, &task_woken);

    return task_woken == pdTRUE;
}


static void init_lcd(void)
{
    lcd_done = xSemaphoreCreateBinary();

    ESP_ERROR_CHECK(
        lcd_done ? ESP_OK : ESP_ERR_NO_MEM
    );

    spi_bus_config_t bus_config = {
        .sclk_io_num = LCD_SCLK,
        .mosi_io_num = LCD_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,

        .max_transfer_sz =
            LCD_WIDTH * STRIP_HEIGHT * 2
    };

    ESP_ERROR_CHECK(
        spi_bus_initialize(
            SPI3_HOST,
            &bus_config,
            SPI_DMA_CH_AUTO
        )
    );

    esp_lcd_panel_io_handle_t io;

    esp_lcd_panel_io_spi_config_t io_config = {
        .dc_gpio_num = LCD_DC,
        .cs_gpio_num = LCD_CS,

        .pclk_hz = 40 * 1000 * 1000,

        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,

        .spi_mode = 0,
        .trans_queue_depth = 1,

        .on_color_trans_done = lcd_transfer_done
    };

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_io_spi(
            (esp_lcd_spi_bus_handle_t)SPI3_HOST,
            &io_config,
            &io
        )
    );

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = -1,

        .rgb_ele_order =
            LCD_RGB_ELEMENT_ORDER_RGB,

        .data_endian =
            LCD_RGB_DATA_ENDIAN_BIG,

        .bits_per_pixel = 16
    };

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_st7789(
            io,
            &panel_config,
            &lcd
        )
    );

    ESP_ERROR_CHECK(esp_lcd_panel_reset(lcd));
    ESP_ERROR_CHECK(esp_lcd_panel_init(lcd));

    ESP_ERROR_CHECK(
        esp_lcd_panel_invert_color(lcd, true)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_swap_xy(lcd, false)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_mirror(lcd, false, false)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_disp_on_off(lcd, true)
    );

    // Turn on LCD backlight
    ESP_ERROR_CHECK(
        gpio_set_direction(LCD_BL, GPIO_MODE_OUTPUT)
    );

    ESP_ERROR_CHECK(
        gpio_set_level(LCD_BL, LCD_BL_ON)
    );

    // JPEG decoding buffer in external RAM
    decoded = heap_caps_malloc(
        320 * 240 * sizeof(uint16_t),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    // DMA-compatible LCD transfer buffer
    lcd_buffer = heap_caps_malloc(
        LCD_WIDTH * STRIP_HEIGHT * sizeof(uint16_t),
        MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL
    );

    ESP_ERROR_CHECK(
        decoded && lcd_buffer
        ? ESP_OK : ESP_ERR_NO_MEM
    );

    ESP_LOGI(TAG, "LCD initialized");
}


// ==================================================
// 3. SD CARD INITIALIZATION
// ==================================================

static void init_sdcard(void)
{
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();

    sdmmc_slot_config_t slot =
        SDMMC_SLOT_CONFIG_DEFAULT();

    slot.width = 1;

    slot.clk = GPIO_NUM_39;
    slot.cmd = GPIO_NUM_38;
    slot.d0  = GPIO_NUM_40;

    esp_vfs_fat_sdmmc_mount_config_t config = {
        .format_if_mount_failed = false,
        .max_files = 5,
        .allocation_unit_size = 16 * 1024
    };

    sdmmc_card_t *card;

    esp_err_t err = esp_vfs_fat_sdmmc_mount(
        SD_PATH,
        &host,
        &slot,
        &config,
        &card
    );

    sd_ready = (err == ESP_OK);

    if (sd_ready) {

        ESP_LOGI(TAG, "SD card mounted");

    } else {

        ESP_LOGW(
            TAG,
            "SD card unavailable: %s",
            esp_err_to_name(err)
        );

        ESP_LOGW(TAG, "Live preview only");
    }
}


// ==================================================
// 4. BUTTON CONTROLLER
// ==================================================

static camera_key_t read_button(void)
{
    int raw;
    int mv;

    if (adc_oneshot_read(
            button_adc,
            ADC_CHANNEL_0,
            &raw
        ) != ESP_OK) {

        return KEY_NONE;
    }

    if (adc_cali_raw_to_voltage(
            button_cali,
            raw,
            &mv
        ) != ESP_OK) {

        return KEY_NONE;
    }

    // Identify button using calibrated voltage

    if (abs(mv - 2410) < 150) {
        return KEY_MENU;
    }

    if (abs(mv - 1980) < 150) {
        return KEY_PLAY;
    }

    if (abs(mv - 820) < 150) {
        return KEY_DOWN;
    }

    if (abs(mv - 380) < 150) {
        return KEY_UP;
    }

    return KEY_NONE;
}


static void button_task(void *arg)
{
    camera_key_t previous = KEY_NONE;
    camera_key_t stable = KEY_NONE;

    int samples = 0;

    while (true) {

        camera_key_t key = read_button();

        if (key == previous) {

            if (samples < 3) {
                samples++;
            }

        } else {

            samples = 0;
            previous = key;
        }

        // Debounce physical buttons
        if (samples >= 2 && key != stable) {

            stable = key;

            if (key != KEY_NONE) {

                ESP_LOGI(
                    TAG,
                    "Button pressed: %d",
                    (int)key
                );

                xQueueSend(button_queue, &key, 0);
            }
        }

        vTaskDelay(1);
    }
}


static void init_buttons(void)
{
    adc_oneshot_unit_init_cfg_t unit_config = {
        .unit_id = ADC_UNIT_1
    };

    ESP_ERROR_CHECK(
        adc_oneshot_new_unit(
            &unit_config,
            &button_adc
        )
    );

    adc_oneshot_chan_cfg_t channel_config = {
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };

    ESP_ERROR_CHECK(
        adc_oneshot_config_channel(
            button_adc,
            ADC_CHANNEL_0,
            &channel_config
        )
    );

    adc_cali_curve_fitting_config_t cali_config = {
        .unit_id = ADC_UNIT_1,
        .chan = ADC_CHANNEL_0,
        .atten = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_DEFAULT
    };

    ESP_ERROR_CHECK(
        adc_cali_create_scheme_curve_fitting(
            &cali_config,
            &button_cali
        )
    );

    button_queue = xQueueCreate(
        8,
        sizeof(camera_key_t)
    );

    ESP_ERROR_CHECK(
        button_queue ? ESP_OK : ESP_ERR_NO_MEM
    );

    BaseType_t result = xTaskCreate(
        button_task,
        "CameraButtons",
        4096,
        NULL,
        3,
        NULL
    );

    ESP_ERROR_CHECK(
        result == pdPASS
        ? ESP_OK : ESP_ERR_NO_MEM
    );

    ESP_LOGI(TAG, "Buttons initialized");
}


// ==================================================
// 5. DISPLAY JPEG IMAGE
// ==================================================

static bool show_image(
    uint8_t *jpeg_data,
    size_t jpeg_size)
{
    // Decode VGA JPEG to 320x240 RGB565

    esp_jpeg_image_cfg_t config = {
        .indata = jpeg_data,
        .indata_size = jpeg_size,

        .outbuf = (uint8_t *)decoded,
        .outbuf_size = 320 * 240 * 2,

        .out_format = JPEG_IMAGE_FORMAT_RGB565,
        .out_scale = JPEG_IMAGE_SCALE_1_2,

        .flags = {
            .swap_color_bytes = 1
        }
    };

    esp_jpeg_image_output_t output = {0};

    if (esp_jpeg_get_image_info(
            &config, &output) != ESP_OK ||
        output.width != 640 ||
        output.height != 480) {

        ESP_LOGE(TAG, "Unsupported JPEG dimensions: %d x %d",
                (int)output.width, (int)output.height);

        return false;
    }

    esp_err_t err = esp_jpeg_decode(
        &config,
        &output
    );

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "JPEG decoding failed: %s",
            esp_err_to_name(err)
        );

        return false;
    }

    // Resize to 240x180 and preserve aspect ratio.
    // Black borders occupy the top and bottom.

    for (
        int top = 0;
        top < LCD_HEIGHT;
        top += STRIP_HEIGHT
    ) {

        memset(
            lcd_buffer,
            0,
            LCD_WIDTH * STRIP_HEIGHT * 2
        );

        for (
            int row = 0;
            row < STRIP_HEIGHT;
            row++
        ) {

            int y = top + row;

            if (y < 30 || y >= 210) {
                continue;
            }

            int src_y = (y - 30) * 240 / 180;

            for (int x = 0; x < 240; x++) {

                int src_x = x * 320 / 240;

                lcd_buffer[row * 240 + x] =
                    decoded[src_y * 320 + src_x];
            }
        }

        ESP_ERROR_CHECK(
            esp_lcd_panel_draw_bitmap(
                lcd,
                0,
                top,
                LCD_WIDTH,
                top + STRIP_HEIGHT,
                lcd_buffer
            )
        );

        // Wait until LCD transfer is completed
        // before modifying the DMA buffer.

        xSemaphoreTake(
            lcd_done,
            portMAX_DELAY
        );
    }

    return true;
}


// ==================================================
// 6. FIND SAVED PHOTOS
// ==================================================

static int find_photo(int current, int direction)
{
    DIR *dir = opendir(SD_PATH);

    if (dir == NULL) {
        return 0;
    }

    struct dirent *entry;

    int first = 0;
    int last = 0;
    int next = 0;
    int previous = 0;

    while ((entry = readdir(dir)) != NULL) {

        const char *name = entry->d_name;

        // Accept IMG00001.JPG style filenames

        if (
            strlen(name) != 12 ||
            strncasecmp(name, "IMG", 3) != 0 ||
            strcasecmp(name + 8, ".JPG") != 0
        ) {
            continue;
        }

        bool valid = true;

        for (int i = 3; i < 8; i++) {
            if (name[i] < '0' || name[i] > '9') {
                valid = false;
                break;
            }
        }

        if (!valid) {
            continue;
        }

        char *end;

        long number = strtol(
            name + 3,
            &end,
            10
        );

        if (
            end != name + 8 ||
            number <= 0 ||
            number > 99999
        ) {
            continue;
        }

        int id = (int)number;

        if (first == 0 || id < first) {
            first = id;
        }

        if (id > last) {
            last = id;
        }

        if (
            id > current &&
            (next == 0 || id < next)
        ) {
            next = id;
        }

        if (
            id < current &&
            id > previous
        ) {
            previous = id;
        }
    }

    closedir(dir);

    // Newest photograph
    if (direction == 0) {
        return last;
    }

    // Next photograph, with wraparound
    if (direction > 0) {
        return next ? next : first;
    }

    // Previous photograph, with wraparound
    return previous ? previous : last;
}


// ==================================================
// 7. SAVE PHOTOGRAPH
// ==================================================

static bool save_photo(camera_fb_t *frame)
{
    if (!sd_ready) {

        ESP_LOGW(TAG, "No SD card");

        return false;
    }

    char filename[64];
    struct stat info;

    // Find an unused filename

    while (true) {

        if (photo_number > 99999) {

            ESP_LOGE(TAG, "Photo number limit reached");

            return false;
        }

        snprintf(
            filename,
            sizeof(filename),
            SD_PATH "/IMG%05d.JPG",
            photo_number++
        );

        if (stat(filename, &info) != 0) {

            if (errno == ENOENT) {
                break;
            }

            ESP_LOGE(TAG, "File access failed");

            return false;
        }
    }

    FILE *file = fopen(filename, "wb");

    if (file == NULL) {

        ESP_LOGE(TAG, "Cannot create JPEG file");

        return false;
    }

    size_t written = fwrite(
        frame->buf,
        1,
        frame->len,
        file
    );

    int result = fclose(file);

    if (
        written == frame->len &&
        result == 0
    ) {

        ESP_LOGI(
            TAG,
            "Photo saved: %s",
            filename
        );

        ESP_LOGI(
            TAG,
            "Photo size: %zu bytes",
            written
        );

        return true;
    }

    // Remove incomplete photograph
    remove(filename);

    ESP_LOGE(TAG, "Photo saving failed");

    return false;
}


// ==================================================
// 8. LOAD AND DISPLAY SAVED PHOTOGRAPH
// ==================================================

static bool display_saved_photo(int number)
{
    char filename[64];

    snprintf(
        filename,
        sizeof(filename),
        SD_PATH "/IMG%05d.JPG",
        number
    );

    FILE *file = fopen(filename, "rb");

    if (file == NULL) {

        ESP_LOGE(
            TAG,
            "Cannot open %s",
            filename
        );

        return false;
    }

    // Determine JPEG file size

    if (fseek(file, 0, SEEK_END) != 0) {

        fclose(file);

        return false;
    }

    long size = ftell(file);

    rewind(file);

    if (
        size <= 0 ||
        size > MAX_PHOTO_SIZE
    ) {

        fclose(file);

        ESP_LOGE(TAG, "Invalid JPEG file size");

        return false;
    }

    // Allocate memory for JPEG data

    uint8_t *jpeg_data = heap_caps_malloc(
        (size_t)size,
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
    );

    if (jpeg_data == NULL) {

        fclose(file);

        ESP_LOGE(TAG, "Not enough memory");

        return false;
    }

    size_t bytes_read = fread(
        jpeg_data,
        1,
        (size_t)size,
        file
    );

    fclose(file);

    if (bytes_read != (size_t)size) {

        free(jpeg_data);

        return false;
    }

    // Display saved image on the LCD

    bool success = show_image(
        jpeg_data,
        (size_t)size
    );

    free(jpeg_data);

    if (success) {

        ESP_LOGI(
            TAG,
            "Viewing photo: %s",
            filename
        );
    }

    return success;
}


// ==================================================
// 9. GALLERY MODE
// ==================================================

static void open_gallery(void)
{
    if (!sd_ready) {

        ESP_LOGW(TAG, "No SD card available");

        return;
    }

    int newest = find_photo(0, 0);

    if (newest == 0) {

        ESP_LOGW(TAG, "Gallery is empty");

        return;
    }

    if (display_saved_photo(newest)) {

        gallery_mode = true;
        current_photo = newest;

        ESP_LOGI(TAG, "Gallery mode");
    }
}


static void browse_gallery(int direction)
{
    int number = find_photo(
        current_photo,
        direction
    );

    if (number != 0) {

        if (display_saved_photo(number)) {

            current_photo = number;
        }
    }
}

static void turn_off_led(void)
{
    gpio_config_t led_config = {
        .pin_bit_mask = (1ULL << GPIO_NUM_3),
        .mode = GPIO_MODE_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };

    ESP_ERROR_CHECK(gpio_config(&led_config));
    ESP_ERROR_CHECK(gpio_set_level(GPIO_NUM_3, 0));
}
// ==================================================
// 10. MAIN APPLICATION
// ==================================================

void app_main(void)
{
    turn_off_led();
    init_camera();

    init_lcd();

    init_sdcard();

    init_buttons();

    // Continue numbering after existing photos

    if (sd_ready) {

        photo_number = find_photo(0, 0) + 1;
    }

    ESP_LOGI(TAG, "==========================");
    ESP_LOGI(TAG, " MINI CAMERA READY");
    ESP_LOGI(TAG, "==========================");
    ESP_LOGI(TAG, "PLAY: Take photograph");
    ESP_LOGI(TAG, "MENU: Open/close gallery");
    ESP_LOGI(TAG, "UP: Next photograph");
    ESP_LOGI(TAG, "DOWN: Previous photograph");
    ESP_LOGI(TAG, "==========================");

    while (true) {

        camera_key_t key = KEY_NONE;

        // Read button events

        xQueueReceive(
            button_queue,
            &key,
            gallery_mode
                ? pdMS_TO_TICKS(100)
                : 0
        );

        // ==========================================
        // SWITCH BETWEEN CAMERA AND GALLERY
        // ==========================================

        if (key == KEY_MENU) {

            if (gallery_mode) {

                gallery_mode = false;

                ESP_LOGI(TAG, "Camera mode");

            } else {

                open_gallery();
            }

            continue;
        }

        // ==========================================
        // GALLERY MODE
        // ==========================================

        if (gallery_mode) {

            if (key == KEY_UP) {

                browse_gallery(1);
            }

            if (key == KEY_DOWN) {

                browse_gallery(-1);
            }

            continue;
        }

        // ==========================================
        // CAMERA MODE
        // ==========================================

        camera_fb_t *frame = esp_camera_fb_get();

        if (frame == NULL) {

            ESP_LOGE(TAG, "Camera capture failed");

            vTaskDelay(pdMS_TO_TICKS(50));

            continue;
        }

        // Display live camera image

        bool preview_ok = show_image(
            frame->buf,
            frame->len
        );

        // PLAY button captures a photograph

        bool captured = false;

        if (key == KEY_PLAY && preview_ok) {

            ESP_LOGI(TAG, "Taking photograph...");

            captured = save_photo(frame);
        }

        // Return camera frame memory

        esp_camera_fb_return(frame);

        // Briefly freeze the captured image

        if (captured) {

            vTaskDelay(pdMS_TO_TICKS(1000));
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
