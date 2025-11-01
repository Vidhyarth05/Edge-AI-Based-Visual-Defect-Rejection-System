#include <Arduino.h>
#include "driver/spi_slave.h"
#include "esp_camera.h"
#include <string.h>

// --- Pin Definitions ---
#define GPIO_MOSI 13
#define GPIO_MISO 12
#define GPIO_SCLK 14
#define GPIO_CS   15

#define SLAVE_LED_PIN 33

// --- Camera Pin Definitions (ESP32-CAM AI-Thinker) ---
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// --- Protocol Definitions ---
#define CMD_SIZE 7
#define IMAGE_SIZE 2304  // 48x48 grayscale = 2304 bytes
#define TOTAL_SIZE (CMD_SIZE + IMAGE_SIZE)  // 2311 bytes total

const char CMD_CAPTURE[] = "CAPTURE";  // Command to trigger capture
const char CMD_GET_IMG[] = "GET IMG";  // Command to retrieve image

// DMA Buffers - MUST use DMA_ATTR for DMA-capable memory
DMA_ATTR uint8_t spi_tx_buffer[TOTAL_SIZE];
DMA_ATTR uint8_t spi_rx_buffer[TOTAL_SIZE];

// Image processing buffer
uint8_t grayscale_48x48[IMAGE_SIZE];
bool image_ready = false;

void init_camera() {
    camera_config_t config;
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sscb_sda = SIOD_GPIO_NUM;
    config.pin_sscb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.xclk_freq_hz = 20000000;
    config.pixel_format = PIXFORMAT_GRAYSCALE;
    config.frame_size = FRAMESIZE_96X96;  // Smaller for faster capture
    config.jpeg_quality = 12;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_LATEST;
    
    // Camera init
    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        Serial.printf("Camera init failed with error 0x%x\n", err);
        while(1) {
            digitalWrite(SLAVE_LED_PIN, !digitalRead(SLAVE_LED_PIN));
            delay(200);
        }
    }
    
    // Warm up camera - take dummy capture
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) {
        esp_camera_fb_return(fb);
    }
    
    Serial.println("Camera initialized and warmed up!");
}

void downsample_to_48x48(camera_fb_t *fb) {
    int src_width = fb->width;
    int src_height = fb->height;
    int dst_width = 48;
    int dst_height = 48;
    
    uint8_t *src = fb->buf;
    
    // Simple nearest-neighbor downsampling
    float x_ratio = (float)src_width / dst_width;
    float y_ratio = (float)src_height / dst_height;
    
    for (int y = 0; y < dst_height; y++) {
        for (int x = 0; x < dst_width; x++) {
            int src_x = (int)(x * x_ratio);
            int src_y = (int)(y * y_ratio);
            int src_idx = src_y * src_width + src_x;
            int dst_idx = y * dst_width + x;
            
            grayscale_48x48[dst_idx] = src[src_idx];
        }
    }
}

bool capture_and_process_image() {
    uint32_t start = millis();
    
    // Capture image
    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("Camera capture failed");
        return false;
    }
    
    Serial.printf("Captured: %dx%d, format: %d\n", fb->width, fb->height, fb->format);
    
    // Downsample to 48x48
    downsample_to_48x48(fb);
    
    // Return the frame buffer
    esp_camera_fb_return(fb);
    
    uint32_t duration = millis() - start;
    Serial.printf("Capture + processing: %lu ms\n", duration);
    
    return true;
}

void init_spi_slave() {
    esp_err_t ret;
    
    spi_bus_config_t buscfg = {
        .mosi_io_num = GPIO_MOSI,
        .miso_io_num = GPIO_MISO,
        .sclk_io_num = GPIO_SCLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = TOTAL_SIZE,
    };
    
    spi_slave_interface_config_t slvcfg = {
        .spics_io_num = GPIO_CS,
        .flags = 0,
        .queue_size = 3,
        .mode = 1,
        .post_setup_cb = NULL,
        .post_trans_cb = NULL
    };
    
    gpio_set_pull_mode((gpio_num_t)GPIO_MOSI, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode((gpio_num_t)GPIO_SCLK, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode((gpio_num_t)GPIO_CS, GPIO_PULLUP_ONLY);
    
    ret = spi_slave_initialize(VSPI_HOST, &buscfg, &slvcfg, SPI_DMA_CH_AUTO);
    
    if (ret != ESP_OK) {
        Serial.printf("SPI Slave init failed: 0x%x\n", ret);
        while(1) {
            digitalWrite(SLAVE_LED_PIN, !digitalRead(SLAVE_LED_PIN));
            delay(200);
        }
    }
    
    Serial.println("SPI Slave initialized!");
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    
    Serial.println("\n========================================");
    Serial.println("ESP32-CAM Real-Time Capture + SPI DMA");
    Serial.println("========================================");
    Serial.println("Protocol: Two-phase operation");
    Serial.println("  1. CAPTURE - Trigger image capture");
    Serial.println("  2. GET IMG - Retrieve captured image");
    Serial.println("========================================\n");
    
    pinMode(SLAVE_LED_PIN, OUTPUT);
    digitalWrite(SLAVE_LED_PIN, HIGH);
    
    Serial.println("Initializing camera...");
    init_camera();
    
    // Initialize buffers
    memset(spi_tx_buffer, 0x00, TOTAL_SIZE);
    memset(spi_rx_buffer, 0, TOTAL_SIZE);
    memset(grayscale_48x48, 0, IMAGE_SIZE);
    
    init_spi_slave();
    
    Serial.println("Ready! Waiting for commands...\n");
}

void loop() {
    esp_err_t ret;
    spi_slave_transaction_t trans;
    
    memset(&trans, 0, sizeof(trans));
    memset(spi_rx_buffer, 0, TOTAL_SIZE);
    
    trans.length = TOTAL_SIZE * 8;
    trans.tx_buffer = spi_tx_buffer;
    trans.rx_buffer = spi_rx_buffer;
    
    digitalWrite(SLAVE_LED_PIN, HIGH);
    
    // Wait for transaction
    ret = spi_slave_transmit(VSPI_HOST, &trans, portMAX_DELAY);
    
    if (ret != ESP_OK || trans.trans_len == 0) {
        delay(10);
        return;
    }
    
    digitalWrite(SLAVE_LED_PIN, LOW);
    delay(50);
    digitalWrite(SLAVE_LED_PIN, HIGH);
    
    // Check which command was received
    if (memcmp(spi_rx_buffer, CMD_CAPTURE, CMD_SIZE) == 0) {
        Serial.println("\n========================================");
        Serial.println("CAPTURE command received!");
        Serial.println("Capturing image...");
        
        digitalWrite(SLAVE_LED_PIN, LOW);  // LED on during capture
        
        bool success = capture_and_process_image();
        
        if (success) {
            // Copy image to TX buffer for next transaction
            memcpy(&spi_tx_buffer[CMD_SIZE], grayscale_48x48, IMAGE_SIZE);
            image_ready = true;
            
            Serial.println("Image ready for transmission!");
            Serial.println("Waiting for GET IMG command...");
            
            digitalWrite(SLAVE_LED_PIN, HIGH);
            
            // Quick success blink
            for (int i = 0; i < 3; i++) {
                digitalWrite(SLAVE_LED_PIN, LOW);
                delay(50);
                digitalWrite(SLAVE_LED_PIN, HIGH);
                delay(50);
            }
        } else {
            Serial.println("Capture FAILED!");
            memset(&spi_tx_buffer[CMD_SIZE], 0x00, IMAGE_SIZE);
            image_ready = false;
            
            digitalWrite(SLAVE_LED_PIN, HIGH);
        }
        Serial.println("========================================\n");
        
    } else if (memcmp(spi_rx_buffer, CMD_GET_IMG, CMD_SIZE) == 0) {
        Serial.println("\n========================================");
        Serial.println("GET IMG command received!");
        
        if (image_ready) {
            Serial.println("Sending captured image (2304 bytes)");
            Serial.println("Image transmission complete!");
            
            // Success blinks
            for (int i = 0; i < 5; i++) {
                digitalWrite(SLAVE_LED_PIN, LOW);
                delay(80);
                digitalWrite(SLAVE_LED_PIN, HIGH);
                delay(80);
            }
            
            image_ready = false;
        } else {
            Serial.println("WARNING: No image ready, sending zeros");
        }
        Serial.println("========================================\n");
        
    } else {
        Serial.println("Unknown command received");
    }
    
    delay(10);
}