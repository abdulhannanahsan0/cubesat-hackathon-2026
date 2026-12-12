#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"

// Custom imports
#include "queues.h"
#include "telemetry_data.h"
#include "tasks/i2c0_sensors_task.h"
#include "tasks/heltec_link_task.h"
#include "tasks/rpi5_link_task.h"
#include "tasks/sd_card_task.h"
#include "tasks/packetizer_task.h"
#include "obc_mode.h"
#include "pus.h"
#include "obc_time.h"
#include "payload_chain.h"
#include "tasks/hk_task.h"
#include "tasks/adcs_logger.h"

static const char *TAG = "OBC_MAIN";

// Instantiate the global queue handles
QueueHandle_t telemetry_queue = NULL;
QueueHandle_t lora_tx_queue = NULL;
QueueHandle_t sd_write_queue = NULL;

void app_main(void)
{
    ESP_LOGI(TAG, "Starting 3U CubeSat On-Board Computer (OBC) Engineering Model...");

    /* Load the persisted operating mode (NVS) before any task starts, so
       a reboot in SAFE mode re-asserts the payload lock-out immediately. */
    obc_time_init();
    pus_init();
    obc_mode_init();
    payload_chain_init();
    adcs_logger_init();

    // 1. Create FreeRTOS Queues
    /* Onboard storage: the OBC SD card is the authoritative archive of
       every packet we emit; the Pi 5 keeps a redundant copy and remains
       the sole store for science products. See sd_archive_packet(). */
    telemetry_queue = xQueueCreate(15, sizeof(telemetry_queue_item_t));
    lora_tx_queue = xQueueCreate(10, sizeof(lora_tx_item_t));
    sd_write_queue = xQueueCreate(20, sizeof(sd_write_item_t));

    if (telemetry_queue == NULL || lora_tx_queue == NULL || sd_write_queue == NULL) {
        ESP_LOGE(TAG, "Critical failure: Failed to create FreeRTOS queues!");
        return;
    }
    ESP_LOGI(TAG, "Queues initialized successfully.");

    // 2. Initialize Shared SPI Bus (SPI2_HOST)
    // Pins: SCK=18, MISO (labeled DO)=19, MOSI (labeled DI)=23
    spi_bus_config_t buscfg = {
        .miso_io_num = GPIO_NUM_19,
        .mosi_io_num = GPIO_NUM_23,
        .sclk_io_num = GPIO_NUM_18,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4096
    };
    esp_err_t spi_ret = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (spi_ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize shared SPI bus: %s", esp_err_to_name(spi_ret));
    } else {
        ESP_LOGI(TAG, "Shared SPI bus (SPI2) initialized on SCK=18, MISO=19, MOSI=23.");
    }


    // 4. Create Tasks Pinned to Cores (Core 0 for low-level sensors, Core 1 for telemetry & communications)
    
    // Core 0 Tasks
    /* 4096, not 3072: the sun-vector maths pulls atan2f/sqrtf onto this stack. */
    xTaskCreatePinnedToCore(i2c0_sensors_task, "i2c0_sensors", 4096, NULL, 4, NULL, 0);
    xTaskCreatePinnedToCore(sd_card_task,      "sd_archive",   4096, NULL, 2, NULL, 0);

    // Core 1 Tasks
    xTaskCreatePinnedToCore(rpi5_link_task,    "rpi5_link_u2", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(packetizer_task,   "packetizer",   3072, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(heltec_link_task,  "heltec_link",  4096, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(hk_task,           "hk_service",   4096, NULL, 4, NULL, 1);   /* Task 5 */

    ESP_LOGI(TAG, "All FreeRTOS tasks started. Dual-core load balancing active.");
}
