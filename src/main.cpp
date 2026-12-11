#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

static const char *TAG = "ESP32_TEST";

extern "C" void app_main(void)
{
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "{\"event\":\"boot\",\"status\":\"ok\"}");
    ESP_LOGI(TAG, "{\"event\":\"test_ready\"}");

    while (1) {
        ESP_LOGI(TAG, "{\"event\":\"heartbeat\",\"status\":\"ok\"}");
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}