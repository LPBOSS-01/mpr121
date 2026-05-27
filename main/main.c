#include <stdio.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "mpr121.h"

#define MPR121_ADDR_GPIO GPIO_NUM_6
#define MPR121_SDA_GPIO GPIO_NUM_7
#define MPR121_SCL_GPIO GPIO_NUM_15
#define MPR121_IRQ_GPIO GPIO_NUM_16
#define MPR121_PRINT_INTERVAL_MS 20

static const char *TAG = "app";
static QueueHandle_t s_touch_irq_queue;

static void IRAM_ATTR mpr121_irq_isr(void *arg)
{
    uint32_t gpio_num = (uint32_t)arg;
    xQueueSendFromISR(s_touch_irq_queue, &gpio_num, NULL);
}

static void mpr121_log_raw_values(mpr121_t *mpr121)
{
    mpr121_channels_t channels = {0};
    esp_err_t err = mpr121_read_all_channels(mpr121, &channels);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "read all channels failed: %s", esp_err_to_name(err));
        return;
    }

    for (uint8_t i = 0; i < MPR121_MAX_ELECTRODES; i++) {
        printf("ELE%02u raw=%4u baseline=%4u diff=%4d\r\n",
               i,
               channels.filtered[i],
               channels.baseline[i],
               (int)channels.baseline[i] - (int)channels.filtered[i]);
    }
    printf("\r\n");
}

void app_main(void)
{
    mpr121_t mpr121 = {0};
    const mpr121_config_t config = {
        .i2c_port = I2C_NUM_0,
        .sda_gpio = MPR121_SDA_GPIO,
        .scl_gpio = MPR121_SCL_GPIO,
        .irq_gpio = MPR121_IRQ_GPIO,
        .addr_gpio = MPR121_ADDR_GPIO,
        .addr_level = 0,
        .clk_speed_hz = 100000,
        .touch_threshold = 0x08,
        .release_threshold = 0x04,
        .electrode_count = MPR121_MAX_ELECTRODES,
    };

    ESP_ERROR_CHECK(mpr121_init(&mpr121, &config));

    s_touch_irq_queue = xQueueCreate(8, sizeof(uint32_t));
    ESP_ERROR_CHECK(mpr121_register_irq_handler(&mpr121, mpr121_irq_isr,
                                                (void *)MPR121_IRQ_GPIO));

    ESP_LOGI(TAG, "printing all channels every %d ms", MPR121_PRINT_INTERVAL_MS);
    mpr121_log_raw_values(&mpr121);

    while (1) {
        uint32_t gpio_num = 0;
        xQueueReceive(s_touch_irq_queue, &gpio_num, pdMS_TO_TICKS(MPR121_PRINT_INTERVAL_MS));
        mpr121_log_raw_values(&mpr121);
    }
}
