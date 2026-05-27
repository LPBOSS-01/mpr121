#pragma once

#include <stdint.h>

#include "driver/gpio.h"
#include "driver/i2c.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MPR121_MAX_ELECTRODES 12

typedef struct {
    i2c_port_t i2c_port;
    gpio_num_t sda_gpio;
    gpio_num_t scl_gpio;
    gpio_num_t irq_gpio;
    gpio_num_t addr_gpio;
    int addr_level;
    uint32_t clk_speed_hz;
    uint8_t touch_threshold;
    uint8_t release_threshold;
    uint8_t electrode_count;
} mpr121_config_t;

typedef struct {
    i2c_port_t i2c_port;
    gpio_num_t irq_gpio;
    uint8_t i2c_addr;
    uint8_t electrode_count;
    uint16_t last_status;
} mpr121_t;

typedef struct {
    uint16_t status;
    uint16_t filtered[MPR121_MAX_ELECTRODES];
    uint16_t baseline[MPR121_MAX_ELECTRODES];
} mpr121_channels_t;

esp_err_t mpr121_init(mpr121_t *dev, const mpr121_config_t *config);
esp_err_t mpr121_read_touch_status(mpr121_t *dev, uint16_t *status);
esp_err_t mpr121_read_filtered_data(mpr121_t *dev, uint8_t electrode, uint16_t *data);
esp_err_t mpr121_read_baseline(mpr121_t *dev, uint8_t electrode, uint16_t *baseline);
esp_err_t mpr121_read_all_channels(mpr121_t *dev, mpr121_channels_t *channels);
esp_err_t mpr121_register_irq_handler(mpr121_t *dev, gpio_isr_t handler, void *arg);

#ifdef __cplusplus
}
#endif
