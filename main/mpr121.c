#include "mpr121.h"

#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define MPR121_ADDR_GND 0x5A
#define MPR121_ADDR_VDD 0x5B

#define MPR121_TOUCH_STATUS_L 0x00
#define MPR121_FILTERED_DATA_0_L 0x04
#define MPR121_BASELINE_0 0x1E
#define MPR121_MHD_RISING 0x2B
#define MPR121_NHD_RISING 0x2C
#define MPR121_NCL_RISING 0x2D
#define MPR121_FDL_RISING 0x2E
#define MPR121_MHD_FALLING 0x2F
#define MPR121_NHD_FALLING 0x30
#define MPR121_NCL_FALLING 0x31
#define MPR121_FDL_FALLING 0x32
#define MPR121_TOUCH_THRESHOLD_0 0x41
#define MPR121_AFE_CONFIG 0x5C
#define MPR121_FILTER_CONFIG 0x5D
#define MPR121_ELECTRODE_CONFIG 0x5E
#define MPR121_ELE0_CDC 0x5F
#define MPR121_ELE0_ELE1_CDT 0x6C
#define MPR121_AUTO_CONFIG_CTRL 0x7B
#define MPR121_AUTO_CONFIG_USL 0x7D
#define MPR121_AUTO_CONFIG_LSL 0x7E
#define MPR121_AUTO_CONFIG_TL 0x7F
#define MPR121_SOFT_RESET 0x80

#define MPR121_ECR_CL_TRACKING_INIT_5BIT 0x80
#define MPR121_TOUCH_STATUS_MASK 0x0FFF
#define MPR121_I2C_TIMEOUT_MS 100
#define MPR121_BURST_READ_LEN (MPR121_BASELINE_0 + MPR121_MAX_ELECTRODES)

static const char *TAG = "mpr121";

typedef struct {
    uint8_t reg;
    uint8_t value;
} mpr121_reg_init_t;

static const mpr121_reg_init_t s_init_table[] = {
    {MPR121_MHD_RISING, 0x01},
    {MPR121_NHD_RISING, 0x01},
    {MPR121_NCL_RISING, 0x00},
    {MPR121_FDL_RISING, 0x00},
    {MPR121_MHD_FALLING, 0x01},
    {MPR121_NHD_FALLING, 0x01},
    {MPR121_NCL_FALLING, 0xFF},
    {MPR121_FDL_FALLING, 0x02},
    {MPR121_FILTER_CONFIG, 0x94},
    {MPR121_AFE_CONFIG, 0x10},
    {MPR121_AUTO_CONFIG_CTRL, 0x08},
};

static const uint8_t s_cdc_values[MPR121_MAX_ELECTRODES] = {
    0x12, 0x12, 0x0A, 0x12, 0x08, 0x08,
    0x12, 0x12, 0x12, 0x12, 0x12, 0x12,
};

static const uint8_t s_cdt_values[MPR121_MAX_ELECTRODES] = {
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
    0x03, 0x03, 0x03, 0x03, 0x03, 0x03,
};

static esp_err_t mpr121_write_u8(const mpr121_t *dev, uint8_t reg, uint8_t value)
{
    return i2c_master_write_to_device(dev->i2c_port, dev->i2c_addr, (uint8_t[]){reg, value},
                                      2, pdMS_TO_TICKS(MPR121_I2C_TIMEOUT_MS));
}

static esp_err_t mpr121_read_u8(const mpr121_t *dev, uint8_t reg, uint8_t *value)
{
    return i2c_master_write_read_device(dev->i2c_port, dev->i2c_addr, &reg, 1, value, 1,
                                        pdMS_TO_TICKS(MPR121_I2C_TIMEOUT_MS));
}

static esp_err_t mpr121_read_block(const mpr121_t *dev, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_write_read_device(dev->i2c_port, dev->i2c_addr, &reg, 1, data, len,
                                        pdMS_TO_TICKS(MPR121_I2C_TIMEOUT_MS));
}

static esp_err_t mpr121_read_u16(const mpr121_t *dev, uint8_t reg, uint16_t *value)
{
    uint8_t data[2] = {0};
    ESP_RETURN_ON_ERROR(i2c_master_write_read_device(dev->i2c_port, dev->i2c_addr, &reg, 1,
                                                     data, sizeof(data),
                                                     pdMS_TO_TICKS(MPR121_I2C_TIMEOUT_MS)),
                        TAG, "read reg 0x%02x failed", reg);
    *value = ((uint16_t)data[1] << 8) | data[0];
    return ESP_OK;
}

static esp_err_t mpr121_set_electrodes(mpr121_t *dev, uint8_t count)
{
    return mpr121_write_u8(dev, MPR121_ELECTRODE_CONFIG,
                           MPR121_ECR_CL_TRACKING_INIT_5BIT | (count & 0x0F));
}

esp_err_t mpr121_init(mpr121_t *dev, const mpr121_config_t *config)
{
    ESP_RETURN_ON_FALSE(dev && config, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(config->electrode_count > 0 &&
                            config->electrode_count <= MPR121_MAX_ELECTRODES,
                        ESP_ERR_INVALID_ARG, TAG, "invalid electrode count");

    if (config->addr_gpio >= 0) {
        gpio_config_t addr_conf = {
            .pin_bit_mask = 1ULL << config->addr_gpio,
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&addr_conf), TAG, "config ADDR gpio failed");
        ESP_RETURN_ON_ERROR(gpio_set_level(config->addr_gpio, config->addr_level), TAG,
                            "set ADDR gpio failed");
        vTaskDelay(pdMS_TO_TICKS(2));
    }

    i2c_config_t i2c_conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = config->sda_gpio,
        .scl_io_num = config->scl_gpio,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = config->clk_speed_hz,
        .clk_flags = 0,
    };
    ESP_RETURN_ON_ERROR(i2c_param_config(config->i2c_port, &i2c_conf), TAG,
                        "i2c param config failed");
    esp_err_t err = i2c_driver_install(config->i2c_port, I2C_MODE_MASTER, 0, 0, 0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "i2c driver install failed: %s", esp_err_to_name(err));
        return err;
    }

    gpio_config_t irq_conf = {
        .pin_bit_mask = 1ULL << config->irq_gpio,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&irq_conf), TAG, "config IRQ gpio failed");

    dev->i2c_port = config->i2c_port;
    dev->irq_gpio = config->irq_gpio;
    dev->i2c_addr = config->addr_level ? MPR121_ADDR_VDD : MPR121_ADDR_GND;
    dev->electrode_count = config->electrode_count;
    dev->last_status = 0;

    ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, MPR121_SOFT_RESET, 0x63), TAG,
                        "soft reset failed");
    vTaskDelay(pdMS_TO_TICKS(5));
    ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, MPR121_ELECTRODE_CONFIG, 0x00), TAG,
                        "enter stop mode failed");

    for (uint8_t i = 0; i < config->electrode_count; i++) {
        uint8_t reg = MPR121_TOUCH_THRESHOLD_0 + i * 2;
        ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, reg, config->touch_threshold), TAG,
                            "write touch threshold failed");
        ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, reg + 1, config->release_threshold), TAG,
                            "write release threshold failed");
    }

    for (size_t i = 0; i < sizeof(s_init_table) / sizeof(s_init_table[0]); i++) {
        ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, s_init_table[i].reg, s_init_table[i].value),
                            TAG, "write init reg 0x%02x failed", s_init_table[i].reg);
    }

    for (uint8_t i = 0; i < config->electrode_count; i++) {
        ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, MPR121_ELE0_CDC + i,
                                            s_cdc_values[i] & 0x3F),
                            TAG, "write ELE%u CDC failed", i);
    }

    for (uint8_t i = 0; i < config->electrode_count; i += 2) {
        uint8_t value = s_cdt_values[i] & 0x07;
        if (i + 1 < config->electrode_count) {
            value |= (s_cdt_values[i + 1] & 0x07) << 4;
        }
        ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, MPR121_ELE0_ELE1_CDT + i / 2, value),
                            TAG, "write ELE%u/ELE%u CDT failed", i, i + 1);
    }

    const uint8_t usl = 0xC9;
    const uint8_t lsl = 0x82;
    const uint8_t tl = 0xB5;
    ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, MPR121_AUTO_CONFIG_USL, usl), TAG,
                        "write autoconfig USL failed");
    ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, MPR121_AUTO_CONFIG_LSL, lsl), TAG,
                        "write autoconfig LSL failed");
    ESP_RETURN_ON_ERROR(mpr121_write_u8(dev, MPR121_AUTO_CONFIG_TL, tl), TAG,
                        "write autoconfig TL failed");
    ESP_RETURN_ON_ERROR(mpr121_set_electrodes(dev, config->electrode_count), TAG,
                        "enable electrodes failed");

    uint16_t status = 0;
    ESP_RETURN_ON_ERROR(mpr121_read_touch_status(dev, &status), TAG, "read status failed");
    ESP_LOGI(TAG, "initialized, addr=0x%02x, electrodes=%u, status=0x%03x",
             dev->i2c_addr, dev->electrode_count, status);
    return ESP_OK;
}

esp_err_t mpr121_read_touch_status(mpr121_t *dev, uint16_t *status)
{
    ESP_RETURN_ON_FALSE(dev && status, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    uint16_t raw = 0;
    ESP_RETURN_ON_ERROR(mpr121_read_u16(dev, MPR121_TOUCH_STATUS_L, &raw), TAG,
                        "read touch status failed");
    dev->last_status = raw & MPR121_TOUCH_STATUS_MASK;
    *status = dev->last_status;
    return ESP_OK;
}

esp_err_t mpr121_read_filtered_data(mpr121_t *dev, uint8_t electrode, uint16_t *data)
{
    ESP_RETURN_ON_FALSE(dev && data && electrode < dev->electrode_count, ESP_ERR_INVALID_ARG,
                        TAG, "invalid argument");
    return mpr121_read_u16(dev, MPR121_FILTERED_DATA_0_L + electrode * 2, data);
}

esp_err_t mpr121_read_baseline(mpr121_t *dev, uint8_t electrode, uint16_t *baseline)
{
    ESP_RETURN_ON_FALSE(dev && baseline && electrode < dev->electrode_count, ESP_ERR_INVALID_ARG,
                        TAG, "invalid argument");
    uint8_t value = 0;
    ESP_RETURN_ON_ERROR(mpr121_read_u8(dev, MPR121_BASELINE_0 + electrode, &value), TAG,
                        "read baseline failed");
    *baseline = (uint16_t)value << 2;
    return ESP_OK;
}

esp_err_t mpr121_read_all_channels(mpr121_t *dev, mpr121_channels_t *channels)
{
    ESP_RETURN_ON_FALSE(dev && channels, ESP_ERR_INVALID_ARG, TAG, "invalid argument");

    uint8_t data[MPR121_BURST_READ_LEN] = {0};
    ESP_RETURN_ON_ERROR(mpr121_read_block(dev, MPR121_TOUCH_STATUS_L, data,
                                          MPR121_BASELINE_0 + dev->electrode_count),
                        TAG, "burst read channels failed");

    channels->status = (((uint16_t)data[1] << 8) | data[0]) & MPR121_TOUCH_STATUS_MASK;
    dev->last_status = channels->status;

    for (uint8_t i = 0; i < dev->electrode_count; i++) {
        uint8_t filtered_reg = MPR121_FILTERED_DATA_0_L + i * 2;
        uint8_t baseline_reg = MPR121_BASELINE_0 + i;

        channels->filtered[i] = ((uint16_t)data[filtered_reg + 1] << 8) | data[filtered_reg];
        channels->baseline[i] = (uint16_t)data[baseline_reg] << 2;
    }

    return ESP_OK;
}

esp_err_t mpr121_register_irq_handler(mpr121_t *dev, gpio_isr_t handler, void *arg)
{
    ESP_RETURN_ON_FALSE(dev && handler, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_ERROR(gpio_set_intr_type(dev->irq_gpio, GPIO_INTR_NEGEDGE), TAG,
                        "set IRQ interrupt type failed");
    ESP_RETURN_ON_ERROR(gpio_intr_disable(dev->irq_gpio), TAG, "disable IRQ interrupt failed");

    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "gpio isr service install failed: %s", esp_err_to_name(err));
        return err;
    }
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(dev->irq_gpio, handler, arg), TAG,
                        "add IRQ handler failed");
    return gpio_intr_enable(dev->irq_gpio);
}
