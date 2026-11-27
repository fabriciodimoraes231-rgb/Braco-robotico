#include "pca9685.h"

#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#define REG_MODE1        0x00
#define REG_MODE2        0x01
#define REG_LED0_ON_L    0x06
#define REG_ALL_OFF_H    0xFD
#define REG_PRESCALE     0xFE

#define MODE1_RESTART    0x80
#define MODE1_AI         0x20
#define MODE1_SLEEP      0x10
#define MODE1_ALLCALL    0x01
#define MODE2_OUTDRV     0x04
#define LED_FULL_OFF     0x10

#define I2C_TIMEOUT_MS   50

static const char *TAG = "pca9685";

static esp_err_t write_reg(pca9685_t *p, uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(p->dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t read_reg(pca9685_t *p, uint8_t reg, uint8_t *val)
{
    return i2c_master_transmit_receive(p->dev, &reg, 1, val, 1, I2C_TIMEOUT_MS);
}

esp_err_t pca9685_init(pca9685_t *p, i2c_port_num_t port, int sda, int scl,
                       uint8_t addr, float osc_hz, float pwm_hz)
{
    i2c_master_bus_config_t bus_cfg = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = port,
        .scl_io_num = scl,
        .sda_io_num = sda,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,   /* a placa já tem pull-ups de 10 kΩ */
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &p->bus);
    if (err != ESP_OK) return err;

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = 400000,
    };
    err = i2c_master_bus_add_device(p->bus, &dev_cfg, &p->dev);
    if (err != ESP_OK) return err;

    err = i2c_master_probe(p->bus, addr, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCA9685 não respondeu no endereço 0x%02X (confira SDA/SCL, VCC e GND)", addr);
        return err;
    }

    p->osc_hz = osc_hz;
    err = write_reg(p, REG_MODE2, MODE2_OUTDRV);          /* saídas em totem-pole */
    if (err != ESP_OK) return err;
    err = write_reg(p, REG_MODE1, MODE1_AI | MODE1_ALLCALL);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(2));                         /* oscilador estabiliza (500 µs) */

    err = pca9685_set_freq(p, pwm_hz);
    if (err != ESP_OK) return err;
    return pca9685_all_off(p);
}

esp_err_t pca9685_set_freq(pca9685_t *p, float pwm_hz)
{
    float pre = roundf(p->osc_hz / (4096.0f * pwm_hz)) - 1.0f;
    if (pre < 3.0f) pre = 3.0f;
    if (pre > 255.0f) pre = 255.0f;
    uint8_t prescale = (uint8_t)pre;

    uint8_t old;
    esp_err_t err = read_reg(p, REG_MODE1, &old);
    if (err != ESP_OK) return err;
    uint8_t sleep = (old & ~MODE1_RESTART) | MODE1_SLEEP;
    if ((err = write_reg(p, REG_MODE1, sleep)) != ESP_OK) return err;      /* prescaler só muda dormindo */
    if ((err = write_reg(p, REG_PRESCALE, prescale)) != ESP_OK) return err;
    if ((err = write_reg(p, REG_MODE1, old & ~MODE1_SLEEP)) != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(2));
    if ((err = write_reg(p, REG_MODE1, (old & ~MODE1_SLEEP) | MODE1_RESTART | MODE1_AI)) != ESP_OK) return err;

    p->pwm_hz = p->osc_hz / (4096.0f * (prescale + 1));
    p->us_per_tick = 1e6f / (p->pwm_hz * 4096.0f);
    ESP_LOGI(TAG, "PWM %.2f Hz (prescale %u), %.3f us/passo", p->pwm_hz, prescale, p->us_per_tick);
    return ESP_OK;
}

esp_err_t pca9685_set_pulse_us(pca9685_t *p, uint8_t ch, float us)
{
    if (ch > 15) return ESP_ERR_INVALID_ARG;
    float t = roundf(us / p->us_per_tick);
    if (t < 0.0f) t = 0.0f;
    if (t > 4095.0f) t = 4095.0f;
    uint16_t off = (uint16_t)t;
    uint8_t buf[5] = {
        (uint8_t)(REG_LED0_ON_L + 4 * ch),
        0x00, 0x00,                      /* ON em 0 */
        (uint8_t)(off & 0xFF),
        (uint8_t)((off >> 8) & 0x0F),    /* OFF no passo calculado */
    };
    return i2c_master_transmit(p->dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t pca9685_channel_off(pca9685_t *p, uint8_t ch)
{
    if (ch > 15) return ESP_ERR_INVALID_ARG;
    uint8_t buf[5] = { (uint8_t)(REG_LED0_ON_L + 4 * ch), 0x00, 0x00, 0x00, LED_FULL_OFF };
    return i2c_master_transmit(p->dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t pca9685_all_off(pca9685_t *p)
{
    return write_reg(p, REG_ALL_OFF_H, LED_FULL_OFF);
}
