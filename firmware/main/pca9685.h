/*
 * pca9685.h — driver mínimo do PCA9685 (16 canais PWM) para ESP-IDF 5.x,
 * usando a API nova do I²C (driver/i2c_master.h).
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c_master.h"

typedef struct {
    i2c_master_bus_handle_t bus;
    i2c_master_dev_handle_t dev;
    float osc_hz;        /* oscilador interno (~25 MHz, varia de placa para placa) */
    float pwm_hz;        /* frequência real obtida após o prescaler */
    float us_per_tick;   /* duração de 1 passo de 4096 */
} pca9685_t;

esp_err_t pca9685_init(pca9685_t *p, i2c_port_num_t port, int sda, int scl,
                       uint8_t addr, float osc_hz, float pwm_hz);
esp_err_t pca9685_set_freq(pca9685_t *p, float pwm_hz);
/* Pulso em microssegundos no canal 0..15. */
esp_err_t pca9685_set_pulse_us(pca9685_t *p, uint8_t ch, float us);
/* Desliga o canal (saída sempre em nível baixo: o servo fica solto). */
esp_err_t pca9685_channel_off(pca9685_t *p, uint8_t ch);
/* Desliga todos os canais de uma vez. */
esp_err_t pca9685_all_off(pca9685_t *p);
