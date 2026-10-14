/* SGP41 VOC + NOx */
#pragma once
#ifndef SGP41_H
#define SGP41_H

#include "esp_err.h"
#include "driver/i2c_master.h"
#include "sensirion_gas.h"

esp_err_t sgp41_init(i2c_master_bus_handle_t bus);

/* Repetir por aproximadamente 10 s antes do modo normal de NOx. */
esp_err_t sgp41_execute_conditioning(
    float humidity_percent,
    float temperature_celsius,
    uint16_t *voc_raw);

esp_err_t sgp41_measure_raw(
    float humidity_percent,
    float temperature_celsius,
    uint16_t *voc_raw,
    uint16_t *nox_raw);

/* VOC+NOx, heater sempre ligado: so com GasIndexAlgorithm_SAMPLING_INTERVAL = 1 s. */
esp_err_t sgp41_get_indices(
    float humidity_percent,
    float temperature_celsius,
    int32_t *voc_index,
    int32_t *nox_index);

esp_err_t sgp41_self_test(uint16_t *test_result);

/* Desliga o heater (0x3615). */
esp_err_t sgp41_turn_heater_off(void);

/*
 * VOC em modo de baixo consumo: chamar a cada GasIndexAlgorithm_SAMPLING_INTERVAL
 * (10 s). Liga o heater por ~170 ms, mede e desliga. Bloqueia ~230 ms.
 */
esp_err_t sgp41_get_voc_index_low_power(
    float humidity_percent,
    float temperature_celsius,
    int32_t *voc_index);

#endif
