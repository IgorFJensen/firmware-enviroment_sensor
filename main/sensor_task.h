#ifndef SENSOR_TASK_H
#define SENSOR_TASK_H

#include <stdbool.h>

#include "esp_err.h"
#include "driver/i2c_master.h"
/*
 * Inicia a task de sensores.
 * economy = false: bursts de 10 s a 2 Hz emendados (modo coleta).
 * economy = true:  uma leitura curta a cada ULP_SENSOR_PERIOD_S, enviada em
 *                  lote (modo produto, ver power_profile.h).
 */
esp_err_t sensor_task_start(i2c_master_bus_handle_t bus_handle, bool economy);

/*
 * Teste de energia (power_test.c): false para as leituras (bursts e SGP41).
 * O burst em andamento termina antes; sensor_task_is_idle() diz quando parou.
 */
void sensor_task_set_enabled(bool enabled);
bool sensor_task_is_idle(void);

/** Perfil ULP: true se ja passou a hora da proxima leitura (vale no deep sleep). */
bool sensor_task_ulp_due(void);

#endif // SENSOR_TASK_H