/*
 * Sequencia de fases do teste de consumo (ver power_test.h).
 */

#include "power_test.h"

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "audio_ml.h"
#include "sensor_task.h"

#if APP_POWER_TEST

static const char *TAG = "POWER_TEST";

#define MARKER_PULSE_MS       20
#define MARKER_GAP_MS         180
#define SENSOR_IDLE_WAIT_MS   30000   /* boot (init dos sensores) + fim do burst atual */
#define PHASE_SETTLE_MS       1000    /* microfone desligar/religar antes do marcador */

typedef struct {
    const char *name;
    uint32_t duration_s;
    bool sensors;
    bool mic;
    bool inference;
    bool duty;
} power_phase_t;

static const power_phase_t PHASES[] = {
    {"BASE",      120, false, false, false, false},
    {"SENSORES",  120, true,  false, false, false},
    {"MIC",       120, false, true,  false, false},
    {"MIC_IA",    120, false, true,  true,  false},
    {"PRODUTO",   300, true,  true,  true,  true },
    {"PIOR_CASO", 120, true,  true,  true,  false},
};
#define PHASE_COUNT ((int)(sizeof(PHASES) / sizeof(PHASES[0])))

static void marker_pulses(int count)
{
    for (int i = 0; i < count; ++i) {
        gpio_set_level(POWER_TEST_MARKER_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(MARKER_PULSE_MS));
        gpio_set_level(POWER_TEST_MARKER_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(MARKER_GAP_MS));
    }
}

static void enter_phase(uint32_t cycle, int index)
{
    const power_phase_t *p = &PHASES[index];

    audio_ml_set_power_test(p->mic, p->inference, p->duty);
    sensor_task_set_enabled(p->sensors);

    /* Sem sensores: espera o burst em andamento terminar, para a fase
     * comecar (marcador) ja sem leituras. */
    if (!p->sensors) {
        for (int t = 0; t < SENSOR_IDLE_WAIT_MS && !sensor_task_is_idle(); t += 100) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
    vTaskDelay(pdMS_TO_TICKS(PHASE_SETTLE_MS));

    marker_pulses(index + 1);
    printf("PWR,%" PRIu32 ",%d,%s,%" PRIu64 ",%" PRIu32 "\n", cycle, index + 1, p->name,
           (uint64_t)(esp_timer_get_time() / 1000LL), p->duration_s);
}

static void power_test_task(void *arg)
{
    (void)arg;
    ESP_LOGW(TAG, "MODO TESTE DE ENERGIA: %s",
             POWER_TEST_FIXED_PHASE < 0 ? "sequencia de fases" : PHASES[POWER_TEST_FIXED_PHASE].name);

    for (uint32_t cycle = 1;; ++cycle) {
        if (POWER_TEST_FIXED_PHASE >= 0) {
            enter_phase(cycle, POWER_TEST_FIXED_PHASE);
            vTaskDelay(pdMS_TO_TICKS(PHASES[POWER_TEST_FIXED_PHASE].duration_s * 1000U));
            continue;
        }
        for (int i = 0; i < PHASE_COUNT; ++i) {
            enter_phase(cycle, i);
            vTaskDelay(pdMS_TO_TICKS(PHASES[i].duration_s * 1000U));
        }
    }
}

esp_err_t power_test_start(void)
{
    _Static_assert(POWER_TEST_FIXED_PHASE < PHASE_COUNT, "POWER_TEST_FIXED_PHASE fora da faixa");

    /* O audio_ml ja configurou o GPIO15 como saida (LED); so garante o nivel. */
    gpio_set_level(POWER_TEST_MARKER_GPIO, 0);
    return xTaskCreate(power_test_task, "power_test", 3072, NULL, 4, NULL) == pdPASS ? ESP_OK : ESP_FAIL;
}

#else

esp_err_t power_test_start(void)
{
    return ESP_OK;
}

#endif
