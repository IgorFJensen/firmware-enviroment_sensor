#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Inicializa o ICS-43434 e o pipeline TinyML desacoplado.
 *
 * Task 1: captura I2S continuamente e preenche double-buffer.
 * Task 2: processa Log-Mel + TFLite Micro sem bloquear a captura.
 */
typedef struct {
    bool duty_cycle;      /* escuta em ciclos (dorme no silencio)            */
    bool usb_recording;   /* gravacao pelo USB (tools/record.py)             */
    bool level_log;       /* linha LVL,... a cada segundo (nivel e decisao)  */
} audio_ml_config_t;

esp_err_t audio_ml_start(const audio_ml_config_t *config);

/**
 * Pausa cooperativamente captura I2S e inferencia. A funcao so retorna ESP_OK
 * quando nenhuma das duas tarefas esta lendo ou processando audio.
 *
 * As pausas sao contadas: cada audio_ml_pause() com sucesso precisa de um
 * audio_ml_resume(). O audio so volta quando todas as pausas forem liberadas
 * (ex.: envio das medias e envio de alerta ao mesmo tempo).
 */
esp_err_t audio_ml_pause(uint32_t timeout_ms);

/** Retoma captura e inferencia depois de audio_ml_pause(). */
void audio_ml_resume(void);

/**
 * Teste de energia (power_test.c): liga/desliga partes do pipeline em tempo
 * de execucao. mic=false para o I2S (o chip pode dormir); inference=false
 * captura sem rodar a IA; duty=false proibe a escuta em ciclos.
 */
void audio_ml_set_power_test(bool mic, bool inference, bool duty);

/** Nivel relativo do microfone; nao e dB SPL calibrado. */
float audio_ml_get_db(void);

typedef struct {
    float probability;
    float history_average;
    bool risk_active;
    uint8_t positive_votes;
    uint8_t history_count;
    uint32_t inference_count;
} audio_ml_risk_status_t;

/** Retorna probabilidade, votos e estado temporal mais recentes. */
esp_err_t audio_ml_get_risk_status(audio_ml_risk_status_t *out_status);

/**
 * Callback chamado pela task de inferencia quando o estado de risco muda
 * (NORMAL -> RISCO ou RISCO -> NORMAL). Deve ser rapido e nao bloquear:
 * o uso esperado e apenas notificar outra task.
 */
typedef void (*audio_ml_risk_callback_t)(bool risk_active, void *ctx);

/** Registra o callback de mudanca de risco. Passe NULL para remover. */
void audio_ml_set_risk_callback(audio_ml_risk_callback_t callback, void *ctx);

/* Chamado pela escuta em ciclos a cada ~17 s (4 janelas), com o chip ja
 * acordado. Implementacao opcional (simbolo fraco em audio_ml.c). */
void audio_ml_duty_window_hook(void);

#ifdef __cplusplus
}
#endif
