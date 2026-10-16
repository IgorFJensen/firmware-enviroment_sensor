#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/*
 * Ponto de operacao da decisao de risco (ajuste aqui).
 * V6.1 original: liga 0,415 / mantem 0,400. No teste de 13/10 (ruido, video de
 * multidao, podcast) a fala normal chegou a 0,40-0,50 e gerou falsos alarmes;
 * tapas chegaram a 0,78. Valores provisorios ate o retreino (V7).
 */
/* V7: entrada = log-mel menos a media global da janela (modelo V7 exige 1; V6.1 exige 0). */
#ifndef TINYML_FEATURE_MEAN_NORM
#define TINYML_FEATURE_MEAN_NORM   1
#endif
#ifndef TINYML_MODEL_NAME
#define TINYML_MODEL_NAME   "V8"
#endif
#ifndef TINYML_RISK_ON_THRESHOLD
#define TINYML_RISK_ON_THRESHOLD   0.75f   /* janela vota "risco" se p >= este valor (teste 4: conversa max 0,68) */
#endif
#ifndef TINYML_RISK_OFF_THRESHOLD
#define TINYML_RISK_OFF_THRESHOLD  0.70f   /* com risco ativo, mantem se p >= este   */
#endif
#ifndef TINYML_HISTORY_SIZE
#define TINYML_HISTORY_SIZE        4       /* janelas consideradas                   */
#endif
#ifndef TINYML_RISK_ON_VOTES
#define TINYML_RISK_ON_VOTES       2       /* votos para ligar                       */
#endif
#ifndef TINYML_RISK_KEEP_VOTES
#define TINYML_RISK_KEEP_VOTES     2       /* votos para manter                      */
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float probability;
    float history_average;
    bool risk_active;
    uint8_t positive_votes;
    uint8_t history_count;
    uint32_t inference_count;
    uint32_t feature_us;   /* tempo do log-mel da ultima inferencia */
    uint32_t invoke_us;    /* tempo da rede neural (Invoke) */
} tinyml_risk_status_t;

/** Inicializa o DSP Log-Mel e o modelo V6.1 INT8. */
esp_err_t tinyml_runtime_init(void);

/**
 * Processa exatamente um segundo de audio PCM16 mono a 16 kHz.
 * A decisao final usa TINYML_RISK_ON_VOTES de TINYML_HISTORY_SIZE janelas
 * (hoje 2 de 4) e histerese (TINYML_RISK_ON/OFF_THRESHOLD).
 */
esp_err_t tinyml_runtime_infer_pcm16(const int16_t *pcm, size_t sample_count);

/**
 * Esquece as janelas do historico de votos (o estado de risco nao muda).
 * Chamar so da mesma tarefa que roda tinyml_runtime_infer_pcm16().
 */
void tinyml_runtime_reset_history(void);

/** Copia de forma atomica o ultimo resultado disponivel. */
esp_err_t tinyml_runtime_get_status(tinyml_risk_status_t *out_status);

#ifdef __cplusplus
}
#endif

