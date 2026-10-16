#pragma once

/*
 * Teste de consumo com o Power Profiler Kit II (sem rede).
 *
 * APP_POWER_TEST 1:
 *   - Thread/MQTT desligados (APP_ENABLE_THREAD forcado a 0);
 *   - gravacao de audio pelo USB desligada (AUDIO_ML_STREAM 0);
 *   - o LED de risco (GPIO15) deixa de seguir a IA e vira marcador de fase;
 *   - uma tarefa percorre as fases abaixo em sequencia, sem parar:
 *
 *     fase  nome       sensores  microfone  IA   escuta em ciclos   duracao
 *      1    BASE          -          -       -          -            120 s
 *      2    SENSORES      x          -       -          -            120 s
 *      3    MIC           -          x       -          -            120 s
 *      4    MIC_IA        -          x       x          -            120 s
 *      5    PRODUTO       x          x       x          x            300 s
 *      6    PIOR_CASO     x          x       x          -            120 s
 *
 * No inicio de cada fase o GPIO15 da N pulsos de 20 ms (N = numero da fase).
 * Os pulsos aparecem no canal digital do PPK2 (D0 no anodo do LED) e tambem
 * como degraus na propria curva de corrente. No serial (so com o USB ligado,
 * para conferir a sequencia) sai uma linha:
 *   PWR,<ciclo>,<fase>,<nome>,<uptime_ms>,<duracao_s>
 *
 * Para medir de verdade o USB precisa estar DESCONECTADO: com o cabo, a placa
 * e alimentada pelo USB (D6) e o light sleep fica bloqueado.
 */

#ifndef APP_POWER_TEST
#define APP_POWER_TEST 0
#endif

/* -1 = sequencia completa; 0..5 = fica so nessa fase (medicoes longas). */
#ifndef POWER_TEST_FIXED_PHASE
#define POWER_TEST_FIXED_PHASE -1
#endif

#define POWER_TEST_MARKER_GPIO  GPIO_NUM_15

#include "esp_err.h"

/** Inicia a tarefa que percorre as fases (nao faz nada com APP_POWER_TEST 0). */
esp_err_t power_test_start(void);
