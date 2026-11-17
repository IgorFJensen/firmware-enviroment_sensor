#include "audio_ml.h"

#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_pm.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

#include "mic_ics43434.h"
#include "power_test.h"
#include "tinyml_runtime.h"

static const char *TAG = "AUDIO_ML";

#define AUDIO_ML_CHUNK_SAMPLES       512
#define AUDIO_ML_WINDOW_SAMPLES      16000
#define AUDIO_ML_BUFFER_COUNT        2

/*
 * 1 = inferência a cada 1 segundo
 * 2 = inferência a cada 2 segundos
 */
#define AUDIO_ML_INFERENCE_DIVIDER   1

#define AUDIO_CAPTURE_STACK_SIZE     4096
#define AUDIO_CAPTURE_PRIORITY       6

#define AUDIO_INFER_STACK_SIZE       8192
#define AUDIO_INFER_PRIORITY         3

#define AUDIO_ML_DIGITAL_GAIN        1

/*
 * LED de risco.
 *
 * GPIO15 em nível alto liga o LED.
 * Caso seu LED funcione invertido, troque os níveis abaixo.
 */
#define AUDIO_ML_RISK_LED_GPIO       GPIO_NUM_15
#define AUDIO_ML_LED_ACTIVE_LEVEL    1
#define AUDIO_ML_LED_INACTIVE_LEVEL  0

/*
 * Saida para grafico (tools/ai_plot.py).
 * A cada inferencia imprime UMA linha no serial, comecando com "AI,":
 *   AI,uptime_ms,n,prob,media,votos,historico,risco,limiar,mic_db,infer_ms,
 *      feature_ms,invoke_ms   (infer = log-mel + rede; feature/invoke separados)
 * Coloque 0 para desligar.
 */
#ifndef AUDIO_ML_SERIAL_PLOT
#define AUDIO_ML_SERIAL_PLOT         1
#endif
/*
 * Gravacao de audio pelo USB (tools/record.py).
 * Fica parado ate o PC mandar "S\n" pelo serial; "X\n" para.
 * Cada bloco de 512 amostras (32 ms) vira UMA linha de texto:
 *   AUD,<seq>,<crc16 hex>,<base64 de 1024 bytes PCM16 little-endian>
 * Texto (e nao binario) para nao conflitar com os logs e com a conversao
 * de fim de linha do console. ~43 KB/s, cabe com folga no USB.
 * Obs.: com o Thread ligado, o CLI do OpenThread tambem le o serial.
 */
#if APP_POWER_TEST
#define AUDIO_ML_STREAM              0       /* sem USB no teste de energia */
#endif
#ifndef AUDIO_ML_STREAM
#define AUDIO_ML_STREAM              1
#endif
#define AUDIO_ML_STREAM_QUEUE_LEN    24      /* ~0,8 s de folga */
#define AUDIO_ML_STREAM_PRIORITY     2
#define AUDIO_ML_STREAM_STACK        6144

/*
 * Escuta em ciclos (modo bateria).
 *
 * Fundo: aprendido sozinho a partir da MEDIANA dos blocos de cada segundo
 * (desce rapido, sobe devagar). Um limiar fixo nao serve: o silencio mede
 * ~55 dB e o ventilador ~68 dB. Antes o fundo vinha do MINIMO do segundo e
 * o "som" era o MAIOR bloco >= fundo + 6 dB; so a variacao natural entre
 * blocos de 32 ms ja da 5-7 dB por segundo, entao todo segundo era "som" e
 * a escuta em ciclos nunca entrava (teste de energia de 15/10).
 *
 * Som: >= AUDIO_LOUD_MIN_BLOCKS blocos (~130 ms) acima de fundo + margem.
 * Nas gravacoes da placa (13/10): silencio 1 % dos segundos, ventilador 0 %,
 * canto 81 %, teclado+canto 83 %.
 *
 * Interesse: segundo com som E a IA com p >= AUDIO_INTEREST_P (algo com
 * cara de voz). A escuta continua so se mantem enquanto houver interesse:
 *   - ciclos -> continua: som (dB) no segundo ligado; a IA nao roda dormindo;
 *   - continua -> ciclos: AUDIO_DUTY_QUIET_HOLD_S sem interesse, depois de
 *     pelo menos AUDIO_MIN_CONTINUOUS_S de escuta (votos da IA), sem risco
 *     ativo e sem gravacao pelo USB.
 * Nos ciclos o microfone fica AUDIO_DUTY_OFF_MS desligado (light sleep) e
 * ~1,25 s ligado. Pior caso: um evento e ouvido ~AUDIO_DUTY_OFF_MS depois.
 */
#ifndef AUDIO_DUTY_ENABLE
#define AUDIO_DUTY_ENABLE            1
#endif
#define AUDIO_DUTY_QUIET_HOLD_S      30
#define AUDIO_DUTY_OFF_MS            3000
#define AUDIO_DUTY_WARMUP_CHUNKS     8       /* ~256 ms descartados ao religar o microfone */
#define AUDIO_LOUD_MARGIN_DB         6.0f
#define AUDIO_LOUD_MIN_BLOCKS        4       /* blocos acima da margem no segundo */
#define AUDIO_INTEREST_P             0.20f   /* IA: "parece voz", bem abaixo do alarme */
#define AUDIO_MIN_CONTINUOUS_S       15      /* ~15 inferencias depois de acordar */
#define AUDIO_LEVEL_CHUNKS           31      /* ~1 s de blocos por avaliacao */
#define AUDIO_FLOOR_FALL             0.30f   /* fundo desce rapido...        */
#define AUDIO_FLOOR_RISE             0.02f   /* ...e sobe devagar (~50 s)    */

#define AUDIO_ML_PLOT_THR_ON         TINYML_RISK_ON_THRESHOLD
#define AUDIO_ML_PLOT_THR_OFF        TINYML_RISK_OFF_THRESHOLD

static volatile float s_latest_mic_db = 0.0f;

/* Escuta em ciclos */
static volatile bool s_duty_mode = false;
/* Teste de energia (audio_ml_set_power_test); no produto ficam sempre true. */
static volatile bool s_mic_wanted = true;
static volatile bool s_infer_wanted = true;
static volatile bool s_duty_allowed = true;
/* audio_ml_config_t.level_log: LVL,uptime_ms,fundo,mediana,4o_maior,som,ciclos */
static bool s_level_log = false;
static float s_floor_db = 0.0f;              /* 0 = ainda nao medido */
static volatile int64_t s_last_loud_us = 0;
static volatile int64_t s_last_interest_us = 0;
static int64_t s_continuous_since_us = 0;
/* Ao dormir: o historico de votos e zerado antes da proxima inferencia, para
 * janelas de antes do sono nao somarem votos com as de depois. */
static volatile bool s_history_reset_req = false;

/* CPU no maximo durante a inferencia (com PM, fora dela a CPU baixa o clock). */
static esp_pm_lock_handle_t s_infer_pm_lock = NULL;

static TaskHandle_t s_capture_task_handle = NULL;
static TaskHandle_t s_infer_task_handle = NULL;

static QueueHandle_t s_free_buffers = NULL;
static QueueHandle_t s_ready_buffers = NULL;
/*
 * [SONO-TAREFAS] Indice falso posto em s_ready_buffers por audio_ml_pause()
 * so para acordar a inferencia (que agora espera ate 10 s por uma janela).
 * Nunca e devolvido para s_free_buffers.
 */
#define AUDIO_WAKE_INDEX 0xFFu

static int16_t *s_pcm_windows = NULL;

static volatile uint32_t s_dropped_chunks = 0;
static volatile uint32_t s_skipped_windows = 0;
static volatile bool s_pause_requested = false;
static volatile bool s_capture_paused = false;
static volatile bool s_infer_paused = false;

static bool s_led_risk_state = false;

/* Contador de pausas: o audio so volta quando todas forem liberadas. */
static portMUX_TYPE s_pause_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_pause_depth = 0;

/* Aviso imediato de mudanca de risco (ver audio_ml_set_risk_callback). */
static audio_ml_risk_callback_t s_risk_callback = NULL;
static void *s_risk_callback_ctx = NULL;
static bool s_last_notified_risk = false;

static inline int16_t pcm24_to_pcm16(int32_t raw)
{
    /*
     * ICS-43434:
     * 24 bits válidos alinhados na parte superior do slot de 32 bits.
     */
    int32_t sample = raw >> 16;

    sample *= AUDIO_ML_DIGITAL_GAIN;

    if (sample > INT16_MAX) {
        sample = INT16_MAX;
    } else if (sample < INT16_MIN) {
        sample = INT16_MIN;
    }

    return (int16_t)sample;
}

/*
 * Nivel sonoro em dB SPL (sem ponderacao A).
 *
 * ICS-43434 (datasheet v1.2): 1 kHz a 94 dB SPL -> -26 dBFS, onde 0 dBFS e
 * uma senoide cujo PICO toca o fundo de escala de 24 bits (2^23).
 * Para uma senoide, RMS = pico / sqrt(2), entao:
 *     dBFS = 20*log10(rms * sqrt(2) / 2^23)
 *     dB SPL = dBFS + 94 + 26 = 20*log10(rms) - 15.46
 * Antes o codigo usava so 20*log10(rms em contagens), que fica ~15.5 dB
 * acima do SPL real (um quarto silencioso aparecia como ~70 dB).
 */
#define MIC_FULL_SCALE_24      8388608.0   /* 2^23 */
#define MIC_SENSITIVITY_DBFS   (-26.0)     /* a 94 dB SPL, 1 kHz */
#define MIC_REF_DB_SPL         94.0
#ifndef MIC_DB_CAL_OFFSET
#define MIC_DB_CAL_OFFSET      0.0         /* ajuste fino contra um decibelimetro */
#endif

static void update_mic_level(
    const int32_t *raw,
    size_t samples)
{
    if (raw == NULL || samples == 0) {
        return;
    }

    /* Remove o nivel DC antes do RMS */
    double mean = 0.0;
    for (size_t i = 0; i < samples; ++i) {
        mean += (double)(raw[i] >> 8);
    }
    mean /= (double)samples;

    double sum_squares = 0.0;
    for (size_t i = 0; i < samples; ++i) {
        const double v = (double)(raw[i] >> 8) - mean;
        sum_squares += v * v;
    }

    const double rms = sqrt(sum_squares / (double)samples);

    if (rms > 0.0) {
        const double dbfs = 20.0 * log10(rms * 1.41421356237 / MIC_FULL_SCALE_24);
        s_latest_mic_db = (float)(dbfs - MIC_SENSITIVITY_DBFS + MIC_REF_DB_SPL + MIC_DB_CAL_OFFSET);
    } else {
        s_latest_mic_db = 0.0f;
    }
}

static esp_err_t read_exact_i2s(
    int32_t *buffer,
    size_t samples)
{
    if (buffer == NULL || samples == 0) {
        return ESP_ERR_INVALID_ARG;
    }

    size_t total_bytes = 0;

    const size_t wanted_bytes =
        samples * sizeof(int32_t);

    while (total_bytes < wanted_bytes) {
        size_t bytes_read = 0;

        esp_err_t err = mic_ics43434_read(
            (int32_t *)((uint8_t *)buffer + total_bytes),
            wanted_bytes - total_bytes,
            &bytes_read);

        if (err != ESP_OK) {
            return err;
        }

        if (bytes_read == 0) {
            return ESP_ERR_TIMEOUT;
        }

        total_bytes += bytes_read;
    }

    return ESP_OK;
}

static int16_t *window_ptr(uint8_t index)
{
    return &s_pcm_windows[
        (size_t)index * AUDIO_ML_WINDOW_SAMPLES
    ];
}

static void risk_led_init(void)
{
    gpio_reset_pin(AUDIO_ML_RISK_LED_GPIO);

    esp_err_t err = gpio_set_direction(
        AUDIO_ML_RISK_LED_GPIO,
        GPIO_MODE_OUTPUT);

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "Falha configurando LED GPIO%d: %s",
            AUDIO_ML_RISK_LED_GPIO,
            esp_err_to_name(err));
        return;
    }

    gpio_set_level(
        AUDIO_ML_RISK_LED_GPIO,
        AUDIO_ML_LED_INACTIVE_LEVEL);

    s_led_risk_state = false;

    ESP_LOGI(
        TAG,
        "LED de risco configurado no GPIO%d",
        AUDIO_ML_RISK_LED_GPIO);
}

static void risk_led_update(void)
{
#if APP_POWER_TEST
    return;   /* GPIO15 e o marcador de fase do teste de energia */
#endif
    tinyml_risk_status_t status = {0};

    esp_err_t err =
        tinyml_runtime_get_status(&status);

    if (err != ESP_OK) {
        ESP_LOGW(
            TAG,
            "Falha lendo estado para LED: %s",
            esp_err_to_name(err));
        return;
    }

    if (status.risk_active == s_led_risk_state) {
        return;
    }

    s_led_risk_state = status.risk_active;

    gpio_set_level(
        AUDIO_ML_RISK_LED_GPIO,
        s_led_risk_state
            ? AUDIO_ML_LED_ACTIVE_LEVEL
            : AUDIO_ML_LED_INACTIVE_LEVEL);

    ESP_LOGI(
        TAG,
        "LED de risco: %s",
        s_led_risk_state
            ? "LIGADO"
            : "DESLIGADO");
}

/*
 * Chamado logo depois de cada inferencia. Dispara o callback somente na
 * borda (mudanca de estado), para o alerta ser enviado uma unica vez.
 */
static void notify_risk_change(void)
{
    tinyml_risk_status_t status = {0};

    if (tinyml_runtime_get_status(&status) != ESP_OK) {
        return;
    }

    if (status.risk_active == s_last_notified_risk) {
        return;
    }

    s_last_notified_risk = status.risk_active;

    const audio_ml_risk_callback_t callback = s_risk_callback;
    if (callback != NULL) {
        callback(status.risk_active, s_risk_callback_ctx);
    }
}

#if AUDIO_ML_SERIAL_PLOT
/* Uma linha CSV por inferencia; o limiar mostrado e o que vale para o
 * proximo voto (liga = 0.415 quando NORMAL, mantem = 0.400 quando RISCO). */
static void plot_emit_line(int64_t infer_us)
{
    tinyml_risk_status_t st = {0};
    if (tinyml_runtime_get_status(&st) != ESP_OK) {
        return;
    }
    printf("AI,%lld,%lu,%.4f,%.4f,%u,%u,%d,%.3f,%.1f,%.1f,%.1f,%.1f\n",
           (long long)(esp_timer_get_time() / 1000LL),
           (unsigned long)st.inference_count,
           st.probability,
           st.history_average,
           (unsigned)st.positive_votes,
           (unsigned)st.history_count,
           st.risk_active ? 1 : 0,
           st.risk_active ? AUDIO_ML_PLOT_THR_OFF : AUDIO_ML_PLOT_THR_ON,
           s_latest_mic_db,
           (double)infer_us / 1000.0,
           (double)st.feature_us / 1000.0,
           (double)st.invoke_us / 1000.0);
}
#endif

static void audio_infer_task(void *arg)
{
    (void)arg;

    uint8_t buffer_index = 0;
    uint32_t received_windows = 0;

    ESP_LOGI(
        TAG,
        "Inferencia configurada: 1 a cada %d janela(s)",
        AUDIO_ML_INFERENCE_DIVIDER);

    /* Watchdog: se a inferencia travar (> CONFIG_ESP_TASK_WDT_TIMEOUT_S), reinicia. */
    esp_task_wdt_add(NULL);

    while (1) {
        esp_task_wdt_reset();
        if (s_pause_requested) {
            s_infer_paused = true;

            /*
             * Devolve janelas antigas enquanto a captura termina de pausar.
             * Assim a inferencia recomeca somente com audio posterior ao MQTT.
             */
            while (s_pause_requested) {
                esp_task_wdt_reset();
                if (uxQueueSpacesAvailable(s_free_buffers) > 0U &&
                    xQueueReceive(
                        s_ready_buffers,
                        &buffer_index,
                        0) == pdTRUE &&
                    buffer_index != AUDIO_WAKE_INDEX) {
                    xQueueSend(
                        s_free_buffers,
                        &buffer_index,
                        0);
                }

                vTaskDelay(pdMS_TO_TICKS(10));
            }

            s_infer_paused = false;
            continue;
        }

        /*
         * [SONO-TAREFAS] Espera a proxima janela por ate 10 s (antes 250 ms:
         * 4 acordares/s a toa na escuta em ciclos, quando nao chega audio).
         * 10 s fica abaixo do watchdog (30 s). Pedido de pausa acorda na hora
         * pelo AUDIO_WAKE_INDEX. Para voltar: pdMS_TO_TICKS(250).
         */
        if (xQueueReceive(
                s_ready_buffers,
                &buffer_index,
                pdMS_TO_TICKS(10000)) != pdTRUE) {
            continue;
        }
        if (buffer_index == AUDIO_WAKE_INDEX) {
            continue;   /* so acordou para ver a pausa */
        }

        ++received_windows;

        /*
         * Com divisor 2:
         *
         * Janela 1: processada
         * Janela 2: ignorada
         * Janela 3: processada
         * Janela 4: ignorada
         */
        const bool should_run_inference =
            (((received_windows - 1U) %
              AUDIO_ML_INFERENCE_DIVIDER) == 0U);

        if (!should_run_inference || !s_infer_wanted) {
            ++s_skipped_windows;

            xQueueSend(
                s_free_buffers,
                &buffer_index,
                portMAX_DELAY);

            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        if (s_history_reset_req) {
            s_history_reset_req = false;
            tinyml_runtime_reset_history();
        }

        if (s_infer_pm_lock != NULL) {
            esp_pm_lock_acquire(s_infer_pm_lock);
        }
        const int64_t infer_t0_us = esp_timer_get_time();
        esp_err_t err =
            tinyml_runtime_infer_pcm16(
                window_ptr(buffer_index),
                AUDIO_ML_WINDOW_SAMPLES);
        const int64_t infer_us = esp_timer_get_time() - infer_t0_us;
        if (s_infer_pm_lock != NULL) {
            esp_pm_lock_release(s_infer_pm_lock);
        }

        if (err != ESP_OK) {
            ESP_LOGE(
                TAG,
                "Inferencia TinyML falhou: %s",
                esp_err_to_name(err));
        } else {
            /*
             * Atualiza o LED imediatamente após a IA atualizar
             * o estado temporal de risco.
             */
            risk_led_update();

            /* Interesse: a IA achou algo com cara de voz num trecho com som. */
            tinyml_risk_status_t st = {0};
            if (tinyml_runtime_get_status(&st) == ESP_OK &&
                st.probability >= AUDIO_INTEREST_P &&
                (esp_timer_get_time() - s_last_loud_us) <= 2000000LL) {
                s_last_interest_us = esp_timer_get_time();
            }

            /*
             * Avisa imediatamente a task de alerta quando o estado muda.
             * O callback apenas notifica; a inferencia continua sem esperar
             * o envio MQTT.
             */
            notify_risk_change();

#if AUDIO_ML_SERIAL_PLOT
            plot_emit_line(infer_us);
#endif
        }

        /*
         * Libera o buffer somente depois da inferência.
         */
        xQueueSend(
            s_free_buffers,
            &buffer_index,
            portMAX_DELAY);

        /*
         * Dá tempo para a tarefa IDLE executar e alimentar
         * o Task Watchdog.
         */
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

#if AUDIO_ML_STREAM
typedef struct {
    uint32_t seq;
    int16_t pcm[AUDIO_ML_CHUNK_SAMPLES];
} stream_chunk_t;

static QueueHandle_t s_stream_queue = NULL;
static volatile bool s_stream_on = false;
static uint32_t s_stream_seq = 0;
static uint32_t s_stream_dropped = 0;

static uint16_t crc16_ccitt(const uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        crc ^= (uint16_t)d[i] << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static size_t base64_encode(const uint8_t *in, size_t n, char *out)
{
    static const char tbl[] =
        "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t o = 0;
    size_t i = 0;
    for (; i + 2 < n; i += 3) {
        const uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | in[i + 2];
        out[o++] = tbl[(v >> 18) & 63];
        out[o++] = tbl[(v >> 12) & 63];
        out[o++] = tbl[(v >> 6) & 63];
        out[o++] = tbl[v & 63];
    }
    if (i < n) {
        uint32_t v = (uint32_t)in[i] << 16;
        if (i + 1 < n) {
            v |= (uint32_t)in[i + 1] << 8;
        }
        out[o++] = tbl[(v >> 18) & 63];
        out[o++] = tbl[(v >> 12) & 63];
        out[o++] = (i + 1 < n) ? tbl[(v >> 6) & 63] : '=';
        out[o++] = '=';
    }
    out[o] = '\0';
    return o;
}

/* Chamado pela captura a cada bloco; nunca bloqueia. */
static void stream_push(const int32_t *raw, size_t samples)
{
    if (!s_stream_on || s_stream_queue == NULL) {
        return;
    }
    static stream_chunk_t chunk;           /* so a tarefa de captura usa */
    chunk.seq = s_stream_seq++;
    for (size_t i = 0; i < samples; ++i) {
        chunk.pcm[i] = pcm24_to_pcm16(raw[i]);
    }
    if (xQueueSend(s_stream_queue, &chunk, 0) != pdTRUE) {
        ++s_stream_dropped;                /* o PC ve o buraco pelo seq */
    }
}

/* Pedidos vindos do PC; a tarefa de envio e quem imprime as respostas. */
static volatile bool s_stream_req_start = false;
static volatile bool s_stream_req_stop = false;
static TaskHandle_t s_stream_task_handle = NULL;

static void audio_stream_task(void *arg)
{
    (void)arg;
    static stream_chunk_t chunk;
    static char b64[((AUDIO_ML_CHUNK_SAMPLES * 2 + 2) / 3) * 4 + 4];

    while (1) {
        if (s_stream_req_start) {
            s_stream_req_start = false;
            xQueueReset(s_stream_queue);
            s_stream_dropped = 0;
            s_stream_on = true;
            /* Durante a gravacao so avisos/erros no log: sobra banda na USB
             * para o audio (~43 KB/s) e as linhas AUD nao disputam a saida. */
            esp_log_level_set("*", ESP_LOG_WARN);
            printf("AUDSTART,%lu,%d\n", (unsigned long)s_stream_seq, 16000);
        }
        if (s_stream_req_stop) {
            s_stream_req_stop = false;
            s_stream_on = false;
            esp_log_level_set("*", ESP_LOG_INFO);
            printf("AUDSTOP,%lu,%lu\n", (unsigned long)s_stream_seq,
                   (unsigned long)s_stream_dropped);
        }
        /*
         * [SONO-TAREFAS] Sem gravacao, dorme ate a tarefa de comandos avisar
         * ("S"/"X"). Antes acordava 2x/s so para conferir.
         * Para voltar: tirar este if (o xQueueReceive usava 500 ms parado).
         */
        if (!s_stream_on) {
            (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
            continue;
        }
        if (xQueueReceive(s_stream_queue, &chunk, pdMS_TO_TICKS(50)) != pdTRUE) {
            continue;
        }
        if (!s_stream_on) {
            continue;
        }
        const uint8_t *bytes = (const uint8_t *)chunk.pcm;   /* RISC-V: little-endian */
        const size_t nbytes = sizeof(chunk.pcm);
        const uint16_t crc = crc16_ccitt(bytes, nbytes);
        base64_encode(bytes, nbytes, b64);
        printf("AUD,%lu,%04x,%s\n", (unsigned long)chunk.seq, crc, b64);
    }
}

/* Le comandos do PC: "S" liga a gravacao, "X" desliga. So sinaliza. */
static void audio_stream_cmd_task(void *arg)
{
    (void)arg;
    while (1) {
        const int c = fgetc(stdin);
        if (c == EOF) {
            clearerr(stdin);
            /* [SONO-TAREFAS] 1 s (antes 200 ms): a gravacao comeca ate 1 s
             * depois do "S". Para voltar: 200. */
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }
        if (c == 'S') {
            s_stream_req_start = true;
        } else if (c == 'X') {
            s_stream_req_stop = true;
        } else {
            continue;
        }
        if (s_stream_task_handle != NULL) {
            xTaskNotifyGive(s_stream_task_handle);
        }
    }
}
#endif /* AUDIO_ML_STREAM */

#if AUDIO_ML_STREAM
#define STREAM_ACTIVE() (s_stream_on)
#else
#define STREAM_ACTIVE() (false)
#endif

/*
 * Avalia ~1 s de blocos: atualiza o fundo e diz se houve som acima dele.
 */
static bool level_second_done(float *db, int n)
{
    for (int i = 1; i < n; ++i) {               /* insercao: n = 31 */
        const float v = db[i];
        int j = i - 1;
        while (j >= 0 && db[j] > v) {
            db[j + 1] = db[j];
            --j;
        }
        db[j + 1] = v;
    }
    const float median = db[n / 2];
    const float kth = db[n - AUDIO_LOUD_MIN_BLOCKS];

    if (s_floor_db <= 0.0f) {
        s_floor_db = median;
    } else {
        const float k = (median < s_floor_db) ? AUDIO_FLOOR_FALL : AUDIO_FLOOR_RISE;
        s_floor_db += k * (median - s_floor_db);
    }
    const bool loud = kth >= s_floor_db + AUDIO_LOUD_MARGIN_DB;
    if (loud) {
        s_last_loud_us = esp_timer_get_time();
    }
    if (s_level_log) {
        printf("LVL,%" PRIu64 ",%.1f,%.1f,%.1f,%d,%d\n", (uint64_t)(esp_timer_get_time() / 1000LL),
               (double)s_floor_db, (double)median, (double)kth, loud ? 1 : 0, s_duty_mode ? 1 : 0);
    }
    return loud;
}

/* Escuta continua comeca (boot, som no segundo ligado, risco, gravacao). */
static void continuous_start(void)
{
    s_duty_mode = false;
    s_continuous_since_us = esp_timer_get_time();
}

static bool no_interest_for_hold(void)
{
    const int64_t now = esp_timer_get_time();
    return (now - s_continuous_since_us) >= (int64_t)AUDIO_MIN_CONTINUOUS_S * 1000000LL &&
           (now - s_last_interest_us) >= (int64_t)AUDIO_DUTY_QUIET_HOLD_S * 1000000LL;
}

/*
 * Gancho da escuta em ciclos: chamado a cada AUDIO_DUTY_HOOK_EVERY janelas
 * ligadas (~4,25 s cada, ~17 s com 4), logo ao religar o microfone, quando o
 * chip ja esta acordado. O main.c usa para o pulso do GPIO20. Fraco: sem
 * implementacao, nao faz nada.
 */
#define AUDIO_DUTY_HOOK_EVERY        4

__attribute__((weak)) void audio_ml_duty_window_hook(void)
{
}

/*
 * Microfone desligado por AUDIO_DUTY_OFF_MS (o chip pode dormir), depois
 * religa e descarta o inicio. Dorme o periodo inteiro de uma vez (antes
 * acordava a cada 250 ms so para conferir pausa/gravacao: ~1 mA a mais).
 * Pausa do MQTT e gravacao pelo USB sao vistas ao fim do periodo (<= 3 s).
 */
static void duty_mic_off_period(int32_t *raw_buffer)
{
    static unsigned s_windows_since_hook = 0;

    mic_ics43434_set_enabled(false);
    esp_task_wdt_reset();
    if (!s_pause_requested && !STREAM_ACTIVE()) {
        vTaskDelay(pdMS_TO_TICKS(AUDIO_DUTY_OFF_MS));
    }
    esp_task_wdt_reset();
    mic_ics43434_set_enabled(true);

    if (++s_windows_since_hook >= AUDIO_DUTY_HOOK_EVERY) {
        s_windows_since_hook = 0;
        audio_ml_duty_window_hook();
    }

    for (int i = 0; i < AUDIO_DUTY_WARMUP_CHUNKS; ++i) {
        if (read_exact_i2s(raw_buffer, AUDIO_ML_CHUNK_SAMPLES) != ESP_OK) {
            break;
        }
    }
}

static void audio_capture_task(void *arg)
{
    (void)arg;

    int32_t *raw_buffer = heap_caps_malloc(
        AUDIO_ML_CHUNK_SAMPLES * sizeof(int32_t),
        MALLOC_CAP_8BIT);

    if (raw_buffer == NULL) {
        ESP_LOGE(
            TAG,
            "Sem memoria para buffer I2S");

        s_capture_task_handle = NULL;

        vTaskDelete(NULL);
        return;
    }

    uint8_t current_buffer = 0;

    bool have_buffer =
        (xQueueReceive(
             s_free_buffers,
             &current_buffer,
             portMAX_DELAY) == pdTRUE);

    size_t window_fill = 0;

    ESP_LOGI(
        TAG,
        "Captura continua ativa: 16 kHz PCM16, "
        "chunk=%d, double-buffer=%d x %d amostras",
        AUDIO_ML_CHUNK_SAMPLES,
        AUDIO_ML_BUFFER_COUNT,
        AUDIO_ML_WINDOW_SAMPLES);

    /* Watchdog: a captura volta aqui a cada bloco de 32 ms (ou 1 s se o I2S falhar). */
    esp_task_wdt_add(NULL);

    int level_chunks = 0;
    float sec_db[AUDIO_LEVEL_CHUNKS];
    continuous_start();
    bool mic_running = true;

    while (1) {
        esp_task_wdt_reset();

        if (s_duty_mode && (STREAM_ACTIVE() || s_last_notified_risk || !s_duty_allowed)) {
            continuous_start();
            ESP_LOGI(TAG, "Escuta continua (gravacao/risco/teste)");
        }

        if (s_pause_requested) {
            /* Descarta a janela parcial para nao misturar antes/depois do MQTT. */
            window_fill = 0;
            s_capture_paused = true;

            while (s_pause_requested) {
                esp_task_wdt_reset();
                vTaskDelay(pdMS_TO_TICKS(10));
            }

            s_capture_paused = false;
            continue;
        }

        /* Teste de energia: microfone parado enquanto a fase pedir. */
        if (!s_mic_wanted) {
            if (mic_running) {
                mic_ics43434_set_enabled(false);
                mic_running = false;
                window_fill = 0;
            }
            esp_task_wdt_reset();
            vTaskDelay(pdMS_TO_TICKS(250));
            continue;
        }
        if (!mic_running) {
            mic_ics43434_set_enabled(true);
            mic_running = true;
            for (int i = 0; i < AUDIO_DUTY_WARMUP_CHUNKS; ++i) {
                if (read_exact_i2s(raw_buffer, AUDIO_ML_CHUNK_SAMPLES) != ESP_OK) {
                    break;
                }
            }
            level_chunks = 0;
            continuous_start();
        }

        esp_err_t err = read_exact_i2s(
            raw_buffer,
            AUDIO_ML_CHUNK_SAMPLES);

        if (err != ESP_OK) {
            ESP_LOGW(
                TAG,
                "Falha lendo I2S: %s",
                esp_err_to_name(err));

            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }

        update_mic_level(
            raw_buffer,
            AUDIO_ML_CHUNK_SAMPLES);

        sec_db[level_chunks] = s_latest_mic_db;
        if (++level_chunks >= AUDIO_LEVEL_CHUNKS) {
            const bool loud = level_second_done(sec_db, AUDIO_LEVEL_CHUNKS);
            level_chunks = 0;

#if AUDIO_DUTY_ENABLE
            if (s_duty_mode && loud) {
                /* Som no segundo ligado: volta a escuta continua e este
                 * audio segue para a IA. */
                continuous_start();
                ESP_LOGI(TAG, "Escuta continua (som acima do fundo %.1f dB)", (double)s_floor_db);
            } else if (s_duty_allowed &&
                       (s_duty_mode ||
                        (!s_pause_requested && !STREAM_ACTIVE() && !s_last_notified_risk &&
                         no_interest_for_hold()))) {
                if (!s_duty_mode) {
                    s_duty_mode = true;
                    s_history_reset_req = true;
                    ESP_LOGI(TAG, "Escuta em ciclos (fundo %.1f dB, %d s sem voz/som)",
                             (double)s_floor_db, AUDIO_DUTY_QUIET_HOLD_S);
                }
                /* Segundo silencioso: descarta a janela parcial (sem IA) e
                 * desliga o microfone ate o proximo ciclo. */
                window_fill = 0;
                duty_mic_off_period(raw_buffer);
                continue;
            }
#else
            (void)loud;
#endif
        }

#if AUDIO_ML_STREAM
        /* Todo bloco vai para a gravacao, mesmo se a IA estiver atrasada. */
        stream_push(raw_buffer, AUDIO_ML_CHUNK_SAMPLES);
#endif

        size_t src = 0;

        while (src < AUDIO_ML_CHUNK_SAMPLES) {
            if (!have_buffer) {
                if (xQueueReceive(
                        s_free_buffers,
                        &current_buffer,
                        0) == pdTRUE) {
                    have_buffer = true;
                    window_fill = 0;
                } else {
                    /*
                     * A inferência ainda não liberou um buffer.
                     * O I2S continua sendo lido para não travar
                     * o DMA, mas este trecho é descartado.
                     */
                    ++s_dropped_chunks;

                    if ((s_dropped_chunks % 50U) == 1U) {
                        ESP_LOGW(
                            TAG,
                            "ML atrasado: descartando audio. "
                            "chunks perdidos=%lu",
                            (unsigned long)s_dropped_chunks);
                    }

                    break;
                }
            }

            const size_t space =
                AUDIO_ML_WINDOW_SAMPLES -
                window_fill;

            const size_t remaining =
                AUDIO_ML_CHUNK_SAMPLES -
                src;

            const size_t copy_count =
                (space < remaining)
                    ? space
                    : remaining;

            int16_t *dst =
                window_ptr(current_buffer);

            for (size_t i = 0; i < copy_count; ++i) {
                dst[window_fill + i] =
                    pcm24_to_pcm16(
                        raw_buffer[src + i]);
            }

            window_fill += copy_count;
            src += copy_count;

            if (window_fill ==
                AUDIO_ML_WINDOW_SAMPLES) {
                if (xQueueSend(
                        s_ready_buffers,
                        &current_buffer,
                        0) != pdTRUE) {
                    ESP_LOGW(
                        TAG,
                        "Fila TinyML cheia; janela descartada");

                    xQueueSend(
                        s_free_buffers,
                        &current_buffer,
                        portMAX_DELAY);
                }

                have_buffer = false;
                window_fill = 0;
            }
        }
    }
}

esp_err_t audio_ml_start(const audio_ml_config_t *config)
{
    if (s_capture_task_handle != NULL ||
        s_infer_task_handle != NULL) {
        return ESP_OK;
    }

    risk_led_init();

    if (config != NULL) {
        s_duty_allowed = config->duty_cycle;
        s_level_log = config->level_log;
    }

    s_pause_requested = false;
    s_capture_paused = false;
    s_infer_paused = false;

    esp_err_t err =
        mic_ics43434_init();

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "Falha ao inicializar ICS-43434: %s",
            esp_err_to_name(err));

        return err;
    }

#if CONFIG_PM_ENABLE
    if (esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "tinyml", &s_infer_pm_lock) != ESP_OK) {
        s_infer_pm_lock = NULL;
    }
#endif

    err = tinyml_runtime_init();

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "Falha ao inicializar runtime TinyML: %s",
            esp_err_to_name(err));

        return err;
    }

    s_pcm_windows = heap_caps_calloc(
        AUDIO_ML_BUFFER_COUNT *
            AUDIO_ML_WINDOW_SAMPLES,
        sizeof(int16_t),
        MALLOC_CAP_8BIT);

    if (s_pcm_windows == NULL) {
        ESP_LOGE(
            TAG,
            "Sem memoria para double-buffer de audio (%u bytes)",
            (unsigned)(
                AUDIO_ML_BUFFER_COUNT *
                AUDIO_ML_WINDOW_SAMPLES *
                sizeof(int16_t)));

        return ESP_ERR_NO_MEM;
    }

    s_free_buffers = xQueueCreate(
        AUDIO_ML_BUFFER_COUNT,
        sizeof(uint8_t));

    s_ready_buffers = xQueueCreate(
        AUDIO_ML_BUFFER_COUNT,
        sizeof(uint8_t));

    if (s_free_buffers == NULL ||
        s_ready_buffers == NULL) {
        ESP_LOGE(
            TAG,
            "Falha criando filas de audio");

        if (s_free_buffers != NULL) {
            vQueueDelete(s_free_buffers);
            s_free_buffers = NULL;
        }

        if (s_ready_buffers != NULL) {
            vQueueDelete(s_ready_buffers);
            s_ready_buffers = NULL;
        }

        free(s_pcm_windows);
        s_pcm_windows = NULL;

        return ESP_ERR_NO_MEM;
    }

    for (uint8_t i = 0;
         i < AUDIO_ML_BUFFER_COUNT;
         ++i) {
        xQueueSend(
            s_free_buffers,
            &i,
            0);
    }

    BaseType_t created = xTaskCreate(
        audio_infer_task,
        "tinyml_infer",
        AUDIO_INFER_STACK_SIZE,
        NULL,
        AUDIO_INFER_PRIORITY,
        &s_infer_task_handle);

    if (created != pdPASS) {
        s_infer_task_handle = NULL;

        ESP_LOGE(
            TAG,
            "Falha criando tarefa de inferencia");

        return ESP_ERR_NO_MEM;
    }

    created = xTaskCreate(
        audio_capture_task,
        "audio_capture",
        AUDIO_CAPTURE_STACK_SIZE,
        NULL,
        AUDIO_CAPTURE_PRIORITY,
        &s_capture_task_handle);

    if (created != pdPASS) {
        s_capture_task_handle = NULL;

        vTaskDelete(s_infer_task_handle);
        s_infer_task_handle = NULL;

        ESP_LOGE(
            TAG,
            "Falha criando tarefa de captura");

        return ESP_ERR_NO_MEM;
    }

#if AUDIO_ML_STREAM
    if (config == NULL || !config->usb_recording) {
        ESP_LOGI(TAG, "Gravacao de audio pelo USB desligada");
    } else if ((s_stream_queue = xQueueCreate(AUDIO_ML_STREAM_QUEUE_LEN, sizeof(stream_chunk_t))) == NULL ||
        xTaskCreate(audio_stream_task, "audio_stream", AUDIO_ML_STREAM_STACK,
                    NULL, AUDIO_ML_STREAM_PRIORITY, &s_stream_task_handle) != pdPASS ||
        xTaskCreate(audio_stream_cmd_task, "audio_cmd", 4096,
                    NULL, AUDIO_ML_STREAM_PRIORITY, NULL) != pdPASS) {
        ESP_LOGW(TAG, "Gravacao de audio indisponivel (sem memoria)");
    } else {
        ESP_LOGI(TAG, "Gravacao de audio pronta: envie 'S' pelo serial para iniciar, 'X' para parar");
    }
#endif

    ESP_LOGI(
        TAG,
        "Pipeline iniciado: capture prio=%d, "
        "infer prio=%d, inferencia a cada %d segundos",
        AUDIO_CAPTURE_PRIORITY,
        AUDIO_INFER_PRIORITY,
        AUDIO_ML_INFERENCE_DIVIDER);

    return ESP_OK;
}

void audio_ml_set_power_test(bool mic, bool inference, bool duty)
{
    s_duty_allowed = duty;
    s_infer_wanted = inference;
    s_mic_wanted = mic;
}

static void release_pause_ref(void)
{
    bool resumed = false;

    portENTER_CRITICAL(&s_pause_mux);
    if (s_pause_depth > 0U) {
        --s_pause_depth;
    }
    if (s_pause_depth == 0U) {
        s_pause_requested = false;
        resumed = true;
    }
    portEXIT_CRITICAL(&s_pause_mux);

    if (resumed) {
        ESP_LOGI(TAG, "Captura I2S e inferencia liberadas");
    }
}

esp_err_t audio_ml_pause(uint32_t timeout_ms)
{
    if (s_capture_task_handle == NULL &&
        s_infer_task_handle == NULL) {
        return ESP_OK;
    }

    portENTER_CRITICAL(&s_pause_mux);
    ++s_pause_depth;
    s_pause_requested = true;
    portEXIT_CRITICAL(&s_pause_mux);

    /* [SONO-TAREFAS] Acorda a inferencia, que pode estar esperando ate 10 s. */
    if (s_ready_buffers != NULL) {
        const uint8_t wake = AUDIO_WAKE_INDEX;
        (void)xQueueSendToFront(s_ready_buffers, &wake, 0);
    }

    const TickType_t start = xTaskGetTickCount();
    const TickType_t timeout_ticks = pdMS_TO_TICKS(timeout_ms);

    while (1) {
        const bool capture_stopped =
            s_capture_task_handle == NULL || s_capture_paused;
        const bool infer_stopped =
            s_infer_task_handle == NULL || s_infer_paused;

        if (capture_stopped && infer_stopped) {
            ESP_LOGI(TAG, "Captura I2S e inferencia pausadas");
            return ESP_OK;
        }

        if ((xTaskGetTickCount() - start) >= timeout_ticks) {
            release_pause_ref();
            ESP_LOGW(TAG, "Timeout pausando pipeline de audio");
            return ESP_ERR_TIMEOUT;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void audio_ml_resume(void)
{
    release_pause_ref();
}

void audio_ml_set_risk_callback(
    audio_ml_risk_callback_t callback,
    void *ctx)
{
    s_risk_callback_ctx = ctx;
    s_risk_callback = callback;
}

float audio_ml_get_db(void)
{
    return s_latest_mic_db;
}

esp_err_t audio_ml_get_risk_status(
    audio_ml_risk_status_t *out_status)
{
    if (out_status == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    tinyml_risk_status_t runtime_status = {0};

    esp_err_t err =
        tinyml_runtime_get_status(
            &runtime_status);

    if (err != ESP_OK) {
        return err;
    }

    out_status->probability =
        runtime_status.probability;

    out_status->history_average =
        runtime_status.history_average;

    out_status->risk_active =
        runtime_status.risk_active;

    out_status->positive_votes =
        runtime_status.positive_votes;

    out_status->history_count =
        runtime_status.history_count;

    out_status->inference_count =
        runtime_status.inference_count;

    return ESP_OK;
}
