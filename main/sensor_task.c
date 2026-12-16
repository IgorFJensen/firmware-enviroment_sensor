/* main/sensor_task.c
 * Made by Igor Jensen - UFES - LAEEC
 *
 * Revisao out/2026:
 *   - temperatura principal agora vem do SHT40 (+-0.2 C) em vez do DPS368
 *     (+-0.5 C); o DPS368 continua sendo lido e aparece como "T_dps"
 *   - correcao de offset de temperatura (TEMP_OFFSET_C) com recalculo da UR
 *   - limites unificados em env_limits.h: terminal e MQTT usam as MESMAS flags
 *   - leituras com falha nao entram mais como 0 nas medias
 *   - flags de VOC/NOx so valem depois do aquecimento do algoritmo Sensirion
 *   - Gas Index atualizado a cada 1.0 s de fato (antes oscilava entre 1 e 1.5 s)
 *   - saida do terminal reorganizada
 */
#include "sensor_task.h"
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include <time.h>
#include <math.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_openthread.h"
#include "openthread/thread.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"

// Drivers
#include "dps310.h"
#include "sgp41.h"
#include "veml7700.h"
#include "as7341.h"
#include "sht40.h"
#include "audio_ml.h"

#include "mqtt_handler.h"
#include "casa.h"
#include "driver/temperature_sensor.h"
#include "risk_alert.h"
#include "stats_utils.h"
#include "env_limits.h"
#include "esp_timer.h"
#include "esp_task_wdt.h"
#include "power_profile.h"

static const char *TAG = "SENSOR_TASK";

#define SENSOR_TASK_STACK_SIZE 10240
#define SENSOR_TASK_PRIORITY   4
#define SENSOR_PWR_PIN         19
#define MQTT_PAYLOAD_MAX_LEN       1280
#define MQTT_PUBLISH_TIMEOUT_MS    5000
#define AUDIO_PAUSE_TIMEOUT_MS     1500
#define MQTT_PRE_TX_QUIET_MS       100
#define MQTT_POST_TX_GUARD_MS      250

#define BASE_REPEAT                5        /* bursts por ciclo longo        */
#define SAMPLE_INTERVAL_MS         500
#define BURST_DURATION_MS          10000
#define BURST_SAMPLES              (BURST_DURATION_MS / SAMPLE_INTERVAL_MS)

/*
 * SGP41 em modo de baixo consumo, so VOC (o NOx foi descartado): uma tarefa
 * propria mede a cada 10 s exatos (GasIndexAlgorithm_SAMPLING_INTERVAL), com
 * o heater ligado so ~170 ms. Em tarefa separada, o envio MQTT da tarefa de
 * sensores nao atrasa mais o ritmo que o algoritmo da Sensirion espera.
 */
#define SGP_PERIOD_MS              10000
#define SGP_TASK_STACK_SIZE        3072
/* VOC so vale se o SGP41 deu leitura boa ha pouco (2 periodos e meio);
 * senao vai como null. O NOx vai sempre como null. */
#define SGP_STALE_US               25000000LL

/* AS7341: ATIME=29, ASTEP=999 -> fundo de escala (29+1)*(999+1) = 30000 */
#define AS7341_FULL_SCALE          30000.0f

#define CIRCULAR_SIZE 3
#define BURST_CIRCULAR_SIZE 5
static const float INVALID_F = -9999.0f;

/* ----------------------------- terminal ----------------------------- */
#if TERM_USE_COLOR
  #define C_RST  "\033[0m"
  #define C_DIM  "\033[2m"
  #define C_BLD  "\033[1m"
  #define C_RED  "\033[31m"
  #define C_GRN  "\033[32m"
  #define C_YEL  "\033[33m"
  #define C_CYN  "\033[36m"
#else
  #define C_RST  ""
  #define C_DIM  ""
  #define C_BLD  ""
  #define C_RED  ""
  #define C_GRN  ""
  #define C_YEL  ""
  #define C_CYN  ""
#endif
#define LINE_EQ "=============================================================================="
#define LINE_DS "------------------------------------------------------------------------------"

// --- DATA STRUCTURES ---

typedef struct {
    float temp;
    float humid;
    float press;
    float lux;
    float mic_db;
    float voc;
    float nox;
    float f1, f2, f3, f4, f5, f6, f7, f8, clear, nir;
    uint32_t ts;
} longa_t;

typedef struct {
    float temp;            /* SHT40 corrigido (TEMP_OFFSET_C)            */
    float humid;           /* SHT40 recalculada p/ a temperatura corrigida */
    float temp_raw;        /* SHT40 sem correcao                          */
    float humid_raw;
    float temp_dps;        /* temperatura interna do DPS368                */
    float press;
    float lux;
    float mic_db;
    float voc;
    float nox;
    float temp_variance;
    float humidity_variance;
    float f1, f2, f3, f4, f5, f6, f7, f8, clear, nir;
    uint8_t n_sht, n_dps, n_veml, n_as;   /* amostras validas no burst */
    bool as_saturated;
    bool veml_saturated;
    uint32_t timestamp;
} burst_hist_t;

/* Flags calculadas UMA vez e usadas no terminal e no MQTT */
typedef struct {
    bool temp_valid, humid_valid, press_valid, lux_valid;
    bool measurement_valid;     /* todos os 4 acima (compatibilidade MQTT) */
    bool gas_ready;
    bool audio_valid;
    audio_ml_risk_status_t audio;
    float temp_stddev_hist;     /* desvio padrao entre os ultimos bursts */
    bool temp_low, temp_high, temp_out_of_range;
    bool temp_variation;
    bool humid_low, humid_high, humidity_out_of_range;
    bool dark;
    bool voc_elevated;
    bool nox_elevated;
    bool audio_risk;
    bool critical;
} env_flags_t;

// --- GLOBAL STATIC BUFFERS ---

static longa_t longa_buffer[CIRCULAR_SIZE];
static int buffer_head = 0;
static int buffer_count = 0;

static burst_hist_t burst_buffer[BURST_CIRCULAR_SIZE];
static int burst_buffer_head = 0;
static int burst_buffer_count = 0;
/* Amostras por burst: 20 (10 s) no perfil padrao, ULP_SENSOR_SAMPLES no ULP. */
static int s_burst_n = BURST_SAMPLES;
/* Modo produto (sensor_task_start com economy = true). */
static bool s_economy = false;
/* ULP: hora da proxima leitura (esp_timer); 0 = ler ja. */
static int64_t s_ulp_next_us = 0;

// SGP41: escrito pela sgp_task, lido pela tarefa de sensores.
static bool s_sgp41_ready = false;
static volatile int32_t s_last_voc_index = 100;
/* int64 no RV32 sao duas palavras: escrita e leitura protegidas (sgp_task x
 * sensor_task, mesma prioridade com time slicing) para nao ler meio valor. */
static int64_t s_last_sgp_update_us = 0;
static int64_t s_first_sgp_index_us = 0;
static portMUX_TYPE s_sgp_mux = portMUX_INITIALIZER_UNLOCKED;

static void sgp_times_get(int64_t *last_us, int64_t *first_us)
{
    taskENTER_CRITICAL(&s_sgp_mux);
    *last_us = s_last_sgp_update_us;
    *first_us = s_first_sgp_index_us;
    taskEXIT_CRITICAL(&s_sgp_mux);
}
static volatile uint32_t s_sgp_ok_count = 0;
/* Compensacao do SGP41: UR/T locais do SHT40 (sem offset), da tarefa de sensores. */
static volatile bool s_sensors_enabled = true;   /* teste de energia */
static volatile bool s_sensors_idle = false;
static volatile float s_comp_rh = 50.0f;
static volatile float s_comp_t = 25.0f;
static uint32_t s_mqtt_cycle_number = 0;

// --- FORWARD DECLARATIONS ---

static void initialize_hardware(i2c_master_bus_handle_t bus_handle);
static float read_microphone_db(void);
static void execute_short_burst(int burst_index, int total_repeats, burst_hist_t *out_burst_mean);
static void push_burst_to_history(const burst_hist_t *new_burst);
static void evaluate_flags(const burst_hist_t *mean, env_flags_t *f);
static void print_burst_report(const burst_hist_t *mean, const env_flags_t *f, int burst_index, int total_bursts);
static bool publish_burst_mean(const burst_hist_t *mean, const env_flags_t *f, int burst_index, int total_bursts,
                               int age_s);
static void process_long_cycle(const float *sums);

// --- HELPERS ---

static float mean_or_invalid(const float *data, size_t n)
{
    return (stats_count_valid_f(data, n, INVALID_F) > 0)
               ? stats_mean_f(data, n, INVALID_F)
               : INVALID_F;
}

static inline bool is_valid(float v) { return v != INVALID_F; }

/* Pressao de vapor de saturacao (Magnus, hPa) */
static float magnus_es(float t_c)
{
    return 6.112f * expf((17.62f * t_c) / (243.12f + t_c));
}

/*
 * Aplica o offset de temperatura e recalcula a UR mantendo a mesma
 * quantidade de vapor (pressao de vapor constante).
 */
static void apply_temp_calibration(float t_raw, float rh_raw, float *t_out, float *rh_out)
{
    const float t_corr = t_raw - TEMP_OFFSET_C;
    float rh_corr = rh_raw;
    if (TEMP_OFFSET_C != 0.0f) {
        rh_corr = rh_raw * magnus_es(t_raw) / magnus_es(t_corr);
        if (rh_corr > 100.0f) rh_corr = 100.0f;
        if (rh_corr < 0.0f) rh_corr = 0.0f;
    }
    *t_out = t_corr;
    *rh_out = rh_corr;
}

static const char *fmt_val(char *buf, size_t sz, float v, const char *fmt)
{
    if (!is_valid(v)) {
        snprintf(buf, sz, "  ---");
    } else {
        snprintf(buf, sz, fmt, v);
    }
    return buf;
}

static const char *tag_ok(bool bad, bool valid, const char *bad_txt)
{
    static char out[4][48];
    static int k = 0;
    k = (k + 1) & 3;
    if (!valid) {
        snprintf(out[k], sizeof(out[k]), C_DIM "[ sem dado ]" C_RST);
    } else if (bad) {
        snprintf(out[k], sizeof(out[k]), C_RED C_BLD "[ %s ]" C_RST, bad_txt);
    } else {
        snprintf(out[k], sizeof(out[k]), C_GRN "[ OK ]" C_RST);
    }
    return out[k];
}

// --- SGP41 (VOC, 10 s) ---

static void sgp_task(void *arg)
{
    (void)arg;
    esp_task_wdt_add(NULL);
    TickType_t next = xTaskGetTickCount();

    while (1) {
        esp_task_wdt_reset();
        if (!s_sensors_enabled) {
            vTaskDelayUntil(&next, pdMS_TO_TICKS(SGP_PERIOD_MS));
            continue;
        }

        /* Mesmo portao da tarefa de sensores: sem I2C durante o envio de um alerta. */
        risk_alert_sensor_gate_enter();
        int32_t voc = s_last_voc_index;
        const esp_err_t err = sgp41_get_voc_index_low_power(s_comp_rh, s_comp_t, &voc);
        risk_alert_sensor_gate_exit();

        if (err == ESP_OK) {
            const int64_t now_us = esp_timer_get_time();
            s_last_voc_index = voc;
            taskENTER_CRITICAL(&s_sgp_mux);
            s_last_sgp_update_us = now_us;
            if (s_first_sgp_index_us == 0) s_first_sgp_index_us = now_us;
            taskEXIT_CRITICAL(&s_sgp_mux);
            s_sgp_ok_count++;
        } else {
            ESP_LOGW(TAG, "SGP41 falhou: %s", esp_err_to_name(err));
        }

        vTaskDelayUntil(&next, pdMS_TO_TICKS(SGP_PERIOD_MS));
    }
}

// --- MAIN TASK LOOP ---

/*
 * Lote do ULP: cada leitura entra no buffer (RAM; o light sleep a mantem) e o
 * lote so e enviado com ULP_BATCH_SEND leituras: o radio liga uma vez para
 * varias mensagens. Se o envio falhar, as leituras ficam para a proxima vez;
 * com o buffer cheio (ULP_BATCH_MAX) a mais antiga e descartada.
 */
typedef struct {
    burst_hist_t m;
    env_flags_t f;
    int64_t t_us;               /* esp_timer_get_time() da leitura */
} ulp_reading_t;

static ulp_reading_t s_batch[ULP_BATCH_MAX];
static int s_batch_count = 0;

static void ulp_batch_add(const burst_hist_t *m, const env_flags_t *f)
{
    if (s_batch_count == ULP_BATCH_MAX) {
        memmove(&s_batch[0], &s_batch[1], (ULP_BATCH_MAX - 1) * sizeof(s_batch[0]));
        --s_batch_count;
        printf(C_YEL "  LOTE: buffer cheio, leitura mais antiga descartada" C_RST "\n");
    }
    s_batch[s_batch_count].m = *m;
    s_batch[s_batch_count].f = *f;
    s_batch[s_batch_count].t_us = esp_timer_get_time();
    ++s_batch_count;
}

static void ulp_batch_send(void)
{
    if (s_batch_count < ULP_BATCH_SEND) {
        printf(C_DIM "  LOTE: %d/%d leituras guardadas" C_RST "\n", s_batch_count, ULP_BATCH_SEND);
        return;
    }
    const int64_t now = esp_timer_get_time();
    int sent = 0;
    while (sent < s_batch_count) {
        const ulp_reading_t *r = &s_batch[sent];
        const int age_s = (int)((now - r->t_us) / 1000000LL);
        if (!publish_burst_mean(&r->m, &r->f, sent + 1, s_batch_count, age_s)) {
            break;
        }
        ++sent;
        esp_task_wdt_reset();
    }
    if (sent > 0) {
        memmove(&s_batch[0], &s_batch[sent], (size_t)(s_batch_count - sent) * sizeof(s_batch[0]));
        s_batch_count -= sent;
    }
    printf("  LOTE: %d enviada(s), %d pendente(s)\n", sent, s_batch_count);
}

/*
 * Perfil ULP: um burst curto (ULP_SENSOR_SAMPLES a 2 Hz) a cada
 * ULP_SENSOR_PERIOD_S. Entre as leituras a tarefa fica parada e marca
 * s_sensors_idle (usado pelo teste de energia).
 */
static void ulp_sensor_loop(void)
{
    s_burst_n = ULP_SENSOR_SAMPLES;
    while (1) {
        while (!s_sensors_enabled || !sensor_task_ulp_due()) {
            s_sensors_idle = true;
            esp_task_wdt_reset();
            const int64_t left_ms = (s_ulp_next_us - esp_timer_get_time()) / 1000LL;
            vTaskDelay(pdMS_TO_TICKS(left_ms > 2000 ? 2000 : (left_ms < 100 ? 100 : left_ms)));
        }
        s_sensors_idle = false;
        s_ulp_next_us = esp_timer_get_time() + (int64_t)ULP_SENSOR_PERIOD_S * 1000000LL;

        burst_hist_t m;
        env_flags_t flags;
        execute_short_burst(1, 1, &m);
        push_burst_to_history(&m);
        evaluate_flags(&m, &flags);
        print_burst_report(&m, &flags, 1, 1);
        ulp_batch_add(&m, &flags);
        esp_task_wdt_reset();
        ulp_batch_send();
        esp_task_wdt_reset();
    }
}

static void sensor_loop_task(void *pvParameters)
{
    i2c_master_bus_handle_t bus_handle = (i2c_master_bus_handle_t)pvParameters;
    setvbuf(stdout, NULL, _IONBF, 0);

    initialize_hardware(bus_handle);

    if (s_sgp41_ready &&
        xTaskCreate(sgp_task, "sgp_task", SGP_TASK_STACK_SIZE, NULL, SENSOR_TASK_PRIORITY, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Falha criando a tarefa do SGP41");
        s_sgp41_ready = false;
    }

    /*
     * Watchdog (CONFIG_ESP_TASK_WDT_TIMEOUT_S = 30 s, com panico -> reinicio).
     * O pior caso normal sem reset e um envio MQTT (~12 s) ou a espera pelo
     * portao enquanto um alerta e enviado (~12 s); um I2C travado passa disso.
     */
    esp_task_wdt_add(NULL);

    if (s_economy) {
        ulp_sensor_loop();
    }
    casa_init();

    while (1) {
        /* temp, humid, press, lux, mic, voc, nox, f1..f8, clear, nir */
        float sums[17] = {0};
        int   counts[17] = {0};

        for (int base_i = 0; base_i < BASE_REPEAT; ++base_i) {
            burst_hist_t m;
            env_flags_t flags;

            /* Teste de energia: sem leituras ate a fase religar os sensores. */
            while (!s_sensors_enabled) {
                s_sensors_idle = true;
                esp_task_wdt_reset();
                vTaskDelay(pdMS_TO_TICKS(200));
            }
            s_sensors_idle = false;

            // 1. 10 s de amostragem
            execute_short_burst(base_i + 1, BASE_REPEAT, &m);

            // 2. Historico + flags (mesmas para terminal e MQTT)
            push_burst_to_history(&m);
            evaluate_flags(&m, &flags);
            print_burst_report(&m, &flags, base_i + 1, BASE_REPEAT);

            /*
             * develop/igor: sem o envio antigo (sensors/data) a cada 10 s, que
             * pausava audio e sensores. A media de 10 s vai para a IA de
             * ambiente e, com o hub fora, para o buffer offline.
             */
            {
                const time_t now = time(NULL);
                const casa_sample_t cs = {
                    .ts = now > 1700000000 ? (uint32_t)now : 0,
                    .t = is_valid(m.temp) ? m.temp : NAN,
                    .rh = is_valid(m.humid) ? m.humid : NAN,
                    .p = is_valid(m.press) ? m.press / 100.0f : NAN,
                    .lux = is_valid(m.lux) ? m.lux : NAN,
                    .db = is_valid(m.mic_db) ? m.mic_db : NAN,
                    .voc = is_valid(m.voc) ? m.voc : NAN,
                };
                casa_on_burst(&cs);
            }
            esp_task_wdt_reset();

            // 3. Acumula para o ciclo longo (ignorando bursts sem dado)
            const float v[17] = {m.temp, m.humid, m.press, m.lux, m.mic_db, m.voc, m.nox,
                                 m.f1, m.f2, m.f3, m.f4, m.f5, m.f6, m.f7, m.f8, m.clear, m.nir};
            for (int i = 0; i < 17; ++i) {
                if (is_valid(v[i])) { sums[i] += v[i]; counts[i]++; }
            }
        }

        for (int i = 0; i < 17; ++i) {
            sums[i] = (counts[i] > 0) ? sums[i] / (float)counts[i] : INVALID_F;
        }
        process_long_cycle(sums);
    }
}

// --- MODULAR SUBSYSTEM IMPLEMENTATIONS ---
static void initialize_hardware(i2c_master_bus_handle_t bus_handle)
{
    /*
     * GPIO19 (TPS22918) ja foi ligado em app_main e NUNCA e desligado: a placa
     * de sensores (e o microfone) fica sempre alimentada. Aqui so se garante o
     * nivel alto; antes havia um gpio_reset_pin que soltava o pino por instantes.
     */
    gpio_set_level(SENSOR_PWR_PIN, 1);

#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
    gpio_sleep_sel_dis(SENSOR_PWR_PIN);
#endif

    printf("\n" C_CYN LINE_EQ "\n"
           "  EnvSens - inicializando sensores (VCC no GPIO %d)\n"
           "  Norma: %s | T %.0f-%.0f C | UR %.0f-%.0f %% | offset T %.2f C\n"
           LINE_EQ C_RST "\n",
           SENSOR_PWR_PIN, ENV_NORM_NAME,
           FLAG_TEMP_MIN_C, FLAG_TEMP_MAX_C, FLAG_HUMID_MIN_PCT, FLAG_HUMID_MAX_PCT,
           TEMP_OFFSET_C);

    vTaskDelay(pdMS_TO_TICKS(100));

    const bool dps_ok = (dps310_init(bus_handle) == ESP_OK);
    s_sgp41_ready = (sgp41_init(bus_handle) == ESP_OK);
    const bool veml_ok = (veml7700_init(bus_handle) == ESP_OK);
    const bool as_ok = (as7341_init(bus_handle) == ESP_OK);
    const bool sht_ok = (sht40_init(bus_handle) == ESP_OK);

    printf("  Sensores: SHT40 %s | DPS368 %s | SGP41 %s | VEML7700 %s | AS7341 %s\n",
           sht_ok ? C_GRN "OK" C_RST : C_RED "FALHA" C_RST,
           dps_ok ? C_GRN "OK" C_RST : C_RED "FALHA" C_RST,
           s_sgp41_ready ? C_GRN "OK" C_RST : C_RED "FALHA" C_RST,
           veml_ok ? C_GRN "OK" C_RST : C_RED "FALHA" C_RST,
           as_ok ? C_GRN "OK" C_RST : C_RED "FALHA" C_RST);

    float t_dps = 25.0f;
    float p = 0.0f;
    uint16_t als_raw = 0;
    sht40_reading_t h = {
        .temperature = 25.0f,
        .humidity = 50.0f
    };

    vTaskDelay(pdMS_TO_TICKS(100));
    dps310_read(&t_dps, &p);
    const bool sht_first_ok = (sht40_read_data(&h) == ESP_OK);
    veml7700_read_als(&als_raw);

    /* Sem conditioning: ele so serve ao NOx, que nao e usado. */
    if (sht_first_ok) {
        s_comp_rh = h.humidity;
        s_comp_t = h.temperature;
    }

    taskENTER_CRITICAL(&s_sgp_mux);
    s_last_sgp_update_us = 0;
    s_first_sgp_index_us = 0;
    taskEXIT_CRITICAL(&s_sgp_mux);
    s_sgp_ok_count = 0;
    printf(C_CYN LINE_EQ C_RST "\n");
    vTaskDelay(pdMS_TO_TICKS(100));
}

static float read_microphone_db(void)
{
    // O I2S e consumido exclusivamente pela task de captura do pipeline TinyML.
    return audio_ml_get_db();
}

static bool gas_index_ready(void)
{
    int64_t last_us, first_us;
    sgp_times_get(&last_us, &first_us);
    if (!s_sgp41_ready || first_us == 0) return false;
    /* Conditioning com falha nao bloqueia para sempre: depois de 10
     * leituras boas consideramos o sensor operando. */
    return (esp_timer_get_time() - first_us) >= (int64_t)GAS_INDEX_WARMUP_S * 1000000LL;
}

static void evaluate_flags(const burst_hist_t *m, env_flags_t *f);
static void publish_state_v2(const burst_hist_t *m, const env_flags_t *f);

/* develop/igor: contrato v2 a cada 1 s (media das 2 amostras de 500 ms). */
static void publish_second_v2(const float *t, const float *h, const float *p, const float *lux,
                              const float *mic, const float *voc, float f[10][BURST_SAMPLES], int i0)
{
    burst_hist_t sec = {0};
    sec.temp   = mean_or_invalid(t + i0, 2);
    sec.humid  = mean_or_invalid(h + i0, 2);
    sec.press  = mean_or_invalid(p + i0, 2);
    sec.lux    = mean_or_invalid(lux + i0, 2);
    sec.mic_db = stats_mean_f(mic + i0, 2, INVALID_F);
    sec.voc    = mean_or_invalid(voc + i0, 2);
    sec.nox    = INVALID_F;
    sec.f1 = mean_or_invalid(f[0] + i0, 2); sec.f2 = mean_or_invalid(f[1] + i0, 2);
    sec.f3 = mean_or_invalid(f[2] + i0, 2); sec.f4 = mean_or_invalid(f[3] + i0, 2);
    sec.f5 = mean_or_invalid(f[4] + i0, 2); sec.f6 = mean_or_invalid(f[5] + i0, 2);
    sec.f7 = mean_or_invalid(f[6] + i0, 2); sec.f8 = mean_or_invalid(f[7] + i0, 2);
    sec.clear = mean_or_invalid(f[8] + i0, 2);
    sec.nir   = mean_or_invalid(f[9] + i0, 2);
    env_flags_t fl;
    evaluate_flags(&sec, &fl);
    publish_state_v2(&sec, &fl);
}

static void execute_short_burst(int burst_index, int total_repeats, burst_hist_t *out)
{
    float b_temp[BURST_SAMPLES], b_hum[BURST_SAMPLES];
    float b_temp_raw[BURST_SAMPLES], b_hum_raw[BURST_SAMPLES], b_temp_dps[BURST_SAMPLES];
    float b_press[BURST_SAMPLES], b_mic[BURST_SAMPLES], b_lux[BURST_SAMPLES];
    float b_voc[BURST_SAMPLES], b_nox[BURST_SAMPLES];
    float b_f[10][BURST_SAMPLES];   /* f1..f8, clear, nir */

    bool as_sat = false, veml_sat = false;
    const int n = s_burst_n;
    /* F1..F8 em cada amostra: sempre no modo coleta; no produto so com a macro. */
    const bool spectral = TERM_PRINT_SPECTRAL_SAMPLE || !s_economy;

    printf("\n" C_BLD "BURST %d/%d" C_RST C_DIM "  (%d amostras, %.1f s)" C_RST "\n",
           burst_index, total_repeats, n, n * SAMPLE_INTERVAL_MS / 1000.0);
#if TERM_PRINT_EACH_SAMPLE
    printf(C_DIM "  #  | T(C)  | UR(%%) | T_dps | P(hPa)  |  Lux    | dB   | VOC | NOx | CLR    NIR%s" C_RST "\n",
           spectral ? "  | F1..F8" : "");
#endif

    TickType_t next_sample_tick = xTaskGetTickCount();

    for (int s = 0; s < n; ++s) {
        esp_task_wdt_reset();
        float t_dps = 0.0f, press = 0.0f;
        uint16_t als_raw = 0;
        sht40_reading_t sht = {0};
        as7341_spectral_data_t sp = {0};

        /*
         * Portao dos sensores: se a IA detectar risco, a task de alerta fecha
         * o portao e esta leitura so comeca depois que o alerta for enviado.
         */
        risk_alert_sensor_gate_enter();

        const float current_db = read_microphone_db();

        const esp_err_t dps_ret = dps310_read(&t_dps, &press);
        const esp_err_t veml_ret = veml7700_read_als(&als_raw);
        const esp_err_t sht_ret = sht40_read_data(&sht);
        const esp_err_t as_ret = as7341_read_all_channels(&sp);

        /* Compensacao do SGP41 (lida pela sgp_task a cada 10 s) */
        if (sht_ret == ESP_OK) {
            s_comp_rh = sht.humidity;
            s_comp_t = sht.temperature;
        } else if (dps_ret == ESP_OK) {
            s_comp_t = t_dps;
        }

        risk_alert_sensor_gate_exit();

        if (sht_ret == ESP_OK) {
            b_temp_raw[s] = sht.temperature;
            b_hum_raw[s]  = sht.humidity;
            apply_temp_calibration(sht.temperature, sht.humidity, &b_temp[s], &b_hum[s]);
        } else {
            b_temp_raw[s] = b_hum_raw[s] = b_temp[s] = b_hum[s] = INVALID_F;
        }
        b_temp_dps[s] = (dps_ret == ESP_OK) ? t_dps : INVALID_F;
        b_press[s]    = (dps_ret == ESP_OK) ? press : INVALID_F;
        b_lux[s]      = (veml_ret == ESP_OK) ? veml7700_raw_to_lux(als_raw) : INVALID_F;
        if (veml_ret == ESP_OK && als_raw >= 65535) veml_sat = true;
        b_mic[s]      = current_db;
        int64_t sgp_last_us, sgp_first_us;
        sgp_times_get(&sgp_last_us, &sgp_first_us);
        const bool sgp_fresh = (sgp_last_us != 0) &&
                               (esp_timer_get_time() - sgp_last_us) < SGP_STALE_US;
        /* Indice 0 = algoritmo ainda no blackout inicial (faixa valida 1-500). */
        b_voc[s]      = (sgp_fresh && s_last_voc_index > 0) ? (float)s_last_voc_index : INVALID_F;
        b_nox[s]      = INVALID_F;   /* NOx descartado (modo baixo consumo) */

        const uint16_t spv[10] = {sp.f1, sp.f2, sp.f3, sp.f4, sp.f5, sp.f6, sp.f7, sp.f8, sp.clear, sp.nir};
        for (int c = 0; c < 10; ++c) {
            b_f[c][s] = (as_ret == ESP_OK) ? (float)spv[c] : INVALID_F;
            if (as_ret == ESP_OK && (float)spv[c] >= AS7341_FULL_SCALE) as_sat = true;
        }

#if TERM_PRINT_EACH_SAMPLE
        /* A linha inteira e montada antes e sai num printf so: em pedacos, uma
         * linha "AI," da inferencia caia no meio e o monitor perdia a amostra. */
        char a[12], b[12], c[12], d[12], e[12], f[12];
        char line[192];
        int len = snprintf(line, sizeof line, "  %02d | %5s | %5s | %5s | %7s | %7s | %4.1f | %3s | --- | %5.0f %5.0f",
               s + 1,
               fmt_val(a, sizeof a, b_temp[s], "%5.2f"),
               fmt_val(b, sizeof b, b_hum[s], "%5.1f"),
               fmt_val(c, sizeof c, b_temp_dps[s], "%5.2f"),
               fmt_val(d, sizeof d, is_valid(b_press[s]) ? b_press[s] / 100.0f : INVALID_F, "%7.2f"),
               fmt_val(e, sizeof e, b_lux[s], "%7.1f"),
               current_db, fmt_val(f, sizeof f, b_voc[s], "%3.0f"),
               is_valid(b_f[8][s]) ? b_f[8][s] : 0.0f,
               is_valid(b_f[9][s]) ? b_f[9][s] : 0.0f);
        if (spectral && len > 0 && len < (int)sizeof line) {
            len += snprintf(line + len, sizeof line - len, "  | %.0f %.0f %.0f %.0f %.0f %.0f %.0f %.0f",
                          b_f[0][s], b_f[1][s], b_f[2][s], b_f[3][s], b_f[4][s], b_f[5][s], b_f[6][s], b_f[7][s]);
        }
        (void)len;
        printf("%s\n", line);
#endif

        if ((s % 2) == 1 && mqtt_is_connected()) {
            publish_second_v2(b_temp, b_hum, b_press, b_lux, b_mic, b_voc, b_f, s - 1);
        }

        vTaskDelayUntil(&next_sample_tick, pdMS_TO_TICKS(SAMPLE_INTERVAL_MS));
    }

    out->temp      = mean_or_invalid(b_temp, n);
    out->humid     = mean_or_invalid(b_hum, n);
    out->temp_raw  = mean_or_invalid(b_temp_raw, n);
    out->humid_raw = mean_or_invalid(b_hum_raw, n);
    out->temp_dps  = mean_or_invalid(b_temp_dps, n);
    out->press     = mean_or_invalid(b_press, n);
    out->lux       = mean_or_invalid(b_lux, n);
    out->mic_db    = stats_mean_f(b_mic, n, INVALID_F);
    out->voc       = mean_or_invalid(b_voc, n);
    out->nox       = mean_or_invalid(b_nox, n);
    out->f1    = mean_or_invalid(b_f[0], n);
    out->f2    = mean_or_invalid(b_f[1], n);
    out->f3    = mean_or_invalid(b_f[2], n);
    out->f4    = mean_or_invalid(b_f[3], n);
    out->f5    = mean_or_invalid(b_f[4], n);
    out->f6    = mean_or_invalid(b_f[5], n);
    out->f7    = mean_or_invalid(b_f[6], n);
    out->f8    = mean_or_invalid(b_f[7], n);
    out->clear = mean_or_invalid(b_f[8], n);
    out->nir   = mean_or_invalid(b_f[9], n);
    out->n_sht  = (uint8_t)stats_count_valid_f(b_temp, n, INVALID_F);
    out->n_dps  = (uint8_t)stats_count_valid_f(b_press, n, INVALID_F);
    out->n_veml = (uint8_t)stats_count_valid_f(b_lux, n, INVALID_F);
    out->n_as   = (uint8_t)stats_count_valid_f(b_f[8], n, INVALID_F);
    out->as_saturated   = as_sat;
    out->veml_saturated = veml_sat;
    out->timestamp = (uint32_t)time(NULL);
    out->temp_variance     = stats_variance_f(b_temp, n, INVALID_F);
    out->humidity_variance = stats_variance_f(b_hum, n, INVALID_F);
}

static void push_burst_to_history(const burst_hist_t *new_burst)
{
    burst_buffer[burst_buffer_head] = *new_burst;
    burst_buffer_head = (burst_buffer_head + 1) % BURST_CIRCULAR_SIZE;
    if (burst_buffer_count < BURST_CIRCULAR_SIZE) burst_buffer_count++;
}

static void evaluate_flags(const burst_hist_t *m, env_flags_t *f)
{
    memset(f, 0, sizeof(*f));

    f->temp_valid  = is_valid(m->temp);
    f->humid_valid = is_valid(m->humid);
    f->press_valid = is_valid(m->press);
    f->lux_valid   = is_valid(m->lux);
    f->measurement_valid = f->temp_valid && f->humid_valid && f->press_valid && f->lux_valid;
    f->gas_ready   = gas_index_ready();
    f->audio_valid = (audio_ml_get_risk_status(&f->audio) == ESP_OK);

    /* Variacao entre bursts (historico) */
    float hist[BURST_CIRCULAR_SIZE];
    int n = 0;
    for (int i = 0; i < burst_buffer_count; ++i) {
        if (is_valid(burst_buffer[i].temp)) hist[n++] = burst_buffer[i].temp;
    }
    f->temp_stddev_hist = (n > 1) ? sqrtf(stats_variance_f(hist, n, INVALID_F)) : 0.0f;

    /* Cada flag depende so do proprio sensor (antes, falha no VEML
     * desligava as flags de temperatura e umidade). */
    f->temp_low   = f->temp_valid && m->temp < FLAG_TEMP_MIN_C;
    f->temp_high  = f->temp_valid && m->temp > FLAG_TEMP_MAX_C;
    f->temp_out_of_range = f->temp_low || f->temp_high;
    f->temp_variation    = (n > 1) && f->temp_stddev_hist > FLAG_TEMP_STDDEV_LIMIT_C;

    f->humid_low  = f->humid_valid && m->humid < FLAG_HUMID_MIN_PCT;
    f->humid_high = f->humid_valid && m->humid > FLAG_HUMID_MAX_PCT;
    f->humidity_out_of_range = f->humid_low || f->humid_high;

    f->dark = f->lux_valid && m->lux < FLAG_DARK_LUX;

    /* Antes do aquecimento o indice vale 0/100 fixo e gerava falso alarme */
    f->voc_elevated = f->gas_ready && m->voc >= FLAG_VOC_ELEVATED_INDEX;
    f->nox_elevated = false;   /* NOx descartado (modo baixo consumo) */

    f->audio_risk = f->audio_valid && f->audio.risk_active;

    f->critical = f->temp_out_of_range || f->temp_variation ||
                  f->humidity_out_of_range || f->voc_elevated ||
                  f->nox_elevated || f->audio_risk;
}

static void print_burst_report(const burst_hist_t *m, const env_flags_t *f, int burst_index, int total_bursts)
{
    char v1[16], v2[16], v3[16];

    printf(C_CYN LINE_EQ C_RST "\n");
    printf(C_BLD " RESUMO BURST %d/%d" C_RST "   ciclo MQTT %" PRIu32 "   uptime %" PRIu32 " s   " C_DIM "(%s)" C_RST "\n",
           burst_index, total_bursts, s_mqtt_cycle_number + 1,
           (uint32_t)(esp_timer_get_time() / 1000000LL), ENV_NORM_NAME);
    printf(C_CYN LINE_DS C_RST "\n");

    printf("  Temperatura  %s C   sd %.2f  " C_DIM "(bruto %s | DPS %s)" C_RST "  faixa %.0f-%.0f  %s\n",
           fmt_val(v1, sizeof v1, m->temp, "%6.2f"),
           is_valid(m->temp) ? sqrtf(m->temp_variance) : 0.0f,
           fmt_val(v2, sizeof v2, m->temp_raw, "%.2f"),
           fmt_val(v3, sizeof v3, m->temp_dps, "%.2f"),
           FLAG_TEMP_MIN_C, FLAG_TEMP_MAX_C,
           tag_ok(f->temp_out_of_range, f->temp_valid, f->temp_low ? "FRIO" : "QUENTE"));

    printf("  Umidade      %s %%   sd %.2f  " C_DIM "(bruto %s)" C_RST "              faixa %.0f-%.0f  %s\n",
           fmt_val(v1, sizeof v1, m->humid, "%6.1f"),
           is_valid(m->humid) ? sqrtf(m->humidity_variance) : 0.0f,
           fmt_val(v2, sizeof v2, m->humid_raw, "%.1f"),
           FLAG_HUMID_MIN_PCT, FLAG_HUMID_MAX_PCT,
           tag_ok(f->humidity_out_of_range, f->humid_valid, f->humid_low ? "SECO" : "UMIDO"));

    printf("  Variacao T   %6.2f C (sd ultimos %d bursts)               limite %.1f  %s\n",
           f->temp_stddev_hist, burst_buffer_count, FLAG_TEMP_STDDEV_LIMIT_C,
           tag_ok(f->temp_variation, burst_buffer_count > 1, "PICO"));

    printf("  Pressao      %s hPa\n",
           fmt_val(v1, sizeof v1, is_valid(m->press) ? m->press / 100.0f : INVALID_F, "%7.2f"));

    printf("  Luz          %s lx%s                                      %s\n",
           fmt_val(v1, sizeof v1, m->lux, "%7.1f"),
           m->veml_saturated ? C_YEL " SATURADO" C_RST : "",
           !f->lux_valid ? C_DIM "[ sem dado ]" C_RST
                         : (f->dark ? C_YEL "[ ESCURO ]" C_RST : C_GRN "[ ACESO ]" C_RST));

    printf("  Som          %6.1f dB\n", m->mic_db);

    if (f->gas_ready) {
        printf("  VOC Index    %6.0f      (100 = media 24 h)           alerta >= %.0f  %s\n",
               m->voc, FLAG_VOC_ELEVATED_INDEX, tag_ok(f->voc_elevated, true, "ELEVADO"));
        printf("  NOx Index       ---      " C_DIM "(desativado: SGP41 em baixo consumo)" C_RST "\n");
    } else {
        printf("  VOC          %s " C_YEL "(aquecendo/aprendendo, flag desativada)" C_RST "\n",
               fmt_val(v1, sizeof v1, m->voc, "%6.0f"));
    }

    printf("  Espectro     F1 %.0f  F2 %.0f  F3 %.0f  F4 %.0f  F5 %.0f  F6 %.0f  F7 %.0f  F8 %.0f\n"
           "               CLR %.0f  NIR %.0f%s\n",
           m->f1, m->f2, m->f3, m->f4, m->f5, m->f6, m->f7, m->f8, m->clear, m->nir,
           m->as_saturated ? C_YEL "   SATURADO (reduza ganho do AS7341)" C_RST : "");

    if (f->audio_valid) {
        printf("  IA audio     p=%.3f  media=%.3f  votos %u/%u                     %s\n",
               f->audio.probability, f->audio.history_average,
               f->audio.positive_votes, f->audio.history_count,
               f->audio.risk_active ? C_RED C_BLD "[ RISCO ]" C_RST : C_GRN "[ NORMAL ]" C_RST);
    } else {
        printf("  IA audio     " C_DIM "sem status" C_RST "\n");
    }

    printf(C_DIM "  Leituras ok: SHT40 %u/%d  DPS368 %u/%d  VEML %u/%d  AS7341 %u/%d  SGP41 %s" C_RST "\n",
           m->n_sht, s_burst_n, m->n_dps, s_burst_n, m->n_veml, s_burst_n,
           m->n_as, s_burst_n,
           !s_sgp41_ready ? "falha" : (f->gas_ready ? "pronto" : "aquecendo"));

    /* Historico compacto */
    printf(C_CYN LINE_DS C_RST "\n");
    printf(C_DIM "  Historico   T(C)    UR(%%)   P(hPa)    Lux     dB    VOC  NOx" C_RST "\n");
    for (int i = 0; i < burst_buffer_count; ++i) {
        const int idx = (burst_buffer_head - burst_buffer_count + i + BURST_CIRCULAR_SIZE) % BURST_CIRCULAR_SIZE;
        const burst_hist_t *h = &burst_buffer[idx];
        char a[12], b[12], c[12], d[12];
        char e[12], g[12];
        printf("  %s%d%s        %6s  %6s  %7s  %6s  %5.1f  %4s %4s\n",
               (i == burst_buffer_count - 1) ? C_BLD : "", i + 1, (i == burst_buffer_count - 1) ? " <" C_RST : "  ",
               fmt_val(a, sizeof a, h->temp, "%6.2f"),
               fmt_val(b, sizeof b, h->humid, "%6.1f"),
               fmt_val(c, sizeof c, is_valid(h->press) ? h->press / 100.0f : INVALID_F, "%7.1f"),
               fmt_val(d, sizeof d, h->lux, "%6.0f"),
               h->mic_db,
               fmt_val(e, sizeof e, h->voc, "%4.0f"),
               fmt_val(g, sizeof g, h->nox, "%4.0f"));
    }

    /* Status geral - exatamente as mesmas flags enviadas no MQTT */
    printf(C_CYN LINE_DS C_RST "\n");
    if (!f->critical) {
        printf("  STATUS: " C_GRN C_BLD "OK" C_RST "%s\n",
               f->measurement_valid ? "" : C_YEL "  (algum sensor sem dado)" C_RST);
    } else {
        printf("  STATUS: " C_RED C_BLD "CRITICO" C_RST " ->");
        if (f->temp_low)       printf(" TEMP_BAIXA");
        if (f->temp_high)      printf(" TEMP_ALTA");
        if (f->temp_variation) printf(" VARIACAO_TEMP");
        if (f->humid_low)      printf(" UMIDADE_BAIXA");
        if (f->humid_high)     printf(" UMIDADE_ALTA");
        if (f->voc_elevated)   printf(" VOC");
        if (f->nox_elevated)   printf(" NOX");
        if (f->audio_risk)     printf(" AUDIO_RISCO");
        printf("\n");
    }
    printf(C_CYN LINE_EQ C_RST "\n");
}


/* ---------- Contrato MQTT v2 (docs/casa/arquitetura.md) ----------
 * Leitura compacta em envsens/<id>/state, com indices fisicos (camada 1 da
 * IA de ambiente): ponto de orvalho e indice de calor. */
static float dew_point_c(float t, float rh)
{
    if (!is_valid(t) || !is_valid(rh) || rh <= 0.0f) {
        return INVALID_F;
    }
    const float a = 17.62f, b = 243.12f;   /* Magnus (-45..60 C) */
    const float g = logf(rh / 100.0f) + a * t / (b + t);
    return b * g / (a - g);
}

static float heat_index_c(float t, float rh)
{
    if (!is_valid(t) || !is_valid(rh)) {
        return INVALID_F;
    }
    if (t < 26.7f) {
        return t;   /* abaixo de ~27 C o indice de calor ~= temperatura */
    }
    const float f = t * 9.0f / 5.0f + 32.0f;   /* Rothfusz (NOAA), em F */
    const float hi = -42.379f + 2.04901523f * f + 10.14333127f * rh
                     - 0.22475541f * f * rh - 0.00683783f * f * f
                     - 0.05481717f * rh * rh + 0.00122874f * f * f * rh
                     + 0.00085282f * f * rh * rh - 0.00000199f * f * f * rh * rh;
    return (hi - 32.0f) * 5.0f / 9.0f;
}

/* Temperatura interna do chip: mostra quanto a placa esquenta (diagnostico
 * de autoaquecimento dos sensores). */
static temperature_sensor_handle_t s_tsens = NULL;

static float chip_temp_c(void)
{
    if (s_tsens == NULL) {
        temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 80);
        if (temperature_sensor_install(&cfg, &s_tsens) != ESP_OK ||
            temperature_sensor_enable(s_tsens) != ESP_OK) {
            s_tsens = NULL;
            return INVALID_F;
        }
    }
    float c = INVALID_F;
    return temperature_sensor_get_celsius(s_tsens, &c) == ESP_OK ? c : INVALID_F;
}

static void publish_state_v2(const burst_hist_t *m, const env_flags_t *f)
{
    if (!mqtt_is_connected()) {
        return;
    }
    char tc_s[12];
    char ts_s[24], t_s[12], h_s[12], p_s[12], l_s[12], voc_s[12], nox_s[12], dew_s[12], hi_s[12];
#define JN(buf, v, fmt) (is_valid(v) ? (snprintf(buf, sizeof buf, fmt, (double)(v)), buf) : "null")
#define SP(v) (is_valid(v) ? (v) : 0.0f)
    const time_t now = time(NULL);
    if (now > 1700000000) {
        snprintf(ts_s, sizeof ts_s, "%lld", (long long)now);
    } else {
        strcpy(ts_s, "null");   /* hora ainda nao veio do hub */
    }
    const float press_hpa = is_valid(m->press) ? m->press / 100.0f : INVALID_F;
    char payload[640];
    const int len = snprintf(payload, sizeof payload,
        "{\"ts\":%s,\"up\":%" PRIu32 ",\"tc\":%s,\"t\":%s,\"rh\":%s,\"p\":%s,\"lux\":%s,\"db\":%.1f,"
        "\"voc\":%s,\"nox\":%s,\"dew\":%s,\"hi\":%s,"
        "\"spec\":[%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f,%.0f],\"clr\":%.0f,\"nir\":%.0f,"
        "\"ai_audio\":{\"p\":%.3f,\"avg\":%.3f,\"risk\":%s},"
        "\"flags\":{\"ok\":%s,\"t\":%s,\"rh\":%s,\"voc\":%s,\"nox\":%s,\"crit\":%s}}",
        ts_s, (uint32_t)(esp_timer_get_time() / 1000000LL),
        JN(tc_s, chip_temp_c(), "%.1f"),
        JN(t_s, m->temp, "%.2f"), JN(h_s, m->humid, "%.1f"), JN(p_s, press_hpa, "%.1f"),
        JN(l_s, m->lux, "%.1f"), (double)m->mic_db,
        JN(voc_s, m->voc, "%.0f"), JN(nox_s, m->nox, "%.0f"),
        JN(dew_s, dew_point_c(m->temp, m->humid), "%.1f"),
        JN(hi_s, heat_index_c(m->temp, m->humid), "%.1f"),
        SP(m->f1), SP(m->f2), SP(m->f3), SP(m->f4), SP(m->f5), SP(m->f6), SP(m->f7), SP(m->f8),
        SP(m->clear), SP(m->nir),
        f->audio_valid ? f->audio.probability : 0.0f,
        f->audio_valid ? f->audio.history_average : 0.0f,
        f->audio_risk ? "true" : "false",
        f->measurement_valid ? "true" : "false",
        (f->temp_out_of_range || f->temp_variation) ? "true" : "false",
        f->humidity_out_of_range ? "true" : "false",
        f->voc_elevated ? "true" : "false",
        f->nox_elevated ? "true" : "false",
        f->critical ? "true" : "false");
#undef JN
#undef SP
    if (len > 0 && (size_t)len < sizeof payload) {
        const esp_err_t e = mqtt_publish_state_v2(payload, (size_t)len);
        if (e != ESP_OK) {
            ESP_LOGD(TAG, "v2: envsens/" ENVSENS_ID "/state nao enviado (%s)", esp_err_to_name(e));
        }
    }
}

/* true = confirmado pelo broker (QoS 1). age_s = idade da leitura (lote do ULP). */
static bool publish_burst_mean(
    const burst_hist_t *m,
    const env_flags_t *f,
    int burst_index,
    int total_bursts,
    int age_s)
{
    if (m == NULL || f == NULL) {
        return false;
    }

    ++s_mqtt_cycle_number;

    /* Valores invalidos vao como null no JSON */
    char t_s[16], h_s[16], p_s[16], l_s[16], td_s[16], tr_s[16], voc_s[16], nox_s[16];
#define JNUM(buf, v, fmt) (is_valid(v) ? (snprintf(buf, sizeof buf, fmt, (double)(v)), buf) : "null")

    char payload[MQTT_PAYLOAD_MAX_LEN];
    const int len = snprintf(
        payload,
        sizeof(payload),
        "{"
        "\"device\":\"esp32c6_environment\","
        "\"cycle\":%" PRIu32 ","
        "\"burst\":%d,"
        "\"total_bursts\":%d,"
        "\"samples\":%d,"
        "\"uptime_ms\":%" PRIu64 ","
        "\"age_s\":%d,"
        "\"temperature_c\":%s,"
        "\"humidity_pct\":%s,"
        "\"temperature_raw_c\":%s,"
        "\"temperature_dps_c\":%s,"
        "\"temp_offset_c\":%.2f,"
        "\"pressure_pa\":%s,"
        "\"lux\":%s,"
        "\"mic_db\":%.2f,"
        "\"voc_index\":%s,"
        "\"nox_index\":%s,"
        "\"f1\":%.0f,\"f2\":%.0f,\"f3\":%.0f,\"f4\":%.0f,"
        "\"f5\":%.0f,\"f6\":%.0f,\"f7\":%.0f,\"f8\":%.0f,"
        "\"clear\":%.0f,\"nir\":%.0f,"
        "\"audio_probability\":%.3f,"
        "\"audio_average\":%.3f,"
        "\"audio_votes\":%u,"
        "\"audio_history\":%u,"
        "\"audio_risk\":%s,"
        "\"norm\":\"%s\","
        "\"flags\":{"
        "\"measurement_valid\":%s,"
        "\"audio_status_valid\":%s,"
        "\"gas_sensor_ready\":%s,"
        "\"temperature_out_of_range\":%s,"
        "\"temperature_variation\":%s,"
        "\"humidity_out_of_range\":%s,"
        "\"dark\":%s,"
        "\"voc_elevated\":%s,"
        "\"nox_elevated\":%s,"
        "\"audio_risk\":%s,"
        "\"critical\":%s"
        "}"
        "}",
        s_mqtt_cycle_number,
        burst_index,
        total_bursts,
        s_burst_n,
        (uint64_t)(esp_timer_get_time() / 1000LL),
        age_s,
        JNUM(t_s, m->temp, "%.2f"),
        JNUM(h_s, m->humid, "%.2f"),
        JNUM(tr_s, m->temp_raw, "%.2f"),
        JNUM(td_s, m->temp_dps, "%.2f"),
        TEMP_OFFSET_C,
        JNUM(p_s, m->press, "%.2f"),
        JNUM(l_s, m->lux, "%.2f"),
        m->mic_db,
        JNUM(voc_s, m->voc, "%.1f"),
        JNUM(nox_s, m->nox, "%.1f"),
        is_valid(m->f1) ? m->f1 : 0.0f, is_valid(m->f2) ? m->f2 : 0.0f,
        is_valid(m->f3) ? m->f3 : 0.0f, is_valid(m->f4) ? m->f4 : 0.0f,
        is_valid(m->f5) ? m->f5 : 0.0f, is_valid(m->f6) ? m->f6 : 0.0f,
        is_valid(m->f7) ? m->f7 : 0.0f, is_valid(m->f8) ? m->f8 : 0.0f,
        is_valid(m->clear) ? m->clear : 0.0f,
        is_valid(m->nir) ? m->nir : 0.0f,
        f->audio_valid ? f->audio.probability : 0.0f,
        f->audio_valid ? f->audio.history_average : 0.0f,
        f->audio_valid ? f->audio.positive_votes : 0U,
        f->audio_valid ? f->audio.history_count : 0U,
        f->audio_risk ? "true" : "false",
        ENV_NORM_NAME,
        f->measurement_valid ? "true" : "false",
        f->audio_valid ? "true" : "false",
        f->gas_ready ? "true" : "false",
        f->temp_out_of_range ? "true" : "false",
        f->temp_variation ? "true" : "false",
        f->humidity_out_of_range ? "true" : "false",
        f->dark ? "true" : "false",
        f->voc_elevated ? "true" : "false",
        f->nox_elevated ? "true" : "false",
        f->audio_risk ? "true" : "false",
        f->critical ? "true" : "false");
#undef JNUM

    if (len < 0 || (size_t)len >= sizeof(payload)) {
        ESP_LOGE(TAG, "Payload MQTT excedeu o buffer de %u bytes", (unsigned)sizeof(payload));
        return false;
    }

    if (!mqtt_is_connected()) {
        printf(C_YEL "  MQTT: desconectado, ciclo %" PRIu32 " nao enviado" C_RST "\n",
               s_mqtt_cycle_number);
        return false;
    }

    ESP_LOGD(TAG, "Pausando sensores e audio para envio; ciclo=%" PRIu32, s_mqtt_cycle_number);

    const esp_err_t pause_err = audio_ml_pause(AUDIO_PAUSE_TIMEOUT_MS);
    if (pause_err != ESP_OK) {
        printf(C_YEL "  MQTT: envio cancelado (audio nao pausou: %s)" C_RST "\n",
               esp_err_to_name(pause_err));
        return false;
    }

    /* Janela silenciosa depois da ultima transacao de sensor. */
    vTaskDelay(pdMS_TO_TICKS(MQTT_PRE_TX_QUIET_MS));

    const int64_t t0 = esp_timer_get_time();
    int msg_id = -1;
    const esp_err_t err = mqtt_publish_sensor_data(payload, (size_t)len, MQTT_PUBLISH_TIMEOUT_MS, &msg_id);
    const int64_t dt_ms = (esp_timer_get_time() - t0) / 1000LL;

    if (err == ESP_OK) {
        printf(C_GRN "  MQTT: ciclo %" PRIu32 " enviado e confirmado" C_RST C_DIM
               " (msg_id=%d, %" PRId64 " ms, %d bytes)" C_RST "\n",
               s_mqtt_cycle_number, msg_id, dt_ms, len);
    } else {
        printf(C_RED "  MQTT: falha no ciclo %" PRIu32 ": %s" C_RST "\n",
               s_mqtt_cycle_number, esp_err_to_name(err));
    }

    /* Margem para o radio encerrar os ultimos pacotes antes das leituras. */
    vTaskDelay(pdMS_TO_TICKS(MQTT_POST_TX_GUARD_MS));
    audio_ml_resume();
    return err == ESP_OK;
}

static void process_long_cycle(const float *avg)
{
    longa_t L = {
        .temp = avg[0], .humid = avg[1], .press = avg[2], .lux = avg[3],
        .mic_db = avg[4], .voc = avg[5], .nox = avg[6],
        .f1 = avg[7], .f2 = avg[8], .f3 = avg[9], .f4 = avg[10],
        .f5 = avg[11], .f6 = avg[12], .f7 = avg[13], .f8 = avg[14],
        .clear = avg[15], .nir = avg[16],
        .ts = (uint32_t)time(NULL),
    };

    longa_buffer[buffer_head] = L;
    buffer_head = (buffer_head + 1) % CIRCULAR_SIZE;
    if (buffer_count < CIRCULAR_SIZE) buffer_count++;

    float temp_buf[CIRCULAR_SIZE];
    for (int i = 0; i < buffer_count; ++i) {
        temp_buf[i] = longa_buffer[i].temp;
    }
    const float var_temp_buf = stats_variance_f(temp_buf, buffer_count, INVALID_F);

    char a[16], b[16], c[16], d[16], e[16], g[16];
    printf("\n" C_CYN LINE_EQ "\n" C_RST C_BLD " CICLO LONGO" C_RST "  media de %d bursts (~%d s)\n",
           BASE_REPEAT, BASE_REPEAT * BURST_DURATION_MS / 1000);
    printf("  T %s C | UR %s %% | P %s hPa | Lux %s | %5.1f dB | VOC %s | NOx %s\n",
           fmt_val(a, sizeof a, L.temp, "%.2f"),
           fmt_val(b, sizeof b, L.humid, "%.1f"),
           fmt_val(c, sizeof c, is_valid(L.press) ? L.press / 100.0f : INVALID_F, "%.2f"),
           fmt_val(d, sizeof d, L.lux, "%.1f"),
           is_valid(L.mic_db) ? L.mic_db : 0.0f,
           fmt_val(e, sizeof e, L.voc, "%.0f"),
           fmt_val(g, sizeof g, L.nox, "%.0f"));
    printf("  Ultimos %d ciclos longos: sd T = %.3f C\n", buffer_count, sqrtf(var_temp_buf));
    printf(C_CYN LINE_EQ C_RST "\n");
}

void sensor_task_set_enabled(bool enabled)
{
    s_sensors_enabled = enabled;
}

bool sensor_task_is_idle(void)
{
    return s_sensors_idle;
}

bool sensor_task_ulp_due(void)
{
    return esp_timer_get_time() >= s_ulp_next_us;
}

esp_err_t sensor_task_start(i2c_master_bus_handle_t bus_handle, bool economy)
{
    s_economy = economy;
    BaseType_t res = xTaskCreate(sensor_loop_task, "sensor_task", SENSOR_TASK_STACK_SIZE, bus_handle, SENSOR_TASK_PRIORITY, NULL);
    return (res == pdPASS) ? ESP_OK : ESP_FAIL;
}
