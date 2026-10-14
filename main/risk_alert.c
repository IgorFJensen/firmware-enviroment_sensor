/*
 * Alerta imediato de risco detectado pela IA de audio.
 * Made by Igor Jensen - UFES - LAEEC
 */
#include "risk_alert.h"

#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"

#include "audio_ml.h"
#include "mqtt_handler.h"

static const char *TAG = "RISK_ALERT";

/*
 * Prioridades atuais: inferencia=3, sensores=4, OpenThread=5, captura=6.
 * O alerta fica acima dos sensores e da inferencia para interrompe-los.
 */
#define RISK_ALERT_TASK_PRIORITY      5
#define RISK_ALERT_TASK_STACK         4096


#define ALERT_PAYLOAD_MAX_LEN         320
#define ALERT_PUBLISH_TIMEOUT_MS      5000
#define ALERT_RETRY_DELAY_MS          2000
#define ALERT_IDLE_RETRY_MS           30000
#define ALERT_QUEUE_LEN               8
#define ALERT_AUDIO_PAUSE_TIMEOUT_MS  1500
#define ALERT_PRE_TX_QUIET_MS         20
#define ALERT_POST_TX_GUARD_MS        100
/* Folga entre alertas seguidos da fila: deixa as tasks de sensores (prioridade
 * menor) passarem pelo portao, senao 8 envios lentos seguidos passavam de 30 s
 * e o watchdog reiniciava a placa. */
#define ALERT_BETWEEN_SENDS_MS        600
/* Espera no portao em passos, alimentando o watchdog de quem espera. */
#define GATE_WAIT_STEP_MS             5000

/*
 * Fila de alertas pendentes. Antes o alerta desistia apos 3 tentativas de 1 s
 * com o MQTT desconectado (uma reconexao Thread leva mais que isso) e o "fim do
 * risco" podia se perder, deixando "inicio" retido no broker. Agora cada evento
 * fica na fila, em ordem, ate o broker confirmar. Se a fila encher, o mais
 * antigo e descartado.
 */
typedef struct {
    bool risk_active;
    uint32_t seq;
    int64_t detected_us;
    float probability;
    float history_average;
    uint8_t votes;
    uint8_t history;
} alert_event_t;

static alert_event_t s_pending[ALERT_QUEUE_LEN];
static unsigned s_pending_head = 0;   /* indice do mais antigo */
static unsigned s_pending_count = 0;

static TaskHandle_t s_alert_task = NULL;
static SemaphoreHandle_t s_sensor_gate = NULL;
static uint32_t s_alert_sequence = 0;
/* Mudancas de estado da IA, na ordem em que aconteceram. Antes eram dois bits
 * de notificacao (inicio/fim): se "fim" e depois "inicio" chegassem durante um
 * envio, eles eram enfileirados como inicio->fim e o broker ficava com "fim"
 * com o risco ativo. */
static QueueHandle_t s_event_queue = NULL;

void risk_alert_sensor_gate_enter(void)
{
    if (s_sensor_gate == NULL) {
        return;
    }
    /* Quem esta no watchdog (sensores, SGP41) nao pode esperar 30 s parado. */
    const bool in_wdt = (esp_task_wdt_status(NULL) == ESP_OK);
    while (xSemaphoreTake(s_sensor_gate, pdMS_TO_TICKS(GATE_WAIT_STEP_MS)) != pdTRUE) {
        if (in_wdt) {
            esp_task_wdt_reset();
        }
    }
}

void risk_alert_sensor_gate_exit(void)
{
    if (s_sensor_gate != NULL) {
        xSemaphoreGive(s_sensor_gate);
    }
}

/* Roda na task de inferencia: guarda o estado da IA no momento da mudanca e
 * poe na fila, sem bloquear. */
static void on_risk_change(bool risk_active, void *ctx)
{
    (void)ctx;
    if (s_event_queue == NULL) {
        return;
    }

    audio_ml_risk_status_t audio = {0};
    const bool valid = (audio_ml_get_risk_status(&audio) == ESP_OK);
    const alert_event_t ev = {
        .risk_active = risk_active,
        .seq = 0,   /* numerado pela task de alerta */
        .detected_us = esp_timer_get_time(),
        .probability = valid ? audio.probability : 0.0f,
        .history_average = valid ? audio.history_average : 0.0f,
        .votes = valid ? audio.positive_votes : 0U,
        .history = valid ? audio.history_count : 0U,
    };
    if (xQueueSend(s_event_queue, &ev, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Fila de eventos de risco cheia; evento descartado");
    }
}

/* Passa o evento para a fila de envio (a mais antiga e descartada se cheia). */
static void enqueue_event(const alert_event_t *in)
{
    if (s_pending_count == ALERT_QUEUE_LEN) {
        /* Com o radio desligado (sem MQTT) a fila enche sempre: nao polui o log. */
        if (mqtt_is_started()) {
            ESP_LOGW(TAG, "Fila de alertas cheia: descartando o alerta seq=%" PRIu32,
                     s_pending[s_pending_head].seq);
        }
        s_pending_head = (s_pending_head + 1U) % ALERT_QUEUE_LEN;
        --s_pending_count;
    }

    alert_event_t *ev = &s_pending[(s_pending_head + s_pending_count) % ALERT_QUEUE_LEN];
    *ev = *in;
    ev->seq = ++s_alert_sequence;
    if (ev->risk_active) {
        ESP_LOGW(TAG, "IA detectou RISCO: alerta seq=%" PRIu32 " na fila de envio", ev->seq);
    }
    ++s_pending_count;
}

static int build_payload(char *buffer, size_t size, const alert_event_t *ev)
{
    const int64_t now_us = esp_timer_get_time();
    return snprintf(
        buffer,
        size,
        "{"
        "\"device\":\"esp32c6_environment\","
        "\"event\":\"%s\","
        "\"alert_seq\":%" PRIu32 ","
        "\"uptime_ms\":%" PRIu64 ","
        "\"detected_uptime_ms\":%" PRIu64 ","
        "\"delay_ms\":%" PRIu64 ","
        "\"audio_risk\":%s,"
        "\"audio_probability\":%.3f,"
        "\"audio_average\":%.3f,"
        "\"audio_votes\":%u,"
        "\"audio_history\":%u"
        "}",
        ev->risk_active ? "audio_risk_start" : "audio_risk_end",
        ev->seq,
        (uint64_t)(now_us / 1000LL),
        (uint64_t)(ev->detected_us / 1000LL),
        (uint64_t)((now_us - ev->detected_us) / 1000LL),
        ev->risk_active ? "true" : "false",
        ev->probability,
        ev->history_average,
        ev->votes,
        ev->history);
}

/* Uma tentativa de envio do alerta mais antigo da fila. */
static esp_err_t try_send(const alert_event_t *ev)
{
    char payload[ALERT_PAYLOAD_MAX_LEN];
    const int len = build_payload(payload, sizeof(payload), ev);

    if (len < 0 || (size_t)len >= sizeof(payload)) {
        ESP_LOGE(TAG, "Payload do alerta excedeu %u bytes; descartado",
                 (unsigned)sizeof(payload));
        return ESP_ERR_INVALID_SIZE;
    }

    if (!mqtt_is_connected()) {
        return ESP_ERR_INVALID_STATE;
    }

    /* 1. Interrompe os sensores (espera no maximo a leitura atual). */
    risk_alert_sensor_gate_enter();

    /* 2. Pausa o audio, como no envio das medias. */
    const bool audio_paused =
        (audio_ml_pause(ALERT_AUDIO_PAUSE_TIMEOUT_MS) == ESP_OK);
    if (!audio_paused) {
        ESP_LOGW(TAG, "Audio nao pausou; enviando alerta mesmo assim");
    }

    vTaskDelay(pdMS_TO_TICKS(ALERT_PRE_TX_QUIET_MS));

    /* 3. Envia o alerta. */
    int msg_id = -1;
    const esp_err_t err = mqtt_publish_alert(
        payload, (size_t)len, ALERT_PUBLISH_TIMEOUT_MS, &msg_id);

    vTaskDelay(pdMS_TO_TICKS(ALERT_POST_TX_GUARD_MS));

    /* 4. Libera audio e sensores. */
    if (audio_paused) {
        audio_ml_resume();
    }
    risk_alert_sensor_gate_exit();

    if (err == ESP_OK) {
        ESP_LOGW(TAG, "ALERTA %s enviado e confirmado em %" PRId64 " ms (seq=%" PRIu32 ", msg_id=%d)",
                 ev->risk_active ? "RISCO" : "FIM DO RISCO",
                 (esp_timer_get_time() - ev->detected_us) / 1000LL,
                 ev->seq, msg_id);
    } else {
        ESP_LOGW(TAG, "Alerta seq=%" PRIu32 " falhou: %s; nova tentativa em %d ms",
                 ev->seq, esp_err_to_name(err), ALERT_RETRY_DELAY_MS);
    }
    return err;
}

static void risk_alert_task(void *arg)
{
    (void)arg;
    bool warned_offline = false;

    while (1) {
        alert_event_t in;
        /*
         * Sem pendencias: dorme ate a IA notificar. Com pendencias: tenta de novo
         * a cada 2 s (ou 30 s enquanto o MQTT nem foi iniciado, radio desligado).
         */
        const TickType_t wait = (s_pending_count == 0U) ? portMAX_DELAY
                              : mqtt_is_started()       ? pdMS_TO_TICKS(ALERT_RETRY_DELAY_MS)
                                                        : pdMS_TO_TICKS(ALERT_IDLE_RETRY_MS);
        if (xQueueReceive(s_event_queue, &in, wait) == pdTRUE) {
            enqueue_event(&in);
            while (xQueueReceive(s_event_queue, &in, 0) == pdTRUE) {
                enqueue_event(&in);   /* mantem a ordem real dos eventos */
            }
        }

        while (s_pending_count > 0U) {
            const esp_err_t err = try_send(&s_pending[s_pending_head]);
            if (err == ESP_OK || err == ESP_ERR_INVALID_SIZE) {
                s_pending_head = (s_pending_head + 1U) % ALERT_QUEUE_LEN;
                --s_pending_count;
                warned_offline = false;
                if (s_pending_count > 0U) {
                    vTaskDelay(pdMS_TO_TICKS(ALERT_BETWEEN_SENDS_MS));
                    while (xQueueReceive(s_event_queue, &in, 0) == pdTRUE) {
                        enqueue_event(&in);
                    }
                }
                continue;
            }
            if (err == ESP_ERR_INVALID_STATE && !warned_offline && mqtt_is_started()) {
                ESP_LOGW(TAG, "MQTT desconectado: %u alerta(s) aguardando conexao",
                         s_pending_count);
                warned_offline = true;
            }
            break;   /* falhou: espera e tenta de novo, mantendo a ordem */
        }
    }
}

esp_err_t risk_alert_start(void)
{
    if (s_alert_task != NULL) {
        return ESP_OK;
    }

    s_sensor_gate = xSemaphoreCreateMutex();
    s_event_queue = xQueueCreate(ALERT_QUEUE_LEN, sizeof(alert_event_t));
    if (s_sensor_gate == NULL || s_event_queue == NULL) {
        ESP_LOGE(TAG, "Sem memoria para o portao dos sensores / fila de eventos");
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(risk_alert_task,
                    "risk_alert",
                    RISK_ALERT_TASK_STACK,
                    NULL,
                    RISK_ALERT_TASK_PRIORITY,
                    &s_alert_task) != pdPASS) {
        vSemaphoreDelete(s_sensor_gate);
        s_sensor_gate = NULL;
        ESP_LOGE(TAG, "Falha criando task de alerta");
        return ESP_ERR_NO_MEM;
    }

    audio_ml_set_risk_callback(on_risk_change, NULL);

    ESP_LOGI(TAG, "Alerta de risco ativo: topico sensors/alert, prioridade %d",
             RISK_ALERT_TASK_PRIORITY);
    return ESP_OK;
}
