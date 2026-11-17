#include "mqtt_handler.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <inttypes.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_pm.h"
#include "esp_timer.h"
#include "mqtt_client.h"

static const char *TAG = "MQTT_HANDLER";

#define MQTT_BROKER_URI  "mqtt://[" MQTT_BROKER_IP "]:1883"
#define MQTT_USERNAME    "kelvin"
#define MQTT_PASSWORD    "teste"
#define MQTT_CLIENT_ID   "esp32_thread"
#define MQTT_STATE_TOPIC "sensors/data"
#define MQTT_ALERT_TOPIC "sensors/alert"
#define MQTT_STATUS_TOPIC "sensors/status"

/* Keep-alive do boost do IP5306 (ver boost_keepalive_task) */
#ifndef BOOST_KEEPALIVE_S
#define BOOST_KEEPALIVE_S        25     /* < 32 s do IP5306                  */
#endif
#ifndef BOOST_KEEPALIVE_HOLD_MS
#define BOOST_KEEPALIVE_HOLD_MS  1000   /* CPU no maximo durante o pulso     */
#endif
#if BOOST_KEEPALIVE_S > 0
static void boost_keepalive_task(void *arg);
#endif

#define MQTT_CONNECTED_BIT     BIT0
#define MQTT_PUBLISHED_BIT     BIT1
#define MQTT_DISCONNECTED_BIT  BIT2

static esp_mqtt_client_handle_t s_mqtt_client = NULL;
static EventGroupHandle_t s_mqtt_events = NULL;
/* Uma publicacao por vez: os bits de confirmacao sao compartilhados. */
static SemaphoreHandle_t s_publish_mutex = NULL;
static volatile bool s_mqtt_connected = false;
static bool s_mqtt_started = false;

/*
 * Ultimos msg_id confirmados (PUBACK). Antes qualquer PUBACK liberava a espera:
 * a confirmacao atrasada de uma publicacao anterior (que deu timeout) podia
 * "confirmar" a publicacao atual sem o broker ter recebido.
 */
#define ACKED_RING_SIZE 8
static volatile int s_acked_ids[ACKED_RING_SIZE];
static volatile unsigned s_acked_head = 0;
static portMUX_TYPE s_acked_mux = portMUX_INITIALIZER_UNLOCKED;

static void remember_ack(int msg_id)
{
    portENTER_CRITICAL(&s_acked_mux);
    s_acked_ids[s_acked_head % ACKED_RING_SIZE] = msg_id;
    s_acked_head++;
    portEXIT_CRITICAL(&s_acked_mux);
}

static bool was_acked(int msg_id)
{
    bool found = false;
    portENTER_CRITICAL(&s_acked_mux);
    for (int i = 0; i < ACKED_RING_SIZE; ++i) {
        if (s_acked_ids[i] == msg_id) {
            found = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_acked_mux);
    return found;
}

static void mqtt_event_handler(
    void *handler_args,
    esp_event_base_t base,
    int32_t event_id,
    void *event_data)
{
    (void)handler_args;
    (void)base;
    (void)event_id;

    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;
    if (event == NULL) {
        return;
    }

    switch (event->event_id) {
    case MQTT_EVENT_CONNECTED:
        s_mqtt_connected = true;
        if (s_mqtt_events != NULL) {
            xEventGroupClearBits(s_mqtt_events, MQTT_DISCONNECTED_BIT);
            xEventGroupSetBits(s_mqtt_events, MQTT_CONNECTED_BIT);
        }
        ESP_LOGI(TAG, "Conectado ao Broker MQTT");
        break;

    case MQTT_EVENT_DISCONNECTED:
        s_mqtt_connected = false;
        if (s_mqtt_events != NULL) {
            xEventGroupClearBits(s_mqtt_events, MQTT_CONNECTED_BIT);
            xEventGroupSetBits(s_mqtt_events, MQTT_DISCONNECTED_BIT);
        }
        ESP_LOGW(TAG, "Desconectado do Broker MQTT");
        break;

    case MQTT_EVENT_PUBLISHED:
        remember_ack(event->msg_id);
        if (s_mqtt_events != NULL) {
            xEventGroupSetBits(s_mqtt_events, MQTT_PUBLISHED_BIT);
        }
        ESP_LOGI(TAG, "Publicacao confirmada pelo broker: msg_id=%d", event->msg_id);
        break;

    case MQTT_EVENT_ERROR:
        /*
         * So registra. O estado de conexao vem de CONNECTED/DISCONNECTED: quando
         * o erro derruba o TCP, o cliente emite DISCONNECTED logo em seguida.
         * Antes um erro que nao derrubava a conexao bloqueava todos os envios
         * ate um novo CONNECTED, que podia nunca vir.
         */
        ESP_LOGE(TAG, "Erro no MQTT");
        if (event->error_handle != NULL &&
            event->error_handle->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT) {
            ESP_LOGE(TAG, "Erro TCP/TLS (errno): %d",
                     event->error_handle->esp_transport_sock_errno);
        }
        break;

    default:
        break;
    }
}

void mqtt_app_start(void)
{
    if (s_mqtt_started) {
        ESP_LOGD(TAG, "Cliente MQTT ja foi iniciado");
        return;
    }

    if (s_mqtt_events == NULL) {
        s_mqtt_events = xEventGroupCreate();
        if (s_mqtt_events == NULL) {
            ESP_LOGE(TAG, "Sem memoria para eventos MQTT");
            return;
        }
    }

    if (s_publish_mutex == NULL) {
        s_publish_mutex = xSemaphoreCreateMutex();
        if (s_publish_mutex == NULL) {
            ESP_LOGE(TAG, "Sem memoria para mutex de publicacao MQTT");
            return;
        }
    }

    const esp_mqtt_client_config_t mqtt_cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
        .credentials.username = MQTT_USERNAME,
        .credentials.client_id = MQTT_CLIENT_ID,
        .credentials.authentication.password = MQTT_PASSWORD,
        .session.keepalive = 60,
        /*
         * Reenvio de QoS 1 sem PUBACK. O padrao do esp-mqtt e 1 s, mas como
         * Sleepy End Device o PUBACK so chega no proximo poll (1 s): quase
         * toda mensagem era reenviada (duplicatas e mais picos de TX, a causa
         * do brownout). 5 s > 3 polls. Duplicatas que ainda escaparem tem o
         * mesmo alert_seq / cycle e podem ser descartadas no consumidor.
         */
        .session.message_retransmit_timeout = 5000,
    };

    s_mqtt_client = esp_mqtt_client_init(&mqtt_cfg);
    if (s_mqtt_client == NULL) {
        ESP_LOGE(TAG, "Falha criando cliente MQTT");
        return;
    }

    esp_err_t err = esp_mqtt_client_register_event(
        s_mqtt_client,
        ESP_EVENT_ANY_ID,
        mqtt_event_handler,
        NULL);

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha registrando eventos MQTT: %s", esp_err_to_name(err));
        esp_mqtt_client_destroy(s_mqtt_client);
        s_mqtt_client = NULL;
        return;
    }

    err = esp_mqtt_client_start(s_mqtt_client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha iniciando MQTT: %s", esp_err_to_name(err));
        esp_mqtt_client_destroy(s_mqtt_client);
        s_mqtt_client = NULL;
        return;
    }

    s_mqtt_started = true;
    ESP_LOGI(TAG, "Cliente iniciado: %s", MQTT_BROKER_URI);

#if BOOST_KEEPALIVE_S > 0
    static bool keepalive_started = false;
    if (!keepalive_started) {
        keepalive_started = true;
        xTaskCreate(boost_keepalive_task, "boost_ka", 3072, NULL, 2, NULL);
        ESP_LOGW(TAG, "Keep-alive do boost: pulso a cada %d s em %s", BOOST_KEEPALIVE_S, MQTT_STATUS_TOPIC);
    }
#endif
}

bool mqtt_is_connected(void)
{
    return s_mqtt_connected;
}

bool mqtt_is_started(void)
{
    return s_mqtt_started;
}

static esp_err_t publish_and_wait(
    const char *topic,
    const char *payload,
    size_t len,
    uint32_t timeout_ms,
    int *out_msg_id)
{
    xEventGroupClearBits(
        s_mqtt_events,
        MQTT_PUBLISHED_BIT | MQTT_DISCONNECTED_BIT);

    const int msg_id = esp_mqtt_client_publish(
        s_mqtt_client,
        topic,
        payload,
        (int)len,
        1,
        1);

    if (out_msg_id != NULL) {
        *out_msg_id = msg_id;
    }

    if (msg_id < 0) {
        ESP_LOGE(TAG, "Falha enfileirando publicacao em %s", topic);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG,
             "Aguardando confirmacao: topico=%s msg_id=%d bytes=%u",
             topic,
             msg_id,
             (unsigned)len);

    /* Espera o PUBACK DESTE msg_id; PUBACKs de outras mensagens sao ignorados. */
    const TickType_t t0 = xTaskGetTickCount();
    const TickType_t limit = pdMS_TO_TICKS(timeout_ms);
    while (!was_acked(msg_id)) {
        const TickType_t elapsed = xTaskGetTickCount() - t0;
        if (elapsed >= limit) {
            break;
        }
        const EventBits_t bits = xEventGroupWaitBits(
            s_mqtt_events,
            MQTT_PUBLISHED_BIT | MQTT_DISCONNECTED_BIT,
            pdTRUE,
            pdFALSE,
            limit - elapsed);

        if ((bits & MQTT_DISCONNECTED_BIT) != 0U && !was_acked(msg_id)) {
            ESP_LOGW(TAG, "MQTT desconectou durante a publicacao");
            return ESP_ERR_INVALID_STATE;
        }
    }

    if (was_acked(msg_id)) {
        return ESP_OK;
    }

    ESP_LOGW(TAG,
             "Timeout aguardando confirmacao MQTT: msg_id=%d timeout=%lu ms",
             msg_id,
             (unsigned long)timeout_ms);
    return ESP_ERR_TIMEOUT;
}

static esp_err_t publish_serialized(
    const char *topic,
    const char *payload,
    size_t len,
    uint32_t timeout_ms,
    int *out_msg_id)
{
    if (payload == NULL || len == 0U) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_mqtt_connected || s_mqtt_client == NULL ||
        s_mqtt_events == NULL || s_publish_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    /* Espera, no maximo, uma publicacao em andamento terminar. */
    if (xSemaphoreTake(s_publish_mutex, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        ESP_LOGW(TAG, "Outra publicacao ocupou o MQTT por mais de %lu ms",
                 (unsigned long)timeout_ms);
        return ESP_ERR_TIMEOUT;
    }

    const esp_err_t err =
        publish_and_wait(topic, payload, len, timeout_ms, out_msg_id);

    xSemaphoreGive(s_publish_mutex);
    return err;
}

/*
 * MANTER O BOOST DO IP5306 LIGADO (teste): o IP5306 desliga a saida de 5 V
 * quando a carga fica abaixo de ~45 mA por ~32 s. Com o EnvSens dormindo, o
 * consumo medio e baixo e o boost cai; a placa passa a depender da bateria
 * pelo diodo D7 e da brownout no proximo TX. Esta task gera um pulso de carga
 * periodico: CPU no maximo + uma publicacao MQTT QoS 1 (TX, espera do PUBACK
 * com polls rapidos) em sensors/status. O intervalo PRECISA ser menor que os
 * ~32 s do IP5306. 0 desliga.
 */

#if BOOST_KEEPALIVE_S > 0
static void boost_keepalive_task(void *arg)
{
    (void)arg;
    esp_pm_lock_handle_t cpu_lock = NULL;
    esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "boost_ka", &cpu_lock);
    uint32_t n = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(BOOST_KEEPALIVE_S * 1000));
        if (cpu_lock != NULL) {
            esp_pm_lock_acquire(cpu_lock);
        }
        const TickType_t t0 = xTaskGetTickCount();

        if (s_mqtt_connected) {
            char msg[128];
            const int len = snprintf(msg, sizeof(msg),
                                     "{\"device\":\"esp32c6_environment\",\"status\":\"alive\","
                                     "\"n\":%" PRIu32 ",\"uptime_s\":%lld}",
                                     ++n, (long long)(esp_timer_get_time() / 1000000));
            const esp_err_t err = publish_serialized(MQTT_STATUS_TOPIC, msg, (size_t)len, 3000, NULL);
            ESP_LOGI(TAG, "Pulso keep-alive do boost #%" PRIu32 ": %s", n, esp_err_to_name(err));
        }

        /* completa o tempo minimo do pulso com a CPU no maximo */
        const TickType_t held = xTaskGetTickCount() - t0;
        if (held < pdMS_TO_TICKS(BOOST_KEEPALIVE_HOLD_MS)) {
            vTaskDelay(pdMS_TO_TICKS(BOOST_KEEPALIVE_HOLD_MS) - held);
        }
        if (cpu_lock != NULL) {
            esp_pm_lock_release(cpu_lock);
        }
    }
}
#endif

esp_err_t mqtt_publish_sensor_data(
    const char *payload,
    size_t len,
    uint32_t timeout_ms,
    int *out_msg_id)
{
    return publish_serialized(
        MQTT_STATE_TOPIC, payload, len, timeout_ms, out_msg_id);
}

esp_err_t mqtt_publish_alert(
    const char *payload,
    size_t len,
    uint32_t timeout_ms,
    int *out_msg_id)
{
    return publish_serialized(
        MQTT_ALERT_TOPIC, payload, len, timeout_ms, out_msg_id);
}
