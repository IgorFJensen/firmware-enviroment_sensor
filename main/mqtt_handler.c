#include "mqtt_handler.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include <errno.h>
#include <fcntl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <unistd.h>

#include "esp_log.h"
#include "esp_https_ota.h"
#include "esp_system.h"
#include "esp_openthread.h"
#include "esp_openthread_lock.h"
#include "openthread/ip6.h"
#include "openthread/thread.h"
#include "openthread/thread_ftd.h"
#include "mqtt_client.h"
#include "system_init.h"

static const char *TAG = "MQTT_HANDLER";

#define MQTT_BROKER_URI  "mqtt://[" MQTT_BROKER_IP "]:1883"
#define MQTT_USERNAME    "kelvin"
#define MQTT_PASSWORD    "teste"
#define MQTT_CLIENT_ID   "esp32_thread"
#define MQTT_STATE_TOPIC "sensors/data"
/* develop/igor: so o contrato v2 (os topicos sensors/... sairam) */
#define MQTT_ALERT_TOPIC MQTT_V2_PREFIX "/alert"

/* Contrato v2 */
#define MQTT_V2_STATE_TOPIC  MQTT_V2_PREFIX "/state"
#define MQTT_V2_ALERT_TOPIC  MQTT_V2_PREFIX "/alert"
#define MQTT_V2_STATUS_TOPIC MQTT_V2_PREFIX "/status"
#define MQTT_HUB_TIME_TOPIC  "hub/time"
#define MQTT_V2_OTA_TOPIC    MQTT_V2_PREFIX "/ota"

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
 * Poll rapido enquanto o MQTT nao esta conectado (TCP + CONNACK precisam de
 * respostas do broker). Um voto so, ligado/desligado pelos eventos.
 */
static volatile bool s_connect_vote = false;

static void set_connect_vote(bool on)
{
    if (on != s_connect_vote) {
        s_connect_vote = on;
        thread_poll_fast(on);
    }
}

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

/* ---------------- OTA pela rede ----------------
 * O hub repassa o firmware (http://[hub]:8070/c6.bin). Progresso e resultado
 * em envsens/<id>/ota/status. */
static char s_ota_url[160];
static volatile bool s_ota_running = false;

static void ota_status(const char *msg)
{
    if (s_mqtt_client != NULL && s_mqtt_connected) {
        esp_mqtt_client_enqueue(s_mqtt_client, MQTT_V2_OTA_TOPIC "/status", msg, 0, 1, 0, true);
    }
    ESP_LOGW(TAG, "OTA: %s", msg);
}

static void ota_task(void *arg)
{
    (void)arg;
    char msg[200];
    snprintf(msg, sizeof msg, "{\"state\":\"start\",\"url\":\"%s\"}", s_ota_url);
    ota_status(msg);
    esp_http_client_config_t http = {
        .url = s_ota_url,
        .timeout_ms = 20000,
        .keep_alive_enable = true,
        .buffer_size = 2048,
    };
    esp_https_ota_config_t cfg = { .http_config = &http };
    const esp_err_t err = esp_https_ota(&cfg);
    if (err == ESP_OK) {
        ota_status("{\"state\":\"ok\",\"msg\":\"reiniciando\"}");
        vTaskDelay(pdMS_TO_TICKS(1500));
        esp_restart();
    }
    snprintf(msg, sizeof msg, "{\"state\":\"error\",\"err\":\"%s\"}", esp_err_to_name(err));
    ota_status(msg);
    s_ota_running = false;
    vTaskDelete(NULL);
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
        set_connect_vote(false);
        ESP_LOGI(TAG, "Conectado ao Broker MQTT");
        /* v2: presenca (o LWT troca para offline se a placa sumir) e hora do hub */
        esp_mqtt_client_publish(s_mqtt_client, MQTT_V2_STATUS_TOPIC, "online", 0, 1, 1);
        esp_mqtt_client_subscribe(s_mqtt_client, MQTT_HUB_TIME_TOPIC, 0);
        esp_mqtt_client_subscribe(s_mqtt_client, MQTT_V2_OTA_TOPIC, 1);
        break;

    case MQTT_EVENT_DISCONNECTED:
        s_mqtt_connected = false;
        if (s_mqtt_events != NULL) {
            xEventGroupClearBits(s_mqtt_events, MQTT_CONNECTED_BIT);
            xEventGroupSetBits(s_mqtt_events, MQTT_DISCONNECTED_BIT);
        }
        set_connect_vote(true);
        ESP_LOGW(TAG, "Desconectado do Broker MQTT");
        break;

    case MQTT_EVENT_PUBLISHED:
        remember_ack(event->msg_id);
        if (s_mqtt_events != NULL) {
            xEventGroupSetBits(s_mqtt_events, MQTT_PUBLISHED_BIT);
        }
        ESP_LOGI(TAG, "Publicacao confirmada pelo broker: msg_id=%d", event->msg_id);
        break;

    case MQTT_EVENT_DATA:
        /* envsens/<id>/ota: {"url":"http://..."} -> atualiza o firmware pela rede */
        if (event->topic_len == (int)strlen(MQTT_V2_OTA_TOPIC) &&
            strncmp(event->topic, MQTT_V2_OTA_TOPIC, event->topic_len) == 0 &&
            event->data_len > 10 && event->data_len < 200) {
            char buf[200];
            memcpy(buf, event->data, event->data_len);
            buf[event->data_len] = '\0';
            const char *k = strstr(buf, "\"url\":\"");
            if (k != NULL) {
                k += 7;
                const char *e = strchr(k, '"');
                if (e != NULL && (size_t)(e - k) < sizeof s_ota_url) {
                    memcpy(s_ota_url, k, e - k);
                    s_ota_url[e - k] = '\0';
                    if (!s_ota_running) {
                        s_ota_running = true;
                        xTaskCreate(ota_task, "ota", 8192, NULL, 4, NULL);
                    }
                }
            }
            break;
        }
        /* hub/time: {"ts":1797000000,...} -> acerta o relogio (a placa nao tem SNTP). */
        if (event->topic_len == (int)strlen(MQTT_HUB_TIME_TOPIC) &&
            strncmp(event->topic, MQTT_HUB_TIME_TOPIC, event->topic_len) == 0 &&
            event->data_len > 0 && event->data_len < 96) {
            char buf[96];
            memcpy(buf, event->data, event->data_len);
            buf[event->data_len] = '\0';
            const char *k = strstr(buf, "\"ts\":");
            if (k != NULL) {
                const long long ts = strtoll(k + 5, NULL, 10);
                const time_t now = time(NULL);
                if (ts > 1700000000LL && llabs(ts - (long long)now) > 2) {
                    const struct timeval tv = { .tv_sec = (time_t)ts, .tv_usec = 0 };
                    settimeofday(&tv, NULL);
                    setenv("TZ", "<-03>3", 1);
                    tzset();
                    ESP_LOGI(TAG, "Relogio acertado pela hora do hub (ts=%lld)", ts);
                }
            }
        }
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


/* ---------------- Descoberta do hub (broker) ----------------
 * Com o EnvSens liderando a rede, o hub C5 e FILHO dele. Um filho so registra
 * no pai UM endereco do prefixo mesh-local (o ML-EID, aleatorio); o endereco
 * fixo fdca:5a00::c5 do hub nao e registrado e fica inalcancavel.
 * Entao, quando o MQTT cai: tenta o endereco fixo e, se nao responder, testa
 * os enderecos dos filhos na porta 1883 e usa o primeiro que aceitar TCP. */

#define HUB_PORT 1883
static char s_broker_uri[80] = MQTT_BROKER_URI;

static bool probe_tcp6(const otIp6Address *a)
{
    int s = socket(AF_INET6, SOCK_STREAM, IPPROTO_TCP);
    if (s < 0) {
        return false;
    }
    fcntl(s, F_SETFL, fcntl(s, F_GETFL, 0) | O_NONBLOCK);
    struct sockaddr_in6 to = { .sin6_family = AF_INET6, .sin6_port = htons(HUB_PORT) };
    memcpy(&to.sin6_addr, a->mFields.m8, 16);
    bool ok = false;
    if (connect(s, (struct sockaddr *)&to, sizeof(to)) == 0) {
        ok = true;
    } else if (errno == EINPROGRESS) {
        fd_set w;
        FD_ZERO(&w);
        FD_SET(s, &w);
        struct timeval tv = { .tv_sec = 1, .tv_usec = 500000 };
        if (select(s + 1, NULL, &w, NULL, &tv) > 0) {
            int err = 0;
            socklen_t l = sizeof(err);
            getsockopt(s, SOL_SOCKET, SO_ERROR, &err, &l);
            ok = (err == 0);
        }
    }
    close(s);
    return ok;
}

static bool find_hub(char *uri, size_t sz)
{
    otIp6Address cand[8];
    int n = 0;
    otIp6AddressFromString(MQTT_BROKER_IP, &cand[n++]);   /* fixo primeiro (hub lider) */

    esp_openthread_lock_acquire(portMAX_DELAY);
    otInstance *ot = esp_openthread_get_instance();
    const otDeviceRole role = otThreadGetDeviceRole(ot);
    if (role == OT_DEVICE_ROLE_LEADER || role == OT_DEVICE_ROLE_ROUTER) {
        const uint16_t max = otThreadGetMaxAllowedChildren(ot);
        for (uint16_t i = 0; i < max && n < 8; i++) {
            otChildInfo ci;
            if (otThreadGetChildInfoByIndex(ot, i, &ci) != OT_ERROR_NONE) {
                continue;
            }
            otChildIp6AddressIterator it = OT_CHILD_IP6_ADDRESS_ITERATOR_INIT;
            otIp6Address a;
            while (n < 8 && otThreadGetChildNextIp6Address(ot, i, &it, &a) == OT_ERROR_NONE) {
                cand[n++] = a;
            }
        }
    }
    esp_openthread_lock_release();

    for (int i = 0; i < n; i++) {
        if (probe_tcp6(&cand[i])) {
            char s6[OT_IP6_ADDRESS_STRING_SIZE];
            otIp6AddressToString(&cand[i], s6, sizeof s6);
            snprintf(uri, sz, "mqtt://[%s]:%d", s6, HUB_PORT);
            return true;
        }
    }
    return false;
}

static void hub_finder_task(void *arg)
{
    (void)arg;
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        if (s_mqtt_connected || s_mqtt_client == NULL) {
            continue;
        }
        char uri[80];
        if (find_hub(uri, sizeof uri)) {
            if (strcmp(uri, s_broker_uri) != 0) {
                strlcpy(s_broker_uri, uri, sizeof s_broker_uri);
                esp_mqtt_client_set_uri(s_mqtt_client, s_broker_uri);
                ESP_LOGW(TAG, "Hub encontrado em %s", s_broker_uri);
            }
            esp_mqtt_client_reconnect(s_mqtt_client);
        } else {
            ESP_LOGW(TAG, "Hub MQTT nao encontrado na rede Thread (tentando de novo)");
        }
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
        .session.keepalive = 60,   /* develop/igor: ping normal, placa na tomada */
        /* v2: se a placa sumir, o broker publica "offline" em envsens/<id>/status */
        .session.last_will = {
            .topic = MQTT_V2_STATUS_TOPIC,
            .msg = "offline",
            .msg_len = 0,
            .qos = 1,
            .retain = 1,
        },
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

    set_connect_vote(true);
    err = esp_mqtt_client_start(s_mqtt_client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Falha iniciando MQTT: %s", esp_err_to_name(err));
        set_connect_vote(false);
        esp_mqtt_client_destroy(s_mqtt_client);
        s_mqtt_client = NULL;
        return;
    }

    s_mqtt_started = true;
    xTaskCreate(hub_finder_task, "hub_finder", 4096, NULL, 3, NULL);
    ESP_LOGI(TAG, "Cliente iniciado: %s", MQTT_BROKER_URI);
}

bool mqtt_is_connected(void)
{
    return s_mqtt_connected;
}

bool mqtt_is_started(void)
{
    return s_mqtt_started;
}

static esp_err_t publish_and_wait_inner(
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
        0);   /* sem retain: alerta antigo nao reaparece quando o app conecta */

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

/* Poll rapido so durante o envio + espera do PUBACK. */
static esp_err_t publish_and_wait(
    const char *topic,
    const char *payload,
    size_t len,
    uint32_t timeout_ms,
    int *out_msg_id)
{
    thread_poll_fast(true);
    const esp_err_t err = publish_and_wait_inner(topic, payload, len, timeout_ms, out_msg_id);
    thread_poll_fast(false);
    return err;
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
    const esp_err_t err = publish_serialized(
        MQTT_ALERT_TOPIC, payload, len, timeout_ms, out_msg_id);
    return err;
}

esp_err_t mqtt_publish_state_v2(const char *payload, size_t len)
{
    if (payload == NULL || len == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_mqtt_connected || s_mqtt_client == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    const int id = esp_mqtt_client_enqueue(s_mqtt_client, MQTT_V2_STATE_TOPIC, payload, (int)len, 0, 0, true);
    return id < 0 ? ESP_FAIL : ESP_OK;
}

esp_err_t mqtt_publish_v2(const char *sub, const char *payload, size_t len, int qos)
{
    if (sub == NULL || payload == NULL || len == 0U) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_mqtt_connected || s_mqtt_client == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    char topic[64];
    snprintf(topic, sizeof topic, MQTT_V2_PREFIX "/%s", sub);
    return esp_mqtt_client_enqueue(s_mqtt_client, topic, payload, (int)len, qos, 0, true) < 0
               ? ESP_FAIL : ESP_OK;
}
