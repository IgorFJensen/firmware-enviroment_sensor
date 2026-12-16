#ifndef MQTT_HANDLER_H
#define MQTT_HANDLER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#include "teste_casa.h"

#if APP_TESTE_CASA
/* TESTE EM CASA: broker MQTT no ESP32-C5 (ver teste_casa.h). */
#define MQTT_BROKER_IP   TESTE_CASA_BROKER_IP
#else
/* Endereco IPv6 do broker (fora da malha Thread, via border router). */
#define MQTT_BROKER_IP   "fd6b:f925:aaf4:3710:2b7a:c448:24b3:235c"
#endif

/* Contrato MQTT v2 (docs/casa/arquitetura.md): id curto do comodo. */
#ifndef ENVSENS_ID
#define ENVSENS_ID "quarto"
#endif
#define MQTT_V2_PREFIX "envsens/" ENVSENS_ID

void mqtt_app_start(void);
bool mqtt_is_connected(void);

/** true depois de mqtt_app_start() (Thread ligado); false com o radio desligado. */
bool mqtt_is_started(void);

/**
 * Publica em sensors/data com QoS 1 e retain, aguardando a confirmacao do
 * broker. Enquanto esta funcao estiver bloqueada, a task chamadora nao inicia
 * novas leituras de sensores.
 */
esp_err_t mqtt_publish_sensor_data(
    const char *payload,
    size_t len,
    uint32_t timeout_ms,
    int *out_msg_id);

/**
 * Publica um alerta em sensors/alert com QoS 1 e retain, aguardando a
 * confirmacao do broker. As publicacoes sao serializadas: se as medias
 * estiverem sendo enviadas, o alerta sai logo em seguida.
 */
esp_err_t mqtt_publish_alert(
    const char *payload,
    size_t len,
    uint32_t timeout_ms,
    int *out_msg_id);

/**
 * Contrato v2: publica a leitura compacta em envsens/<id>/state (QoS 0, sem
 * retain, sem esperar confirmacao). Os topicos antigos continuam em paralelo.
 */
esp_err_t mqtt_publish_state_v2(const char *payload, size_t len);

/** Publica em envsens/<id>/<sub> sem esperar confirmacao (enfileira). */
esp_err_t mqtt_publish_v2(const char *sub, const char *payload, size_t len, int qos);

#ifdef __cplusplus
}
#endif

#endif /* MQTT_HANDLER_H */
