#include "system_init.h"
#include "esp_openthread.h"
#include "esp_openthread_cli.h"
#include "esp_openthread_netif_glue.h"
#include "esp_openthread_lock.h"
#include "esp_openthread_types.h"
#include "openthread/cli.h"
#include "openthread/instance.h"
#include "openthread/logging.h"
#include "openthread/tasklet.h"
#include "openthread/thread.h"
#include "openthread/link.h"
#include "openthread/child_supervision.h"
#include "openthread/ip6.h"
#include "openthread/netdata.h"
#include "openthread/platform/radio.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_vfs_eventfd.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "esp_sleep.h"
#include "mqtt_handler.h"
#include "teste_casa.h"

#if CONFIG_OPENTHREAD_CLI_ESP_EXTENSION
#include "esp_ot_cli_extension.h"
#endif

static esp_netif_t *init_openthread_netif(const esp_openthread_platform_config_t *config)
{
    esp_netif_config_t cfg = ESP_NETIF_DEFAULT_OPENTHREAD();
    esp_netif_t *netif = esp_netif_new(&cfg);
    assert(netif != NULL);
    ESP_ERROR_CHECK(esp_netif_attach(netif, esp_openthread_netif_glue_init(config)));
    return netif;
}
// Assinatura corrigida: Retorna otError e argc é uint8_t
otError ot_cli_restart_command(void *context, uint8_t argc, char *argv[])
{
    (void)context; 
    (void)argc; 
    (void)argv;

    ESP_LOGI("OT_CLI", "Reiniciando sistema..."); 
    
    // Pequeno delay para garantir que o log saia antes do reset
    vTaskDelay(pdMS_TO_TICKS(100));
    esp_restart();

    return OT_ERROR_NONE; // Retorno obrigatório
}

// O array agora aceitará a função sem erros
static const otCliCommand commands[] = {
    {"restart", ot_cli_restart_command},
};

static bool prefix_covers(const otIp6Prefix *prefix, const otIp6Address *addr)
{
    return otIp6PrefixMatch(&prefix->mPrefix, addr) >= prefix->mLength;
}

/*
 * true se os dados de rede (vindos do border router) ja tem uma rota que
 * cobre o broker. Logo depois de anexar como CHILD essa rota ainda nao
 * chegou: o primeiro connect falhava ("Failed to find valid route"), o
 * esp-mqtt esperava 10 s de timeout + 10 s para tentar de novo e os dois
 * primeiros ciclos se perdiam.
 */
static bool broker_route_ready(otInstance *instance)
{
#if APP_TESTE_CASA
    /* Broker no C5 (pai do EnvSens), dentro do prefixo mesh-local: alcancavel
     * direto, sem rota anunciada por border router. */
    (void)instance;
    return true;
#endif
    otIp6Address broker;
    if (otIp6AddressFromString(MQTT_BROKER_IP, &broker) != OT_ERROR_NONE) {
        return true;    /* endereco invalido: deixa o MQTT reportar o erro */
    }

    otNetworkDataIterator it = OT_NETWORK_DATA_ITERATOR_INIT;
    otExternalRouteConfig route;
    while (otNetDataGetNextRoute(instance, &it, &route) == OT_ERROR_NONE) {
        if (prefix_covers(&route.mPrefix, &broker)) {
            return true;
        }
    }

    it = OT_NETWORK_DATA_ITERATOR_INIT;
    otBorderRouterConfig prefix;
    while (otNetDataGetNextOnMeshPrefix(instance, &it, &prefix) == OT_ERROR_NONE) {
        if (prefix_covers(&prefix.mPrefix, &broker)) {
            return true;
        }
    }
    return false;
}

static void openthread_state_changed_cb(otChangedFlags flags, void *ctx)
{
    otInstance *instance = esp_openthread_get_instance();
    const otDeviceRole role = otThreadGetDeviceRole(instance);

    if (flags & OT_CHANGED_THREAD_ROLE) {
        ESP_LOGI("OT_STATE", "Mudança de estado Thread. Novo papel: %d", role);
    }

    /* Como SED o papel esperado e CHILD (MTD nao vira roteador nem lider). */
    const bool attached = role == OT_DEVICE_ROLE_CHILD || role == OT_DEVICE_ROLE_ROUTER ||
                          role == OT_DEVICE_ROLE_LEADER;
    if (!attached || mqtt_is_started() ||
        !(flags & (OT_CHANGED_THREAD_ROLE | OT_CHANGED_THREAD_NETDATA))) {
        return;
    }

    if (broker_route_ready(instance)) {
        ESP_LOGI("OT_STATE", "Anexado e com rota para o broker. Iniciando MQTT...");
        mqtt_app_start();
    } else if (flags & OT_CHANGED_THREAD_ROLE) {
        ESP_LOGI("OT_STATE", "Anexado; aguardando rota do border router para o broker...");
    }
}

/*
 * Potencia de transmissao do radio Thread (802.15.4), em dBm.
 * Em +20 dBm (padrao do ESP32-C6) cada transmissao puxa um pico de corrente
 * de centenas de mA. Com a alimentacao da placa (diodo + LDO, e a bateria
 * direto pelo D7 quando o boost do IP5306 esta desligado) esses picos
 * derrubam o 3V3 e disparam o brownout. 10 dBm ainda cobre um comodo.
 */
#ifndef OT_TX_POWER_DBM
#define OT_TX_POWER_DBM 10
#endif

/*
 * Sleepy End Device (SED): o receptor fica desligado e o EnvSens pergunta ao
 * roteador pai se ha mensagens a cada poll. Cada poll e um pico de radio de
 * ~1 ms que, medido na bateria (boost do IP5306), chega a ~700 mA.
 *
 * O EnvSens nao assina nenhum topico: so recebe algo da rede quando ele
 * mesmo pede (CONNACK, PUBACK, ACK do TCP). Por isso o poll e adaptativo:
 *   - OT_POLL_SLOW_MS em repouso: o minimo para o pai nao esquecer o filho;
 *   - OT_POLL_FAST_MS enquanto o MQTT conecta ou espera um PUBACK
 *     (thread_poll_fast), para a resposta chegar rapido.
 * O lento precisa ficar bem abaixo do child timeout (OT_CHILD_TIMEOUT_S,
 * pedido pelo proprio EnvSens ao entrar na rede; o padrao seria 240 s). Os
 * envios (lote a cada 10 min, alertas) tambem contam como sinal de vida.
 * A checagem de supervisao do lado do filho fica desligada: com polls tao
 * espacados ela geraria Child Update Requests extras.
 * Custo: se o pai reiniciar, o EnvSens pode levar ate ~1 poll lento para
 * perceber e reentrar na rede.
 * Precisa de um roteador/border router Thread ligado na tomada como pai.
 */
#ifndef OT_POLL_SLOW_MS
#define OT_POLL_SLOW_MS 300000      /* 5 min */
#endif
#ifndef OT_CHILD_TIMEOUT_S
#define OT_CHILD_TIMEOUT_S 1200     /* 20 min = 4 polls lentos de folga */
#endif
#ifndef OT_POLL_FAST_MS
#define OT_POLL_FAST_MS 500
#endif

static volatile bool s_sed_ready = false;
static volatile int s_fast_votes = 0;

static uint32_t current_poll_ms(void)
{
    return (s_fast_votes > 0) ? OT_POLL_FAST_MS : OT_POLL_SLOW_MS;
}

void thread_poll_fast(bool on)
{
    if (!s_sed_ready) {
        /* Antes do OpenThread subir: so conta; configure_sleepy_end_device aplica. */
        s_fast_votes += on ? 1 : (s_fast_votes > 0 ? -1 : 0);
        return;
    }
    esp_openthread_lock_acquire(portMAX_DELAY);
    const uint32_t before = current_poll_ms();
    s_fast_votes += on ? 1 : (s_fast_votes > 0 ? -1 : 0);
    const uint32_t after = current_poll_ms();
    if (after != before) {
        (void)otLinkSetPollPeriod(esp_openthread_get_instance(), after);
    }
    esp_openthread_lock_release();
}

static void configure_sleepy_end_device(otInstance *instance)
{
    otLinkModeConfig mode = {0};
    mode.mRxOnWhenIdle = false;   /* radio dorme entre polls */
    mode.mDeviceType = false;     /* MTD: nunca vira roteador */
    mode.mNetworkData = false;    /* so os dados de rede estaveis */

    otThreadSetChildTimeout(instance, OT_CHILD_TIMEOUT_S);
    otChildSupervisionSetCheckTimeout(instance, 0);
    const otError e1 = otLinkSetPollPeriod(instance, current_poll_ms());
    const otError e2 = otThreadSetLinkMode(instance, mode);
    s_sed_ready = true;
    if (e1 != OT_ERROR_NONE || e2 != OT_ERROR_NONE) {
        ESP_LOGE("OT_INIT", "Falha configurando SED (poll %d, modo %d)", (int)e1, (int)e2);
    } else {
        ESP_LOGI("OT_INIT", "Thread como Sleepy End Device, poll %d s (rapido %d ms so durante o MQTT), child timeout %d s",
                 OT_POLL_SLOW_MS / 1000, OT_POLL_FAST_MS, OT_CHILD_TIMEOUT_S);
    }
}

void ot_task_worker(void *aContext)
{
    // Agora o compilador reconhece essas macros porque estão no system_init.h
    esp_openthread_platform_config_t config = {
        .radio_config = ESP_OPENTHREAD_DEFAULT_RADIO_CONFIG(),
        .host_config = ESP_OPENTHREAD_DEFAULT_HOST_CONFIG(),
        .port_config = ESP_OPENTHREAD_DEFAULT_PORT_CONFIG(),
    };

    ESP_ERROR_CHECK(esp_openthread_init(&config));

    {
        const otError txe = otPlatRadioSetTransmitPower(esp_openthread_get_instance(), OT_TX_POWER_DBM);
        int8_t txp = 0;
        otPlatRadioGetTransmitPower(esp_openthread_get_instance(), &txp);
        ESP_LOGI("OT_INIT", "Potencia TX Thread: %d dBm (%s)", (int)txp,
                 txe == OT_ERROR_NONE ? "ok" : "falha ao ajustar");
    }

#if CONFIG_OPENTHREAD_LOG_LEVEL_DYNAMIC
    (void)otLoggingSetLevel(CONFIG_LOG_DEFAULT_LEVEL);
#endif

#if CONFIG_OPENTHREAD_CLI
    esp_openthread_cli_init();
#endif
    
    otCliSetUserCommands(commands, 1, esp_openthread_get_instance());

    esp_netif_t *openthread_netif = init_openthread_netif(&config);
    esp_netif_set_default_netif(openthread_netif);

#if CONFIG_OPENTHREAD_CLI_ESP_EXTENSION
    esp_cli_custom_command_init();
#endif

#if CONFIG_OPENTHREAD_CLI
    esp_openthread_cli_create_task();
#endif
    otOperationalDatasetTlvs dataset;
    bool dataset_ready = false;

#if APP_TESTE_CASA
    /* TESTE EM CASA: usa o dataset da rede do C5, sem ler nem gravar o NVS
     * (o dataset do laboratorio fica intacto para quando APP_TESTE_CASA = 0). */
    memcpy(dataset.mTlvs, k_teste_casa_dataset, sizeof(k_teste_casa_dataset));
    dataset.mLength = sizeof(k_teste_casa_dataset);
    dataset_ready = true;
    ESP_LOGW("OT_INIT", "TESTE EM CASA: rede EnvSens-Casa (C5), broker %s", MQTT_BROKER_IP);
#else
    // 1. First attempt: Try to load the dataset saved in NVS (persisted before deep-sleep)
    if (load_openthread_dataset(&dataset) == ESP_OK) {
        ESP_LOGI("OT_INIT", "Dataset loaded from NVS, restoring Thread network...");
        dataset_ready = true;
    } 
    // 2. Second attempt: If not in NVS, try to fetch it from the internal stack
    else {
        otError error = otDatasetGetActiveTlvs(esp_openthread_get_instance(), &dataset);
        if (error == OT_ERROR_NONE) {
            ESP_LOGI("OT_INIT", "Active dataset found in stack, restoring Thread network...");
            dataset_ready = true;
        } 
        // 3. FALLBACK: If everything else fails, inject your hardcoded factory TLV
        else {
            ESP_LOGW("OT_INIT", "No dataset in NVS or stack. Injecting default factory TLV...");
            
            const uint8_t factory_tlv[] = {
                0x05, 0x10, 0xbe, 0x3f, 0xcf, 0x43, 0xe8, 0x40, 0x2b, 0x39, 0xf1, 0xf7, 0x3d, 0x8a, 0xd6, 0x9b,
                0x84, 0x36, 0x03, 0x10, 0x41, 0x4d, 0x5a, 0x4e, 0x2d, 0x54, 0x68, 0x72, 0x65, 0x61, 0x6d, 0x2d,
                0x32, 0x36, 0x36, 0x30, 0x02, 0x08, 0x6b, 0xf9, 0x25, 0xaa, 0xf4, 0x62, 0x37, 0x10, 0x01, 0x02,
                0x26, 0x60, 0x04, 0x10, 0x5d, 0xfd, 0x5a, 0x31, 0xc3, 0x04, 0xee, 0xc4, 0xe6, 0x03, 0x41, 0xdb,
                0x8b, 0xd0, 0x14, 0x04, 0x35, 0x06, 0x00, 0x04, 0x00, 0x00, 0x08, 0x00, 0x00, 0x03, 0x00, 0x00,
                0x14, 0x0c, 0x04, 0x02, 0xa0, 0xff, 0xf8, 0x0e, 0x08, 0x00, 0x00, 0x00, 0x00, 0x69, 0xf1, 0x1b,
                0xce
            };

            dataset.mLength = sizeof(factory_tlv);
            memcpy(dataset.mTlvs, factory_tlv, sizeof(factory_tlv));

            // Apply the default dataset to the OpenThread instance
            if (otDatasetSetActiveTlvs(esp_openthread_get_instance(), &dataset) == OT_ERROR_NONE) {
                ESP_LOGI("OT_INIT", "Default factory TLV set successfully!");
                dataset_ready = true;
                
                // Optional: Save immediately to NVS so the next boot/deep-sleep wake is faster
                save_openthread_dataset(); 
            } else {
                ESP_LOGE("OT_INIT", "Critical failure while setting factory TLV.");
            }
        }
    }

#endif /* APP_TESTE_CASA */

    configure_sleepy_end_device(esp_openthread_get_instance());

    // If a valid dataset was acquired from any of the sources, start the network
    if (dataset_ready) {
        ESP_ERROR_CHECK(esp_openthread_auto_start(&dataset));
        ESP_LOGI("OT_INIT", "Thread interface automatically enabled and started.");
    }

    otSetStateChangedCallback(esp_openthread_get_instance(), openthread_state_changed_cb, NULL);
    esp_openthread_launch_mainloop();

    esp_openthread_netif_glue_deinit();
    esp_netif_destroy(openthread_netif);
    esp_vfs_eventfd_unregister();
    vTaskDelete(NULL);
}

// Persist the operational dataset TLVs into NVS so they can be restored after deep-sleep
esp_err_t save_openthread_dataset(void)
{
    otOperationalDatasetTlvs dataset;
    otError err = otDatasetGetActiveTlvs(esp_openthread_get_instance(), &dataset);
    if (err != OT_ERROR_NONE) {
        ESP_LOGW("OT_PERSIST", "Nenhum dataset ativo para salvar (%d)", err);
        return ESP_FAIL;
    }

    nvs_handle_t h;
    esp_err_t res = nvs_open("ot_ds", NVS_READWRITE, &h);
    if (res != ESP_OK) return res;

    // Salva o comprimento e os bytes TLV
    uint32_t len = dataset.mLength;
    res = nvs_set_u32(h, "len", len);
    if (res != ESP_OK) { nvs_close(h); return res; }

    res = nvs_set_blob(h, "tlvs", dataset.mTlvs, len);
    if (res != ESP_OK) { nvs_close(h); return res; }

    res = nvs_commit(h);
    nvs_close(h);
    if (res == ESP_OK) ESP_LOGI("OT_PERSIST", "Dataset salvo (%u bytes)", (unsigned)len);
    return res;
}

// Carrega dataset da NVS para o buffer fornecido
esp_err_t load_openthread_dataset(otOperationalDatasetTlvs *dataset)
{
    if (!dataset) return ESP_ERR_INVALID_ARG;
    nvs_handle_t h;
    esp_err_t res = nvs_open("ot_ds", NVS_READONLY, &h);
    if (res != ESP_OK) return res;

    uint32_t len = 0;
    res = nvs_get_u32(h, "len", &len);
    if (res != ESP_OK) { nvs_close(h); return res; }

    size_t required = len;
    if (required == 0 || required > sizeof(dataset->mTlvs)) {
        nvs_close(h);
        return ESP_ERR_INVALID_SIZE;
    }

    res = nvs_get_blob(h, "tlvs", dataset->mTlvs, &required);
    if (res == ESP_OK) {
        dataset->mLength = (uint8_t)required;
    }
    nvs_close(h);
    if (res == ESP_OK) ESP_LOGI("OT_PERSIST", "Dataset carregado (%u bytes)", (unsigned)dataset->mLength);
    return res;
}