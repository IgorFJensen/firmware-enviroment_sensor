
/*
    Made by Igor Jensen - UFES - LAEEC
    Refactored: 20/11/2025
*/

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_vfs_eventfd.h"
#include "nvs_flash.h"
#include "esp_sleep.h"
#include "esp_pm.h"
#include "esp_system.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"

// Inclusão módulos
#include "system_init.h"
#include "sensor_task.h"
#include "mqtt_handler.h"
#include "audio_ml.h"
#include "risk_alert.h"
#include "power_test.h"
// Drivers de sensores (apenas para init)
#include "dps310.h"
#include "sgp41.h"
#include "veml7700.h"
#include "as7341.h"
#include "sht40.h"
#include "mic_ics43434.h"

static const char *TAG = "MAIN";

/* ============================================================================
 *  CONFIGURACAO DO ENVSENS: escolha o MODO e se o Thread fica ligado.
 * ============================================================================
 *
 *  APP_MODE_COLETA (1): para coletar dados e testar com o PC.
 *    - Sensores lidos sem parar: bursts de 10 s a 2 Hz, emendados, com tabela
 *      e resumo no serial e envio de cada burst pelo MQTT (se o Thread estiver
 *      ligado).
 *    - IA ouvindo direto: inferencia a cada 1 s, sem escuta em ciclos.
 *    - Serial: linhas AI,... (tools/monitor.py e tools/ai_plot.py) e
 *      gravacao de audio pelo USB (tools/record.py).
 *    - Consumo ~25 mA: nao e para bateria.
 *
 *  APP_MODE_PRODUTO (2): economia de bateria (parametros em power_profile.h).
 *    - Sensores: 5 amostras a cada 2 min; lote com 5 leituras enviado a cada
 *      10 min pelo MQTT (campo age_s).
 *    - Escuta em ciclos: em silencio o microfone fica 3 s desligado e ~1,25 s
 *      ouvindo, com o ESP em light sleep. Com som, escuta continua com a IA
 *      (minimo 15 s; volta aos ciclos apos 30 s sem voz).
 *    - Serial: as mesmas tabelas, linhas AI,... e LVL,... (nivel sonoro e
 *      decisao da escuta a cada segundo). Sem gravacao pelo USB.
 *    - Medido: ~6,9 mA em silencio, ~25 mA com voz (docs/testes/energia).
 *
 *  APP_ENABLE_THREAD: 1 liga o Thread (Sleepy End Device) e o MQTT; 0 deixa o
 *    radio desligado (em casa, sem border router). Vale nos dois modos.
 * ========================================================================== */
#define APP_MODE_COLETA    1
#define APP_MODE_PRODUTO   2

#ifndef APP_MODE
#define APP_MODE           APP_MODE_PRODUTO   /* 1 coleta / 2 produto */
#endif

#ifndef APP_ENABLE_THREAD
#define APP_ENABLE_THREAD  1     /* 0 sem rede/ 1 no laboratorio */
#endif

#if APP_MODE != APP_MODE_COLETA && APP_MODE != APP_MODE_PRODUTO
#error "APP_MODE deve ser APP_MODE_COLETA (1) ou APP_MODE_PRODUTO (2)"
#endif
#define APP_IS_PRODUTO     (APP_MODE == APP_MODE_PRODUTO)

/* Inicializacao por etapas (ver app_main): tempos em ms. */
#ifndef BOOT_POWER_SETTLE_MS
#define BOOT_POWER_SETTLE_MS          300    /* placa de sensores ligada -> estabiliza */
#endif
#ifndef BOOT_THREAD_ATTACH_TIMEOUT_MS
#define BOOT_THREAD_ATTACH_TIMEOUT_MS 20000  /* espera maxima pela rede Thread       */
#endif
#ifndef BOOT_MQTT_CONNECT_TIMEOUT_MS
#define BOOT_MQTT_CONNECT_TIMEOUT_MS  5000   /* espera maxima pelo broker            */
#endif
#ifndef BOOT_STAGE_GAP_MS
#define BOOT_STAGE_GAP_MS             500    /* folga entre etapas                   */
#endif
#ifndef BOOT_LED_ON_MS
#define BOOT_LED_ON_MS                1000   /* LED aceso ao ligar (0 desliga)       */
#endif
#ifndef LED_SEMPRE_ACESO
#define LED_SEMPRE_ACESO              1      /* TESTE: LED aceso 100% (igual em audio_ml.c) */
#endif
#ifndef AUDIO_LED_ON_LEVEL
#define AUDIO_LED_ON_LEVEL            1      /* GPIO15 em 1 acende o LED             */
#endif
#ifndef BOOT_CPU_MAX_MHZ
#define BOOT_CPU_MAX_MHZ              80     /* CPU limitada nas etapas 1-3          */
#endif
#ifndef BOOT_SENSORS_SETTLE_MS
#define BOOT_SENSORS_SETTLE_MS        1500   /* sensores inicializados -> audio      */
#endif
#if APP_POWER_TEST          /* teste de energia em casa: sem rede (power_test.h) */
#undef APP_ENABLE_THREAD
#define APP_ENABLE_THREAD 0
#endif

i2c_master_bus_handle_t bus_handle;

/*
 * Gerenciamento de energia: CPU a 160 MHz so quando alguem pede (inferencia,
 * Thread), 40 MHz no resto, e light sleep automatico quando todas as tarefas
 * estao paradas e nenhum periferico segura o clock (o I2S segura enquanto o
 * microfone esta ligado; ver escuta em ciclos em audio_ml.c). Com o cabo USB
 * conectado ao PC o light sleep fica bloqueado (CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION)
 * para o monitor serial continuar funcionando.
 */
static void power_management_init(int max_freq_mhz)
{
    (void)max_freq_mhz;
#if CONFIG_PM_ENABLE
    const esp_pm_config_t pm_config = {
        .max_freq_mhz = max_freq_mhz,
        .min_freq_mhz = 40,
#if CONFIG_FREERTOS_USE_TICKLESS_IDLE
        .light_sleep_enable = true,
#endif
    };
    const esp_err_t err = esp_pm_configure(&pm_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_pm_configure falhou: %s", esp_err_to_name(err));
    }
#endif
}

/*
 * No light sleep o ESP-IDF isola todos os GPIOs (ficam flutuando). Estes
 * mantem a configuracao normal durante o sono: GPIO19 (alimentacao dos
 * sensores, NUNCA desliga), LED, I2C (21/22) e clock/WS do microfone (6/7).
 */
static void keep_pins_in_sleep(void)
{
    static const gpio_num_t pins[] = {GPIO_NUM_19, GPIO_NUM_15, GPIO_NUM_21, GPIO_NUM_22,
                                      GPIO_NUM_6, GPIO_NUM_7};
    for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
        gpio_sleep_sel_dis(pins[i]);
    }
}

void app_main(void)
{
    esp_sleep_wakeup_cause_t wakeup_cause = esp_sleep_get_wakeup_cause();
    switch (wakeup_cause) {
        case ESP_SLEEP_WAKEUP_TIMER:
            ESP_LOGI(TAG, "Acordado por timer de deep sleep");
            break;
        case ESP_SLEEP_WAKEUP_UNDEFINED:
            ESP_LOGI(TAG, "Boot normal (não foi deep sleep)");
            break;
        default:
            ESP_LOGI(TAG, "Boot com causa de wakeup: %d", wakeup_cause);
            break;
    }
    /* Motivo do ultimo reset: ajuda a achar reinicios inesperados */
    const esp_reset_reason_t rr = esp_reset_reason();
    static const char *const rr_txt[] = {
        "desconhecido", "power-on", "pino externo", "software (esp_restart)",
        "panico/excecao", "watchdog de interrupcao", "watchdog de tarefa",
        "outro watchdog", "saida de deep sleep", "brownout (tensao baixa)", "SDIO",
        "USB", "JTAG", "erro de eFuse", "falha de energia", "CPU lockup"};
    const char *rr_name = ((int)rr >= 0 && (int)rr < (int)(sizeof(rr_txt) / sizeof(rr_txt[0])))
                              ? rr_txt[rr] : "?";
    if (rr == ESP_RST_POWERON || rr == ESP_RST_SW || rr == ESP_RST_DEEPSLEEP) {
        ESP_LOGI(TAG, "Motivo do reset: %s (%d)", rr_name, (int)rr);
    } else {
        ESP_LOGW(TAG, "Motivo do reset: %s (%d)", rr_name, (int)rr);
    }
    printf("RESET,%d,%s\n", (int)rr, rr_name);

    ESP_LOGI(TAG, "--- Inicializando Sistema ---");
    ESP_LOGW(TAG, "Modo %d: %s | Thread %s", APP_MODE, APP_IS_PRODUTO ? "PRODUTO (economia)" : "COLETA (dados no serial)",
             APP_ENABLE_THREAD ? "ligado" : "desligado");
    /* Boot com a CPU limitada (menos corrente nos picos do boot e do
     * primeiro TX do Thread); volta a 160 MHz so na etapa 4 (IA). */
    power_management_init(BOOT_CPU_MAX_MHZ);

    //Inicialização de Sistema Básico (NVS, Netif, EventLoop)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    ESP_ERROR_CHECK(esp_netif_init());
    
    esp_vfs_eventfd_config_t eventfd_config = { .max_fds = 5 };
    ESP_ERROR_CHECK(esp_vfs_eventfd_register(&eventfd_config));

    //Inicialização de Hardware (I2C)
    ESP_LOGI(TAG, "Configurando I2C...");
    i2c_master_bus_config_t bus_config = {
            .i2c_port = I2C_NUM_0,
            .sda_io_num = GPIO_NUM_21,
            .scl_io_num = GPIO_NUM_22,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
    };
    
    if (i2c_new_master_bus(&bus_config, &bus_handle) != ESP_OK) {
        ESP_LOGE(TAG, "Erro fatal: Não foi possível criar barramento I2C");
        return;
    }
    /*
     * GPIO19 liga a placa de sensores (TPS22918) e NUNCA e desligado pelo
     * firmware. O nivel e definido ANTES de virar saida, para o pino nao
     * passar por 0 (antes: reset -> saida em 0 -> 1, um pulso desligando
     * os sensores). GPIO15 = LED de risco, comeca apagado.
     */
    gpio_set_level(GPIO_NUM_19, 1);
    const gpio_config_t pwr_cfg = {
        .pin_bit_mask = 1ULL << GPIO_NUM_19,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&pwr_cfg);
    gpio_set_level(GPIO_NUM_19, 1);
    gpio_sleep_sel_dis(GPIO_NUM_19);
    /*
     * Hold do pad: trava o GPIO19 em 1 tambem durante resets do chip (panico,
     * watchdog, esp_restart). Sem isso, a cada reinicio o pino voltava a ser
     * entrada e a placa de sensores desligava por instantes (perdendo o estado
     * do SGP41). So um power-down (placa desligada) libera o hold; no boot
     * seguinte a linha acima ja deixa o nivel em 1 antes de travar de novo.
     */
    gpio_hold_en(GPIO_NUM_19);
    gpio_reset_pin(GPIO_NUM_15);
    gpio_set_level(GPIO_NUM_15, 0);
    gpio_set_direction(GPIO_NUM_15, GPIO_MODE_OUTPUT);
    keep_pins_in_sleep();

#if BOOT_LED_ON_MS > 0
    /* LED de risco aceso ao ligar: mostra que a placa ligou. Fica antes do
     * radio, para nao somar com o pico do Thread. Se a placa entrar em loop
     * de brownout, o LED pisca a cada reinicio (da para ver sem o monitor). */
    gpio_set_level(GPIO_NUM_15, AUDIO_LED_ON_LEVEL);
    vTaskDelay(pdMS_TO_TICKS(BOOT_LED_ON_MS));
#if !LED_SEMPRE_ACESO
    gpio_set_level(GPIO_NUM_15, !AUDIO_LED_ON_LEVEL);
#endif
#endif

    /* =====================================================================
     *  INICIALIZACAO POR ETAPAS
     *  Na placa atual, alimentada pela bateria via diodo, o 3V3 fica no limite
     *  do brownout. Se o primeiro TX do Thread, a inicializacao dos sensores
     *  e a captura/IA comecarem juntos, a soma dos picos derruba o ESP
     *  (brownout em loop ~0,4 s apos o boot). Cada bloco entra sozinho e
     *  espera o anterior estabilizar.
     *    Etapa 1: base (NVS, I2C, GPIO19 liga a placa de sensores) -> acima
     *    Etapa 2: Thread entra na rede (e MQTT conecta) com o resto parado
     *    Etapa 3: sensores
     *    Etapa 4: audio + IA
     * ===================================================================== */

    /* Task de alerta: so filas e um semaforo (sem carga eletrica). Precisa
     * existir antes dos sensores (portao) e da IA (callback de risco). */
    ESP_LOGI(TAG, "Iniciando task de alerta de risco...");
    if (risk_alert_start() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao iniciar alerta de risco");
    }

    /* Deixa os capacitores da placa de sensores carregarem (inrush do TPS22918). */
    vTaskDelay(pdMS_TO_TICKS(BOOT_POWER_SETTLE_MS));

#if APP_ENABLE_THREAD
    ESP_LOGI(TAG, "[Etapa 2] Thread: entrando na rede (ate %d s), resto parado...",
             BOOT_THREAD_ATTACH_TIMEOUT_MS / 1000);
    ot_boot_events_init();
    xTaskCreate(ot_task_worker, "ot_task", 10240, xTaskGetCurrentTaskHandle(), 5, NULL);
    if (ot_wait_attached(BOOT_THREAD_ATTACH_TIMEOUT_MS)) {
        ESP_LOGI(TAG, "[Etapa 2] Thread conectado; aguardando o MQTT (ate %d s)...",
                 BOOT_MQTT_CONNECT_TIMEOUT_MS / 1000);
        for (int waited = 0; !mqtt_is_connected() && waited < BOOT_MQTT_CONNECT_TIMEOUT_MS;
             waited += 100) {
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        ESP_LOGI(TAG, "[Etapa 2] MQTT %s", mqtt_is_connected() ? "conectado" : "ainda nao conectou (segue em segundo plano)");
    } else {
        ESP_LOGW(TAG, "[Etapa 2] Thread nao conectou em %d s; seguindo (continua tentando em segundo plano)",
                 BOOT_THREAD_ATTACH_TIMEOUT_MS / 1000);
    }
    vTaskDelay(pdMS_TO_TICKS(BOOT_STAGE_GAP_MS));
#else
    /* Radio desligado: sem Thread e sem MQTT (dados so no serial). */
    ESP_LOGW(TAG, "Thread DESATIVADO (APP_ENABLE_THREAD=0): radio desligado, MQTT nao sera usado");
#endif

    ESP_LOGI(TAG, "[Etapa 3] Sensores...");
    if (sensor_task_start(bus_handle, APP_IS_PRODUTO) != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao criar task de sensores");
    }
    vTaskDelay(pdMS_TO_TICKS(BOOT_SENSORS_SETTLE_MS));

    /* A task de audio permanece como a unica leitora do I2S. */
    ESP_LOGI(TAG, "[Etapa 4] Audio + IA (TinyML)...");
    power_management_init(CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);   /* IA precisa de 160 MHz */
    const audio_ml_config_t audio_cfg = {
        .duty_cycle = APP_IS_PRODUTO,       /* produto: dorme no silencio      */
        .usb_recording = !APP_IS_PRODUTO,   /* coleta: tools/record.py         */
        .level_log = APP_IS_PRODUTO,        /* produto: LVL,... a cada segundo */
    };
    if (audio_ml_start(&audio_cfg) != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao iniciar pipeline de audio TinyML");
    }
    keep_pins_in_sleep();   /* de novo: o I2S acabou de configurar os pinos 6/7 */

#if APP_POWER_TEST
    if (power_test_start() != ESP_OK) {
        ESP_LOGE(TAG, "Falha ao iniciar o teste de energia");
    }
#endif

    ESP_LOGI(TAG, "Main finalizada (Tasks rodando).");
}
