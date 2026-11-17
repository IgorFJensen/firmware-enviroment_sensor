#pragma once

/*
 * Parametros do MODO PRODUTO (APP_MODE_PRODUTO, escolhido em main.c).
 *
 * Sensores: ULP_SENSOR_SAMPLES amostras a 2 Hz a cada ULP_SENSOR_PERIOD_S.
 * As leituras ficam num lote e saem juntas pelo MQTT a cada ULP_BATCH_SEND
 * leituras (cada mensagem leva "age_s", a idade da leitura).
 *
 * Escuta (audio_ml.c): em silencio, microfone 3 s desligado e ~1,25 s
 * ouvindo; com som, escuta continua com a IA (minimo 15 s, volta aos ciclos
 * apos 30 s sem voz). Com o microfone desligado o ESP entra em light sleep:
 * a RAM fica ligada, entao as tarefas, o indice VOC e a conexao Thread
 * (Sleepy End Device, poll de 20 s, ~17 s junto da escuta nos ciclos; 0,5 s durante o MQTT) continuam.
 *
 * Deep sleep foi testado e removido (teste 3, 15/10): economizava so 0,11 mA
 * (o piso de ~0,76 mA e da placa, nao do ESP), reiniciava o chip a cada
 * ciclo de ~4 s e derrubava o Thread.
 */

#define ULP_SENSOR_PERIOD_S   120     /* uma leitura a cada 2 min */
#define ULP_SENSOR_SAMPLES    5       /* 2,5 s a 2 Hz por leitura */
#define ULP_BATCH_SEND        5       /* envia o lote com 5 leituras (a cada 10 min) */
#define ULP_BATCH_MAX         15      /* ate 30 min guardados se o envio falhar */
