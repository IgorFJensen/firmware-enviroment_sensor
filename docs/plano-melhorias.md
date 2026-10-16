# Plano de melhorias do EnvSens (energia, robustez e IA)

Criado em 13–14/10/2026 a partir da revisão do firmware. Cada item marcado como
feito aponta para o commit. As decisões do Igor ficam na seção "Decisões".

## Decisões (14/10/2026)

- **GPIO19 nunca desliga no firmware.** A placa de sensores e o microfone ficam sempre alimentados.
- **NOx pode ser descartado por enquanto.** O SGP41 passa a medir só VOC, em modo de baixo consumo.
- **Modo bateria com escuta em ciclos: aprovado.**
- **Thread volta como end device dormente (SED),** para economizar o máximo de bateria.
- **Corrente:** medida com o PPK2 em 15/10 (`docs/testes/energia/registro.md`). As tabelas de "situação de partida" abaixo são as estimativas de antes.
- **IA:** ajustar primeiro o limiar da V8‑M com testes; a V8‑S fica para depois.
- **Deep sleep removido (15/10/2026).** Só light sleep: ele mantém a RAM e a conexão Thread (SED).
  O deep sleep economizava só 0,11 mA, porque o piso de ~0,76 mA é da placa, e derrubava o Thread a cada ciclo
  (teste 3 em `docs/testes/energia/registro.md`).
- **VOC sem estado salvo (15/10/2026).** A cada reinício, o algoritmo da Sensirion recomeça do zero: o índice sai em
  ~45 s e se ajusta ao ambiente em algumas horas. O Igor decidiu não salvar o estado na NVS, porque o VOC não é
  crítico e a Sensirion só recomenda restaurar depois de interrupções curtas (~10 min).
- **Modos (15/10/2026)**, escolhidos em `main/main.c` (`APP_MODE`): 1 = COLETA (sensores e IA contínuos, tudo no serial, gravação pelo USB); 2 = PRODUTO, com os parâmetros em `main/power_profile.h`:
  - sensores a cada 2 min;
  - lote de 5 leituras enviado a cada 10 min (campo `age_s`);
  - escuta em ciclos com no mínimo 15 s acordada e IA com p ≥ 0,2 como interesse.

## Situação de partida (estimada)

| Cenário | Consumo | Autonomia (3000 mAh) |
|---|---|---|
| Thread desligado, nada otimizado | ~30–35 mA | ~3 dias |
| Thread ligado como roteador (FTD) | ~170 mA da bateria | ~15 h |

## Fase A: correções seguras (FEITA, commits 2e4ffe66, 85842059, dc9022a9)

1. DPS368: o init não trava mais (loop com limite) e confere os erros.
2. SHT40: timeout I2C de 100 ms, em vez de infinito.
3. VOC/NOx vão como `null` quando o SGP41 falha.
4. SGP41: compensação de UR/T limitada à faixa do sensor.
5. AS7341: canais lidos em uma transação; bit de banco e comentário do ganho corrigidos.
6. VEML7700: constante de 25 ms corrigida (0x0C).
7. GPIO19 sem pulso baixo no boot; `sleep_manager` (código morto) removido.
8. MQTT: o PUBACK confere o `msg_id`; `MQTT_EVENT_ERROR` não derruba a conexão.
9. Alertas de risco em fila, reenviados até a confirmação.
10. Watchdog de 30 s nas tarefas de sensores, captura e inferência (reinicia se travar).
11. Compilação em `-O2`.

Fica para a fase B: o ritmo de 1 s do SGP41 é quebrado pela publicação MQTT.

## Ajuste do limiar da IA V8‑M (FEITO, commit a05b4251; testado na placa)

> Depois do teste 4 (13/10) o limiar foi para **0,75 / 0,70 com 2 de 4**, o valor atual (`docs/testes/ia/registro.md`). O texto abaixo descreve a escolha inicial de 0,85.

- Script `ml/tune_v8.py`: escolhe a regra de votos e o limiar pela **detecção de eventos**
  (grito, choro e fala de risco inseridos no ruído real da placa), com limite de alarmes falsos/h.
  Antes, o critério era o recall por janela, e o limiar ficou alto demais (0,91; 4,5 % dos eventos).
- A escolha usa a validação; o teste só confirma.
- **Nenhum ponto tem muitos eventos e quase nenhum alarme falso ao mesmo tempo**: o limite é o modelo.
  Os fluxos de teste trocam de som a cada 5 s por 1 h (pior caso; uma casa real é mais quieta).
- Escolhido: **2 votos em 4 janelas, liga com p ≥ 0,85, mantém com ≥ 0,80**, inferência a cada 1 s.

| | V7 (antes) | V8‑M 0,91 / 3 de 5 | **V8‑M 0,85 / 2 de 4** |
|---|---|---|---|
| Eventos detectados (teste) | 1,6 % | 4,5 % | **22,7 %** |
| Alarmes falsos/h, ambiente (teste) | 3,8–4,4 | 3,0–5,6 | 13,2 |
| Alarmes falsos/h, risada e conversa | 26,6 | 0 | 34,3 |

- Próximo: gravar na placa e repetir o teste 3 (choro e grito tocados perto da placa), contando
  alarmes falsos numa hora de uso normal. Se houver alarme falso demais, subir para 0,90 ou 3 de 5
  (só trocar `TINYML_RISK_*` em `components/tinyml_runtime/tinyml_runtime.h`).
- Depois: treinar a V8‑S sozinha (o PC desligou quando rodavam duas coisas pesadas juntas:
  15 GB de RAM e sem swap).

## Fase B: energia (PARCIAL, ver "Feito" abaixo)

- PM com DFS e tickless idle (`CONFIG_PM_ENABLE`, `CONFIG_FREERTOS_USE_TICKLESS_IDLE`).
  A CPU vai a 160 MHz só durante a inferência (lock de PM).
- Sensores em baixo consumo:
  - VEML7700 em shutdown entre leituras;
  - AS7341 desligado (PON=0) entre bursts;
  - DPS368 em one-shot (`MEAS_CFG` comando), e não em modo contínuo.
- SGP41 em uma tarefa própria com período exato (corrige o item pendente da fase A).
- MQTT agrupado: QoS0 para os dados periódicos e QoS1 só para os alertas.
- Log em WARN durante a operação normal.

**Feito:**
- PM com DFS (160 MHz só na inferência, 40 MHz no resto) e light sleep automático (tickless idle).
- Com o cabo USB no PC o light sleep fica bloqueado, para o monitor serial funcionar
  (`CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION`). **O consumo só cai na bateria, sem USB.**
- Pinos 19, 15, 21, 22, 6 e 7 mantêm o estado no sleep (o IDF deixaria flutuando).
- SGP41 em tarefa própria, a cada 10 s exatos.
- Tick do FreeRTOS em 1000 Hz: esperas de 1–5 ms dos drivers eram 0 ticks em 100 Hz.
- Tarefas que acordavam a cada 20–50 ms (inferência, comandos do PC, gravação) agora acordam a cada 200–500 ms.

**Pendente** (ganho pequeno, < 1 mA no total; fica para depois do teste):
- VEML7700, AS7341 e DPS368 em modos de baixo consumo.
- MQTT: QoS0 nos dados periódicos.

## Fase C: modo bateria (FEITO)

- SGP41 só VOC, no modo de baixo consumo da Sensirion (amostra a cada 10 s, heater
  desligado entre as amostras). O NOx sai como `null`.
- Escuta em ciclos (`main/audio_ml.c`, `AUDIO_DUTY_*`):
  - o nível de fundo é aprendido sozinho pela **mediana** de cada segundo (o silêncio mede ~55 dB, o ventilador ~68 dB);
  - "som" = 4 blocos de 32 ms no segundo ≥ fundo + 6 dB (critério corrigido em 15/10; o antigo, de 1 bloco
    contra o mínimo, disparava sozinho e a placa nunca dormia);
  - "interesse" = som + IA com p ≥ 0,2; 30 s sem interesse (com pelo menos 15 s acordada, sem risco ativo
    nem gravação pelo USB) → microfone 3 s desligado (I2S parado, chip em light sleep) e ~1,25 s ligado;
  - medido em silêncio: 6,7 mA (teste da versão estável, `docs/testes/energia/registro.md`);
  - som no segundo ligado → volta à escuta contínua, e esse áudio vai para a IA;
  - pior caso: um evento é ouvido até ~3 s depois de começar.

## Fase D: Thread como Sleepy End Device (FEITO no código; liga com `APP_ENABLE_THREAD 1`, falta medir no laboratório)

- OpenThread como MTD, sem roteador (`CONFIG_OPENTHREAD_MTD`), modo `rx-off-when-idle`.
- Poll do pai a cada 1 s (`OT_POLL_PERIOD_MS`); o rádio só liga para transmitir e no poll.
  1 s mantém o PUBACK do QoS 1 dentro do timeout de 5 s do MQTT.
- Alertas continuam saindo na hora (a transmissão não espera o poll).
- Precisa de um roteador/border router Thread ligado na tomada como pai.

## Próxima revisão de placa (para o texto do TCC)

- Buck-boost 3,3 V (TPS63802) no lugar do OU de diodos + boost + LDO (resolve o brownout).
- Divisor da bateria num ADC (GPIO0–4).
- KEY do IP5306 ligado a um GPIO.
- Chave separada para o microfone.
- Cristal de 32 kHz (sleep mais preciso e menor consumo).
