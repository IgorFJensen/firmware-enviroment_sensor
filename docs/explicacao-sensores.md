# Como o EnvSens lê os sensores (e o que faz com as leituras)

> Material de estudo para o TCC (capítulo de firmware e medições).
> Estado em 16/10/2026. A IA de áudio está em `docs/explicacao-ia.md`; a visão geral com diagramas, em `docs/guia-envsens.html`.
> O firmware tem dois modos (`APP_MODE` em `main/main.c`): **COLETA**, com as leituras contínuas descritas na seção 3, e **PRODUTO**, com uma leitura a cada 2 min e envio em lote (seção 3.4).

---

## 1. Visão geral

O EnvSens tem duas placas empilhadas:
- **Placa principal:** ESP32-C6, carregador/boost IP5306, LDO e LED de risco (GPIO15).
- **Placa de sensores:** fica exposta no topo e é alimentada por uma chave de carga TPS22918, controlada pelo **GPIO19**.

| Sensor | Mede | Barramento | Endereço |
|---|---|---|---|
| **SHT40** (Sensirion) | temperatura e umidade relativa | I2C | 0x44 |
| **DPS368** (Infineon) | pressão (e uma temperatura interna) | I2C | 0x77 |
| **SGP41** (Sensirion) | gases: índice de VOC (o NOx está desligado) | I2C, 100 kHz | 0x59 |
| **VEML7700** (Vishay) | luz ambiente (lux) | I2C | 0x10 |
| **AS7341** (ams) | espectro de luz em 8 cores + claro + infravermelho | I2C | 0x39 |
| **ICS-43434** (TDK) | som (microfone digital) | I2S | — |

O I2C usa o GPIO21 (SDA) e o GPIO22 (SCL), a 400 kHz, com pull-ups internos. O microfone usa o GPIO6 (clock), o GPIO7 (WS) e o GPIO5 (dados).

**Regra do projeto: o GPIO19 nunca é desligado pelo firmware.** Os sensores e o microfone ficam sempre alimentados. Desligar perderia o aprendizado do SGP41 e poderia alimentar os sensores "por trás" pelos pull-ups do I2C. A economia de energia vem dos modos de baixo consumo de cada sensor.

## 2. As tarefas do firmware (quem faz o quê)

O ESP32-C6 roda o **FreeRTOS**, um sistema operacional de tempo real. Cada função é uma **tarefa** com prioridade. Uma tarefa de prioridade maior interrompe as menores.

| Tarefa | Prioridade | Arquivo | Função |
|---|---|---|---|
| `audio_capture` | 6 | `main/audio_ml.c` | lê o microfone a cada 32 ms e mede o dB |
| `risk_alert` | 5 | `main/risk_alert.c` | envia o alerta de risco pelo MQTT na hora |
| `ot_task` (Thread) | 5 | `main/system_init.c` | rede Thread e MQTT (só com `APP_ENABLE_THREAD 1`) |
| `sensor_task` | 4 | `main/sensor_task.c` | lê os sensores (2 Hz contínuo na coleta; 5 amostras a cada 2 min no produto), calcula médias e flags, publica |
| `sgp_task` | 4 | `main/sensor_task.c` | mede o VOC a cada 10 s exatos |
| `audio_infer` | 3 | `main/audio_ml.c` | log-mel + rede neural, uma vez por segundo |

A ordem do boot está em `main/main.c` (`app_main`):
1. registra o motivo do último reset (`RESET,<código>,<nome>`), útil para achar brownout ou watchdog;
2. liga o gerenciamento de energia (seção 8);
3. NVS, rede e I2C;
4. **GPIO19 = 1**. O nível é definido *antes* de o pino virar saída, para não haver um pulso em 0 que desligaria os sensores;
5. tarefa de alerta → áudio e IA → Thread (se ligado) → tarefa de sensores.

## 3. O ciclo de leitura: amostra, burst e ciclo longo

No **modo COLETA**, a `sensor_task` trabalha em três escalas de tempo:

```
amostra (500 ms) ──► burst = 20 amostras (10 s) ──► ciclo longo = 5 bursts (~50 s)
   lê os sensores        média, flags, terminal, MQTT       média geral, desvio da temperatura
```

### 3.1 Uma amostra (a cada 500 ms)

Em `execute_short_burst`, cada amostra:
1. **Entra no "portão" dos sensores** (`risk_alert_sensor_gate_enter`). Se um alerta de risco estiver sendo enviado, a leitura espera ele terminar (seção 6).
2. Pega o **nível sonoro** atual. Quem calcula é a captura de áudio; o I2S só tem um leitor.
3. Lê **DPS368, VEML7700, SHT40 e AS7341**, nessa ordem.
4. Atualiza a **compensação do SGP41** com a umidade e a temperatura locais do SHT40. A `sgp_task` usa esses valores.
5. Sai do portão.
6. Guarda cada valor no vetor do burst. **Leitura que falhou vira "inválido"** (`INVALID_F = −9999`). Ela não entra nas médias e sai como `null` no MQTT. Assim uma falha nunca vira um número falso.

O intervalo é mantido por `vTaskDelayUntil`, que acorda no horário certo mesmo que a leitura tenha demorado.

### 3.2 Um burst (a cada 10 s)

Depois de 20 amostras:
- calcula a **média** de cada grandeza, só com as amostras válidas, e conta quantas leituras deram certo (`SHT40 20/20`…);
- marca **saturação** (VEML no máximo de 65 535 contagens ou AS7341 no fundo de escala), indicando luz forte demais para a configuração;
- guarda o burst num **histórico circular de 5 bursts** (~1 min);
- calcula as **flags** (seção 5);
- imprime o resumo colorido no terminal e **publica no MQTT** (seção 7).

### 3.3 O ciclo longo (a cada 5 bursts, ~50 s)

- Faz a média dos 5 bursts e guarda num histórico de 3 ciclos longos.
- Mostra o **desvio padrão da temperatura** entre eles: uma medida de estabilidade de alguns minutos.
- Hoje o ciclo longo só aparece no terminal (`CICLO LONGO`).

### 3.4 Modo PRODUTO: uma leitura a cada 2 min, envio em lote

- Uma leitura = **5 amostras a 2 Hz** (2,5 s), com as mesmas médias, contagens e flags de um burst.
- A leitura vai para um **buffer na RAM**. Quando juntam **5 leituras** (10 min), elas saem pelo MQTT uma atrás da outra: o rádio liga uma vez só.
- Cada mensagem leva o campo **`age_s`**, a idade da leitura em segundos, para o painel colocar o ponto na hora certa (ainda não há relógio/SNTP).
- Se o envio falhar, as leituras ficam no buffer (até 15, ou 30 min) e saem na próxima vez.
- Entre as leituras, a tarefa fica parada e o chip pode dormir. Custo medido: ~17 mC por leitura, ~0,14 mA de média (contra 1,5 mA com os sensores a 2 Hz sem parar).
- O SGP41 continua na sua tarefa, a cada 10 s, nos dois modos.
- Parâmetros em `main/power_profile.h`.

## 4. Cada sensor em detalhe

### SHT40: temperatura e umidade (`components/sht40/sht40.c`)
- Comando **0xFD** (alta precisão): ~±0,2 °C e ±1,8 % UR. A medida leva ~9 ms, e o firmware espera 20 ms.
- A resposta tem 6 bytes: temperatura e umidade, cada uma com um **CRC-8** que é conferido. Se o CRC não bate, a leitura é descartada.
- Conversão do datasheet: `T = −45 + 175·raw/65535` e `UR = −6 + 125·raw/65535`. A umidade é limitada a 0–100 %.
- Timeout I2C de 100 ms (era infinito; um barramento travado congelava tudo).

**Calibração de temperatura** (`TEMP_OFFSET_C` em `main/env_limits.h`):
- A placa de sensores fica sobre a placa principal (ESP32, IP5306, LDO) e ao lado do aquecedor do SGP41. Por isso o SHT40 lê **mais quente** que o ambiente.
- O firmware subtrai o offset e **recalcula a umidade** com a fórmula de Magnus, mantendo a mesma quantidade de vapor. O ar perto de um sensor mais quente tem UR menor.
- Hoje o offset é 0. Para calibrar: deixar a placa ligada ≥ 30 min dentro do case, pôr um termômetro de referência ao lado por 15 min e fazer `offset = média(placa) − média(referência)`.
- O terminal e o MQTT mostram o valor **corrigido** e o **bruto** (`temperature_raw_c`).
- Observado em 13/10: com o heater do SGP41 em baixo consumo, a temperatura caiu ~0,5 °C em 5 min. Parte do "quente" era autoaquecimento.

### DPS368: pressão (`components/dps310/dps310.c`)
- **Oversampling de 16×** para pressão e temperatura: mede 16 vezes e faz a média por dentro (precisão de ~±0,002 hPa, ~2 cm de altitude).
- Modo **contínuo** (*background*): o sensor mede sozinho e o firmware só lê o resultado.
- **Coeficientes de calibração:** cada chip vem de fábrica com 18 bytes de coeficientes (c0, c1, c00, c10…). O firmware os lê no boot e aplica a fórmula do datasheet, que compensa a pressão pela temperatura.
- Correções da fase A:
  - o loop que esperava os coeficientes não tinha limite e travava o boot se o sensor falhasse. Agora são 20 tentativas;
  - se o init falha, as leituras retornam erro, em vez de calcular pressão com coeficientes zerados.
- A pressão mal muda num cômodo (±0,1 hPa). No teste de 14/10 ela subiu 0,15 hPa quando a placa foi coberta pela boca.

### SGP41: qualidade do ar, índice de VOC (`components/sgp40/sgp41.c`)
- O SGP41 tem uma **placa aquecida** (hotplate) com material sensível a gases. A resistência muda com os compostos orgânicos voláteis (VOC: álcool, perfume, produtos de limpeza, hálito, cozinha).
- O valor bruto (SRAW) passa pelo **Gas Index Algorithm** da Sensirion (`components/sensirion_gas`). Ele aprende a "linha de base" do ambiente e devolve um **índice de 1 a 500**:
  - **100 = a média das últimas ~24 h**;
  - acima de 100 = ar pior que o normal, abaixo = melhor;
  - é uma medida **relativa** ao próprio ambiente, não uma concentração em ppm.
- **Compensação:** cada medida recebe a UR e a temperatura do SHT40, porque elas afetam o sensor.

**Modo de baixo consumo (fase C):**
- O NOx foi descartado: ele exige o heater ligado o tempo todo (~3 mA).
- O VOC é medido a cada **10 s**, numa tarefa própria (`sgp_task`) com período exato:
  1. 1ª medida liga o heater (resultado descartado);
  2. espera ~170 ms de aquecimento;
  3. 2ª medida vale;
  4. o heater é desligado (comando 0x3615).
- O algoritmo foi configurado para 10 s (`GasIndexAlgorithm_SAMPLING_INTERVAL`), como manda a nota de aplicação da Sensirion.
- Ficar numa tarefa separada garante os 10 s exatos que o algoritmo espera, mesmo quando a `sensor_task` está ocupada publicando.

**Aquecimento:**
- Nos primeiros ~50 s o algoritmo devolve 0 ("ainda não sei"). O firmware publica isso como `null`.
- Depois, o índice sobe e oscila enquanto aprende. Em 13/10 ele chegou a 164 e desceu a ~100 em 5 min.
- Por isso a flag de VOC só vale depois de **15 min** (`GAS_INDEX_WARMUP_S`). Antes disso, o terminal mostra "aquecendo".
- Teste de 14/10: a placa perto da boca levou o VOC de 100 a **210** (o hálito tem VOC). O sensor funciona.

### VEML7700: luz em lux (`components/veml7700/veml7700.c`)
- Ganho 1× e integração de **50 ms** → **0,1344 lx por contagem**. O fundo de escala é ~8 800 lx; acima disso satura (sol direto).
- Fórmula do datasheet: `lux = contagens × 0,0042 × (800/IT) × (2/ganho)`, com a correção de não-linearidade para valores altos.
- Flag **escuro**: abaixo de 10 lx (luz do cômodo apagada).

### AS7341: espectro de luz (`components/as7341/as7341.c`)
- Tem 11 canais: F1–F8 (415 a 680 nm, do violeta ao vermelho), **Clear** (luz total) e **NIR** (infravermelho próximo).
- O chip só tem 6 conversores. Um multiplexador interno (**SMUX**) liga os canais a eles em duas rodadas: F1–F4 e depois F5–F8 + Clear + NIR.
- Integração: `(ATIME+1)×(ASTEP+1)×2,78 µs = 30 × 1000 × 2,78 µs ≈ 83 ms` por rodada, com ganho 32×. Fundo de escala = 30 000 contagens.
- Uma leitura completa leva ~170 ms (as duas rodadas). Os canais de cada rodada são lidos numa única transação I2C, para não misturar integrações diferentes.
- Uso: distinguir tipos de luz (LED, incandescente, sol) e o ciclo dia/noite. Hoje é só registrado; não gera flag.

### ICS-43434: nível sonoro (dB)
- Microfone digital (I2S, 24 bits, 16 kHz). Sensibilidade do datasheet: **−26 dBFS a 94 dB SPL**.
- A cada bloco de 32 ms: tira o nível DC, calcula o RMS e converte: `dB SPL = 20·log10(rms·√2 / 2²³) + 26 + 94`.
- É **dB SPL sem ponderação A**. Ruído de fundo e graves contam mais do que contariam num decibelímetro comum. Por isso o quarto "silencioso" mede 55–62 dB.
- O valor por amostra é o do bloco mais recente (32 ms), então oscila bastante (63–85 dB numa conversa). A média do burst é mais estável.

## 5. As flags: o que é "fora do normal"

Todos os limites ficam num lugar só, `main/env_limits.h`, e as flags são calculadas **uma vez** por burst (`evaluate_flags`). O terminal e o MQTT usam exatamente as mesmas flags. Antes, cada um usava limites diferentes.

**Norma de referência: ABNT NBR 17037:2023** (qualidade do ar interior em ambientes climatizados). Ela substituiu a ANVISA RE 9/2003 em 2024 e foi adotada como referência para a residência, porque não há norma residencial.

| Flag | Condição | Observação |
|---|---|---|
| `temperature_out_of_range` | T < 21 °C ou T > 26 °C | média do burst, já corrigida |
| `temperature_variation` | desvio padrão da T nos últimos 5 bursts > 1,0 °C | variação brusca em ~1 min |
| `humidity_out_of_range` | UR < 35 % ou UR > 65 % | |
| `dark` | lux < 10 | informativa, não é crítica |
| `voc_elevated` | índice VOC ≥ 150, **depois de 15 min** | ar 50 % pior que a média |
| `nox_elevated` | sempre falso | NOx desligado |
| `audio_risk` | a IA confirmou risco | ver `docs/explicacao-ia.md` |
| `critical` | qualquer uma das de cima, exceto `dark` | o resumo mostra `STATUS: CRITICO -> ...` |

**Cada flag depende só do próprio sensor.** Antes, uma falha no VEML desligava as flags de temperatura. Uma leitura inválida nunca dispara flag.

## 6. O alerta de risco e o "portão" dos sensores

Quando a IA muda de estado (início ou fim do risco):
1. a tarefa de inferência só **avisa** a tarefa `risk_alert` (uma notificação) e continua ouvindo;
2. a `risk_alert`, com prioridade 5, maior que a dos sensores, coloca o evento numa **fila** de até 8 alertas;
3. para enviar, ela **fecha o portão dos sensores** (um semáforo). Nenhuma leitura I2C nova começa, e a atual termina;
4. **pausa o áudio**, publica `sensors/alert` com QoS 1 e espera a confirmação (PUBACK) do broker;
5. libera o áudio e os sensores.

- Se o MQTT estiver desconectado, o alerta fica na fila e é **reenviado** (a cada 2 s, ou 30 s sem rede) até ser confirmado. Antes, o alerta desistia depois de 3 s e o "fim do risco" podia se perder.
- Por que pausar sensores e áudio? Para que a transmissão de rádio, que puxa picos de corrente, não coincida com leituras. Com a alimentação atual da placa, esses picos causam brownout.

## 7. MQTT: o que é publicado

O Thread liga com `APP_ENABLE_THREAD 1` em `main/main.c`. Em casa, sem border router, fica em 0 e o terminal mostra `MQTT: desconectado` (no modo produto, as leituras esperam no buffer). Com ele ligado:

- **Rede:** Thread (802.15.4, IPv6) até um border router, que encaminha ao broker Mosquitto. Configuração em `main/mqtt_handler.c`.
- **`sensors/data`**, com QoS 1: a cada burst (10 s) no modo coleta; no produto, um lote de 5 mensagens a cada 10 min. Um JSON com:
  - `cycle`, `burst`, `uptime_ms`, `age_s` (idade da leitura; 0 no modo coleta);
  - `temperature_c` (corrigida), `temperature_raw_c`, `temperature_dps_c`, `temp_offset_c`, `humidity_pct`, `pressure_pa`, `lux`, `mic_db`;
  - `voc_index` e `nox_index` (`null` quando não há dado), `f1`…`f8`, `clear`, `nir`;
  - `audio_probability`, `audio_average`, `audio_votes`, `audio_history`, `audio_risk`;
  - `norm` e o objeto `flags` com todas as flags da seção 5.
- **`sensors/alert`**, na hora em que o risco começa ou termina, com QoS 1.
- **QoS 1:** o broker confirma o recebimento com um PUBACK. O firmware confere se a confirmação é da mensagem certa (`msg_id`; corrigido na fase A).
- Durante cada publicação, o áudio é pausado por até alguns segundos. É um ponto a melhorar: na fase B ficou pendente usar QoS 0 nos dados periódicos.

## 8. Energia e robustez

**Gerenciamento de energia (fases B e C):**
- **DFS:** a CPU fica em 40 MHz e sobe para 160 MHz só quando alguém pede, como a rede neural (~150 ms por segundo).
- **Light sleep automático** (*tickless idle*): quando todas as tarefas estão esperando, o chip dorme e acorda no próximo evento.
  - Com o **USB conectado ao PC, o light sleep fica bloqueado** de propósito (`CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION`), senão o monitor serial cairia. **A economia só aparece na bateria.**
  - Enquanto o microfone está ligado, o driver I2S também impede o sono. Daí a **escuta em ciclos** do modo produto (`docs/explicacao-ia.md`, seção 8).
- No light sleep, o ESP-IDF deixaria todos os GPIOs flutuando. O firmware **mantém o estado** do GPIO19 (sensores), GPIO15 (LED), GPIO21/22 (I2C) e GPIO6/7 (microfone).
- **Tick do FreeRTOS em 1000 Hz:** em 100 Hz, esperas de 1–5 ms dos drivers viravam zero, como os 5 ms do VEML ao ligar.
- **Thread como Sleepy End Device** (fase D, pronto no código): o rádio fica desligado e consulta o roteador pai a cada 1 s. Antes ele era roteador, com o rádio sempre ligado (~170 mA da bateria estimados). O light sleep mantém a RAM, então a conexão sobrevive ao sono.
- **Deep sleep foi testado e removido** (15/10): economizava só 0,11 mA, porque o piso de ~0,76 mA é da placa e não do ESP, e reiniciava o chip a cada ciclo, derrubando o Thread.

**Medido com o PPK2 em 15/10** (3,74 V no J6, sem USB e sem rádio; detalhes em `docs/testes/energia/registro.md`):

| Situação | Consumo | Autonomia ideal (3000 mAh) |
|---|---|---|
| Placa parada (dormindo) | 1,2 mA | ~104 dias |
| Sensores a 2 Hz, sem microfone | 2,7 mA | ~46 dias |
| **Modo produto em silêncio** | **6,7 mA** | **~18,5 dias** |
| Microfone ligado, sem IA | 19,8 mA | ~6 dias |
| Modo coleta / escuta contínua | 24,8 mA | ~5 dias |

O rádio ainda não foi medido; a estimativa é de +0,3 a 1,2 mA. Antes da medição, a estimativa era de ~30–35 mA.

**Robustez (fase A):**
- **Watchdog de tarefas, 30 s:** se a tarefa de sensores, de captura ou de inferência travar, a placa reinicia sozinha. O motivo aparece no próximo boot (`RESET,...,watchdog de tarefa`).
- **Timeouts I2C** de 100 ms nos drivers (alguns eram infinitos).
- **Brownout:** o detector de tensão baixa reinicia a placa se o 3,3 V cai. O problema é de hardware: o D7 alimenta o LDO direto da bateria. A correção definitiva fica para a próxima revisão da placa (buck-boost TPS63802).

## 9. Ferramentas para acompanhar

| Ferramenta | Uso |
|---|---|
| `python3 tools/monitor.py --port /dev/ttyACM0` | terminal + log completo em `dados/logs/` + gráficos ao vivo da IA e dos sensores (reabre a porta se cair) |
| `python3 tools/ai_plot.py --file <log ou csv> --png ia.png` | gráfico da IA a partir de um log salvo |
| `python3 tools/record.py --port /dev/ttyACM0` | grava áudio da placa para o treino |
| `idf.py -p /dev/ttyACM0 flash` | grava o firmware |

## 10. Perguntas prováveis da banca

1. **Por que médias de 10 s e não cada leitura?** Reduzem o ruído (20 amostras), diminuem o volume de mensagens e ainda reagem rápido para conforto térmico.
2. **Por que o VOC é um índice e não ppm?** O SGP41 não é seletivo a um gás. A Sensirion recomenda o índice relativo, que mostra se o ar está pior que o normal *daquele* ambiente.
3. **Por que a NBR 17037?** É a norma brasileira vigente de qualidade do ar interior. Não existe norma residencial, então ela é usada como referência.
4. **Por que a temperatura precisa de offset?** A eletrônica aquece o sensor. Sem calibração, a placa lê alguns décimos a alguns graus a mais.
5. **Por que os sensores nunca são desligados?** Para manter o aprendizado do SGP41 e não alimentar os sensores pelos pull-ups do I2C. A economia vem dos modos internos de cada sensor.
6. **O que acontece se um sensor falhar?** A leitura vira "inválida", sai como `null`, não entra nas médias e não dispara flags. O resumo mostra quantas leituras deram certo.
7. **Limitações:**
   - temperatura sem calibração;
   - VOC relativo e lento para aprender;
   - consumo do rádio ainda não medido, e os picos de transmissão podem causar brownout;
   - o AS7341 ainda não gera nenhuma informação útil ao usuário.
