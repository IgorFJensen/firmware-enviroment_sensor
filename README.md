# EnvSens — firmware (ESP32‑C6)

Monitor de ambiente residencial do TCC de Igor Jensen (UFES / LAEEC). O dispositivo mede:

- temperatura, umidade e pressão;
- qualidade do ar (VOC);
- luz e espectro.

As medições são conferidas contra a **ABNT NBR 17037:2023**. Uma **IA embarcada (TinyML)** escuta o microfone e detecta situações de risco pela voz, como grito e choro. O áudio nunca sai do aparelho: só a probabilidade e o estado de risco são enviados, por **Thread → MQTT**.

**Comece pelo [guia do sistema](docs/guia-envsens.html)** (abra no navegador). Ele tem diagramas do hardware, das tarefas, dos dois modos, da escuta em ciclos e do consumo medido.

## Estrutura

```
.
├── main/                 firmware da aplicação
│   ├── main.c            ← escolha do MODO (coleta/produto) e do Thread
│   ├── audio_ml.c        captura do microfone, IA, escuta em ciclos, LED
│   ├── sensor_task.c     leituras, flags da norma, terminal, envio em lote
│   ├── risk_alert.c      fila e envio dos alertas de risco
│   ├── mqtt_handler.c    cliente MQTT
│   ├── system_init.c     Thread (Sleepy End Device)
│   ├── power_profile.h   parâmetros do modo produto (2 min, lote de 5)
│   ├── power_test.c/.h   modo de teste de energia com o PPK2
│   └── env_limits.h      limites da norma, calibração, opções do terminal
├── components/           drivers e IA
│   ├── sht40, dps310 (DPS368), sgp40 (SGP41), sensirion_gas, veml7700, as7341
│   ├── ics43434          microfone I2S
│   ├── tinyml_runtime    log-mel em ponto fixo + TFLite Micro + votação
│   └── tinyml_model      modelo V8-M INT8
├── tools/                ferramentas no PC (monitor, gráficos, gravação)
├── ml/                   treino e exportação dos modelos (ver ml/README.md)
├── docs/                 documentação (vai para o GitHub)
│   ├── guia-envsens.html     visão geral com diagramas
│   ├── explicacao-ia.md      a IA em detalhe
│   ├── explicacao-sensores.md  sensores, flags, MQTT e energia
│   ├── plano-melhorias.md    decisões de projeto e próximos passos
│   └── testes/
│       ├── ia/               registro dos testes da IA + CSVs dos testes registrados
│       └── energia/          protocolo e registro das medições com o PPK2
└── dados/                só no PC (fora do git): PPK2, logs, gravações
    ├── energia/          CSVs do Power Profiler
    ├── logs/             sessões do tools/monitor.py (log, CSV da IA, gráficos)
    └── recordings/       áudios gravados pela placa (tools/record.py)
```

O ESP-IDF exige `CMakeLists.txt`, `sdkconfig`, `sdkconfig.defaults`, `partitions.csv` e `dependencies.lock` na raiz. Esses arquivos não devem ser movidos.

## Modos

No topo de `main/main.c`:

```c
#define APP_MODE           APP_MODE_PRODUTO   // APP_MODE_COLETA (1) ou APP_MODE_PRODUTO (2)
#define APP_ENABLE_THREAD  0                  // 1 liga o Thread + MQTT (precisa de border router)
```

| | Coleta (1) | Produto (2) |
|---|---|---|
| Uso | coletar dados e testar com o PC | funcionar na bateria |
| Sensores | 2 Hz o tempo todo | 5 amostras a cada 2 min, lote a cada 10 min |
| IA | inferência a cada 1 s, sempre | escuta em ciclos: dorme no silêncio, acorda com som |
| Serial | tabelas com espectro, `AI,`, gravação de áudio | tabelas, `AI,`, `LVL,` |
| Consumo medido | ~24,8 mA | 6,7 mA em silêncio, ~24,8 mA com voz |

## Compilar e gravar

ESP-IDF **5.4.1**:

```bash
. ~/esp/v5.4.1/esp-idf/export.sh
idf.py build
idf.py -p /dev/ttyACM0 flash
```

## Ferramentas

```bash
python3 tools/monitor.py --port /dev/ttyACM0    # terminal + log + gráficos da IA, sensores e espectro
python3 tools/record.py  --port /dev/ttyACM0    # grava áudio pela placa (modo coleta)
python3 tools/ai_plot.py --file dados/logs/sessao_<data>.txt   # refaz o gráfico da IA
```

Dependências: `pip install pyserial matplotlib`. Os arquivos gerados vão para `dados/` e ficam fora do git.

## Hardware

- **Placa principal:**
  - ESP32‑C6‑WROOM‑1‑N8;
  - IP5306 (carga e boost) e LDO de 3,3 V;
  - USB‑C;
  - LED de risco no GPIO15.
- **Placa de sensores:** SHT40, DPS368, SGP41, VEML7700, AS7341 e microfone ICS‑43434. É ligada pelo GPIO19, que o firmware **nunca desliga**.
- **Bateria:** Li‑Po de 3,7 V e 3000 mAh.
