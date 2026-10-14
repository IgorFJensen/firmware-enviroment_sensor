# EnvSens — Documento de passagem (13/10/2026, 21h)

> Gerado na conversa "Case design..." do projeto TCC (claude.ai) para continuar no Claude Code.
> PC do Igor (Linux), pasta `/home/jensen/Documents/GitHub/firmware-enviroment_sensor`.
> Repositório: `github.com/IgorFJensen/firmware-enviroment_sensor`. Branch de trabalho atual: **`Audio-graph`** (último commit `c5196c1`).
> Tudo o que está no repositório (scripts, firmware) é a versão final; este documento aponta para os arquivos em vez de copiar milhares de linhas de código.

---

## 0. Atualização de 14/10/2026 (leia primeiro)

As seções 1 a 9 abaixo são o retrato de 13/10, 21h. Desde então:

- **IA V8‑M na placa** (substitui a V7):
  - grito e choro reais no treino;
  - inferência a cada 1 s em ~285 ms (log-mel em ponto fixo);
  - limiar 0,75 / 0,70 com 2 votos em 4.
  - Testes 3 e 4 em `docs/testes-ia/registro.md`. No teste de 14/10, 5 alarmes para 5 áudios de choro/grito e nenhum na conversa.
- **Fases A–D de robustez e bateria:** `docs/plano-melhorias.md`. Decisões do Igor:
  - o GPIO19 nunca desliga;
  - o NOx foi descartado (SGP41 só VOC, em baixo consumo);
  - escuta em ciclos aprovada;
  - Thread como Sleepy End Device.
- **Material de estudo atualizado:**
  - `docs/explicacaoIA.md`: a IA como está hoje;
  - `docs/explicacaoSensores.md`: leitura dos sensores, flags, alertas, MQTT e energia.
- **Ferramenta:** `python3 tools/monitor.py --port /dev/ttyACM0` (terminal + log em `logs/` + gráficos da IA e dos sensores).
- **Itens da seção 7 que mudaram:**
  - item 1: a V7 foi para a placa e já foi substituída pela V8;
  - item 6: inferência ~285 ms, resolvido;
  - item 8: bateria e medidor de corrente chegam em 15/10.
- **Ainda em aberto:**
  - escuta em ciclos não ativa no ambiente do quarto (critério de áudio a ajustar);
  - Thread desligado (brownout);
  - temperatura sem calibração;
  - consumo não medido;
  - V8‑S não treinada.

---

## 1. Objetivo

- **TCC** de Igor Jensen (UFES / LAEEC). Produto: **EnvSens**, um dispositivo de monitoramento de ambiente residencial.
- **O que ele mede:**
  - temperatura, umidade e pressão;
  - VOC e NOx (índices da Sensirion);
  - luz e espectro;
  - nível sonoro.
- **IA embarcada (TinyML):** escuta o microfone e detecta "risco pela voz" (raiva, medo ou tristeza).
- **Como envia:** dados e alertas via **Thread → MQTT** (Node-RED/dashboard).
- **Problema que resolve:** avisar sobre condições ambientais fora da norma (ABNT NBR 17037:2023) e sobre situações de risco detectadas pela voz. O áudio **nunca sai do aparelho**; só sai a probabilidade e o estado (argumento de privacidade/LGPD).
- **"Case design":** a caixa impressa em 3D para o produto acabado. Abriga as duas placas empilhadas e a bateria. A placa de sensores fica exposta no topo. O orientador pediu para mostrar o "produto acabado" (case + funcionamento a bateria).
- **Orientações do professor (07/10):**
  - focar na IA rodando na placa comissionada (além da IA de voz, ver outras ideias de IA; falar com o Helder);
  - fazer uma **demo ao vivo**;
  - descrever o hardware **brevemente** (diagrama de blocos, foto, sensores);
  - mostrar a placa comissionada na rede Thread com MQTT, Node-RED, ESPHome e dashboard;
  - mostrar o produto acabado.
- **Decisões do Igor para o texto:**
  - reduzir a parte de hardware;
  - **foco principal na IA** (melhorar a atual e criar estratégias além do áudio);
  - gráficos das decisões da IA em 3 cenários: silêncio, conversa normal e fatores de risco.

## 2. Contexto técnico

### Hardware (KiCad 9, repositório `Hard-EnvSens`)

**Placa principal (60×60 mm, 2 camadas):**
- ESP32-C6-WROOM-1-N8: RISC-V, **sem FPU**, 8 MB de flash.
- IP5306 (carregador + boost 5 V).
- LDO SPX3819 (3,3 V) e TPS79318 (1,8 V).
- Chave TPS22918 que liga os sensores pelo GPIO19.
- USB-C.
- Conector de bateria J6, Molex KK 2,54 mm.
- Botões BOOT, EN e ON-OFF.
- LED de risco no GPIO15.
- BMI160 previsto, mas **não montado**.

**Placa de sensores (34,7×15,7 mm):**
- Encaixa sobre a principal por J2 (1×4) e J5 (2×2), a ~11 mm de altura.
- Sensores:

| Sensor | Grandeza | Interface |
|---|---|---|
| SHT40 | T/UR (principal) | I2C 0x44 |
| DPS368 | pressão (+T diagnóstico) | I2C 0x77 |
| SGP41 | VOC/NOx Index (Gas Index a cada 1 s) | I2C 0x59 |
| VEML7700 | lux | I2C 0x10 |
| AS7341 | espectro F1–F8, Clear, NIR | I2C 0x39 |
| ICS-43434 | microfone I2S 16 kHz (−26 dBFS a 94 dB SPL) | I2S |

**Pinos:** I2C em SDA GPIO21 / SCL GPIO22 a 400 kHz. I2S em BCLK GPIO6, WS GPIO7, SD GPIO5.

**Caminho de alimentação** (causa do brownout, ver seção 7): a entrada do LDO U13 é um "OU" de três Schottky CMS30I30A:
- D6 (USB +5 V);
- D5 (boost do IP5306);
- **D7 (Bat+ direto)**.

**Bateria escolhida:** Rontek Li-po 3,7 V 3000 mAh, 9,5×40×58 mm, com PCM (Mercado Livre). Atenção: a bateria costuma vir com JST-PH 2.0 e a placa usa Molex KK, então é preciso trocar o plug ou o conector. **Ainda não testada.**

### Firmware

- **Base:** ESP-IDF **5.4.1**, FreeRTOS (HZ=100), OpenThread FTD, MQTT, console USB-Serial-JTAG, brownout nível 7.
- **Tarefas:** áudio I2S (prio 6), OpenThread (5), alerta (5), sensores (4), inferência TinyML (3).
- **Ciclo de sensores:** burst de 20 amostras a 2 Hz → 1 publicação MQTT por burst. A cada 5 bursts, média longa (só no terminal).
- **MQTT:**
  - broker `mqtt://[fd6b:f925:aaf4:3710:2b7a:c448:24b3:235c]:1883`, QoS 1, sem TLS e sem autenticação;
  - tópicos `sensors/data` e `sensors/alert`;
  - os valores sem leitura válida vão como `null`.
- **Norma:** apenas **ABNT NBR 17037:2023** (21–26 °C, UR 35–65 %); a ANVISA foi removida pelo Igor.
- **Outros limites:**
  - VOC ≥ 150 e NOx ≥ 20, só depois de 60 s do primeiro índice válido;
  - escuro < 10 lux;
  - variação de temperatura: desvio > 1,0 °C entre 5 bursts.
- **Calibração:** `TEMP_OFFSET_C` (`main/env_limits.h`) está em 0.0 e corrige a UR por Magnus. `MIC_DB_CAL_OFFSET` serve para o ajuste fino do dB SPL.

### IA de áudio atual na placa (V6.1)

- **Modelo:** DS-CNN INT8 com **17 136 bytes** e 3 913 parâmetros. Arena de 64 KB (~34,7 KB usados).
- **Entrada:**
  - log-mel 49×32, calculado sobre 1 s de áudio a 16 kHz;
  - frame 480, passo 320, FFT 512, Hann periódica;
  - 32 mel entre 80 e 7600 Hz, `ln(energia + 1e-6)`;
  - PCM vira int16 por `raw >> 16` (24 bits alinhados no slot de 32).
- **Saída:** sigmoid (probabilidade de risco).
- **Treino:** CREMA-D, votos só de voz.
  - Risco = raiva/medo/tristeza; não risco = alegria/neutro; nojo descartado.
  - Filtros: ≥ 7 respostas, ≤ 25 % de votos de nojo, confiança ≥ 0,70.
  - 1 410 gravações de risco e 2 901 de não risco → 6 015 / 11 172 janelas de 1 s com 50 % de sobreposição.
  - Divisão por locutor 70/15/15.
  - Script: `ml/train_cremad_v61_voicevote_binary.py`; manifest: `ml/dataset/voicevote_v61_manifest.csv` (17 187 linhas).
- **Execução e decisão no firmware:**
  - inferência a cada 2 s (`AUDIO_ML_INFERENCE_DIVIDER 2`);
  - ativa com **2 de 3 votos**; liga e mantém com os limiares de `components/tinyml_runtime/tinyml_runtime.h`;
  - na `main`: 0,415 / 0,400; na `Audio-graph`: **0,55 / 0,50** (provisórios).
- **Tempos:** inferência ≈ **850 ms** (era ~1047 ms antes do mel esparso).

### Ferramentas

- Python 3 + TensorFlow **2.16–2.20** (testado com 2.20 CPU), numpy, scipy, scikit-learn, pyserial.
- OpenSCAD (case), GitHub Desktop.
- O Igor usa **Linux** para código (Windows não).
- Porta serial: `/dev/ttyACM0`.

### Restrições

- ESP32-C6 sem FPU (inferência lenta).
- RAM: mel esparso para economizar 33 KB.
- Bateria e consumo não medidos (estimativa: 70–100 mA).
- Prazo do TCC: não definido nesta conversa.

## 3. Decisões tomadas

1. **Somente NBR 17037** em vez da ANVISA RE 9/2003. Motivo: a NBR substituiu a RE 9 em 25/07/2024. Alternativa descartada: norma selecionável.
2. **SHT40 como temperatura principal**, com offset + Magnus. Motivo: precisão de ±0,2 °C. Descartado: DPS368 (±0,5 °C).
3. **Thread desligado na branch Audio-graph** (`APP_ENABLE_THREAD 0` em `main/main.c`). Motivo: os picos de TX causavam **brownout**. Antes houve uma tentativa com TX a 10 dBm (`OT_TX_POWER_DBM 10` em `main/system_init.c`). No teste 2, com o rádio desligado, houve 0 reinícios.
4. **Limiares provisórios 0,55 / 0,50** (commit `dc49aeb`). Motivo: o podcast gerava ~6 falsos alarmes com 0,415. Os tapas continuam ativando, porque o problema é do modelo.
5. **Mel esparso** (2 taps por bin, em vez da matriz densa 257×32). Mesmo resultado numérico, menos RAM e mais rapidez.
6. **Gravação pela própria placa** (`tools/record.py` + streaming no firmware). Motivo: dados reais do microfone/ambiente para treinar. Formato: linhas `AUD,<seq>,<crc16>,<base64 de 1024 bytes>`. Duração padrão **5 minutos**; o Enter cria um arquivo novo com o mesmo rótulo.
7. **V7 = mesma arquitetura DS-CNN da V6.1** (cabe e roda no mesmo tempo). Descartado por enquanto: modelo maior/BC-ResNet (fica para depois).
8. **Normalização da V7:** subtrair a **média global (um escalar) do log-mel da janela**.
   - Motivo: o microfone entrega a fala ~30 dB abaixo do CREMA-D. A V6.1 usava o volume como pista e nunca disparava com fala real em −50 dBFS (recall 0,6 %).
   - **Descartado: CMVN por banda.** Ele removeria também o formato do espectro (timbre do grito), que é pista de emoção.
   - **Descartado: PCEN.** Mais complexo de portar.
9. **Negativos que não são fala:** ESC-50 (sem a classe `crying_baby`), ruídos sintéticos (branco, rosa, marrom, zumbido 50/60 Hz, "ventilador") e as gravações do aparelho.
   - FSD50K, MUSAN e Common Voice ficaram de fora porque eram inacessíveis da nuvem; no PC podem ser usados.
10. **Divisão das gravações do aparelho por tempo dentro de cada arquivo:** 0–70 % treino, 75–85 % validação, 90–100 % teste. Motivo: há poucos arquivos; as folgas evitam que janelas vizinhas vazem entre treino e teste.
11. **Avaliação por alarmes falsos por hora**, com a mesma lógica de votos do firmware (janela de 1 s a cada 2 s, 2 de 3, histerese).
12. **Blocos perdidos nas gravações:** cada bloco de 512 amostras todo em zero é trocado pelo bloco vizinho (`conceal_gaps`), para a IA não aprender "buraco = não risco".
13. **Commits:** autor **"Igor Jensen" <igorrferrari@gmail.com>**, **sem** o Claude como coautor (pedido explícito). Use `git -c user.name="Igor Jensen" -c user.email="igorrferrari@gmail.com" commit ...`.

## 4. Estado atual

### Pronto
- **`main`** (PR #2, merge `244922c`):
  - limites unificados (NBR) e terminal reorganizado;
  - SHT40 + offset;
  - correção do SMUX do AS7341 (CFG6 0xAF), DPS368 propagando erros, não-linearidade do VEML7700;
  - mic em dB SPL;
  - `.gitignore` do dataset.
- **`Audio-graph`:**
  - saída serial `AI,uptime_ms,n,prob,media,votos,historico,risco,limiar,mic_db,infer_ms,feature_ms,invoke_ms` e `RESET,<cod>,<motivo>` no boot;
  - `tools/ai_plot.py` (gráfico contínuo ao vivo + CSV; também lê CSVs antigos);
  - mel esparso e medição de tempos;
  - Thread desligado;
  - limiares 0,55/0,50;
  - streaming de áudio + `tools/record.py`;
  - correção do pânico ao iniciar a gravação (tarefa de comando só sinaliza; pilhas de 6144 / 4096). As gravações das 19:41 em diante funcionaram, então a correção parece OK.
- **Commit `c5196c1`:**
  - `ml/train_v7.py`;
  - firmware com `TINYML_FEATURE_MEAN_NORM` (o código existe, mas a macro **não está definida** → vale 0 e o firmware continua igual ao da V6.1);
  - logs em WARN durante a gravação (**não testado em hardware**);
  - `record.py` mostra os blocos descartados pela fila (campo do AUDSTOP).
- **Case:** 3 STLs entregues em `EnvSens_case_STL.rar` (`1_tampa_de_cima.stl`, `2_base_mediana.stl`, `3_tampa_de_baixo.stl`).

### Pela metade
- **Treino V7.**
  - O 1º treino na nuvem terminou (resultados abaixo). Porém o EarlyStopping olhava `val_loss` e parou na época 17, com o melhor modelo na época 7.
  - O script foi corrigido para monitorar `val_auc` (patience 12, ReduceLR com patience 4).
  - O 2º treino estava na época 54/60 (val_auc ≈ 0,819) quando foi interrompido; **o resultado se perdeu**.
  - **O modelo V7 ainda não foi exportado para o firmware.**

**Resultados do 1º treino V7** (teste: CREMA-D com locutores separados, ESC-50 fold 5 e o trecho final de 10 % das gravações do aparelho):

| Teste | V6.1 (0,55/0,50) | V7 int8 (limiar 0,60/0,55) |
|---|---|---|
| CREMA-D, volume original: AUC / acurácia balanceada | 0,823 / 0,735 (recall 0,560, especificidade 0,910) | 0,773 / 0,668 (recall 0,398, especificidade 0,937) |
| CREMA-D a **−50 dBFS** (volume do aparelho): AUC / acurácia balanceada | 0,657 / 0,503 (**recall 0,006**) | 0,757 / 0,649 (recall 0,352) |
| ESC-50 teste (32,7 min): alarmes/h | **371** (52,5 % das janelas acima do limiar; p média 0,625) | **20,2** (3,7 %; p média 0,124) |
| Aparelho, não risco (2,1 min): janelas acima | 0 % (p média 0,377) | 4,5 % (p média 0,122, p95 0,584) |
| Aparelho, choro (0,1 min): janelas acima | 25 % (p média 0,423) | 25 % (p média 0,493, p95 0,781) |

- Tamanho int8 da V7: **15 224 bytes**.
- Tempo: ~22–40 s por época em 2 núcleos de CPU; 9 min no total do 1º treino.

### Não começado
- Exportar a V7 para a placa e testar.
- FFT em ponto fixo.
- Calibração de temperatura/som contra referência.
- Histerese nas flags de T/UR.
- SNTP/timestamp; fila local MQTT.
- Ponderação A (dBA).
- Teste MQTT na rede Thread depois das mudanças.
- Prints do Node-RED/ESPHome/dashboard.
- Medição de corrente/bateria.
- "IA além do áudio" (ideias em aberto).
- Atualizar `MODEL_V61_METADATA.json`.

## 5. Conteúdo produzido (versões finais)

### 5.1 Como treinar a V7 no PC (rodar na raiz do repositório)

**1) Dependências:**

    pip install "tensorflow>=2.16,<2.21" numpy scipy scikit-learn soundfile

**2) CREMA-D:** são precisos os WAVs **originais** (a pasta `AudioWAV`, 4 311 arquivos usados pelo manifest).
- Se já existe no PC: o caminho está em `CREMAD_ROOT` dentro de `ml/prepare_cremad_v61_voicevote.py`.
- Senão, baixe um a um de `https://media.githubusercontent.com/media/CheyneyComputerScience/CREMA-D/master/AudioWAV/<arquivo>`. A lista de arquivos é a coluna `source_file` do manifest:

    mkdir -p ~/data/cremad && cut -d, -f2 ml/dataset/voicevote_v61_manifest.csv | tail -n +2 | sort -u | \
      xargs -P 16 -I{} curl -sS --retry 3 -o ~/data/cremad/{} https://media.githubusercontent.com/media/CheyneyComputerScience/CREMA-D/master/AudioWAV/{}

**3) ESC-50** (2 000 clipes de 5 s, ~880 MB):

    mkdir -p ~/data/esc50 && curl -sS https://raw.githubusercontent.com/karolpiczak/ESC-50/master/meta/esc50.csv -o ~/data/esc50.csv
    tail -n +2 ~/data/esc50.csv | cut -d, -f1 | xargs -P 16 -I{} curl -sS --retry 3 -o ~/data/esc50/{} https://raw.githubusercontent.com/karolpiczak/ESC-50/master/audio/{}

**4) Baseline V6.1** (opcional, para comparar): extrair o `.tflite` de `components/tinyml_model/model_data.cc`:

    python3 -c "import re;s=open('components/tinyml_model/model_data.cc').read().split('g_model[] = {')[1].split('};')[0];open('ml/build_v7_v61.tflite','wb').write(bytes(int(x,16) for x in re.findall(r'0x([0-9a-fA-F]{2})',s)))"

**5) Treinar.** As gravações ficam em `recordings/`, com `index.csv`.

    python3 ml/train_v7.py --cremad ~/data/cremad --esc50 ~/data/esc50 --esc50-csv ~/data/esc50.csv \
      --recordings recordings --baseline ml/build_v7_v61.tflite --out ml/build_v7

Saídas em `ml/build_v7/`: `v7.keras`, `v7_int8.tflite`, `v7_report.json` (limiares escolhidos e métricas V7 × V6.1) e `history.csv`.

**6) Exportar para o firmware.** Rodar de novo com `--export`, ou adaptar para não retreinar.
- `--export` escreve `components/tinyml_model/model_data.cc` e `components/tinyml_model/MODEL_V7_METADATA.json`. Os caminhos são relativos, então é preciso rodar na raiz do repositório.
- **Em seguida, obrigatoriamente:**
  - adicionar em `components/tinyml_runtime/tinyml_runtime.h`:

        #ifndef TINYML_FEATURE_MEAN_NORM
        #define TINYML_FEATURE_MEAN_NORM 1
        #endif

  - trocar `TINYML_RISK_ON_THRESHOLD` / `TINYML_RISK_OFF_THRESHOLD` por `limiar_on` / `limiar_off` do `v7_report.json` (o 1º treino deu 0,60 / 0,55).
- **Atenção:** o modelo V7 com `MEAN_NORM=0`, ou a V6.1 com `MEAN_NORM=1`, dá resultado errado.
- Depois: `idf.py build flash monitor` e um teste com `tools/ai_plot.py`.

### 5.2 O que o `ml/train_v7.py` faz (resumo; o código completo está no repositório)

- **Rótulos das gravações do aparelho:**
  - coluna `conteudo` contém grit / chor / brig / raiva / socorro / medo / discuss / xing / berr / agress / panic / desespero / risco → **risco**;
  - o resto → não risco;
  - para forçar, criar uma coluna `classe` no `index.csv` com `risco` / `nao_risco` / `ignorar`.
- **Aumento de dados:**
  - fala do CREMA-D: deslocamento ±1280 amostras; EQ (filtro `1 − a·z⁻¹`, a ∈ ±0,6) com probabilidade 0,5; reverberação sintética (RT60 0,15–0,7 s) com probabilidade 0,3; nível −60 a −15 dBFS; ruído real com SNR 0–25 dB e probabilidade 0,65; quantização int16;
  - não-fala: nível −75 a −15 dBFS;
  - aparelho: ganho ±6 dB;
  - SpecAugment: máscara de até 5 frames e 3 bandas, probabilidade 0,5.
- **Composição de cada época:** todo o treino do CREMA-D + não-fala (35 % desse tamanho) + aparelho não risco (25 %) + aparelho risco (10 %, se existir). Os pesos equilibram positivos e negativos.
- **Treino:** Adam 1e-3, lote 64, até 60 épocas, EarlyStopping por `val_auc`.
- **Escolha do limiar:** varre 0,10 a 0,90 e maximiza a acurácia balanceada de validação. Há penalidade quando mais de 2 % das janelas de não-fala / aparelho de validação passam do limiar. O OFF fica em ON − 0,05.

### 5.3 Firmware: o que o `TINYML_FEATURE_MEAN_NORM` faz (já no código, em `extract_logmel`)

- Com a macro em 1, o log-mel vai para `float s_logmel[49*32]` (6,3 KB).
- Calcula-se a média dos 1 568 valores e quantiza-se `s_logmel[i] − média` para a entrada int8.
- É idêntico a `features_v7()` no Python.

### 5.4 Case (versão final, 08/10)

- **Arquivo-fonte:** `envsens_case.scad` (OpenSCAD). Está **só na nuvem do chat antigo**; o Igor tem os STLs.
- **Medidas gerais:** externo **64,6 × 64,6 × 32 mm** (+ placa de sensores por cima).
- **Parâmetros:**
  - placa 60×60×1,6; folga 0,3; parede 2,0; raio dos cantos 3,0; fundo 2,2;
  - bolso da bateria Rontek 9,5×40×58 (folga 0,4 por lado; bay_h = 9,5 + 1,5);
  - andar (tray) 2,4 mm; postes de 4 mm sob a PCB nos furos (2,78; 2,80), (57,58; 2,49), (2,80; 57,17), (57,49; 57,15);
  - tampa 1,5 mm; stack_h 11,0; folga de 0,2 mm entre o topo da tampa e a placa pequena (a placa de sensores apoia na tampa e os headers não fazem força);
  - `label = ""` (sem texto); `button_holes = false` (botões cobertos, sem pinos);
  - 5 fendas de ventilação no topo da tampa (2,0 × 20 mm, passo 4,5 mm, sobre o ESP32);
  - recortes para J2/J5/J7, LEDs e USB-C.
- **Parafusos:** 4× M3×14 (tampa → postes) e 4× M3×18 escareados (fundo → andar).
- **Peças:**
  - **tampa de cima** (`1_tampa_de_cima.stl`);
  - **base mediana** / andar (`2_base_mediana.stl`);
  - **tampa de baixo** / fundo com bateria (`3_tampa_de_baixo.stl`).

## 6. Arquivos enviados / documentos do projeto

**Arquivos que o Igor enviou:**
- **`Hard-EnvSens.rar`**: projeto KiCad 9 das placas. Dele vieram os furos, os conectores e o caminho de alimentação descritos acima.
- **`sdkconfig.old`**: configuração do ESP-IDF (console USB-Serial-JTAG primário, secundário nenhum).
- **Pasta do firmware**: o mesmo conteúdo do repositório.
- **`recordings.zip`** (13/10). Ficou no chat antigo; a original está no PC em `recordings/`. Todas as gravações são de 13/10:

| id | conteúdo | s | perdidos | CRC | dBFS | IA V6.1 p média / máx |
|---|---|---|---|---|---|---|
| 1, 2 | ruído sem ventilador | 30 | 50, 47 | 6, 3 | −67 | 0,35 / 0,36–0,38 |
| 3, 4 | ruído com ventilador velocidade média | 30 | 49, 48 | 4, 3 | −57 / −56 | 0,40–0,43 / 0,43–0,45 |
| 5, 6 | áudio com ventilador e eu ouvindo um vídeo bem longe | 30 | 48, 47 | 4, 2 | −54,5 | 0,44 / 0,48–0,54 |
| 7, 8 | áudio de choro no fundo (**rótulo = risco**) | 30 | 47, 48 | 2, 4 | −54 | 0,42–0,47 / 0,51–0,56 |
| 9–13 | cantando uma música animada | 30 cada | 47–52 | 2–4 | −47 a −50 | 0,35–0,37 / 0,41–0,43 |
| 14 | ruído com ventilador ligado | 300 | 471 | 25 | −55 | 0,44 / 0,46 |
| 15 | ruído sem ventilador ligado | 300 | 529 | 37 | −67 | 0,35 / 0,39 |
| 16 | eu jogando com barulho do teclado e cantando músicas às vezes | 300 | 495 | 35 | −51,5 | 0,34 / 0,46 |

  Total ≈ 21,5 min, dos quais só **1 min é de risco**.

**CSVs da IA no repositório (branch Audio-graph):**
- `ai_20261013_184636.csv` (teste 1);
- `ai_20261013_191046.csv` e `ai_20261013_192048.csv` (commit `f41babe`, **ainda não analisados**).

**Documentos do Projeto "TCC" no claude.ai:**
- `claude/ia-audio-testes.md`: registro vivo dos testes da IA.
  - **Teste 1** (cantando + ventilador): 33 inferências, p média 0,352, p95 0,398, 2 reinícios por brownout.
  - **Teste 2** (~280 s, Thread desligado): 0 reinícios.
    - ruído com ventilador: p 0,27–0,40;
    - **tapas: até 0,78** (ativou);
    - multidão: 0,36–0,38;
    - **podcast: 0,38–0,50, ~6 falsos alarmes** com 0,415;
    - silêncio: 0,34–0,35.
  - Contém também o diagnóstico, o plano V7 e o backlog.
- `claude/tcc-artigo-status.md`:
  - formato do TCC: modelo UFES abnTeX2 em modo PG 2;
  - repositório `IgorFJensen/TCC-Igor` (privado);
  - capítulos: 1 Introdução, 2 Trabalhos Relacionados, 3 Visão Geral, 4 Monitoramento Ambiental, 5 Detecção de Risco pela Voz, 6 Comunicação Thread e Alertas, 7 Consumo Energético, 8 Conclusão;
  - cores: preto = Igor; azul = Claude (reescrever); vermelho = pendência;
  - seções novas a escrever: 3.1, 4.1 (aviso), 4.3, 5.9, 5.10, 6.1, 6.4.
- `claude/envsens-estado-atual.md`: relatório de 06/10 (hardware, firmware, 13 correções, medições de 06/10, limitações). **Desatualizado** em dois pontos: a norma (agora só NBR) e a descrição do treino (que é a da V6.1, igual à da seção 2).
- `claude/case-envsens.md`: decisões do case de 01/10. **Desatualizado:** cita "plungers" (pinos de botão), mas a versão final não tem pinos nem furos.

## 7. Problemas e dúvidas em aberto

1. **A V7 ainda não foi para a placa.**
   - Não se sabe como ela se comporta no aparelho de verdade.
   - Ela perdeu acurácia no CREMA-D em volume original (0,735 → 0,668 de acurácia balanceada), porque não usa mais o volume como pista.
   - Só há 1 min de exemplos de risco reais.
2. **Perda de ~5 % dos blocos** e erros de CRC no streaming (~1,6 blocos por segundo).
   - Hipóteses: a vazão do console USB-Serial-JTAG **sem driver** (a fila de 24 blocos enche → `s_stream_dropped`) e/ou bytes perdidos na saída.
   - O log em WARN durante a gravação foi feito para aliviar, mas **não foi testado**.
   - Correção mais forte, não implementada: instalar o driver `usb_serial_jtag` com buffer de TX grande. **Risco:** `printf` pode bloquear sem um PC conectado; verificar antes.
3. **Brownout:** é um problema de hardware (D7 alimenta o LDO direto da bateria → 3V3 ≈ 2,9–3,0 V).
   - Contorno atual: Thread desligado. **Sem Thread não há MQTT nem alertas** na branch Audio-graph.
   - Correção definitiva: buck-boost 3,3 V (TPS63020/TPS63802) ou ideal-diode, bulk ≥ 100 µF e KEY do IP5306 controlado pelo ESP.
4. **IP5306** desliga o boost com carga leve (~45 mA / ~32 s).
5. **Temperatura alta:** SHT40 e DPS368 concordam (~0,35 °C de diferença), mas o autoaquecimento não foi quantificado (`TEMP_OFFSET_C` = 0).
6. **Inferência lenta** (~850 ms). FFT em ponto fixo / `logf` por tabela ainda não foram feitos.
7. **`MODEL_V61_METADATA.json`** diverge do firmware.
8. Bateria não testada; consumo não medido; MQTT não testado após as mudanças.
9. **`classify_recording`:** "choro no fundo" vinha de um vídeo. Confirmar se o Igor quer choro (e choro de bebê) como risco. Hoje choro = risco e o `crying_baby` do ESC-50 é ignorado.

## 8. Próximos passos (ordem)

1. `git pull` na branch `Audio-graph` (commit `c5196c1` ou mais novo).
2. Gravar mais dados com `python3 tools/record.py --port /dev/ttyACM0`:
   - **risco:** grito, choro, briga ou discussão encenados, ou vídeos tocados perto da placa, vários minutos;
   - **fala normal:** conversa, podcast, TV;
   - **impactos:** tapas, palmas, porta, louça.
3. Treinar a V7 no PC (seção 5.1) e conferir o `v7_report.json`. Meta: CREMA-D a −50 dBFS com AUC > 0,757 e poucos alarmes/h no ESC-50 e no aparelho.
4. Exportar (`--export`), ativar `TINYML_FEATURE_MEAN_NORM 1`, ajustar os limiares, compilar e gravar.
5. Testar na placa os 3 cenários (silêncio, conversa normal, risco) com `tools/ai_plot.py`. Registrar o teste em `claude/ia-audio-testes.md` (e/ou em um doc no repositório) e comparar com o teste 2.
6. Verificar no `record.py` se os blocos perdidos caíram com o log em WARN; se não, estudar o driver USB-JTAG.
7. Atualizar a metadata dos modelos e escrever a seção 5.9/5.10 do TCC com os números V6.1 × V7.
8. Depois: FFT em ponto fixo → inferência < 300 ms → `AUDIO_ML_INFERENCE_DIVIDER 1`; calibração do offset de temperatura; religar o Thread e testar o MQTT; medir o consumo; corrigir o hardware de alimentação na próxima revisão.

## 9. Preferências do Igor

- Português do Brasil, direto e prático, com explicação do "porquê" quando há diagnóstico.
- **Não colocar o Claude como coautor nos commits.** Commits em nome de Igor Jensen <igorrferrari@gmail.com>; push pode ser feito pelo assistente.
- Código e comandos **para Linux**; Windows não é usado para código. Usa o GitHub Desktop.
- Quer que **cada teste seja analisado e registrado** "para o futuro sempre para tentarmos aprimorar cada vez mais o produto".
- Gráficos contínuos (não reiniciando a cada janela).
- Gravações longas (5 min) e simples de fazer: Enter cria um arquivo novo com o mesmo rótulo.
- Não gosta de espera longa sem retorno: avisar o andamento e não ficar parado esperando processos.
- No texto do TCC: não alterar as palavras dele ao reorganizar; azul = texto do Claude para ele reescrever; vermelho = pendência.
