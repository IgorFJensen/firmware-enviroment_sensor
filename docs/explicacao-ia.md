# Como funciona a IA de áudio do EnvSens (e como ela é treinada)

> Material de estudo para o TCC (capítulo 5, Detecção de Risco pela Voz).
> Estado em 16/10/2026: **V8‑M na placa**, limiar 0,75 / 0,70, 2 votos em 4, inferência a cada 1 s.
> No modo PRODUTO a IA só roda quando há som (escuta em ciclos, seção 8). Visão geral com diagramas: `docs/guia-envsens.html`.
> A história das versões anteriores (V6.1 e V7) está na seção 9, porque ela é o argumento do capítulo.

---

## 1. O que a IA faz, em uma frase

A cada **1 segundo**, a placa pega o último segundo de áudio e o transforma numa "imagem" do som (o espectrograma log-mel). Uma rede neural pequena dá uma **probabilidade de 0 a 1** de que aquilo seja uma situação de risco: grito, choro, ou fala com raiva, medo ou tristeza. Uma lógica de votação decide se o alarme liga.

```
Microfone ICS-43434 ─► 1 s de áudio ─► log-mel 49×32 ─► − média ─► rede DS-CNN ─► p(risco) ─► 2 votos em 4 ─► ALARME
     (16 kHz)         (16 000 amostras) (ponto fixo)    (volume)    (int8, 29 KB)    (0 a 1)     + histerese     (LED + MQTT)
```

- O áudio **nunca sai do aparelho**: só a probabilidade e o estado (risco sim/não) são enviados. Esse é o argumento de privacidade (LGPD).
- Tempo medido na placa: **~285 ms por segundo de áudio** (log-mel ~131 ms + rede ~151 ms). Sobram ~700 ms livres em cada segundo.

## 2. O caminho do áudio no firmware

O áudio passa por três tarefas do FreeRTOS (`main/audio_ml.c`):

1. **Captura** (prioridade 6, a mais alta do áudio).
   - Lê o microfone pelo I2S em blocos de **512 amostras (32 ms)**.
   - O ICS-43434 entrega 24 bits dentro de um slot de 32 bits. O firmware guarda 16 bits (`raw >> 16`).
   - A cada bloco, calcula o nível sonoro em **dB SPL**, usando a sensibilidade do datasheet (−26 dBFS a 94 dB SPL).
   - Junta 16 000 amostras (1 s) numa janela e entrega à inferência.
   - Usa **dois buffers** (*double buffer*): enquanto a rede processa um, a captura enche o outro. Assim nenhum áudio se perde.
2. **Inferência** (prioridade 3).
   - Pega a janela pronta, calcula o log-mel e roda a rede.
   - Atualiza a votação e acende ou apaga o LED (GPIO15).
   - Avisa a tarefa de alerta quando o estado muda.
   - Imprime uma linha `AI,...` no serial, que é o que o `tools/monitor.py` e o `tools/ai_plot.py` desenham.
   - Durante a rede, segura um *lock* de energia que mantém a CPU em 160 MHz. No resto do tempo, a CPU pode baixar o clock (seção 8).
3. **Gravação pelo USB** (só no modo COLETA, `tools/record.py`). O PC manda `S` e cada bloco vira uma linha de texto `AUD,...` (base64 + CRC). É assim que gravamos o som real da placa para o treino.

**Janelas sem sobreposição:** cada inferência olha um segundo novo. Antes (V6.1/V7), a inferência levava ~850 ms e só rodava a cada 2 s, então metade do áudio nem era analisada. Com o log-mel em ponto fixo (seção 3), agora todo segundo é analisado.

## 3. Do som à "imagem" (as features)

A rede **não recebe o áudio bruto**. 16 000 números por segundo seria demais para o ESP32-C6, e a maior parte não importa. O áudio vira um **espectrograma log-mel**:

1. **Cortar em frames:** o segundo é fatiado em pedaços de 480 amostras (30 ms), andando de 320 em 320 (20 ms). Isso dá **49 frames**.
2. **FFT de 512 pontos com janela de Hann:** em cada frame, calcula quanta energia há em cada frequência ("quais notas estão tocando agora"). A janela de Hann suaviza as bordas para não criar frequências falsas (vazamento espectral).
3. **Escala mel (32 bandas, de 80 a 7600 Hz):** agrupa as frequências do jeito que o ouvido percebe, com muita resolução nos graves e pouca nos agudos. Cada bin da FFT contribui para no máximo 2 bandas ("mel esparso"), o que economiza ~33 KB de RAM.
4. **Logaritmo:** `ln(energia + 1e-6)`. O ouvido percebe volume em escala log (decibéis), e isso comprime a faixa de valores.
5. **Subtrair a média global** (desde a V7): calcula a média dos 49×32 valores e subtrai de todos. Isso tira o **volume** da imagem (seção 9).
6. **Quantizar para int8** (seção 6) e entregar à rede.

O resultado é uma matriz **49 (tempo) × 32 (frequência)**, uma "foto" de 1 segundo de som. Grito, choro, fala calma e ventilador deixam padrões diferentes nessa foto.

### Log-mel em ponto fixo (por que a inferência ficou 3× mais rápida)

O ESP32-C6 **não tem FPU** (unidade de ponto flutuante). Cada conta com `float` é emulada por software. A FFT em float levava ~750 ms por janela. Hoje ela é feita com **inteiros**:

- A janela de Hann é guardada em **Q15**: um inteiro que representa um número entre 0 e 1, multiplicado por 2¹⁵.
- Os "twiddles" da FFT (senos e cossenos) ficam numa tabela em **Q30**.
- A amostra entra em **Q4** (1/16 do menor passo). Isso dá precisão extra sem estourar os 32 bits ao longo dos 9 estágios da FFT.
- Só a parte final (energia por banda, logaritmo e média) continua em float. São poucas contas.

Resultado medido na placa: log-mel de **748 ms para ~130 ms**.

O script `ml/fx_logmel.py` simula o firmware **bit a bit** em Python. Contra o log-mel em float do treino, o erro máximo em áudio real é 0,033. Isso é menor que um passo da entrada int8 (~0,11), ou seja, a rede vê praticamente a mesma imagem.

**Regra de ouro:** o firmware (`components/tinyml_runtime/tinyml_runtime.cpp`) e o Python do treino (`features_v7` em `ml/train_v7.py`) precisam calcular **a mesma coisa**. Se a placa calculasse diferente, a rede veria "fotos" que nunca viu no treino. As constantes (Hann e filtros mel) são geradas pelo `ml/export_dsp_constants.py`.

## 4. A rede neural: DS-CNN, versão "M"

É uma **CNN** (rede convolucional, o tipo usado em imagens), na versão **Depthwise Separable**, criada para microcontroladores (Zhang et al., "Hello Edge: Keyword Spotting on Microcontrollers", ARM, 2017). Está definida em `ml/train_v8.py` (`build_model`).

| Camada | O que faz |
|---|---|
| Conv 3×3, 16 filtros | Detecta padrões locais simples: bordas no tempo e na frequência. |
| 4 blocos: depthwise 3×3 + pointwise 1×1 (32, 48, 64 e 64 filtros; os dois primeiros com stride 2) | Combina padrões simples em padrões complexos. "Separable" divide a convolução em duas partes baratas: uma espacial por canal e uma que mistura canais. São ~8–9× menos contas. |
| BatchNorm + ReLU em cada camada | O BatchNorm estabiliza o treino. A ReLU é a não-linearidade (sem ela, a rede seria uma conta linear). |
| Global Average Pooling | Resume tudo num vetor de 64 números (a média de cada filtro). |
| Dropout 0,25 | Desliga 25 % dos neurônios ao acaso durante o treino, para a rede não decorar. |
| Dense 1 + **sigmoid** | Um número entre 0 e 1: a probabilidade de risco. |

- **V8‑M:** 12 401 parâmetros, **29 216 bytes** em int8, ~1,5 milhão de multiplicações por inferência.
- **V8‑S** (ainda não treinada): a DS-CNN menor da V6.1/V7, com 3 blocos (24, 32 e 48 filtros). Tem metade das contas.
- A M é maior, mas o **pico de memória das ativações é o mesmo** da V7 (~31 KB). Por isso cabe na mesma arena de 64 KB do TensorFlow Lite Micro.

## 5. Como o treino funciona (V8)

**A ideia:** mostrar milhares de exemplos com a resposta certa (o rótulo) e ajustar os pesos para que a rede erre cada vez menos. Isso é aprendizado supervisionado.

### O que a V8 trouxe

O teste 3 (V7 na placa) mostrou que a V7 reagia a choro e grito, mas com pouca confiança. O motivo: **todos os positivos do treino eram frases atuadas** (CREMA-D, em inglês). Grito e choro de verdade são vocalizações sem palavras, e a V7 nunca os tinha visto. A V8 corrige isso:

| Fonte | Risco (1) | Não risco (0) |
|---|---|---|
| **CREMA-D** (inglês, 91 atores) | frases com raiva, medo, tristeza (pelos votos dos ouvintes) | frases neutras e alegres |
| **emoUERJ** (português) | raiva, tristeza | alegria, neutro |
| **ASVP-ESD**, fala | triste, raiva, medo, dor | tédio, neutro, alegre, prazer |
| **ASVP-ESD**, não-fala | grito, pânico, choro, fungar, sofrimento, fúria | risada |
| **FSD50K** (sons reais do Freesound) | `Screaming`, `Crying_and_sobbing` | risada, conversa; e ~1 800 clipes de ambiente |
| **ESC-50** | `crying_baby` | `laughing`; e as outras 48 classes de ambiente (chuva, porta, cachorro…) |
| Ruídos sintéticos | — | branco, rosa, marrom, zumbido 50/60 Hz, ventilador |
| **Gravações da placa** (`tools/record.py`) | ~1 min de choro | ~20 min de ruído, ventilador, vídeo, canto, teclado |

Os **negativos de voz** (risada, conversa, canto, fala alegre) são importantes. Sem eles, a rede aprenderia "voz alta = risco", e uma festa viraria alarme.

**Rótulo fraco:** um clipe do FSD50K com o rótulo "Screaming" pode ter 10 s, mas o grito ocupa só 1 s. Por isso o treino pega uma janela de 1 s **onde há energia** (até 10 dB abaixo do trecho mais forte do clipe) (`active_window`). Assim a janela rotulada como risco contém o grito, e não o silêncio antes dele.

### Divisão treino / validação / teste

- **Por pessoa ou por gravação, nunca por janela.** Um ator ou locutor que aparece no teste nunca foi visto no treino. Sem isso, a rede poderia decorar vozes e o resultado seria inflado.
  - CREMA-D por locutor (70/15/15);
  - emoUERJ: locutores m04 e w04 no teste, m03 na validação;
  - ESC-50: folds 1–3 treino, 4 validação, 5 teste;
  - FSD50K: o conjunto *eval* oficial é o teste.
- As **gravações da placa** são divididas por tempo dentro de cada arquivo (0–70 % treino, 75–85 % validação, 90–100 % teste). As folgas entre as faixas evitam que janelas vizinhas, quase iguais, caiam em conjuntos diferentes.
- **Treino:** os dados com que a rede aprende. **Validação:** vigia o treino e escolhe a melhor época. **Teste:** fica intocado até o fim e dá o número "oficial".

### Uma época

Cada época sorteia **29 300 exemplos** numa proporção fixa por fonte (`TrainSeq.QUOTA`):

| CREMA-D | ASVP fala | emoUERJ | grito/choro | risada/conversa | ambiente | placa (não) | placa (risco) |
|---|---|---|---|---|---|---|---|
| 9 000 | 3 000 | 1 500 | 4 500 | 2 500 | 5 500 | 2 500 | 800 |

A proporção fixa impede que a fonte maior (CREMA-D) domine. Os positivos recebem **peso 1,77** para equilibrar risco e não risco, e os exemplos da placa recebem peso extra de 1,5×.

Em cada lote de 64 exemplos:
1. a rede chuta as probabilidades;
2. a **função de perda** (*binary cross-entropy*) mede o erro. Ela pune muito um erro confiante, como dar 0,95 para algo que não é risco;
3. o otimizador **Adam** ajusta cada peso um pouquinho na direção que reduz o erro (gradiente descendente). O tamanho do passo é a **taxa de aprendizado**, que começa em 0,001.

A V8‑M rodou **53 épocas** (~33 s cada). A melhor foi a 40, com `val_auc` 0,799 (`auc` de treino 0,864).

### Aumento de dados (*data augmentation*)

O mesmo áudio é sorteado a cada época com variações diferentes:
- **volume:** fala de −60 a −15 dBFS, não-fala de −75 a −15 dBFS;
- **ruído de fundo real**, com SNR de 0 a 25 dB, em 65 % dos casos;
- **eco/reverberação** sintética (RT60 de 0,15 a 0,7 s), em 30 % dos casos;
- **deslocamento** no tempo de até ±80 ms e **equalização** (filtro de inclinação);
- **SpecAugment:** apaga pedaços do espectrograma (até 5 frames e 3 bandas).

Assim a rede nunca vê duas vezes o mesmo exemplo. Ela aprende o que importa (o tipo de som) e não detalhes da gravação.

### Lendo o log do treino

Exemplo: `auc: 0.8429 - val_auc: 0.8070 - learning_rate: 5e-04`

- **AUC** (área sob a curva ROC): a chance de que, pegando um áudio de risco e um normal ao acaso, a rede dê nota maior ao de risco. 0,5 é chute e 1,0 é perfeito. **Não depende do limiar.**
- `auc` é a nota no treino e `val_auc` na validação. O treino é sempre maior. Se o treino sobe e a validação cai, a rede está **decorando** (*overfitting*).
- **ReduceLROnPlateau:** se o `val_auc` não melhora por 4 épocas, a taxa de aprendizado cai pela metade, e passos menores refinam o ajuste.
- **EarlyStopping:** se o `val_auc` não melhora por 12 épocas, o treino para e **volta aos pesos da melhor época**.
- O `val_auc` da V8 (0,80) **não se compara** com o da V7: a validação da V8 é mais difícil (grito contra risada, português, ruído real).

## 6. Depois do treino: quantização INT8

A rede é treinada em float32, mas o ESP32-C6 não tem FPU. A **quantização** converte cada peso e cada ativação para um inteiro de 8 bits (−128 a 127), acompanhado de uma escala e de um zero-point:

```
valor_real ≈ escala × (valor_int8 − zero_point)
```

- O modelo fica ~4× menor (29 KB) e as contas viram inteiras, que são rápidas no RISC-V.
- Perde-se um pouco de precisão. Por isso **toda a avaliação usa o modelo já quantizado**.
- A escala de cada camada é calibrada com um **conjunto representativo**: 300 janelas de risco e 300 de não risco da validação.
- A saída também é int8, então a probabilidade tem "degraus". O valor **0,047** que aparece repetido no log é o menor degrau acima de zero e significa "nada".
- Na placa, o modelo roda no **TensorFlow Lite Micro** (`esp-tflite-micro`), numa arena de 64 KB.

### Onde a IA fica na memória (flash × RAM)

O ESP32‑C6 tem **8 MB de flash** e **452 KB de RAM principal**. A IA usa as duas, cada uma para uma coisa:

| Parte | Onde | Tamanho |
|---|---|---|
| Modelo V8‑M (pesos e estrutura, `model_data.cc`) | flash, só leitura | 29 KB |
| Código do TensorFlow Lite Micro | flash | ~55 KB |
| Tabelas do log-mel (Hann, senos/cossenos, filtros mel) | flash | poucos KB |
| Arena do TFLite (ativações de cada camada) | RAM | 64 KB reservados, 36,6 KB usados |
| Log-mel da janela, antes da normalização | RAM | 6,3 KB |
| Áudio: 2 janelas de 1 s (double buffer, 16 bits) | RAM | 64 KB |

- **A flash é mapeada na memória através de um cache.** O processador lê código e constantes direto dela, como se fossem RAM, sem copiar. Por isso os 29 KB de pesos **não ocupam RAM**: a rede lê da flash conforme calcula.
- **Na RAM fica só o que muda durante o cálculo:** os resultados intermediários de cada camada (a arena) e o áudio que está chegando.
- **Uso do sistema** (`idf.py size`, 16/10/2026):
  - partição do app de 6 MB, com ~0,52 MB usados (8,6 %);
  - na RAM, 163 KB fixos no build (variáveis, incluindo a arena, e código que precisa rodar da RAM). Sobram 288 KB para o heap, de onde saem o buffer de áudio, as pilhas das tarefas e, com o Thread ligado, a rede.
- **O limite para uma IA maior é a RAM (a arena) e o tempo, não a flash.** Caberia um modelo muitas vezes maior na flash. Mas uma rede maior precisa de mais memória para as ativações e, sem FPU, demora mais que os ~280 ms de hoje e gasta mais bateria.

## 7. Do número ao alarme: limiar, votos, histerese

Uma probabilidade sozinha oscila muito. O firmware (`update_temporal_decision` em `tinyml_runtime.cpp`) guarda as **4 últimas** probabilidades:

- **Limiar ON = 0,75:** uma janela com p ≥ 0,75 "vota risco".
- **Ligar:** o alarme liga quando **2 das 4** últimas janelas votam. Um som isolado de 1 s não basta.
- **Histerese:** com o alarme ligado, o voto passa a valer a partir de **0,70** (limiar OFF). O alarme só desliga quando menos de 2 das 4 janelas passam de 0,70. Isso evita o alarme piscar quando p fica perto do limite.
- Quando o estado muda, o LED (GPIO15) acende ou apaga na hora e a tarefa de alerta envia `sensors/alert` pelo MQTT (seção 6 do `docs/explicacao-sensores.md`).

- Quando a placa entra na escuta em ciclos, o histórico é **zerado**: um voto de antes do sono não se soma a um de depois.

Os valores ficam em `components/tinyml_runtime/tinyml_runtime.h` (`TINYML_RISK_*`).

### Como o limiar foi escolhido (duas etapas)

**1. No PC, pela detecção de eventos** (`ml/tune_v8.py`). Antes, o limiar era escolhido pelo acerto por janela, e o resultado foi conservador demais (0,91, com 3 em 5, pegando só 4,5 % dos eventos). Agora o script:
- insere cada grito, choro ou frase de risco da validação **dentro do ruído real gravado pela placa** e conta se o alarme dispara (detecção de eventos);
- passa horas de sons sem risco (ambiente, risada, conversa, gravações da placa) e conta **alarmes falsos por hora**;
- testa todas as combinações de votos (1 de 1 até 3 de 5) e limiares de 0,40 a 0,95.

Conclusão importante: **nenhuma combinação tem muitos eventos e quase nenhum alarme falso ao mesmo tempo**. O limite está no modelo, não no limiar. Os fluxos de teste do PC são pessimistas: trocam de som a cada 5 s, sem parar, durante 1 h.

**2. Na placa, com testes reais** (`docs/testes/ia/registro.md`, teste 4). Com 0,85 e 2 de 4, choro e grito tocados perto da placa geraram só 2 alarmes. Simulando no CSV desse teste:

| Limiar | Regra | Alarmes na conversa (5 min) | Alarmes no choro/grito (4,5 min) |
|---|---|---|---|
| 0,85 | 2 de 4 | 0 | 2 |
| 0,85 | 3 de 4 | 0 | 0 |
| **0,75** | **2 de 4** | **0** | **10** |
| 0,70 | 2 de 4 | 0 | 14 |

- Na conversa, a maior probabilidade foi 0,68. O limiar 0,75 deixa uma margem de 0,07.
- **3 votos piora a detecção**: exige mais janelas altas seguidas. Serve para reduzir alarmes falsos, que nesse teste foram zero.
- No teste seguinte (14/10), com 0,75: **5 alarmes para 5 áudios, nenhum fora deles**.

Ideia em estudo: um **"atalho"** em que uma única janela com p ≥ 0,90 já dispara o alarme. Nos dois testes ele adiantaria o alarme em 1 a 5 s, sem alarme falso.

## 8. IA e bateria

Ouvir 100 % do tempo custa energia. Medido com o PPK2 em 15/10: com o microfone ligado, o chip não consegue dormir (**+18,6 mA**), e a IA soma **+4,6 mA** (CPU a 160 MHz durante os ~280 ms de cada inferência, 40 MHz no resto). Ouvindo sem parar, a placa fica em ~24,8 mA (~5 dias de bateria).

Por isso o **modo PRODUTO** tem a **escuta em ciclos** (`main/audio_ml.c`):
- **fundo:** o nível normal do cômodo, aprendido pela **mediana** de cada segundo (desce rápido, sobe devagar). O ventilador vira fundo;
- **som:** pelo menos 4 blocos de 32 ms no segundo com nível ≥ fundo + 6 dB;
- **interesse:** um segundo com som **e** a IA com p ≥ 0,2 (algo com cara de voz);
- depois de **30 s sem interesse** (e pelo menos 15 s acordada, sem risco ativo), o microfone passa a ficar 3 s desligado e ~1,25 s ouvindo, com o chip em light sleep e sem rodar a IA;
- som no trecho ouvindo → volta à escuta contínua com a IA.

O critério antigo (o maior bloco ≥ o menor bloco + 6 dB) disparava sozinho: a variação natural entre blocos já dá 5–7 dB por segundo, e a placa nunca dormia. Com o critério novo, a média em silêncio medida foi **6,7 mA** (~18 dias). O custo é a latência: um evento que começa com o microfone desligado é ouvido até ~3 s depois. No modo COLETA a escuta em ciclos fica desligada.

Detalhes de energia em `docs/explicacao-sensores.md`, seção 8.

## 9. A evolução V6.1 → V7 → V8 (o argumento central do capítulo)

### V6.1: o atalho do volume
- O microfone da placa entrega a fala **~30 dB mais baixa** que as gravações do CREMA-D (a cerca de −50 dBFS).
- A V6.1 aprendeu um atalho: **"alto = raiva"**, porque no CREMA-D a raiva é gritada.
- Na placa, a voz nunca é "alta". Por isso a V6.1 quase nunca detectava risco (**recall de 0,6 %** a −50 dBFS), e sons altos que não são fala a disparavam: **371 alarmes falsos/h** no ESC-50.
- Parada, ela já marcava p = 0,34–0,45.

### V7: tirar o volume da imagem
- O espectrograma está em escala log, então mudar o volume **soma uma constante** a todos os valores. Subtrair a média da janela cancela essa constante.
- O que sobra é o **formato** do som: timbre, distribuição de energia, variação no tempo. A rede é obrigada a aprender **como** se fala, não **quão alto**.
- A normalização é pela média global e não por banda (CMVN), porque normalizar cada banda apagaria o formato do espectro, que é a pista da emoção.
- Resultado: CREMA-D a −50 dBFS foi de AUC 0,657 para **0,757**; ESC-50 de 371 para **20 alarmes falsos/h**. Na placa (teste 3), o silêncio caiu para p ≈ 0,02.
- Problema: a V7 reagia a choro e grito com picos isolados de 0,6–0,8, e quase não alarmava. Ela nunca tinha visto choro e grito reais no treino.

### V8: os sons certos, e a placa inteira analisada
- Positivos reais de grito e choro (FSD50K, ASVP-ESD, ESC-50), fala em português (emoUERJ) e negativos de voz (risada, conversa).
- Log-mel em ponto fixo: inferência de 852 para ~285 ms, e análise **a cada 1 s** em vez de 2 s.
- Limiar escolhido por **eventos detectados**, e não por janela.

| | V7 (na placa) | V8‑M (na placa) |
|---|---|---|
| Separação grito/choro × risada/conversa (AUC, teste no PC) | 0,41 | **0,886** |
| Alarmes falsos/h com risada e conversa (PC, pessimista) | 26,6 | 34,3 (com 0,75 é maior; na placa: 0 em ~10 min) |
| Choro/grito tocado perto da placa | 1 alarme no teste 3 | **5 de 5** no teste de 14/10 |
| Tempo por inferência | 852 ms (a cada 2 s) | **~285 ms (a cada 1 s)** |

## 10. Glossário

| Termo | Significado |
|---|---|
| TinyML | Aprendizado de máquina em microcontroladores (pouca RAM, sem sistema operacional completo). |
| dBFS / dB SPL | dBFS: decibéis em relação ao máximo digital (0 = maior valor possível). dB SPL: pressão sonora real (conversa ≈ 60 dB). |
| Época / lote | Época: uma passada pelos dados sorteados. Lote: grupo de 64 exemplos antes de cada ajuste dos pesos. |
| Overfitting | A rede decora o treino e vai mal em dados novos. |
| Recall / especificidade | Recall: dos casos de risco, quantos foram detectados. Especificidade: dos normais, quantos foram ignorados. |
| AUC | Capacidade de separar as classes, independente do limiar. |
| Ponto fixo (Q15, Q30) | Número fracionário guardado como inteiro multiplicado por 2¹⁵ ou 2³⁰. É rápido em chips sem FPU. |
| Quantização | Converter os pesos de float32 para int8. |
| Histerese | Limiares diferentes para ligar e desligar, para evitar oscilação. |
| Rótulo fraco | Rótulo que vale para o clipe inteiro, embora o som ocupe só uma parte dele. |

## 11. Perguntas prováveis da banca

1. **Por que não mandar o áudio para a nuvem?** Privacidade e LGPD: o áudio nunca sai do aparelho, só a probabilidade. Também há latência e o fato de funcionar sem internet.
2. **Por que dividir por locutor ou gravação?** Para medir a generalização para vozes e lugares novos, e não a memorização.
3. **Por que AUC e alarmes falsos por hora, e não acurácia?** As classes são desbalanceadas: um modelo que sempre diz "não risco" teria boa acurácia e seria inútil. E para o usuário importa quantas vezes por hora o alarme toca à toa.
4. **Por que 2 votos em 4 e não 1?** Uma janela isolada oscila. Exigir 2 em 4 segundos corta picos soltos (um tapa, uma porta) e ainda reage em 2–4 s.
5. **Por que a média global?** Torna a rede independente da distância e do volume, que variam muito numa casa e que enganaram a V6.1.
6. **Por que tristeza e choro contam como risco?** Decisão de projeto: tristeza intensa e choro podem indicar vulnerabilidade. Precisa estar justificada no texto.
7. **Quais as limitações?**
   - Grito e choro de datasets são diferentes dos reais da casa do usuário.
   - Só há ~1 min de risco gravado pela própria placa.
   - Na escuta em ciclos, um evento pode ser ouvido até ~3 s depois; com conversa o dia todo, a placa fica em escuta contínua (~25 mA).
   - A V8 ainda dá alarmes falsos com risada e conversa nos testes pessimistas do PC.
8. **Como melhorar?**
   - Gravar risco e não risco reais com a placa (`tools/record.py`) e retreinar.
   - O atalho de janela única com p ≥ 0,90.
   - Um microfone com detecção de som (wake-on-sound) na próxima placa, para o ESP dormir sem ficar surdo.
   - Modelos maiores (BC-ResNet).
   - Combinar o áudio com os sensores ambientais.
