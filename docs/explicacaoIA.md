# Como funciona a IA de áudio do EnvSens (e como ela é treinada)

> Material de estudo para o TCC (capítulo 5, Detecção de Risco pela Voz).
> Números referentes à V6.1 (na placa) e à V7 (em desenvolvimento), outubro/2026.

---

## 1. O que a IA faz, em uma frase

A cada 2 s, a placa pega **1 segundo de áudio**, transforma esse áudio numa "imagem" do som (o espectrograma), e uma rede neural pequena dá uma **probabilidade de 0 a 1** de que aquilo seja voz em situação de risco: raiva, medo ou tristeza. Uma lógica de votação decide se acende o alarme.

```
Microfone ICS-43434 ─► 1 s de áudio ─► log-mel 49×32 ─► rede DS-CNN ─► p(risco) ─► votação 2 de 3 ─► ALARME
     (16 kHz)          (16 000 amostras)  ("imagem")      (int8, ~17 KB)  (0 a 1)     + histerese
```

O áudio **nunca sai do aparelho**: só a probabilidade e o estado (risco sim/não) são enviados. Esse é o argumento de privacidade (LGPD).

## 2. Do som à "imagem" (as features)

A rede **não recebe o áudio bruto**. 16 000 números por segundo seria demais para o ESP32-C6, e a maior parte não importa para emoção. Antes, o áudio vira um **espectrograma log-mel**:

1. **Cortar em frames:** o segundo de áudio é fatiado em pedaços de 480 amostras (30 ms), andando de 320 em 320 (20 ms). Isso dá **49 frames**.
2. **FFT (512 pontos) com janela de Hann:** em cada frame, calcula quanta energia há em cada frequência. É o "quais notas estão tocando agora". A janela de Hann suaviza as bordas do frame para evitar frequências falsas (vazamento espectral).
3. **Escala mel (32 bandas, de 80 a 7600 Hz):** agrupa as frequências do jeito que o ouvido humano percebe. Muita resolução nos graves, pouca nos agudos.
4. **Logaritmo:** `ln(energia + 1e-6)`. O ouvido percebe volume em escala logarítmica (decibéis), e isso também comprime a faixa de valores. O `1e-6` evita `ln(0)`.

O resultado é uma matriz **49 (tempo) × 32 (frequência)**, uma "foto" de 1 segundo de som. Grito, choro e fala calma deixam padrões visuais diferentes nessa foto: onde a energia se concentra, como o tom varia, quão "áspero" é o som.

**Ponto importante:** o firmware em C (`extract_logmel` em `components/tinyml_runtime/tinyml_runtime.cpp`) e o Python do treino (`logmel_raw` em `ml/train_v7.py`) precisam calcular **exatamente a mesma coisa**. Se a placa calculasse um pouco diferente, a rede veria "fotos" que nunca viu no treino. As constantes (janela de Hann e filtros mel) são geradas pelo `ml/export_dsp_constants.py`.

**Otimização no firmware:** cada banda mel usa só 2 coeficientes por bin da FFT (o "mel esparso"), em vez de uma matriz densa de 257×32. O resultado numérico é o mesmo, com ~33 KB a menos de RAM e mais rapidez. A inferência caiu de ~1047 ms para ~850 ms.

## 3. A rede neural: DS-CNN

É uma **CNN** (rede convolucional, o tipo usado para imagens), na versão **Depthwise Separable**, criada para microcontroladores (Zhang et al., "Hello Edge: Keyword Spotting on Microcontrollers", ARM, 2017). Definição em `ml/train_v7.py` (`build_model`):

| Camada | O que faz |
|---|---|
| Conv 3×3, 16 filtros | Detecta padrões locais simples: bordas no tempo e na frequência. |
| 3 blocos: depthwise 3×3 + pointwise 1×1 (24, 32 e 48 filtros; os dois primeiros com stride 2) | Combina padrões simples em padrões complexos. "Separable" divide a convolução em duas partes baratas (uma espacial por canal e uma que mistura canais), com ~8–9× menos contas. |
| BatchNorm + ReLU em cada camada | BatchNorm estabiliza o treino; ReLU é a não-linearidade (sem ela, a rede seria só uma conta linear). |
| Global Average Pooling | Resume tudo num vetor de 48 números (a média de cada filtro). |
| Dropout 0,2 | Desliga 20 % dos neurônios aleatoriamente durante o treino, para evitar decorar. |
| Dense 1 + **sigmoid** | Um único número entre 0 e 1: a probabilidade de risco. |

São **3 913 pesos treináveis**. O treino mostra 4 297 porque soma as médias e variâncias internas do BatchNorm, e essas são "embutidas" nas convoluções na conversão para a placa.

## 4. Como o treino funciona

**A ideia:** mostrar milhares de exemplos com a resposta certa (o rótulo) e ajustar os pesos para que a rede erre cada vez menos (aprendizado supervisionado).

### Dados

- **CREMA-D:** 91 atores falando frases com emoções. São usados os **votos** das pessoas que ouviram os áudios, não a emoção que o ator pretendia.
  - Risco = raiva/medo/tristeza; não risco = alegria/neutro; nojo descartado.
  - Só entram os áudios em que os votos concordaram bastante: ≥ 7 respostas, confiança ≥ 0,70, ≤ 25 % de votos de nojo.
  - 1 410 gravações de risco e 2 901 de não risco, cortadas em janelas de 1 s com 50 % de sobreposição.
- **ESC-50:** 2 000 clipes de sons que não são fala (chuva, cachorro, porta, motor...). Todos são rotulados como "não risco", para a rede aprender que barulho não é perigo. A classe `crying_baby` fica de fora.
- **Ruídos sintéticos:** branco, rosa, marrom, zumbido de 50/60 Hz e "ventilador".
- **Gravações da placa** (`tools/record.py`): o ruído real do ambiente e do microfone.

### Divisão treino / validação / teste

- O CREMA-D é dividido **por locutor** (70/15/15). Um ator que aparece no teste nunca foi visto no treino. Sem isso, a rede poderia decorar vozes, e o resultado seria inflado.
- **Treino:** os dados com que a rede aprende.
- **Validação:** os dados que vigiam o treino (escolhem a melhor época e o limiar).
- **Teste:** os dados intocados, usados só no fim para o número "oficial".
- As gravações da placa são divididas **por tempo** dentro de cada arquivo: 0–70 % treino, 75–85 % validação, 90–100 % teste. As folgas entre as faixas evitam que janelas vizinhas, quase iguais, caiam em conjuntos diferentes.

### Uma época

Uma **época** é uma passada pelos dados: na V7, 20 412 exemplos em 319 lotes de 64. Em cada lote:

1. a rede chuta as probabilidades;
2. a **função de perda** (*binary cross-entropy*) mede o quanto errou. Ela pune muito um erro confiante, como dizer 0,95 para um áudio que não é risco;
3. o otimizador **Adam** ajusta cada peso um pouquinho na direção que reduz o erro (gradiente descendente). O tamanho do passo é a **taxa de aprendizado** (*learning rate*), que começa em 0,001.

Os exemplos recebem **pesos de classe** para compensar o desbalanceamento: há mais exemplos de não risco do que de risco.

### Aumento de dados (*data augmentation*)

A cada época, o mesmo áudio é sorteado com variações:

- volume diferente: fala de −60 a −15 dBFS, não-fala de −75 a −15 dBFS;
- ruído de fundo real, com SNR de 0 a 25 dB, em 65 % dos casos;
- eco/reverberação sintética (RT60 de 0,15 a 0,7 s), em 30 % dos casos;
- deslocamento no tempo de até ±80 ms;
- equalização (filtro de inclinação);
- **SpecAugment:** pedaços apagados no espectrograma (até 5 frames e 3 bandas).

Assim a rede nunca vê duas vezes o mesmo exemplo e aprende o que importa (a emoção), não detalhes da gravação.

## 5. Lendo o log do treino

Exemplo: `auc: 0.8429 - val_auc: 0.8070 - learning_rate: 5e-04`

- **AUC** (área sob a curva ROC): a chance de que, pegando um áudio de risco e um normal ao acaso, a rede dê nota maior ao de risco. 0,5 é chute e 1,0 é perfeito. É a melhor métrica aqui porque **não depende do limiar**.
- `auc` é a nota no **treino** e `val_auc` na **validação**. O treino é sempre maior. Se o treino subir e a validação cair, a rede está **decorando** (*overfitting*).
- **ReduceLROnPlateau:** se o `val_auc` não melhora por 4 épocas, a taxa de aprendizado cai pela metade. Passos menores refinam o ajuste. No treino de 13/10, na época 15, isso fez o val_auc subir de 0,797 para 0,806.
- **EarlyStopping:** se o `val_auc` não melhora por 12 épocas, o treino para e **volta aos pesos da melhor época**. No 1º treino da V7, ele vigiava o `val_loss`, que oscila muito com o aumento de dados, e parou cedo demais (na época 17, com o melhor modelo na época 7). Por isso passou a vigiar o `val_auc`.

## 6. Depois do treino: quantização INT8

A rede é treinada com números de ponto flutuante (float32). O ESP32-C6 **não tem FPU** (unidade de ponto flutuante), então conta com float é lenta. A **quantização** converte cada peso e cada ativação para um inteiro de 8 bits (−128 a 127), acompanhado de uma escala e de um zero-point:

```
valor_real ≈ escala × (valor_int8 − zero_point)
```

- O modelo fica ~4× menor: V6.1 com 17 136 bytes, V7 com ~15 KB.
- As contas viram inteiras (rápidas no RISC-V).
- Perde-se um pouquinho de precisão, e por isso o relatório avalia o modelo **já quantizado**.
- A escala é calibrada com um **conjunto representativo** (~600 janelas de validação), que mostra a faixa de valores de cada camada.
- Na placa, o modelo roda com o **TensorFlow Lite Micro** (`esp-tflite-micro`), numa arena de 64 KB de RAM, dos quais ~35 KB são usados.

## 7. Do número ao alarme: limiar, votos e histerese

Uma probabilidade sozinha oscila muito. O firmware faz assim:

- **Limiar ON** (ex.: 0,55): acima dele, a janela "vota risco".
- **Votação 2 de 3:** só ativa se 2 das 3 últimas janelas votarem. Um tapa isolado não basta.
- **Histerese:** para desligar, a probabilidade precisa cair abaixo de um limiar **menor** (OFF = 0,50). Isso evita o alarme piscar quando a probabilidade fica perto do limite.

O limiar é escolhido automaticamente na validação: o script maximiza a **acurácia balanceada** (média entre o *recall*, que é acertar risco, e a especificidade, que é acertar não risco). Há penalidade se mais de 2 % das janelas de ruído/não-fala passarem do limiar.

A avaliação final usa **alarmes falsos por hora**, simulando exatamente essa lógica (janela a cada 2 s, 2 de 3, histerese). É a métrica que importa para o usuário do produto.

## 8. O que muda da V6.1 para a V7 (o argumento central do capítulo)

**Problema descoberto:**
- O microfone da placa entrega a fala **~30 dB mais baixa** do que as gravações do CREMA-D, a cerca de −50 dBFS.
- A V6.1 aprendeu um atalho: **"alto = raiva"**, porque no CREMA-D a raiva é gritada.
- No aparelho real a voz nunca é "alta", então a V6.1 quase nunca detectava risco: **recall de 0,6 %** a −50 dBFS.
- Sons altos que não são fala disparavam a rede: **371 alarmes falsos por hora** no ESC-50.

**Solução da V7:**
- Subtrair do espectrograma a sua **média global** (um único número por janela). Como o espectrograma está em escala log, mudar o volume soma uma constante a todos os valores, e subtrair a média cancela essa constante.
- Isso remove o volume e preserva o **formato** do som: timbre, distribuição de energia entre as frequências, variação no tempo.
- A rede é obrigada a aprender **como** se fala, não **quão alto**.
- Somam-se a isso os negativos que não são fala (ESC-50, ruídos e gravações da placa).
- Na placa: macro `TINYML_FEATURE_MEAN_NORM 1` em `components/tinyml_runtime/tinyml_runtime.h`.

**Por que a média global e não por banda (CMVN):** normalizar cada banda separadamente apagaria o formato do espectro, que é justamente a pista da emoção. O PCEN foi descartado por ser mais complexo de portar para o firmware.

**Resultados do 1º treino da V7** (teste):

| Teste | V6.1 | V7 |
|---|---|---|
| CREMA-D, volume original: AUC / acurácia balanceada | 0,823 / 0,735 | 0,773 / 0,668 |
| CREMA-D a −50 dBFS (volume real do aparelho): AUC / acurácia balanceada | 0,657 / 0,503 (recall 0,6 %) | 0,757 / 0,649 (recall 35 %) |
| ESC-50 (sons que não são fala): alarmes falsos por hora | 371 | 20 |

**O *trade-off*:** no CREMA-D em volume original a V7 é um pouco pior, porque perdeu a "cola" do volume. Mas esse cenário não é o real da placa. No cenário real ela é muito melhor.

## 9. Glossário rápido

| Termo | Significado |
|---|---|
| TinyML | Aprendizado de máquina rodando em microcontroladores (pouca RAM, sem sistema operacional completo). |
| dBFS | Decibéis em relação ao máximo digital (0 dBFS = maior valor possível; −50 dBFS = bem baixo). |
| Época | Uma passada completa pelos dados de treino. |
| Lote (*batch*) | Grupo de exemplos processado antes de cada ajuste dos pesos (64). |
| Overfitting | A rede decora o treino e vai mal em dados novos. |
| Recall (sensibilidade) | Dos casos de risco reais, quantos a rede detectou. |
| Especificidade | Dos casos normais, quantos a rede corretamente ignorou. |
| Acurácia balanceada | Média de recall e especificidade. |
| AUC | Capacidade de separar as classes, independente do limiar. |
| Quantização | Converter os pesos de float32 para int8. |
| Histerese | Limiares diferentes para ligar e desligar, para evitar oscilação. |

## 10. Perguntas prováveis da banca

1. **Por que não mandar o áudio para a nuvem?** Privacidade/LGPD: o áudio nunca sai do aparelho, só a probabilidade. Também há latência e o fato de funcionar sem internet.
2. **Por que dividir por locutor?** Para medir a generalização para vozes novas, e não a memorização.
3. **Por que AUC e acurácia balanceada, e não acurácia simples?** As classes são desbalanceadas (≈ 1 risco para 2 não riscos). Um modelo que sempre diz "não risco" teria ~67 % de acurácia e seria inútil.
4. **Por que essa arquitetura?** A DS-CNN é o padrão para áudio em microcontroladores: ~4 mil parâmetros, ~17 KB, cabe na RAM do ESP32-C6.
5. **Por que tristeza conta como risco?** Decisão de projeto: tristeza intensa e choro podem indicar uma situação de vulnerabilidade. Precisa estar justificada no texto.
6. **Quais as limitações?**
   - Os atores do CREMA-D encenam emoções, que é diferente de uma situação real.
   - O CREMA-D está em inglês.
   - Há só ~1 min de risco gravado na placa.
   - A inferência leva ~850 ms (sem FPU), por isso ela só roda a cada 2 s.
   - Tapas e impactos ainda podem ativar a V6.1.
7. **Como melhorar?** Mais gravações reais, FFT em ponto fixo (inferência mais rápida), modelos maiores (BC-ResNet) e outras IAs além do áudio, usando os sensores ambientais.
