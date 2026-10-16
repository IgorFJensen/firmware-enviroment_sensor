# Registro dos testes de consumo

Protocolo e montagem: `protocolo.md`.

## Teste 1 (15/10/2026, 20:37–21:08, em casa)

- **Montagem:** PPK2 em Source meter, 3,74 V no J6, sem USB e sem bateria.
- **Gravação:** 100 kS/s, 29 min (2 ciclos completos de fases). Firmware com `APP_POWER_TEST 1`.
- **Canais digitais:** não pegaram o GPIO15. As fases foram separadas pelos degraus de corrente e pelos tempos.
- **Arquivos:** `dados/energia/teste real.csv` (5 GB, sessão inteira) e `dados/energia/testeenergia.csv` (últimos 10 s).

| Fase | Ciclo 1 | Ciclo 2 | Autonomia ideal (3000 mAh) |
|---|---|---|---|
| BASE (tudo parado) | 1,20 mA | 1,23 mA | ~100 dias |
| SENSORES | 2,72 mA | ~2,7 mA | ~46 dias |
| MIC (sem IA) | 19,83 mA | 19,83 mA | ~6 dias |
| MIC_IA | 24,46 mA | ~24,4 mA | ~5 dias |
| PRODUTO | 24,73 mA | 24,75 mA | ~5 dias |
| PIOR_CASO | 24,75 mA | 24,76 mA | ~5 dias |

A autonomia "ideal" é só 3000 / I: não conta o corte por tensão baixa nem o envelhecimento da bateria.

**Detalhes:**
- **Piso dormindo: 0,87 mA**, constante. Os despertares da CPU acontecem em 2,5 % do tempo e somam só ~0,33 mA.
  O ESP32‑C6 em light sleep gasta bem menos que isso. O resto deve vir de LDOs, IP5306, sensores em repouso,
  pull-ups e LEDs, mas não foi separado.
- **Sensores:** +1,5 mA. Leituras a 2 Hz (acordado ~12 % do tempo) e o SGP41 a cada 10 s.
- **Microfone ligado:** +18,6 mA. O I2S impede o light sleep, e o chip fica acordado com base em ~19,2 mA
  e um pico a cada 32 ms (bloco de 512 amostras).
- **Inferência:** 283 ms, pico médio de 36 mA, **4,8 mC** de carga extra por inferência. A 1 Hz, isso dá +4,6 mA.

**Problema encontrado:** a fase PRODUTO ficou igual à PIOR_CASO nos dois ciclos (nenhum segundo abaixo de 15 mA).
**A escuta em ciclos nunca entrou**, a mesma falha já vista no quarto (ver `tcc-contexto.md`, seção 0).

Hipóteses, a verificar:
1. Barulho real perto da placa (teclado, fala) durante a fase.
2. Ruído elétrico da própria inferência no microfone: o degrau de 19 → 36 mA a cada 1 s poderia aparecer
   como um bloco "alto" (+6 dB), reiniciando o tempo de silêncio sem fim.
3. Critério sensível demais: basta 1 bloco de 32 ms acima de fundo + 6 dB.

**Estimativa com a escuta em ciclos funcionando** (3 s desligado e 1,25 s ligado, sem IA): ~8 mA, cerca de 16 dias ideais.

**Causa encontrada (15/10, análise das gravações de 13/10, dB recalculado bloco a bloco como no firmware):**
- **O critério antigo disparava sozinho.** Ele comparava o *maior* bloco de 32 ms do segundo com um fundo tirado do *menor*.
  Só a variação natural entre blocos já dá 5,1 dB (mediana) e 6,7 dB (p90) por segundo no silêncio, e 6,4 / 8,5 dB
  com o ventilador. Com a margem de 6 dB, quase todo segundo contava como "som" e o tempo de silêncio nunca completava.
- **A hipótese 2 caiu:** não há periodicidade nos blocos altos ligada às inferências.
- **Um limiar absoluto não serve:** o silêncio mede ~55,5 dB e o ventilador ~67,9 dB. O canto perto da placa fica em 66–78 dB.

**Correção** (`main/audio_ml.c`):
- fundo tirado da mediana do segundo;
- "som" = 4 blocos (~130 ms) ≥ fundo + 6 dB;
- volta para os ciclos depois de 30 s sem "interesse" (som + IA com p ≥ 0,20), com no mínimo 5 s de escuta contínua.

Nas gravações, a fração de segundos com "som" ficou assim:

| Situação | Critério antigo | Critério novo |
|---|---|---|
| Silêncio | quase todos | 1 % |
| Ventilador | quase todos | 0 % |
| Canto | 91 % | 81 % |
| Teclado + canto | 91 % | 83 % |
| Choro tocado ao fundo com o ventilador | 35 % | 0 % (abaixo do ruído) |

O limiar de p 0,20 vem dos testes da IA:
- **ambiente quieto com ventilador (teste 7):** p ≥ 0,2 em só 0,8 % das janelas;
- **conversa (teste 4):** 40 %.

Falta testar na placa.

## Teste 2 (15/10/2026, ~21:42): escuta em ciclos corrigida, fase PRODUTO fixa

- **Montagem:** a mesma do teste 1.
- **Firmware:** `POWER_TEST_FIXED_PHASE 4` e o critério novo de som/interesse, com mínimo contínuo de 15 s e o histórico de votos zerado ao dormir.
- **Gravação:** `dados/energia/teste-sleep1.csv`, 141 s a 100 kS/s.
- **Cenário:** livre, com o Igor em silêncio e depois falando. Os horários não foram anotados.

| Trecho (s) | O que foi | Corrente |
|---|---|---|
| 0–29 | Escuta contínua com a IA | 24,82 mA |
| **29–62** | **Escuta em ciclos** (silêncio) | **7,52 mA** |
| 62,9–78 | Acordou por som; 15 s de IA sem interesse e voltou a dormir | ~25 mA |
| 83–132 | Acordou de novo; escuta contínua mantida (voz com p ≥ 0,2) | 24,82 mA |
| 132–141 | De volta aos ciclos | |

**Escuta em ciclos medida:**
- período de **4,22 s**, com **1,27 s** de microfone ligado (19,9 mA) e 2,95 s desligado (2,62 mA, com os sensores a 2 Hz);
- **média de 7,52 mA**, contra 24,7 mA no teste 1, ou seja **3,3× menos**;
- autonomia ideal (3000 / I): **~16,6 dias** em silêncio, contra ~5 dias.

**Latência:** o som que acordou a placa começou entre 58,7 s (fim da janela ligada anterior, que estava quieta) e 62,9 s, quando saiu a primeira inferência.

## Teste 3 (15/10/2026, ~22:03): perfil ULP com deep sleep

- **Firmware:** `APP_POWER_PROFILE POWER_PROFILE_ULP`, `ULP_DEEP_SLEEP 1`, sensores a cada 5 min, `ULP_QUICK_LOG 1`.
- **Gravação:** `dados/energia/testesleep2.csv`, 142 s a 100 kS/s. Silêncio com uma fala por volta dos 96 s.
  A leitura de 5 min dos sensores não caiu dentro da gravação.

| Medida | Valor |
|---|---|
| Ciclo em silêncio | 4,35 s: **1,39 s acordado** (boot + mic) a 20,0 mA e 2,96 s em deep sleep |
| **Deep sleep (placa toda)** | **0,76 mA** (light sleep da BASE: piso de 0,87 mA, média de 1,20 mA) |
| Carga por despertar | 27,7 mC |
| **Média em silêncio** | **6,89 mA**, ~18 dias ideais (perfil padrão: 7,52 mA) |
| Fala (96 s) | Acordou, fez o boot completo, ficou ~30 s em escuta contínua e voltou a dormir |

**Conclusões:**
- **O deep sleep economiza só 0,11 mA no piso:** os ~0,76 mA são da placa (reguladores, IP5306, sensores), não do ESP.
- **O boot custa +0,12 s acordado por ciclo** (1,39 s, contra 1,27 s no light sleep).
- Estimativa do ULP com light sleep: (1,27 × 19,9 + 2,95 × ~1,2) / 4,22 ≈ 6,8 mA, praticamente igual. Falta medir para confirmar.
- **93 % da média em silêncio é a janela de escuta** (27,7 mC a cada 4,35 s ≈ 6,4 mA). A próxima economia tem de vir dela:
  janela mais curta, menos tempo de microfone mudo ao ligar, ou mais tempo desligado.

## Teste 4 (15/10/2026, ~22:10): custo de uma leitura dos sensores (ULP deep, período de teste de 20 s)

- **Gravação:** `dados/energia/testesleep3.csv`, 123 s em silêncio. As leituras saíram a cada 22,6 s:
  20 s mais o alinhamento com o ciclo de escuta.
- **Cada leitura:**
  - 2,39 s acordado a 20 mA (escuta rápida + boot completo + init dos sensores), 49,0 mC;
  - 5 amostras a 2 Hz em light sleep, ~2,3 mA, 6,6 mC;
  - 1,29 s de escuta e de volta ao deep sleep.
- **Carga extra por leitura (comparada a ciclos normais no mesmo intervalo): 16,8 mC**, igual nas 4 leituras.
  Quase tudo é o boot completo, não as medições.
- **Custo médio:**
  - a cada 20 s: +0,74 mA (média do teste: 7,68 mA, contra 6,90 mA sem leituras);
  - **a cada 5 min: +0,056 mA**;
  - perfil padrão, sensores a 2 Hz contínuos: +1,5 mA.

**Decisão (15/10):** o deep sleep foi removido do firmware e só o light sleep ficou, com o Thread funcionando.
O perfil ULP passou a ler os sensores a cada 2 min e a enviar um lote de 5 leituras a cada 10 min.
Média estimada em silêncio: ~6,8 mA + 0,14 mA dos sensores + o custo do Thread SED, que ainda vai ser medido no laboratório.
