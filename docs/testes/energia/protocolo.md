# Teste de consumo com o PPK2 (sem rede)

Criado em 15/10/2026. Firmware com `APP_POWER_TEST 1` (`main/power_test.h`; o padrão é 0, ligue só para este teste).
Para medir o produto em uso real, use `APP_POWER_TEST 0` e `APP_MODE_PRODUTO`. Os CSVs vão em `dados/energia/` (fora do git).

## O que o firmware faz

O Thread e a gravação pelo USB ficam desligados. O GPIO15 (LED) vira marcador
de fase e não acende mais com o risco. As fases se repetem sem parar
(ciclo de 15 min):

| Fase | Nome | Sensores | Mic | IA | Escuta em ciclos | Duração |
|---|---|---|---|---|---|---|
| 1 | BASE | – | – | – | – | 120 s |
| 2 | SENSORES | x | – | – | – | 120 s |
| 3 | MIC | – | x | – | – | 120 s |
| 4 | MIC_IA | – | x | x | – | 120 s |
| 5 | PRODUTO | x | x | x | x | 300 s |
| 6 | PIOR_CASO | x | x | x | – | 120 s |

- Cada fase começa com N pulsos de 20 ms no GPIO15 (N = número da fase).
- Com o USB ligado sai `PWR,<ciclo>,<fase>,<nome>,<uptime_ms>,<duracao_s>` no serial.
  Use isso só para conferir a sequência: com o USB ligado, o consumo medido não vale.
- `POWER_TEST_FIXED_PHASE` (0–5) prende o firmware numa fase só, para medições longas.
- O GPIO19 continua sempre ligado. "Sensores desligados" significa sem leituras: a placa de sensores segue alimentada, em repouso.

## Montagem

1. Grave o firmware pelo USB. Confira os `PWR,` no serial e **desconecte o USB**.
2. Ligue o PPK2 em **Source meter**: VOUT → Bat+ do J6, GND → Bat− (sem a bateria de verdade).
3. Canais digitais: D0 → GPIO15 (lado do pino, antes do resistor do LED), VCC do conector lógico → 3V3 da placa, GND comum.
4. Fonte em 3,70 V e, depois, ligue a saída (*Enable power output*).
5. Grave pelo menos 2 ciclos (30 min) no *Data logger*, a 10 kS/s.
6. Para ver eventos isolados (uma amostra dos sensores, o SGP41, uma inferência), faça capturas curtas a 100 kS/s.
7. Exporte o CSV com os canais digitais.

## O que anotar

- Corrente média de cada fase, descartando os primeiros 15 s depois do marcador.
- Carga de cada evento (µC): amostra de sensores (2 Hz), medida do SGP41 (10 s), inferência (1 s) e o ciclo de escuta (3 s desligado, ~1,25 s ligado).
- Se aparecer um degrau de corrente ~30 s depois do boot, é o boost do IP5306 desligando: anote os dois patamares.
- Tensão mínima: baixe a fonte de 0,1 em 0,1 V (4,2 → 3,3 V) na fase PIOR_CASO. Anote em qual tensão a placa reinicia (brownout).
