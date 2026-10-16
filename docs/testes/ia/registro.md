# Registro dos testes da IA na placa

Cada teste: data, firmware/modelo, cenário, CSV e conclusões.

> **Atenção:** nos testes 3 a 7, todos os eventos de risco foram **gravações tocadas pelo celular** perto da placa, não voz ao vivo. O alto-falante do celular corta os graves e muda o timbre. Falta testar grito, choro, fala alta e risada **ao vivo**, a 1–3 m da placa. Os testes 1 e 2 (V6.1) estão resumidos em `docs/tcc-contexto.md` (seção 6).

---

## Teste 3: V7 na placa (13/10/2026, 21:41)

- **Modelo:** V7 int8 (15 224 bytes), `TINYML_FEATURE_MEAN_NORM 1`, limiares 0,84 / 0,79, votos 2 de 3, inferência a cada 2 s. Thread desligado.
- **CSV:** `ai_20261013_214126.csv` (200 inferências, ~400 s, 0 reinícios).
- **Cenário:** vários áudios de choro e grito tocados perto da placa (~74–312 s), um evento forte em ~50 s, silêncio no fim (~320–384 s).
- **Tempo:** inferência ≈ 852 ms (log-mel 748 ms + rede 103 ms), igual à V6.1.

| Trecho | Janelas | p média | p ≥ 0,5 | p ≥ 0,6 | p ≥ 0,84 |
|---|---|---|---|---|---|
| Início (0–48 s) | 22 | 0,121 | 2 | 1 | 0 |
| Evento (50–60 s) | 8 | 0,582 | 5 | 5 | 5 → **1 alarme** |
| Choro/grito (74–312 s) | 118 | 0,267 | 26 | 19 | 1 |
| Silêncio (320–384 s) | 32 | **0,024** | 0 | 0 | 0 |

**Conclusões:**
- Ruído e silêncio ficam muito baixos (p ≈ 0,02). A V6.1 ficava em 0,34–0,45 parada. A normalização funcionou.
- A V7 **reage** ao choro/grito (picos de 0,6 a 0,82), mas os picos são isolados e quase sempre abaixo de 0,84. Por isso quase não há 2 votos em 3: só 1 alarme.
- Simulação neste CSV (votos 2 de 3): limiar 0,70 → 3 alarmes; 0,60 → 4; 0,50 → 8.

**Simulação nos dados de teste** (CREMA-D a −50 dBFS, ESC-50 contínuo 32,7 min, aparelho 2,1 min), votos 2 de 3, passo de 2 s:

| ON | recall CREMA (−50 dBFS) | especificidade | alarmes/h ESC-50 | alarmes/h aparelho |
|---|---|---|---|---|
| 0,84 | 0,354 | 0,964 | 12,9 | 0 |
| **0,75** | **0,470** | 0,922 | 20,2 | 0 |
| 0,70 | 0,520 | 0,888 | 22,0 | 58,5 (2 alarmes em 2,1 min) |
| 0,60 | 0,631 | 0,755 | 34,9 | 58,5 |
| 0,50 | 0,767 | 0,599 | 47,8 | 87,8 |

- Inferir a cada 1 s, no mesmo limiar, aumenta os falsos alarmes (0,75: ESC-50 de 20 → 35/h).
- A regra "1 voto basta" dobra ou triplica os falsos alarmes.

**Diagnóstico:**
1. **Os positivos do treino não são choro/grito.** O CREMA-D tem *frases* faladas com raiva, medo ou tristeza; não tem gritos nem choro (vocalizações não verbais). O `crying_baby` do ESC-50 foi excluído.
2. Há só ~1 min de risco gravado pela placa (6 s no teste).
3. A janela de 1 s a cada 2 s deixa metade do áudio sem análise.

---

## Teste 4: V8‑M na placa, conversa e choro/grito (13/10/2026, 23:46)

- **Firmware:** fases A–D, V8‑M int8 (29 216 bytes), inferência a cada 1 s (~285 ms: log-mel 131 + rede 151), limiar 0,85 / 0,80, 2 votos em 4. USB no PC (sem light sleep).
- **Arquivos:** `ai_20261013_234654.csv` (574 inferências, 575 s, 0 reinícios); log completo e gráficos em `dados/logs/sessao_20261013_234654*` (fora do git).
- **Cenário:** 0–300 s conversa normal do Igor; 300–575 s áudios de choro e grito tocados em sequência perto da placa.

| Trecho | Janelas | p mediana | p90 | p máx | p ≥ 0,7 | p ≥ 0,85 | dB mediana |
|---|---|---|---|---|---|---|---|
| Conversa (0–300 s) | 298 | 0,164 | 0,406 | **0,680** | 0 | 0 | 62,2 |
| Choro/grito (300–575 s) | 276 | 0,172 | 0,762 | 0,938 | 46 | 14 | 67,8 |

Alarmes simulados no mesmo CSV:

| Limiar | Regra | Conversa | Choro/grito |
|---|---|---|---|
| 0,85 (gravado) | 2 de 4 | 0 | 2 (igual à placa) |
| 0,85 | 3 de 4 / 3 de 5 | 0 | 0 |
| 0,80 | 2 de 4 | 0 | 6 |
| **0,75** | **2 de 4** | **0** | **10** |
| 0,70 | 2 de 4 | 0 | 14 |

**Conclusões:**
- A V8 separa bem: na conversa, p nunca passou de 0,68. Com a V7, a conversa e o silêncio ficavam em 0,34–0,45 (V6.1).
- No choro e no grito, p passa de 0,85 só em janelas isoladas; com 0,85 quase nunca juntam 2 votos.
- 3 votos piora a detecção (pede mais janelas altas); serve para reduzir alarme falso, que aqui foi zero.
- **Mudança:** limiar 0,75 / 0,70, mantendo 2 votos em 4 (margem de 0,07 sobre o máximo da conversa).
- Só 5 min de conversa: falta um teste longo de uso normal (TV, música, conversa) para confirmar os alarmes falsos.

---

## Teste 5: V8‑M com limiar 0,75 / 0,70 (14/10/2026, 00:01)

- **Firmware:** igual ao teste 4, com limiar 0,75 / 0,70 e 2 votos em 4.
- **Arquivos:** `ai_20261014_000131.csv` (303 inferências, ~5 min, 0 reinícios); log e gráficos em `dados/logs/sessao_20261014_000131*` (fora do git).
- **Cenário:**
  - ~105–190 s: áudios de choro e grito em sequência;
  - fora disso, ambiente normal;
  - ~250–280 s: placa perto da boca, para testar os sensores.

**Resultado:** **5 alarmes, um para cada áudio** (116, 138, 158, 176 e 182 s), e nenhum fora deles. Fora dos eventos, o maior p foi 0,69, por volta dos 266 s, com a boca perto do microfone.

Simulação no mesmo CSV:

| Opção | Alarmes | Observação |
|---|---|---|
| 0,75, 2 de 4 (gravado) | 5 | |
| 0,70 ou 0,65, 2 de 4 | 5 | mesmos momentos, só 1 adianta 2 s; margem de 0,01 sobre o 0,69 |
| + atalho: 1 janela com p ≥ 0,90 | 9 | adianta 1–5 s; parte eventos em dois alarmes, então precisa de tempo mínimo ligado |

**Sensores no mesmo teste:** a placa perto da boca deu:
- luz → 0;
- temperatura +2 °C;
- UR 91 %;
- pressão +0,15 hPa;
- VOC de 100 → 210.

**Conclusões:**
- O limiar 0,75 funciona. Baixar quase não acelera, porque quem limita a velocidade é a regra de 2 votos.
- O atalho com p ≥ 0,90 é o melhor candidato para alarmes mais rápidos.
- Falta um teste longo de uso normal, de 30–60 min, para confirmar os alarmes falsos.

---

## Teste 6: rodada de medições, ~18 min (14/10/2026, 00:16)

- **Firmware:** igual ao teste 5 (V8‑M, 0,75 / 0,70, 2 de 4), antes das correções da revisão (commit 5ab8e452).
- **Arquivos:** `ai_20261014_001609.csv` (até 959 s; a sessão completa tem 1 062 inferências, ~18 min); log e gráficos em `dados/logs/sessao_20261014_001609*`.
- **Cenário:** rodada de medições do Igor, sem áudios de risco tocados de propósito. A luz do cômodo foi apagada por volta dos 4 min.

**IA:** **0 alarmes em 16 min.** p ≥ 0,75 em só 2 janelas isoladas (máximo 0,867). A regra de 2 votos em 4 segurou as duas.

**Sensores:**
- 1 927 amostras, todas válidas, e só o reset do flash (USB).
- **VOC:** 95–112 depois do aprendizado, e "pronto" aos 15 min, sem VOC_ELEVADO falso.
- **Temperatura:** 28,4–28,7 °C, com o DPS368 ~0,4 °C abaixo do SHT40. UR de 68–69 %.
- **Pressão:** caiu 0,35 hPa em 16 min (tempo/clima).
- **Luz:** ~33 lx → 0,7 lx, com a flag `dark`.

**Conclusões:**
- Sem alarme falso de áudio e sem flag falsa de VOC. O sistema está estável.
- TEMP_ALTA e UMIDADE_ALTA continuam, porque o cômodo está quente e úmido e a temperatura ainda não foi calibrada. Falta um termômetro de referência para separar ambiente de autoaquecimento.

---

## Teste 7: firmware da revisão, silêncio + 3 áudios (14/10/2026, 00:40)

- **Firmware:** com as correções da revisão (commit 5ab8e452). V8‑M, 0,75 / 0,70, 2 de 4.
- **Arquivos:** `ai_20261014_004010.csv` (474 inferências, ~8 min, 0 reinícios); log e gráficos em `dados/logs/sessao_20261014_004010*`.
- **Cenário:** ~6 min de ambiente quieto, com a luz apagada e o ventilador lento sobre a placa, seguidos de áudios de risco entre ~380 e 450 s.

**IA:**
- **3 alarmes** (385, 428 e 443 s). O primeiro saiu 2 s depois da primeira janela alta (383 s).
- Fora dos eventos, o maior p foi **0,22**.
- O trecho de 404–420 s não alarmou: p ficou em 0,60–0,72, com uma única janela de 0,88 isolada.

Comparação nas 4 sessões com o firmware 0,75:

| Opção | Teste 4 (choro) | Teste 5 | Teste 6 (uso normal) | Teste 7 |
|---|---|---|---|---|
| 0,75, 2 de 4 (atual) | 10 | 5 | **0** | 3 |
| 0,70, 2 de 4 | 14 | 5 | **1 falso** (67 s) | 4 |
| 0,75 + atalho p ≥ 0,85 | 14 | 9 | **1 falso** (67 s) | 4 |
| 3 de 4 ou 3 de 5 | menos | menos | 0 | 3, 1–3 s mais tarde |

O alarme falso das duas alternativas viria do momento de 67 s do teste 6: p 0,79 / 0,74 com um pico de 92 dB e uma sombra na luz, alguém mexendo perto da placa.

**Sensores:**
- 948 amostras válidas;
- VOC aprendeu até ~100 em 3 min e ficou estável;
- T 28,6 °C (SHT40) / 28,2 °C (DPS368);
- UR ~68 %;
- pressão 1009,1 hPa: coerente com o 10º andar, ~3 hPa abaixo do Open-Meteo para o nível da região;
- luz 1–3 lx (cômodo escuro).

**Conclusões:**
- Fica **0,75 com 2 de 4**: é a única opção sem alarme falso em todas as sessões.
- Baixar para 0,70 ou usar um atalho com 0,85 pegaria o evento fraco, mas criaria o falso do teste 6.
- Um atalho com **≥ 0,90** continua possível, porque nenhum trecho sem risco passou de 0,87.
