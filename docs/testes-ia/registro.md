# Registro dos testes da IA na placa

Cada teste: data, firmware/modelo, cenário, CSV e conclusões. Os testes 1 e 2 (V6.1) estão resumidos em `docs/tcc-contexto.md` (seção 6).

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
