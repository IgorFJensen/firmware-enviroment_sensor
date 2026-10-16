# IA de áudio do EnvSens

Treino no PC; a placa recebe só o modelo INT8 (`components/tinyml_model/model_data.cc`).

| Arquivo | Para que serve |
|---|---|
| `train_v8.py` | **Modelo na placa hoje (V8‑M).** Grito e choro reais, fala em português, negativos de voz; exporta com `export_v8.py`. |
| `tune_v8.py` | Escolhe o limiar e a regra de votos pela detecção de eventos. |
| `fx_logmel.py` | Simulação bit a bit do log-mel em ponto fixo do firmware. |
| `train_v7.py` | V7: normalização pela média global do log-mel, negativos não-fala (ESC-50, ruídos), gravações do aparelho (`dados/recordings/`). A V8 reaproveita as funções dele. |
| `prepare_cremad_v61_voicevote.py` | Gera o dataset e o manifest da V6.1 (`dataset/voicevote_v61_manifest.csv`, usado também pela V7). |
| `train_cremad_v61_voicevote_binary.py` | Treino da V6.1 (histórico). |
| `quantize_v61_int8.py` | Quantização INT8 da V6.1. |
| `export_dsp_constants.py` | Gera `components/tinyml_runtime/dsp_constants.h` (janela Hann e filtros mel). |
| `evaluate_risk_threshold.py`, `compare_v6_v61_common_test.py` | Avaliação de limiares e comparação V6 × V6.1. |
| `legacy/` | Versões antigas (5 classes, V1–V6), mantidas só como histórico do TCC. |

Passo a passo completo do treino e da exportação da V7: `docs/tcc-contexto.md`, seção 5.1.

Ambiente Python no PC: `~/venvs/tcc-ml` (TensorFlow 2.20 CPU).

```bash
~/venvs/tcc-ml/bin/python ml/train_v7.py --cremad ~/Documents/datasets/CREMA-D/AudioWAV \
  --esc50 ~/data/esc50 --esc50-csv ~/data/esc50.csv --recordings dados/recordings \
  --baseline ml/build_v7_v61.tflite --out ml/build_v7
```
