#!/usr/bin/env python3
"""
export_v8.py - leva o modelo V8 treinado para o firmware, sem retreinar.

Le <build>/v8_int8.tflite e v8_report.json (saidas do ml/train_v8.py) e:
  1. escreve components/tinyml_model/model_data.cc e MODEL_V8_METADATA.json
  2. em components/tinyml_runtime/tinyml_runtime.h: nome do modelo, MEAN_NORM=1,
     limiares ON/OFF, historico e votos escolhidos na validacao
  3. em main/audio_ml.c: inferencia a cada 1 s (AUDIO_ML_INFERENCE_DIVIDER 1)

Rodar na raiz do repositorio:
  python3 ml/export_v8.py --build ml/build_v8_m
"""
import argparse
import json
import re
from pathlib import Path

from export_v7 import write_cc, MODEL_CC, RUNTIME_H

META = Path("components/tinyml_model/MODEL_V8_METADATA.json")
AUDIO_ML = Path("main/audio_ml.c")


def set_define(s, name, value):
    pat = rf"(#define {name}\s+)\S+"
    if re.search(pat, s):
        return re.sub(pat, lambda m: m.group(1) + value, s, count=1)
    block = f"#ifndef {name}\n#define {name}   {value}\n#endif\n"
    return s.replace("#ifndef TINYML_RISK_ON_THRESHOLD", block + "#ifndef TINYML_RISK_ON_THRESHOLD", 1)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--build", required=True)
    args = ap.parse_args()
    build = Path(args.build)
    tfl = (build / "v8_int8.tflite").read_bytes()
    rep = json.loads((build / "v8_report.json").read_text())

    write_cc(tfl, MODEL_CC)
    MODEL_CC.write_text(MODEL_CC.read_text().replace("IA de audio V7 (ver ml/train_v7.py)", "IA de audio V8 (ver ml/train_v8.py)"))
    META.write_text(json.dumps({"versao": "V8", **{k: rep[k] for k in (
        "criado", "arquitetura", "parametros", "tamanho_int8", "periodo_s", "limiar_on", "limiar_off",
        "votos", "historico", "validacao", "resultados")},
        "entrada": "log-mel 49x32 (480/320/512, 80-7600 Hz, ln(x+1e-6)) menos a media global da janela",
        "firmware": "TINYML_FEATURE_MEAN_NORM=1, log-mel em ponto fixo"}, indent=2, ensure_ascii=False))

    h = RUNTIME_H.read_text()
    h = set_define(h, "TINYML_MODEL_NAME", '"V8"')
    h = set_define(h, "TINYML_FEATURE_MEAN_NORM", "1")
    h = set_define(h, "TINYML_RISK_ON_THRESHOLD", f"{rep['limiar_on']:.2f}f")
    h = set_define(h, "TINYML_RISK_OFF_THRESHOLD", f"{rep['limiar_off']:.2f}f")
    h = set_define(h, "TINYML_HISTORY_SIZE", str(rep["historico"]))
    h = set_define(h, "TINYML_RISK_ON_VOTES", str(rep["votos"]))
    h = set_define(h, "TINYML_RISK_KEEP_VOTES", str(rep["votos"]))
    RUNTIME_H.write_text(h)

    a = AUDIO_ML.read_text()
    a = re.sub(r"(#define AUDIO_ML_INFERENCE_DIVIDER\s+)\d+", lambda m: m.group(1) + str(int(round(rep["periodo_s"]))), a, count=1)
    AUDIO_ML.write_text(a)
    print(f"V8 ({len(tfl)} bytes) exportada: liga {rep['votos']} de {rep['historico']} com p >= {rep['limiar_on']:.2f}, "
          f"mantem >= {rep['limiar_off']:.2f}, inferencia a cada {rep['periodo_s']:.0f} s")


if __name__ == "__main__":
    main()
