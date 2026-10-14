#!/usr/bin/env python3
"""
export_v7.py - leva um modelo V7 ja treinado para o firmware, sem retreinar.

Le ml/build_v7/v7_int8.tflite e v7_report.json (saidas do train_v7.py) e:
  1. escreve components/tinyml_model/model_data.cc
  2. escreve components/tinyml_model/MODEL_V7_METADATA.json
  3. em components/tinyml_runtime/tinyml_runtime.h: liga TINYML_FEATURE_MEAN_NORM
     e troca os limiares ON/OFF pelos escolhidos no treino

Rodar na raiz do repositorio:
  python3 ml/export_v7.py [--build ml/build_v7]
"""

import argparse
import json
import re
from pathlib import Path

MODEL_CC = Path("components/tinyml_model/model_data.cc")
META = Path("components/tinyml_model/MODEL_V7_METADATA.json")
RUNTIME_H = Path("components/tinyml_runtime/tinyml_runtime.h")


def write_cc(tfl, path):
    lines = ['#include "model_data.h"', "",
             "/* IA de audio V7 (ver ml/train_v7.py). Entrada: log-mel 49x32 menos a media global. */",
             "alignas(16) const unsigned char g_model[] = {"]
    for i in range(0, len(tfl), 12):
        lines.append("    " + ", ".join(f"0x{b:02x}" for b in tfl[i:i + 12]) + ",")
    lines += ["};", "", f"const unsigned int g_model_len = {len(tfl)};", ""]
    path.write_text("\n".join(lines))


def patch_runtime_h(thr_on, thr_off):
    s = RUNTIME_H.read_text()
    s = re.sub(r"(#define TINYML_RISK_ON_THRESHOLD\s+)[0-9.]+f", rf"\g<1>{thr_on:.2f}f", s)
    s = re.sub(r"(#define TINYML_RISK_OFF_THRESHOLD\s+)[0-9.]+f", rf"\g<1>{thr_off:.2f}f", s)
    if "define TINYML_FEATURE_MEAN_NORM" not in s:
        block = ("/* V7: entrada = log-mel menos a media global da janela (modelo V7 exige 1; V6.1 exige 0). */\n"
                 "#ifndef TINYML_FEATURE_MEAN_NORM\n"
                 "#define TINYML_FEATURE_MEAN_NORM   1\n"
                 "#endif\n")
        s = s.replace("#ifndef TINYML_RISK_ON_THRESHOLD", block + "#ifndef TINYML_RISK_ON_THRESHOLD", 1)
    RUNTIME_H.write_text(s)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--build", default="ml/build_v7")
    args = ap.parse_args()

    build = Path(args.build)
    tfl = (build / "v7_int8.tflite").read_bytes()
    report = json.loads((build / "v7_report.json").read_text())
    thr_on, thr_off = float(report["limiar_on"]), float(report["limiar_off"])

    write_cc(tfl, MODEL_CC)
    META.write_text(json.dumps({
        "versao": "V7",
        "criado": report.get("criado"),
        "entrada": "log-mel 49x32 (480/320/512, 80-7600 Hz, ln(x+1e-6)) menos a media global da janela",
        "firmware": "TINYML_FEATURE_MEAN_NORM=1",
        "limiar_on": thr_on, "limiar_off": thr_off, "votos": report.get("votos"),
        "tamanho_int8": len(tfl), "parametros": report.get("parametros"),
        "resultados_teste": report.get("resultados"),
    }, indent=2, ensure_ascii=False))
    patch_runtime_h(thr_on, thr_off)
    print(f"Modelo V7 ({len(tfl)} bytes) exportado; limiares {thr_on:.2f}/{thr_off:.2f}; MEAN_NORM=1")


if __name__ == "__main__":
    main()
