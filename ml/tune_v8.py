#!/usr/bin/env python3
"""
tune_v8.py - escolhe a regra de votos e o limiar da V8 pela DETECCAO DE EVENTOS.

O train_v8.py escolhia o ponto de operacao pelo recall por janela, e a V8-M
ficou em 0,91 / 3 de 5, detectando so 4,5 % dos eventos de teste. Aqui:

  1. Monta cenas de VALIDACAO: cada grito/choro/fala de risco da validacao
     (FSD50K, ASVP-ESD, ESC-50, emoUERJ) inserido no ruido real da placa.
  2. Monta fluxos negativos de validacao: ambiente (FSD50K+ESC-50), risada e
     conversa, e as gravacoes da placa.
  3. Varre regras (N de M) e limiares; para cada um mede eventos detectados e
     alarmes falsos/h. Escolhe o que detecta mais eventos com
     alarmes falsos/h <= --max-fa-amb (ambiente e placa) e <= --max-fa-voz
     (risada e conversa).
  4. Confirma no TESTE (as mesmas cenas e fluxos do train_v8.py).
  5. Grava <build>/v8_tune.json e, com --apply, atualiza o v8_report.json para
     o ml/export_v8.py usar.

As probabilidades ficam em cache em <build>/v8_tune_cache.npz (rodar de novo
com outros limites de alarme e instantaneo).

Uso:
  python3 ml/tune_v8.py --build ml/build_v8_m
  python3 ml/tune_v8.py --build ml/build_v8_m --max-fa-amb 2 --max-fa-voz 6 --apply
"""
import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import train_v8 as V8  # noqa: E402
from train_v8 import (SR, WIN, SEED, DEFAULTS, as_float, windows, alarms, negative_stream,  # noqa: E402
                      neg_aug, event_scenes, predict, features_v7, TFLiteModel)

RULES = ((1, 1), (2, 2), (2, 3), (3, 4), (2, 4), (3, 5))
THRS = [round(x, 2) for x in np.arange(0.40, 0.951, 0.05)]
HYST = 0.05


def load_sets(args):
    rng = np.random.default_rng(SEED)
    emo = V8.load_emouerj(args.emouerj)
    asvp = V8.load_asvp(args.asvp, rng)
    fsd = V8.load_fsd50k(args.fsd50k)
    esc = V8.load_esc50_v8(args.esc50, args.esc50_csv)
    dev = V8.load_device(args.recordings)

    def voz(split, label):
        return [i for i in fsd[split] + asvp[split] + esc[split] if i["group"] == "voz" and i["label"] == label]

    sets = {}
    for split, seed in (("val", 101), ("test", 21)):
        pos = voz(split, 1) + [i for i in emo[split] if i["label"] == 1]
        if split == "test":
            bgs = [i for i in dev["test"] + dev["val"] if i["label"] == 0]   # igual ao train_v8.py
        else:
            bgs = [i for i in dev["val"] + dev["train"] if i["label"] == 0]
        scenes = event_scenes(pos, bgs, np.random.default_rng(seed))
        s0 = 11 if split == "test" else 111
        neg = {
            "ambiente": negative_stream([i for i in fsd[split] + esc[split] if i["group"] == "ambiente"],
                                        np.random.default_rng(s0), neg_aug),
            "risada/conversa": negative_stream(voz(split, 0), np.random.default_rng(s0 + 2), neg_aug),
            "placa": np.concatenate([as_float(i["audio"]) for i in dev[split] if i["label"] == 0]),
        }
        sets[split] = (scenes, neg)
    return sets


def probabilities(model, sets):
    out = {}
    for split, (scenes, neg) in sets.items():
        for k, s in neg.items():
            out[f"{split}|neg|{k}"] = predict(model, windows(s, 1.0)) if len(s) >= WIN else np.zeros(0, np.float32)
        for j, (x, t0, t1) in enumerate(scenes):
            out[f"{split}|ev|{j}"] = predict(model, windows(x, 1.0))
            out[f"{split}|evt|{j}"] = np.array([t0, t1], np.float32)
    return out


def evaluate(P, split, on, need, hist):
    off = round(on - HYST, 2)
    fa = {}
    for key, ps in P.items():
        sp, kind, name = key.split("|")
        if sp == split and kind == "neg" and len(ps):
            fa[name] = round(alarms(ps, on, off, need, hist)[0] / (len(ps) / 3600.0), 1)  # 1 janela = 1 s
    n_ev = sum(1 for key in P if key.startswith(f"{split}|ev|"))
    hit = 0
    for j in range(n_ev):
        ps = P[f"{split}|ev|{j}"]
        t0, t1 = P[f"{split}|evt|{j}"]
        _, starts = alarms(ps, on, off, need, hist)
        hit += any(t0 - 1.0 <= st + 1.0 <= t1 + 2.0 for st in starts)
    return round(hit / max(n_ev, 1), 3), fa, n_ev


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k, v in DEFAULTS.items():
        ap.add_argument("--" + k.replace("_", "-"), default=str(v))
    ap.add_argument("--build", required=True)
    ap.add_argument("--max-fa-amb", type=float, default=2.0, help="alarmes falsos/h em ambiente e placa")
    ap.add_argument("--max-fa-voz", type=float, default=6.0, help="alarmes falsos/h em risada e conversa")
    ap.add_argument("--apply", action="store_true", help="grava o ponto escolhido no v8_report.json")
    args = ap.parse_args()
    build = Path(args.build)
    cache = build / "v8_tune_cache.npz"
    t0 = time.time()

    if cache.exists():
        P = dict(np.load(cache))
        print(f"Probabilidades do cache {cache}")
    else:
        model = TFLiteModel(build / "v8_int8.tflite", features_v7)
        P = probabilities(model, load_sets(args))
        np.savez_compressed(cache, **P)
        print(f"Probabilidades calculadas em {(time.time() - t0) / 60:.1f} min")

    rows = []
    for need, hist in RULES:
        for on in THRS:
            ev_v, fa_v, n_v = evaluate(P, "val", on, need, hist)
            ev_t, fa_t, n_t = evaluate(P, "test", on, need, hist)
            rows.append({"regra": f"{need} de {hist}", "votos": need, "historico": hist, "limiar_on": on,
                         "limiar_off": round(on - HYST, 2), "val": {"eventos": ev_v, "fa_h": fa_v},
                         "teste": {"eventos": ev_t, "fa_h": fa_t}})

    def ok(r):
        fa = r["val"]["fa_h"]
        return (fa.get("ambiente", 0) <= args.max_fa_amb and fa.get("placa", 0) <= args.max_fa_amb
                and fa.get("risada/conversa", 0) <= args.max_fa_voz)

    feasible = [r for r in rows if ok(r)]
    # mais eventos; empate -> menos alarmes; depois limiar mais alto (mais conservador)
    best = max(feasible, key=lambda r: (r["val"]["eventos"], -sum(r["val"]["fa_h"].values()), r["limiar_on"])) \
        if feasible else None

    print(f"\nEventos: val {n_v}, teste {n_t}.  Limites: ambiente/placa <= {args.max_fa_amb}/h, "
          f"risada/conversa <= {args.max_fa_voz}/h (na validacao)\n")
    print(f"{'regra':7} {'on':>5} | {'ev val':>6} {'amb':>5} {'voz':>5} {'placa':>5} | "
          f"{'ev tst':>6} {'amb':>5} {'voz':>5} {'placa':>5}")
    for r in rows:
        v, t = r["val"], r["teste"]
        mark = " <==" if r is best else (" ok" if ok(r) else "")
        print(f"{r['regra']:7} {r['limiar_on']:5.2f} | {v['eventos']:6.3f} {v['fa_h'].get('ambiente', 0):5.1f} "
              f"{v['fa_h'].get('risada/conversa', 0):5.1f} {v['fa_h'].get('placa', 0):5.1f} | "
              f"{t['eventos']:6.3f} {t['fa_h'].get('ambiente', 0):5.1f} "
              f"{t['fa_h'].get('risada/conversa', 0):5.1f} {t['fa_h'].get('placa', 0):5.1f}{mark}")

    res = {"criado": time.strftime("%Y-%m-%d %H:%M"), "max_fa_amb": args.max_fa_amb,
           "max_fa_voz": args.max_fa_voz, "escolhido": best, "varredura": rows}
    (build / "v8_tune.json").write_text(json.dumps(res, indent=2, ensure_ascii=False))
    if best is None:
        print("\nNenhum ponto cumpre os limites; afrouxe --max-fa-amb/--max-fa-voz.")
        return
    print(f"\nEscolhido: {best['regra']}, liga com p >= {best['limiar_on']:.2f} (mantem >= {best['limiar_off']:.2f}); "
          f"eventos val {best['val']['eventos']:.1%}, teste {best['teste']['eventos']:.1%}")
    if args.apply:
        rp = build / "v8_report.json"
        rep = json.loads(rp.read_text())
        rep.update({k: best[k] for k in ("limiar_on", "limiar_off", "votos", "historico")})
        rep["ajuste_limiar"] = {"script": "ml/tune_v8.py", **{k: res[k] for k in ("criado", "max_fa_amb", "max_fa_voz")},
                                "val": best["val"], "teste": best["teste"]}
        rp.write_text(json.dumps(rep, indent=2, ensure_ascii=False))
        print(f"Gravado em {rp}; rode: python3 ml/export_v8.py --build {build}")


if __name__ == "__main__":
    main()
