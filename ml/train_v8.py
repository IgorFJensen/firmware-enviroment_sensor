#!/usr/bin/env python3
"""
train_v8.py - IA de audio V8 (risco vs nao-risco) para o EnvSens.

Diagnostico do teste 3 (docs/testes/ia/registro.md): a V7 reage a choro e grito,
mas com pouca confianca, porque os positivos do treino eram so FRASES atuadas
(CREMA-D, em ingles). O que muda na V8:

  1. Positivos novos: grito e choro reais (FSD50K "Screaming" e
     "Crying_and_sobbing", ASVP-ESD nao-fala: grito, panico, choro, dor, furia,
     ESC-50 "crying_baby") e fala com raiva/tristeza em PORTUGUES (emoUERJ).
  2. Negativos de voz: risada, conversa e fala neutra (FSD50K, ASVP-ESD,
     emoUERJ alegria/neutro), para fala alta e alegre nao virar alarme.
  3. Negativos de ambiente: ESC-50 + 1 800 clipes variados do FSD50K + ruidos
     sinteticos + gravacoes da placa.
  4. Inferencia a cada 1 s (antes 2 s): o log-mel em ponto fixo no firmware
     deixou a inferencia rapida o bastante; metade do audio deixava de ser
     analisada. A regra de votos (N de M) e o limiar sao escolhidos na
     validacao com alarmes falsos por hora como restricao.
  5. Avaliacao de EVENTOS: cada grito/choro/frase de risco do teste e inserido
     num fundo real da placa e conta como detectado se o alarme dispara.

Mesma entrada da V7 (log-mel 49x32 menos a media global), entao o firmware so
troca o modelo, os limiares e a regra de votos (ml/export_v8.py).

Uso (na raiz do repositorio):
  python3 ml/train_v8.py --arch m --out ml/build_v8_m
"""
import argparse
import csv
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import train_v7 as V7  # noqa: E402
from train_v7 import (SR, WIN, N_FRAMES, N_MELS, SEED, features_v7, to_int16_domain,  # noqa: E402
                      rms_db, read_wav, Augmenter, spec_augment, TFLiteModel, KerasModel,
                      quantize, balanced_acc, auc)

import tensorflow as tf  # noqa: E402

HOME = Path.home()
DEFAULTS = {
    "cremad": HOME / "Documents/datasets/CREMA-D/AudioWAV",
    "esc50": HOME / "data/esc50", "esc50_csv": HOME / "data/esc50.csv",
    "emouerj": HOME / "data/emouerj/emoUERJ",
    "asvp": HOME / "data/asvp/ASVP-ESD_UPDATE/Audio",
    "fsd50k": HOME / "data/fsd50k",
    "recordings": Path("dados/recordings"),
}
PERIOD_S = 1.0                       # inferencia a cada 1 s no firmware
RULES = ((2, 3), (3, 5), (2, 4))     # (votos para ligar, historico)
MAX_FA_PER_HOUR = 8.0                # restricao na validacao
MAX_CLIP_S = 12.0                    # corta clipes longos (memoria)


# ---------------------------------------------------------------- utilidades
def as_int16(a):
    return np.clip(np.round(a * 32768.0), -32768, 32767).astype(np.int16)


def as_float(a):
    return a.astype(np.float32) / 32768.0


def active_window(a, rng, margin_db=10.0):
    """Janela de 1 s onde ha som: escolhe entre as janelas com energia ate
    margin_db abaixo da mais forte (rotulo fraco de clipe -> janela com o evento)."""
    if len(a) <= WIN:
        return np.pad(a, (0, WIN - len(a)))
    hop = WIN // 4
    starts = np.arange(0, len(a) - WIN + 1, hop)
    e = np.array([rms_db(a[s:s + WIN]) for s in starts])
    ok = starts[e >= e.max() - margin_db]
    s = int(rng.choice(ok)) + int(rng.integers(-hop // 2, hop // 2 + 1))
    s = min(max(s, 0), len(a) - WIN)
    return a[s:s + WIN]


def item(audio, label, name, group):
    a = audio[: int(MAX_CLIP_S * SR)]
    return {"audio": as_int16(a), "label": int(label), "name": name, "group": group}


# ---------------------------------------------------------------- fontes
def load_emouerj(root):
    """emoUERJ (portugues): [m|w][locutor][a|h|n|s][take].wav.
    raiva/tristeza = risco; alegria/neutro = nao. Teste: locutores m04 e w04."""
    out = {"train": [], "val": [], "test": []}
    root = Path(root)
    if not root.exists():
        print(f"AVISO: emoUERJ nao encontrado em {root}")
        return out
    for p in sorted(root.glob("*.wav")):
        spk, emo = p.stem[:3], p.stem[3]
        sp = "test" if spk in ("m04", "w04") else ("val" if spk in ("m03",) else "train")
        out[sp].append(item(read_wav(p), emo in "as", f"emouerj/{emo}", "fala"))
    print("emoUERJ: " + ", ".join(f"{k} {len(v)}" for k, v in out.items()))
    return out


def asvp_label(stem):
    """ASVP-ESD: 03-<canal>-<emocao>-<intens>-<n>-<ator>-<idade>-<fonte>-<lingua>[-<tipo>-<n>].
    Retorna (rotulo, grupo) ou None para emocoes ambiguas."""
    f = stem.split("-")
    if len(f) < 9:
        return None
    try:
        canal, emo = int(f[1]), int(f[2])
    except ValueError:
        return None
    if canal == 2 and len(f) >= 10:              # nao-fala
        try:
            sub = int(f[9])
        except ValueError:
            return None
        # subtipo e emocao precisam concordar (descarta rotulos inconsistentes)
        if (sub in (16, 36) and emo in (6, 11)) or (sub in (14, 34, 44) and emo == 4) \
                or (sub == 15 and emo == 5):       # grito/panico, choro/fungar/sofrimento, furia
            return 1, "voz"
        if sub in (13, 23) and emo == 3:           # risada
            return 0, "voz"
        return None
    if canal == 1:                                 # fala
        if emo in (4, 5, 6, 11):                   # triste, raiva, medo, dor
            return 1, "fala"
        if emo in (1, 2, 3, 10):                   # tedio, neutro, alegre, prazer
            return 0, "fala"
    return None


def load_asvp(root, rng):
    out = {"train": [], "val": [], "test": []}
    root = Path(root)
    if not root.exists():
        print(f"AVISO: ASVP-ESD nao encontrado em {root}")
        return out
    files = sorted(root.rglob("*.wav"))
    n_skip = 0
    for p in files:
        lab = asvp_label(p.stem)
        if lab is None:
            n_skip += 1
            continue
        actor = p.stem.split("-")[5]
        h = (sum(map(ord, actor)) * 2654435761) % 100     # divisao estavel por ator
        sp = "test" if h < 15 else ("val" if h < 25 else "train")
        try:
            a = read_wav(p)
        except Exception:
            continue
        if len(a) < SR // 2:
            continue
        out[sp].append(item(a, lab[0], f"asvp/{lab[1]}/{'risco' if lab[0] else 'nao'}", lab[1]))
    print(f"ASVP-ESD: {len(files)} arquivos, {n_skip} ignorados; " + ", ".join(
        f"{k} {len(v)} ({sum(i['label'] for i in v)} risco)" for k, v in out.items()))
    return out


def load_fsd50k(root):
    out = {"train": [], "val": [], "test": []}
    root = Path(root)
    sel = root / "selecao.csv"
    if not sel.exists():
        print(f"AVISO: FSD50K nao encontrado em {root}")
        return out
    for r in csv.DictReader(open(sel)):
        p = root / "clips" / f"{r['part']}_{r['fname']}.wav"
        if not p.exists() or p.stat().st_size < 2000:
            continue
        try:
            a = read_wav(p)
        except Exception:
            continue
        cls = r["classe"]
        group = "voz" if cls in ("risco", "voz_nao_risco") else "ambiente"
        out[r["split"]].append(item(a, cls == "risco", f"fsd50k/{cls}", group))
    print("FSD50K: " + ", ".join(f"{k} {len(v)} ({sum(i['label'] for i in v)} risco)" for k, v in out.items()))
    return out


def load_esc50_v8(audio_dir, meta_csv):
    """ESC-50 inteiro: crying_baby = risco (choro), laughing = voz nao-risco, o resto ambiente."""
    out = {"train": [], "val": [], "test": []}
    for r in csv.DictReader(open(meta_csv, newline="", encoding="utf-8")):
        p = Path(audio_dir) / r["filename"]
        if not p.exists():
            continue
        fold = int(r["fold"])
        sp = "train" if fold <= 3 else ("val" if fold == 4 else "test")
        cat = r["category"]
        if cat == "crying_baby":
            it = item(read_wav(p), 1, "esc50/crying_baby", "voz")
        elif cat == "laughing":
            it = item(read_wav(p), 0, "esc50/laughing", "voz")
        else:
            it = item(read_wav(p), 0, f"esc50/{cat}", "ambiente")
        out[sp].append(it)
    print("ESC-50: " + ", ".join(f"{k} {len(v)}" for k, v in out.items()))
    return out


def load_cremad_items(args, rng):
    c = V7.load_cremad(args.manifest, args.cremad, rng)
    out = {}
    for sp in ("train", "val", "test"):
        out[sp] = [{"audio": as_int16(x), "label": int(y), "name": "cremad", "group": "fala"}
                   for x, y in zip(c[sp]["x"], c[sp]["y"])]
    return out


def load_device(rec_dir):
    d = V7.load_recordings(str(rec_dir))
    return {sp: [{"audio": as_int16(i["audio"]), "label": i["label"], "name": i["name"],
                  "group": "aparelho", "file": i["file"]} for i in v] for sp, v in d.items()}


# ---------------------------------------------------------------- treino
class TrainSeq(tf.keras.utils.PyDataset):
    """Cada epoca sorteia exemplos de cada fonte na proporcao de QUOTA."""
    QUOTA = {"cremad": 9000, "asvp_fala": 3000, "emouerj": 1500, "voz_risco": 4500,
             "voz_nao": 2500, "ambiente": 5500, "dev_nao": 2500, "dev_risco": 800}

    def __init__(self, pools, aug, batch, rng, **kw):
        super().__init__(**kw)
        self.pools = {k: v for k, v in pools.items() if v}
        self.aug, self.batch, self.rng = aug, batch, rng
        self.quota = {k: self.QUOTA[k] for k in self.pools}
        self.total = sum(self.quota.values())
        # peso dos positivos: equilibra risco x nao-risco
        n_pos = 0.0
        for k, n in self.quota.items():
            n_pos += n * np.mean([i["label"] for i in self.pools[k]])
        self.pos_w = (self.total - n_pos) / max(n_pos, 1.0)
        print("Epoca: " + ", ".join(f"{k} {n}" for k, n in self.quota.items())
              + f" = {self.total}; peso dos positivos {self.pos_w:.2f}")
        self.on_epoch_end()

    def on_epoch_end(self):
        plan = [k for k, n in self.quota.items() for _ in range(n)]
        self.rng.shuffle(plan)
        self.plan = plan

    def __len__(self):
        return math.ceil(self.total / self.batch)

    def make(self, kind, it):
        a = as_float(it["audio"])
        if kind == "cremad":
            return self.aug.speech(a)
        if kind in ("asvp_fala", "emouerj", "voz_risco", "voz_nao"):
            return self.aug.speech(active_window(a, self.rng))
        if kind == "ambiente":
            return self.aug.nonspeech(self.aug.random_window(a))
        return self.aug.device(self.aug.random_window(a))

    def __getitem__(self, b):
        xs, ys, ws = [], [], []
        for kind in self.plan[b * self.batch:(b + 1) * self.batch]:
            pool = self.pools[kind]
            it = pool[self.rng.integers(len(pool))]
            xs.append(self.make(kind, it))
            ys.append(it["label"])
            w = self.pos_w if it["label"] else 1.0
            ws.append(w * (1.5 if kind.startswith("dev") else 1.0))
        f = features_v7(tf.constant(np.stack(xs))).numpy()
        f = spec_augment(f, self.rng)
        return f, np.array(ys, np.float32), np.array(ws, np.float32)


def build_model(arch):
    """s = DS-CNN da V6.1/V7 (~0,7 M MAC); m = mais profunda/larga (~1,5 M MAC,
    mesma ativacao de pico -> mesma arena de 64 KB no firmware)."""
    L = tf.keras.layers
    blocks = {"s": ((24, 2), (32, 2), (48, 1)),
              "m": ((32, 2), (48, 2), (64, 1), (64, 1))}[arch]
    inp = tf.keras.Input(shape=(N_FRAMES, N_MELS, 1), name="logmel")
    x = L.Conv2D(16, 3, padding="same", use_bias=False)(inp)
    x = L.ReLU()(L.BatchNormalization()(x))
    for filters, stride in blocks:
        x = L.DepthwiseConv2D(3, strides=stride, padding="same", use_bias=False)(x)
        x = L.ReLU()(L.BatchNormalization()(x))
        x = L.Conv2D(filters, 1, use_bias=False)(x)
        x = L.ReLU()(L.BatchNormalization()(x))
    x = L.GlobalAveragePooling2D()(x)
    x = L.Dropout(0.25)(x)
    out = L.Dense(1, activation="sigmoid", name="risk_probability")(x)
    return tf.keras.Model(inp, out)


# ---------------------------------------------------------------- avaliacao
def predict(m, x, chunk=256):
    """Prediz em lotes: o log-mel de 1 h de audio de uma vez passava de 2 GB."""
    if len(x) == 0:
        return np.zeros(0, np.float32)
    return np.concatenate([np.asarray(m.predict(x[i:i + chunk])).ravel() for i in range(0, len(x), chunk)])


def windows(a, step_s):
    step = int(step_s * SR)
    if len(a) < WIN:
        return np.zeros((0, WIN), np.float32)
    return np.stack([a[i:i + WIN] for i in range(0, len(a) - WIN + 1, step)])


def alarms(ps, on, off, need, hist):
    """Mesma logica do firmware: liga com need de hist >= on; mantem com need >= off."""
    H, act, n, starts = [], False, 0, []
    for i, p in enumerate(ps):
        H = (H + [p])[-hist:]
        v = sum(h >= (off if act else on) for h in H)
        if not act and len(H) >= need and v >= need:
            act, n = True, n + 1
            starts.append(i)
        elif act and len(H) == hist and v < need:
            act = False
    return n, starts


def place(x, level_db):
    return x * (10 ** ((level_db - rms_db(x)) / 20.0))


def negative_stream(items, rng, aug_fn):
    """Concatena negativos num fluxo continuo (como a placa escuta), com niveis variados."""
    parts = []
    for it in items:
        a = as_float(it["audio"])
        parts.append(aug_fn(a, rng))
    return to_int16_domain(np.clip(np.concatenate(parts), -1, 1)) if parts else np.zeros(0, np.float32)


def neg_aug(a, rng):
    return np.clip(place(a, rng.uniform(-70, -25)), -1, 1)


def event_scenes(pos_items, backgrounds, rng, level=(-55, -40)):
    """Insere cada evento de risco num trecho de fundo real da placa.
    Retorna lista de (audio, inicio_s, fim_s)."""
    scenes = []
    bg = np.concatenate([as_float(b["audio"]) for b in backgrounds]) if backgrounds else None
    for it in pos_items:
        ev = as_float(it["audio"])
        ev = ev[: int(6 * SR)]
        ev = place(ev, rng.uniform(*level))
        pre, post = int(rng.uniform(2, 4) * SR), 3 * SR
        n = pre + len(ev) + post
        if bg is not None and len(bg) > n:
            s = rng.integers(0, len(bg) - n)
            x = bg[s:s + n].copy()
        else:
            x = place(rng.standard_normal(n).astype(np.float32), -65)
        x[pre:pre + len(ev)] += ev
        scenes.append((to_int16_domain(np.clip(x, -1, 1)), pre / SR, (pre + len(ev)) / SR))
    return scenes


def choose_operating_point(model, pos_val_x, neg_stream, period):
    """Maximiza o recall por janela dos positivos de validacao com alarmes falsos/h
    no fluxo negativo <= MAX_FA_PER_HOUR, testando cada regra de votos."""
    pp = predict(model, pos_val_x)
    pn = predict(model, windows(neg_stream, period))
    hours = len(neg_stream) / SR / 3600
    best = None
    for need, hist in RULES:
        for thr in np.arange(0.30, 0.951, 0.01):
            thr = float(round(thr, 2))
            n, _ = alarms(pn, thr, thr - 0.05, need, hist)
            fa = n / hours
            rec = float((pp >= thr).mean())
            ok = fa <= MAX_FA_PER_HOUR
            key = (ok, rec if ok else -fa)
            if best is None or key > best[0]:
                best = (key, thr, need, hist, rec, fa)
    _, thr, need, hist, rec, fa = best
    print(f"Ponto de operacao: liga {need} de {hist} com p >= {thr:.2f} (mantem >= {thr-0.05:.2f}); "
          f"recall janela val {rec:.3f}; alarmes falsos val {fa:.1f}/h em {hours*60:.0f} min")
    return {"limiar_on": thr, "limiar_off": round(thr - 0.05, 2), "votos": need, "historico": hist,
            "recall_val": rec, "fa_h_val": fa}


def window_metrics(model, items, rng, level=-50.0):
    if not items:
        return None
    x = np.stack([to_int16_domain(np.clip(place(active_window(as_float(i["audio"]), rng), level), -1, 1))
                  for i in items])
    y = np.array([i["label"] for i in items])
    return x, y


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    for k, v in DEFAULTS.items():
        ap.add_argument("--" + k.replace("_", "-"), default=str(v))
    ap.add_argument("--manifest", default="ml/dataset/voicevote_v61_manifest.csv")
    ap.add_argument("--arch", default="m", choices=("s", "m"))
    ap.add_argument("--out", default="ml/build_v8")
    ap.add_argument("--epochs", type=int, default=70)
    ap.add_argument("--batch", type=int, default=64)
    ap.add_argument("--v7", default="ml/build_v7/v7_int8.tflite", help="modelo V7 para comparar")
    ap.add_argument("--eval-only", action="store_true", help="nao treina: avalia <out>/v8.keras e v8_int8.tflite")
    args = ap.parse_args()

    rng = np.random.default_rng(SEED)
    tf.keras.utils.set_random_seed(SEED)
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()

    crema = load_cremad_items(args, rng)
    emo = load_emouerj(args.emouerj)
    asvp = load_asvp(args.asvp, rng)
    fsd = load_fsd50k(args.fsd50k)
    esc = load_esc50_v8(args.esc50, args.esc50_csv)
    dev = load_device(args.recordings)
    synth = [{"audio": as_int16(s["audio"]), "label": 0, "name": s["name"], "group": "ambiente"}
             for s in V7.synthetic_noises(rng)]

    def by(split, cond):
        return [i for src in (emo, asvp, fsd, esc) for i in src[split] if cond(i)]

    pools = {
        "cremad": crema["train"],
        "asvp_fala": [i for i in asvp["train"] if i["group"] == "fala"],
        "emouerj": emo["train"],
        "voz_risco": by("train", lambda i: i["group"] == "voz" and i["label"] == 1),
        "voz_nao": by("train", lambda i: i["group"] == "voz" and i["label"] == 0),
        "ambiente": by("train", lambda i: i["group"] == "ambiente") + synth,
        "dev_nao": [i for i in dev["train"] if i["label"] == 0],
        "dev_risco": [i for i in dev["train"] if i["label"] == 1],
    }
    if not args.eval_only:
        noise_bank = [{"audio": as_float(i["audio"])} for i in pools["ambiente"] + pools["dev_nao"]]
        aug = Augmenter(noise_bank, rng)
        train = TrainSeq(pools, aug, args.batch, rng, workers=1, use_multiprocessing=False)

    # ---- validacao fixa
    vrng = np.random.default_rng(SEED + 1)
    vaug = Augmenter([{"audio": as_float(i["audio"])} for i in esc["val"] + synth], vrng)
    val_items = crema["val"] + emo["val"] + asvp["val"] + [i for i in fsd["val"] + esc["val"] if i["group"] == "voz"]
    vx, vy = [], []
    for it in val_items:
        a = as_float(it["audio"])
        vx.append(vaug.speech(a if it["name"] == "cremad" else active_window(a, vrng))); vy.append(it["label"])
    for it in [i for i in fsd["val"] + esc["val"] if i["group"] == "ambiente"]:
        vx.append(vaug.nonspeech(vaug.random_window(as_float(it["audio"])))); vy.append(0)
    for it in dev["val"]:
        for w in windows(as_float(it["audio"]), 1.0):
            vx.append(to_int16_domain(w)); vy.append(it["label"])
    vx = np.stack(vx); vy = np.array(vy, np.float32)
    vf = features_v7(tf.constant(vx)).numpy()
    print(f"Validacao: {len(vy)} janelas ({int(vy.sum())} risco)")

    if args.eval_only:
        model = tf.keras.models.load_model(out / "v8.keras")
        tfl = (out / "v8_int8.tflite").read_bytes()
    else:
        model = build_model(args.arch)
        model.compile(optimizer=tf.keras.optimizers.Adam(1e-3), loss="binary_crossentropy",
                      metrics=[tf.keras.metrics.AUC(name="auc"), tf.keras.metrics.BinaryAccuracy(name="acc")])
        print(f"Arquitetura {args.arch}: {model.count_params()} parametros")
        cbs = [tf.keras.callbacks.EarlyStopping(monitor="val_auc", mode="max", patience=12, restore_best_weights=True, verbose=1),
               tf.keras.callbacks.ReduceLROnPlateau(monitor="val_auc", mode="max", patience=4, factor=0.5, min_lr=1e-5, verbose=1),
               tf.keras.callbacks.CSVLogger(str(out / "history.csv"))]
        model.fit(train, validation_data=(vf, vy), epochs=args.epochs, callbacks=cbs, verbose=2)
        model.save(out / "v8.keras")

        # ---- int8
        rep = np.concatenate([vx[np.flatnonzero(vy == 1)[:300]], vx[np.flatnonzero(vy == 0)[:300]]])
        tfl = quantize(model, rep)
        (out / "v8_int8.tflite").write_bytes(tfl)
        del train, aug, noise_bank                 # libera memoria antes da avaliacao
    n_train = {k: len(v) for k, v in pools.items()}
    del pools, vf
    q8 = TFLiteModel(tfl, features_v7)
    print(f"Modelo int8: {len(tfl)} bytes")

    # ---- ponto de operacao (validacao)
    pos_val = vx[vy == 1]
    neg_val_stream = negative_stream(
        [i for i in fsd["val"] + esc["val"] if i["label"] == 0], np.random.default_rng(7), neg_aug)
    neg_val_stream = np.concatenate([neg_val_stream] + [as_float(i["audio"]) for i in dev["val"] if i["label"] == 0])
    op = choose_operating_point(q8, pos_val, neg_val_stream, PERIOD_S)

    # ---- teste
    trng = np.random.default_rng(SEED + 2)
    tests = {
        "CREMA-D (ingles, -50 dBFS)": crema["test"],
        "emoUERJ (portugues, -50 dBFS)": emo["test"],
        "ASVP-ESD fala (-50 dBFS)": [i for i in asvp["test"] if i["group"] == "fala"],
        "grito/choro x risada/fala (FSD50K+ASVP+ESC, -50 dBFS)": [i for i in fsd["test"] + asvp["test"] + esc["test"] if i["group"] == "voz"],
    }
    neg_test = {
        "ESC-50 (ambiente)": negative_stream([i for i in esc["test"] if i["group"] == "ambiente"], np.random.default_rng(11), neg_aug),
        "FSD50K ambiente": negative_stream([i for i in fsd["test"] if i["group"] == "ambiente"], np.random.default_rng(12), neg_aug),
        "FSD50K/ESC risada e conversa": negative_stream([i for i in fsd["test"] + esc["test"] if i["group"] == "voz" and i["label"] == 0], np.random.default_rng(13), neg_aug),
        "Aparelho (gravacoes da placa)": np.concatenate([as_float(i["audio"]) for i in dev["test"] if i["label"] == 0]),
    }
    pos_events = ([i for i in fsd["test"] + asvp["test"] + esc["test"] if i["group"] == "voz" and i["label"] == 1]
                  + [i for i in emo["test"] if i["label"] == 1])
    bgs = [i for i in dev["test"] + dev["val"] if i["label"] == 0]
    scenes = event_scenes(pos_events, bgs, np.random.default_rng(21))
    win_sets = {k: window_metrics(None, v, np.random.default_rng(31)) for k, v in tests.items()}

    candidates = [("V8 int8", q8, PERIOD_S, op["limiar_on"], op["limiar_off"], op["votos"], op["historico"])]
    if args.v7 and Path(args.v7).exists():
        candidates.append(("V7 int8 (atual: 2 s, 0,84, 2 de 3)", TFLiteModel(Path(args.v7), features_v7), 2.0, 0.84, 0.79, 2, 3))
    report = {"criado": time.strftime("%Y-%m-%d %H:%M"), "arquitetura": args.arch,
              "parametros": int(model.count_params()), "tamanho_int8": len(tfl), "periodo_s": PERIOD_S,
              **{k: op[k] for k in ("limiar_on", "limiar_off", "votos", "historico")},
              "validacao": {"recall_janela": op["recall_val"], "alarmes_falsos_h": op["fa_h_val"]},
              "dados_treino": n_train, "resultados": []}
    for name, m, period, on, off, need, hist in candidates:
        r = {"modelo": name, "janelas": {}, "alarmes_falsos_h": {}}
        for k, xy in win_sets.items():
            if xy is None:
                continue
            p = predict(m, xy[0]); y = xy[1]
            ba, tpr, tnr = balanced_acc(y, p, on)
            r["janelas"][k] = {"auc": round(auc(y, p), 3), "recall": round(float(tpr), 3),
                               "especificidade": round(float(tnr), 3), "n": int(len(y))}
        # probabilidades calculadas uma vez; o ponto de operacao e a varredura reaproveitam
        neg_p = {k: (predict(m, windows(s, period)), len(s) / SR / 3600) for k, s in neg_test.items() if len(s) >= WIN}
        scene_p = [predict(m, windows(x, period)) for x, _, _ in scenes]

        def summary(on_, off_, need_, hist_):
            fa = {k: round(alarms(ps, on_, off_, need_, hist_)[0] / h, 1) for k, (ps, h) in neg_p.items()}
            hit = sum(any(t0 - 1.0 <= st * period + 1.0 <= t1 + 2.0 for st in alarms(ps, on_, off_, need_, hist_)[1])
                      for ps, (_, t0, t1) in zip(scene_p, scenes))
            return fa, round(hit / max(len(scenes), 1), 3)

        fa, ev = summary(on, off, need, hist)
        r["alarmes_falsos_h"] = {k: {"por_hora": v, "minutos": round(neg_p[k][1] * 60, 1)} for k, v in fa.items()}
        r["eventos_detectados"] = {"taxa": ev, "n_eventos": len(scenes)}
        # varredura: mostra a troca entre deteccao de eventos e alarmes falsos
        r["varredura"] = []
        for need_, hist_ in ((need, hist),) + tuple(x for x in RULES if x != (need, hist)):
            for thr in (0.5, 0.6, 0.7, 0.8, 0.85, 0.9):
                fa_, ev_ = summary(thr, thr - 0.05, need_, hist_)
                r["varredura"].append({"regra": f"{need_} de {hist_}", "limiar": thr, "eventos": ev_, "alarmes_falsos_h": fa_})
        report["resultados"].append(r)
    (out / "v8_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(json.dumps(report, indent=2, ensure_ascii=False))
    print(f"Tempo total {(time.time() - t0) / 60:.1f} min")


if __name__ == "__main__":
    main()
