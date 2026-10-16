#!/usr/bin/env python3
"""
train_v7.py - IA de audio V7 (risco vs nao-risco) para o EnvSens.

O que muda em relacao a V6.1 (diagnostico em claude/ia-audio-testes.md):

  1. Normalizacao de ganho: o log-mel de cada janela de 1 s tem a MEDIA GLOBAL
     subtraida (um unico escalar por janela). Na V6.1 o modelo via o volume
     absoluto: o CREMA-D e gravado ~30 dB mais alto que o ICS-43434 entrega
     (fala a 1 m ~ -55 dBFS), entao tudo no aparelho parecia "fala baixa" e o
     que mais mexia na saida era o volume (tapas -> 0,78). O firmware faz a
     mesma subtracao (TINYML_FEATURE_MEAN_NORM em tinyml_runtime.cpp).
  2. Negativos que nao sao fala: ESC-50 (2000 sons do dia a dia, sem
     "crying_baby"), ruido sintetico (branco/rosa/marrom/zumbido de rede) e as
     gravacoes do proprio aparelho (tools/record.py). A V6.1 so viu fala.
  3. Aumento de dados forte: nivel -65..-15 dBFS, mistura com ruido real a
     SNR 0-25 dB, reverberacao sintetica, equalizacao aleatoria e
     quantizacao para int16 igual ao firmware.
  4. Gravacoes do aparelho divididas no tempo (inicio = treino, meio =
     validacao, fim = teste, com folga entre as partes): com poucos arquivos
     e o jeito de nao vazar janelas vizinhas entre treino e teste.
  5. Avaliacao por alarmes falsos por hora com a mesma logica de votos do
     firmware (janela de 1 s a cada 2 s, 2 de 3 votos, histerese).

Uso:
  python3 ml/train_v7.py \
      --cremad /caminho/CREMA-D/AudioWAV \
      --esc50 /caminho/ESC-50/audio --esc50-csv /caminho/ESC-50/meta/esc50.csv \
      --recordings dados/recordings \
      --baseline ml/build_v7/v61.tflite \
      --export

Rotulo das gravacoes do aparelho: pela coluna "conteudo" de dados/recordings/index.csv
(palavras como grito, choro, briga, raiva, socorro -> risco; o resto ->
nao-risco). Para forcar, crie uma coluna "classe" com risco / nao_risco /
ignorar.
"""
import argparse
import csv
import json
import math
import os
import re
import sys
import time
import unicodedata
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import resample_poly, fftconvolve, lfilter

os.environ.setdefault("TF_CPP_MIN_LOG_LEVEL", "2")
import tensorflow as tf  # noqa: E402

# ---------------------------------------------------------------- constantes
# Iguais ao firmware (components/tinyml_runtime/tinyml_runtime.cpp)
SR = 16000
WIN = 16000
FRAME_LENGTH = 480
FRAME_STEP = 320
FFT_LENGTH = 512
N_MELS = 32
N_FRAMES = 1 + (WIN - FRAME_LENGTH) // FRAME_STEP     # 49
LOWER_HZ = 80.0
UPPER_HZ = 7600.0
LOG_FLOOR = 1e-6
# Logica de decisao do firmware
INFER_PERIOD_S = 2.0
HISTORY = 3
ON_VOTES = 2
KEEP_VOTES = 2

SEED = 42
RISK_WORDS = ("grit", "chor", "brig", "raiva", "socorro", "medo", "discuss",
              "xing", "berr", "agress", "panic", "desespero", "risco")
ESC50_EXCLUDE = {"crying_baby"}          # choro de bebe: nem risco nem nao-risco

MEL = tf.signal.linear_to_mel_weight_matrix(
    num_mel_bins=N_MELS, num_spectrogram_bins=FFT_LENGTH // 2 + 1,
    sample_rate=SR, lower_edge_hertz=LOWER_HZ, upper_edge_hertz=UPPER_HZ)


# ---------------------------------------------------------------- utilidades
def read_wav(path):
    """Le WAV como float32 em [-1, 1], mono, 16 kHz."""
    sr, x = wavfile.read(str(path))
    if x.ndim > 1:
        x = x.mean(axis=1)
    if x.dtype == np.int16:
        x = x.astype(np.float32) / 32768.0
    elif x.dtype == np.int32:
        x = x.astype(np.float32) / 2147483648.0
    elif x.dtype == np.uint8:
        x = (x.astype(np.float32) - 128.0) / 128.0
    else:
        x = x.astype(np.float32)
    if sr != SR:
        g = math.gcd(sr, SR)
        x = resample_poly(x, SR // g, sr // g).astype(np.float32)
    return x


def rms_db(x):
    r = float(np.sqrt(np.mean(np.square(x, dtype=np.float64)) + 1e-20))
    return 20.0 * math.log10(r + 1e-12)


def slug(text):
    t = unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode()
    return re.sub(r"[^a-z0-9]+", "_", t.lower()).strip("_")


def logmel_raw(audio_batch):
    """audio [B, 16000] float -> log-mel [B, 49, 32] (igual a V6.1)."""
    stft = tf.signal.stft(audio_batch, frame_length=FRAME_LENGTH,
                          frame_step=FRAME_STEP, fft_length=FFT_LENGTH,
                          window_fn=tf.signal.hann_window, pad_end=False)
    power = tf.square(tf.abs(stft))
    return tf.math.log(tf.matmul(power, MEL) + LOG_FLOOR)


def features_v7(audio_batch):
    """Log-mel menos a media global da janela -> [B, 49, 32, 1]."""
    lm = logmel_raw(audio_batch)
    lm = lm - tf.reduce_mean(lm, axis=[1, 2], keepdims=True)
    return lm[..., None]


def features_v61(audio_batch):
    return logmel_raw(audio_batch)[..., None]


def to_int16_domain(x):
    """Quantiza como o firmware entrega (int16)."""
    return np.clip(np.round(x * 32768.0), -32768, 32767).astype(np.float32) / 32768.0


# ---------------------------------------------------------------- dados
def load_cremad(manifest, cremad_dir, rng):
    """Segmentos de 1 s do manifest da V6.1, com divisao por locutor 70/15/15."""
    rows = list(csv.DictReader(open(manifest, newline="", encoding="utf-8")))
    speakers = sorted({r["speaker"] for r in rows})
    perm = np.random.default_rng(SEED).permutation(speakers)
    n_tr = int(round(0.70 * len(perm)))
    n_va = int(round(0.15 * len(perm)))
    split_of = {s: "train" for s in perm[:n_tr]}
    split_of.update({s: "val" for s in perm[n_tr:n_tr + n_va]})
    split_of.update({s: "test" for s in perm[n_tr + n_va:]})

    cache = {}
    out = {k: {"x": [], "y": [], "orig": []} for k in ("train", "val", "test")}
    missing = 0
    for r in rows:
        src = r["source_file"]
        if src not in cache:
            p = Path(cremad_dir) / src
            if not p.exists() or p.stat().st_size < 100:
                cache[src] = None
            else:
                try:
                    cache[src] = read_wav(p)
                except Exception:
                    cache[src] = None
        a = cache[src]
        if a is None:
            missing += 1
            continue
        s = int(r["start_sample"])
        seg = a[s:s + WIN]
        if len(seg) < WIN:
            seg = np.pad(seg, (0, WIN - len(seg)))
        sp = split_of[r["speaker"]]
        out[sp]["x"].append(seg.astype(np.float32))
        out[sp]["y"].append(1 if r["target_class"] == "risk" else 0)
        out[sp]["orig"].append(r["original_id"])
    for k in out:
        out[k]["x"] = np.stack(out[k]["x"]) if out[k]["x"] else np.zeros((0, WIN), np.float32)
        out[k]["y"] = np.array(out[k]["y"], np.int32)
    print(f"CREMA-D: {sum(len(out[k]['y']) for k in out)} segmentos "
          f"(faltando {missing}); " + ", ".join(
              f"{k} {len(out[k]['y'])} ({out[k]['y'].mean()*100:.0f}% risco)" for k in out))
    return out


def load_esc50(audio_dir, meta_csv):
    """Clipes de 5 s; folds 1-3 treino, 4 validacao, 5 teste."""
    out = {"train": [], "val": [], "test": []}
    if not audio_dir:
        return out
    n = 0
    for r in csv.DictReader(open(meta_csv, newline="", encoding="utf-8")):
        if r["category"] in ESC50_EXCLUDE:
            continue
        p = Path(audio_dir) / r["filename"]
        if not p.exists() or p.stat().st_size < 100:
            continue
        try:
            a = read_wav(p)
        except Exception:
            continue
        fold = int(r["fold"])
        sp = "train" if fold <= 3 else ("val" if fold == 4 else "test")
        out[sp].append({"audio": a, "name": f"esc50/{r['category']}"})
        n += 1
    print(f"ESC-50: {n} clipes; " + ", ".join(f"{k} {len(v)}" for k, v in out.items()))
    return out


def classify_recording(row):
    forced = (row.get("classe") or "").strip().lower()
    if forced:
        if forced.startswith("ign"):
            return None
        return 1 if forced.startswith("risc") or forced in ("1", "risk") else 0
    text = slug(row.get("conteudo", ""))
    return 1 if any(w in text for w in RISK_WORDS) else 0


def conceal_gaps(a, chunk=512):
    """record.py preenche blocos perdidos/CRC com 512 zeros alinhados. Zero
    digital exato nao acontece com o ICS-43434 ligado (piso ~ -67 dBFS), entao
    cada bloco todo zerado e trocado pelo bloco anterior (ou o seguinte). Assim
    a IA nao aprende 'buraco de 32 ms = nao-risco'."""
    a = a.copy()
    n = len(a) // chunk
    blocks = a[:n * chunk].reshape(n, chunk)
    zero = ~blocks.any(axis=1)
    for i in np.flatnonzero(zero):
        j = i - 1
        while j >= 0 and zero[j]:
            j -= 1
        if j < 0:
            j = i + 1
            while j < n and zero[j]:
                j += 1
        if 0 <= j < n:
            blocks[i] = blocks[j]
    return a


def load_recordings(rec_dir):
    """Gravacoes do aparelho, cortadas no tempo: 0-70% treino, 75-85% val, 90-100% teste."""
    out = {"train": [], "val": [], "test": []}
    if not rec_dir:
        return out
    idx = Path(rec_dir) / "index.csv"
    if not idx.exists():
        print(f"AVISO: {idx} nao existe; seguindo sem gravacoes do aparelho")
        return out
    total = {0: 0.0, 1: 0.0}
    for r in csv.DictReader(open(idx, newline="", encoding="utf-8")):
        label = classify_recording(r)
        p = Path(rec_dir) / r["arquivo"]
        if label is None or not p.exists():
            continue
        a = conceal_gaps(read_wav(p))
        if len(a) < 4 * SR:
            continue
        n = len(a)
        cuts = {"train": (0.00, 0.70), "val": (0.75, 0.85), "test": (0.90, 1.00)}
        for sp, (lo, hi) in cuts.items():
            part = a[int(lo * n):int(hi * n)]
            if len(part) >= WIN:
                out[sp].append({"audio": part, "label": label,
                                "name": f"aparelho/{slug(r['conteudo'])}",
                                "file": r["arquivo"]})
        total[label] += n / SR
        print(f"  {r['arquivo']:40s} {'RISCO' if label else 'nao-risco':9s} "
              f"{n/SR/60:5.1f} min  '{r['conteudo']}'")
    print(f"Aparelho: {total[0]/60:.1f} min nao-risco, {total[1]/60:.1f} min risco")
    return out


def synthetic_noises(rng, n=60, seconds=10):
    """Ruidos sinteticos: branco, rosa, marrom, zumbido 60 Hz com harmonicos, ventilador."""
    out = []
    L = seconds * SR
    for i in range(n):
        kind = i % 5
        w = rng.standard_normal(L).astype(np.float32)
        if kind == 0:
            a = w
        elif kind == 1:      # rosa (filtro de Voss aproximado)
            b = [0.049922035, -0.095993537, 0.050612699, -0.004408786]
            aa = [1, -2.494956002, 2.017265875, -0.522189400]
            a = lfilter(b, aa, w)
        elif kind == 2:      # marrom
            a = np.cumsum(w)
            a = a - np.convolve(a, np.ones(2001) / 2001, mode="same")
        elif kind == 3:      # zumbido de rede + harmonicos + um pouco de ruido
            t = np.arange(L) / SR
            f0 = rng.choice([50.0, 60.0])
            a = sum(rng.uniform(0.2, 1.0) / k * np.sin(2 * np.pi * f0 * k * t + rng.uniform(0, 6.3))
                    for k in range(1, 8)) + 0.05 * w
        else:                # "ventilador": ruido passa-baixa com modulacao de pas
            t = np.arange(L) / SR
            lp = lfilter([1.0], [1.0, -rng.uniform(0.85, 0.98)], w)
            a = lp * (1.0 + 0.2 * np.sin(2 * np.pi * rng.uniform(15, 40) * t))
        a = np.asarray(a, np.float32)
        a /= (np.sqrt(np.mean(a ** 2)) + 1e-9)
        out.append({"audio": a * 0.05, "name": f"sintetico/{['branco','rosa','marrom','zumbido','ventilador'][kind]}"})
    return out


# ---------------------------------------------------------------- aumento
class Augmenter:
    def __init__(self, noise_bank, rng):
        self.noise = noise_bank
        self.rng = rng

    def random_window(self, a):
        if len(a) <= WIN:
            return np.pad(a, (0, WIN - len(a)))
        s = self.rng.integers(0, len(a) - WIN + 1)
        return a[s:s + WIN]

    def noise_window(self):
        return self.random_window(self.noise[self.rng.integers(len(self.noise))]["audio"])

    def set_level(self, x, lo, hi):
        target = self.rng.uniform(lo, hi)
        return x * (10 ** ((target - rms_db(x)) / 20.0))

    def eq(self, x):
        """Inclinacao espectral aleatoria (resposta do microfone/caixa)."""
        a = self.rng.uniform(-0.6, 0.6)
        return lfilter([1.0, -a], [1.0], x).astype(np.float32)

    def reverb(self, x):
        rt60 = self.rng.uniform(0.15, 0.7)
        n = int(rt60 * SR)
        t = np.arange(n) / SR
        rir = self.rng.standard_normal(n) * np.exp(-6.9 * t / rt60)
        rir[0] = 1.0 / self.rng.uniform(0.3, 1.0)
        rir /= np.sqrt(np.sum(rir ** 2))
        return fftconvolve(x, rir)[:WIN].astype(np.float32)

    def shift(self, x, m=1280):
        k = int(self.rng.integers(-m, m + 1))
        if k > 0:
            return np.concatenate([np.zeros(k, np.float32), x[:-k]])
        if k < 0:
            return np.concatenate([x[-k:], np.zeros(-k, np.float32)])
        return x

    def speech(self, x):
        x = self.shift(x)
        if self.rng.random() < 0.5:
            x = self.eq(x)
        if self.rng.random() < 0.3:
            x = self.reverb(x)
        x = self.set_level(x, -60.0, -15.0)
        if self.rng.random() < 0.65 and self.noise:
            n = self.noise_window()
            snr = self.rng.uniform(0.0, 25.0)
            n = n * (10 ** ((rms_db(x) - snr - rms_db(n)) / 20.0))
            x = x + n
        return to_int16_domain(np.clip(x, -1, 1))

    def device(self, x):
        """Gravacao do aparelho: ja esta no dominio certo; varia pouco o ganho."""
        x = self.shift(x, 3200) * (10 ** (self.rng.uniform(-6, 6) / 20.0))
        if self.rng.random() < 0.3 and self.noise:
            n = self.noise_window()
            n = n * (10 ** ((rms_db(x) - self.rng.uniform(5, 25) - rms_db(n)) / 20.0))
            x = x + n
        return to_int16_domain(np.clip(x, -1, 1))

    def nonspeech(self, x):
        if self.rng.random() < 0.3:
            x = self.eq(x)
        if self.rng.random() < 0.2:
            x = self.reverb(x)
        x = self.set_level(x, -75.0, -15.0)
        if self.rng.random() < 0.4:
            n = self.noise_window()
            n = n * (10 ** ((rms_db(x) - self.rng.uniform(0, 20) - rms_db(n)) / 20.0))
            x = x + n
        return to_int16_domain(np.clip(x, -1, 1))


def spec_augment(f, rng):
    f = f.copy()
    for i in range(f.shape[0]):
        if rng.random() < 0.5:
            fill = f[i].mean()
            w = rng.integers(0, 6)
            s = rng.integers(0, N_FRAMES - w + 1)
            f[i, s:s + w] = fill
            w = rng.integers(0, 4)
            s = rng.integers(0, N_MELS - w + 1)
            f[i, :, s:s + w] = fill
    return f


class TrainSeq(tf.keras.utils.PyDataset):
    """Gera cada epoca na hora: fala do CREMA-D + nao-fala + aparelho."""

    def __init__(self, cremad, nonspeech, device, aug, batch, rng, nonspeech_frac=0.35,
                 device_frac=0.25, **kw):
        super().__init__(**kw)
        self.c, self.ns, self.dev, self.aug, self.batch, self.rng = cremad, nonspeech, device, aug, batch, rng
        n_c = len(cremad["y"])
        self.n_ns = int(n_c * nonspeech_frac)
        dev_neg = [d for d in device if d["label"] == 0]
        dev_pos = [d for d in device if d["label"] == 1]
        self.dev_neg, self.dev_pos = dev_neg, dev_pos
        self.n_dneg = int(n_c * device_frac) if dev_neg else 0
        self.n_dpos = int(n_c * 0.10) if dev_pos else 0
        self.total = n_c + self.n_ns + self.n_dneg + self.n_dpos
        n_pos = int(cremad["y"].sum()) + self.n_dpos
        # classes equilibradas: assim p=0,5 fica perto do ponto de decisao
        self.pos_w = (self.total - n_pos) / max(n_pos, 1)
        self.on_epoch_end()

    def on_epoch_end(self):
        n_c = len(self.c["y"])
        plan = [("c", i) for i in range(n_c)]
        plan += [("ns", None)] * self.n_ns
        plan += [("dn", None)] * self.n_dneg
        plan += [("dp", None)] * self.n_dpos
        self.rng.shuffle(plan)
        self.plan = plan

    def __len__(self):
        return math.ceil(self.total / self.batch)

    def pick(self, items):
        it = items[self.rng.integers(len(items))]
        return self.aug.random_window(it["audio"])

    def __getitem__(self, b):
        xs, ys, ws = [], [], []
        for kind, i in self.plan[b * self.batch:(b + 1) * self.batch]:
            if kind == "c":
                xs.append(self.aug.speech(self.c["x"][i])); ys.append(self.c["y"][i])
                ws.append(self.pos_w if self.c["y"][i] else 1.0)
            elif kind == "ns":
                xs.append(self.aug.nonspeech(self.pick(self.ns))); ys.append(0); ws.append(1.0)
            elif kind == "dn":
                xs.append(self.aug.device(self.pick(self.dev_neg))); ys.append(0); ws.append(1.5)
            else:
                xs.append(self.aug.device(self.pick(self.dev_pos))); ys.append(1); ws.append(1.5 * self.pos_w)
        f = features_v7(tf.constant(np.stack(xs))).numpy()
        f = spec_augment(f, self.rng)
        return f, np.array(ys, np.float32), np.array(ws, np.float32)


# ---------------------------------------------------------------- modelo
def build_model():
    """Mesma DS-CNN da V6.1 (3,9 mil parametros, ~17 KB int8)."""
    L = tf.keras.layers
    inp = tf.keras.Input(shape=(N_FRAMES, N_MELS, 1), name="logmel")
    x = L.Conv2D(16, 3, padding="same", use_bias=False)(inp)
    x = L.ReLU()(L.BatchNormalization()(x))
    for filters, stride in ((24, 2), (32, 2), (48, 1)):
        x = L.DepthwiseConv2D(3, strides=stride, padding="same", use_bias=False)(x)
        x = L.ReLU()(L.BatchNormalization()(x))
        x = L.Conv2D(filters, 1, use_bias=False)(x)
        x = L.ReLU()(L.BatchNormalization()(x))
    x = L.GlobalAveragePooling2D()(x)
    x = L.Dropout(0.2)(x)
    out = L.Dense(1, activation="sigmoid", name="risk_probability")(x)
    return tf.keras.Model(inp, out)


# ---------------------------------------------------------------- avaliacao
class TFLiteModel:
    def __init__(self, path_or_bytes, feat_fn):
        kw = {"model_content": path_or_bytes} if isinstance(path_or_bytes, bytes) else {"model_path": str(path_or_bytes)}
        self.it = tf.lite.Interpreter(**kw)
        self.it.allocate_tensors()
        self.inp = self.it.get_input_details()[0]
        self.out = self.it.get_output_details()[0]
        self.feat = feat_fn

    def predict(self, audio):
        f = self.feat(tf.constant(audio)).numpy()
        s, z = self.inp["quantization"]
        so, zo = self.out["quantization"]
        res = []
        for i in range(len(f)):
            q = np.clip(np.round(f[i:i + 1] / s) + z, -128, 127).astype(np.int8)
            self.it.set_tensor(self.inp["index"], q)
            self.it.invoke()
            res.append((self.it.get_tensor(self.out["index"]).astype(np.float32).ravel()[0] - zo) * so)
        return np.array(res)


class KerasModel:
    def __init__(self, m):
        self.m = m

    def predict(self, audio):
        return self.m.predict(features_v7(tf.constant(audio)), verbose=0, batch_size=256).ravel()


def stream_windows(a):
    """Janelas de 1 s a cada 2 s, como o firmware."""
    step = int(INFER_PERIOD_S * SR)
    idx = range(0, max(len(a) - WIN, 0) + 1, step)
    return np.stack([a[i:i + WIN] for i in idx]) if len(a) >= WIN else np.zeros((0, WIN), np.float32)


def firmware_alarms(probs, on, off):
    """Conta quantas vezes o firmware confirmaria risco (2 de 3 votos, histerese)."""
    hist, active, alarms, active_n = [], False, 0, 0
    for p in probs:
        hist = (hist + [p])[-HISTORY:]
        thr = off if active else on
        votes = sum(h >= thr for h in hist)
        if not active and len(hist) >= ON_VOTES and votes >= ON_VOTES:
            active, alarms = True, alarms + 1
        elif active and len(hist) == HISTORY and votes < KEEP_VOTES:
            active = False
        active_n += active
    return alarms, active_n


def balanced_acc(y, p, thr):
    pred = p >= thr
    tpr = (pred & (y == 1)).sum() / max((y == 1).sum(), 1)
    tnr = (~pred & (y == 0)).sum() / max((y == 0).sum(), 1)
    return 0.5 * (tpr + tnr), tpr, tnr


def auc(y, p):
    order = np.argsort(p)
    ranks = np.empty(len(p)); ranks[order] = np.arange(1, len(p) + 1)
    npos, nneg = (y == 1).sum(), (y == 0).sum()
    if npos == 0 or nneg == 0:
        return float("nan")
    return float((ranks[y == 1].sum() - npos * (npos + 1) / 2) / (npos * nneg))


def evaluate(name, model, crema, streams, on, off, level_db=None):
    """crema: dict x/y; streams: lista de {audio, name, label}."""
    r = {"modelo": name}
    x = crema["x"]
    if level_db is not None:   # CREMA-D no nivel do aparelho (fala ~ -50 dBFS)
        x = np.stack([to_int16_domain(s * 10 ** ((level_db - rms_db(s)) / 20)) for s in x])
    p = model.predict(x)
    ba, tpr, tnr = balanced_acc(crema["y"], p, on)
    r.update({"cremad_auc": auc(crema["y"], p), "cremad_bal_acc": ba,
              "cremad_recall_risco": tpr, "cremad_especificidade": tnr})
    groups = {}
    for s in streams:
        w = stream_windows(s["audio"])
        if len(w) == 0:
            continue
        ps = model.predict(w)
        alarms, act = firmware_alarms(ps, on, off)
        g = groups.setdefault(s["name"].split("/")[0] + ("/risco" if s.get("label") else ""),
                              {"horas": 0.0, "alarmes": 0, "janelas": 0, "acima": 0, "p": []})
        g["horas"] += len(s["audio"]) / SR / 3600
        g["alarmes"] += alarms
        g["janelas"] += len(ps)
        g["acima"] += int((ps >= on).sum())
        g["p"].extend(ps.tolist())
    r["fluxos"] = {}
    for k, g in groups.items():
        r["fluxos"][k] = {
            "minutos": round(g["horas"] * 60, 1),
            "alarmes": g["alarmes"],
            "alarmes_por_hora": round(g["alarmes"] / g["horas"], 1) if g["horas"] else None,
            "janelas_acima_limiar_%": round(100 * g["acima"] / max(g["janelas"], 1), 1),
            "p_media": round(float(np.mean(g["p"])), 3),
            "p95": round(float(np.percentile(g["p"], 95)), 3),
        }
    return r


def choose_threshold(model, crema_val, neg_val_windows):
    p = model.predict(crema_val["x"])
    pn = model.predict(neg_val_windows) if len(neg_val_windows) else np.zeros(0)
    best = None
    for thr in np.arange(0.10, 0.91, 0.01):
        ba, tpr, tnr = balanced_acc(crema_val["y"], p, thr)
        fa = float((pn >= thr).mean()) if len(pn) else 0.0
        score = ba - 2.0 * max(0.0, fa - 0.02)      # penaliza >2% de janelas nao-fala acima
        if best is None or score > best[0]:
            best = (score, float(round(thr, 2)), ba, fa)
    print(f"Limiar escolhido {best[1]:.2f}: bal.acc val {best[2]:.3f}, "
          f"nao-fala/aparelho acima do limiar {best[3]*100:.1f}%")
    return best[1]


# ---------------------------------------------------------------- export
def quantize(model, rep_audio):
    def rep():
        f = features_v7(tf.constant(rep_audio)).numpy()
        for i in range(len(f)):
            yield [f[i:i + 1].astype(np.float32)]
    conv = tf.lite.TFLiteConverter.from_keras_model(model)
    conv.optimizations = [tf.lite.Optimize.DEFAULT]
    conv.representative_dataset = rep
    conv.target_spec.supported_ops = [tf.lite.OpsSet.TFLITE_BUILTINS_INT8]
    conv.inference_input_type = tf.int8
    conv.inference_output_type = tf.int8
    return conv.convert()


def write_cc(tfl, path):
    lines = ['#include "model_data.h"', "",
             "/* IA de audio V7 (ver ml/train_v7.py). Entrada: log-mel 49x32 menos a media global. */",
             "alignas(16) const unsigned char g_model[] = {"]
    for i in range(0, len(tfl), 12):
        lines.append("    " + ", ".join(f"0x{b:02x}" for b in tfl[i:i + 12]) + ",")
    lines += ["};", "", f"const unsigned int g_model_len = {len(tfl)};", ""]
    Path(path).write_text("\n".join(lines))


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cremad", required=True, help="pasta AudioWAV do CREMA-D")
    ap.add_argument("--manifest", default="ml/dataset/voicevote_v61_manifest.csv")
    ap.add_argument("--esc50", default=None, help="pasta audio/ do ESC-50")
    ap.add_argument("--esc50-csv", default=None)
    ap.add_argument("--recordings", default=None, help="pasta dados/recordings/ do tools/record.py")
    ap.add_argument("--baseline", default=None, help="modelo V6.1 .tflite para comparar")
    ap.add_argument("--out", default="ml/build_v7")
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--batch", type=int, default=64)
    ap.add_argument("--export", action="store_true",
                    help="escreve components/tinyml_model/model_data.cc")
    args = ap.parse_args()

    rng = np.random.default_rng(SEED)
    tf.keras.utils.set_random_seed(SEED)
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()

    crema = load_cremad(args.manifest, args.cremad, rng)
    esc = load_esc50(args.esc50, args.esc50_csv)
    dev = load_recordings(args.recordings)
    synth = synthetic_noises(rng)

    noise_bank_train = esc["train"] + synth + [d for d in dev["train"] if d["label"] == 0]
    nonspeech_train = esc["train"] + synth
    aug = Augmenter(noise_bank_train, rng)

    # validacao fixa (aumentada uma vez, semente fixa) para EarlyStopping
    vrng = np.random.default_rng(SEED + 1)
    vaug = Augmenter(esc["val"] + synth, vrng)
    vx = [vaug.speech(s) for s in crema["val"]["x"]]
    vy = list(crema["val"]["y"])
    for it in esc["val"]:
        for w in stream_windows(it["audio"]):
            vx.append(vaug.nonspeech(w)); vy.append(0)
    for it in dev["val"]:
        for w in stream_windows(it["audio"]):
            vx.append(to_int16_domain(w)); vy.append(it["label"])
    vf = features_v7(tf.constant(np.stack(vx))).numpy()
    vy = np.array(vy, np.float32)

    train = TrainSeq(crema["train"], nonspeech_train, dev["train"], aug, args.batch, rng,
                     workers=1, use_multiprocessing=False)
    print(f"Treino: {train.total} exemplos/epoca ({len(train)} lotes); validacao {len(vy)}")

    model = build_model()
    model.compile(optimizer=tf.keras.optimizers.Adam(1e-3), loss="binary_crossentropy",
                  metrics=[tf.keras.metrics.AUC(name="auc"), tf.keras.metrics.BinaryAccuracy(name="acc")])
    model.summary(print_fn=lambda s: None)
    print(f"Parametros: {model.count_params()}")
    cbs = [tf.keras.callbacks.EarlyStopping(monitor="val_auc", mode="max", patience=12, restore_best_weights=True, verbose=1),
           tf.keras.callbacks.ReduceLROnPlateau(monitor="val_auc", mode="max", patience=4, factor=0.5, min_lr=1e-5, verbose=1),
           tf.keras.callbacks.CSVLogger(str(out / "history.csv"))]
    model.fit(train, validation_data=(vf, vy), epochs=args.epochs, callbacks=cbs, verbose=2)
    model.save(out / "v7.keras")

    # limiar
    neg_val = []
    for it in esc["val"]:
        neg_val += [vaug.nonspeech(w) for w in stream_windows(it["audio"])]
    for it in dev["val"]:
        if it["label"] == 0:
            neg_val += [to_int16_domain(w) for w in stream_windows(it["audio"])]
    neg_val = np.stack(neg_val) if neg_val else np.zeros((0, WIN), np.float32)
    thr_on = choose_threshold(KerasModel(model), {"x": np.stack(vx[:len(crema['val']['y'])]),
                                                  "y": crema["val"]["y"]}, neg_val)
    thr_off = round(max(0.05, thr_on - 0.05), 2)

    # int8
    rep = np.concatenate([np.stack(vx[:400]), neg_val[:200]]) if len(neg_val) else np.stack(vx[:600])
    tfl = quantize(model, rep)
    (out / "v7_int8.tflite").write_bytes(tfl)
    q7 = TFLiteModel(tfl, features_v7)
    print(f"Modelo int8: {len(tfl)} bytes")

    # teste
    test_streams = esc["test"] + dev["test"]
    report = {"criado": time.strftime("%Y-%m-%d %H:%M"), "limiar_on": thr_on, "limiar_off": thr_off,
              "votos": f"{ON_VOTES} de {HISTORY}", "periodo_s": INFER_PERIOD_S,
              "tamanho_int8": len(tfl), "parametros": int(model.count_params()),
              "dados": {"cremad_treino": int(len(crema["train"]["y"])),
                        "esc50_clipes_treino": len(esc["train"]),
                        "aparelho_min_treino": round(sum(len(d["audio"]) for d in dev["train"]) / SR / 60, 1),
                        "aparelho_arquivos": sorted({d["file"] for d in dev["train"]})},
              "resultados": []}
    report["resultados"].append(evaluate("V7 int8", q7, crema["test"], test_streams, thr_on, thr_off))
    report["resultados"].append(evaluate("V7 int8 (CREMA-D a -50 dBFS)", q7, crema["test"], [], thr_on, thr_off, level_db=-50))
    if args.baseline and Path(args.baseline).exists():
        b = TFLiteModel(Path(args.baseline), features_v61)
        report["resultados"].append(evaluate("V6.1 int8 (0,55/0,50)", b, crema["test"], test_streams, 0.55, 0.50))
        report["resultados"].append(evaluate("V6.1 int8 (CREMA-D a -50 dBFS)", b, crema["test"], [], 0.55, 0.50, level_db=-50))

    (out / "v7_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False))
    print(json.dumps(report, indent=2, ensure_ascii=False))

    if args.export:
        write_cc(tfl, "components/tinyml_model/model_data.cc")
        meta = {"versao": "V7", "entrada": "log-mel 49x32 (480/320/512, 80-7600 Hz, ln(x+1e-6)) menos a media global da janela",
                "firmware": "TINYML_FEATURE_MEAN_NORM=1", "limiar_on": thr_on, "limiar_off": thr_off,
                "tamanho_int8": len(tfl)}
        Path("components/tinyml_model/MODEL_V7_METADATA.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False))
        print(f"Exportado para components/tinyml_model/model_data.cc (limiares {thr_on}/{thr_off})")
    print(f"Tempo total {(time.time()-t0)/60:.1f} min")


if __name__ == "__main__":
    main()
