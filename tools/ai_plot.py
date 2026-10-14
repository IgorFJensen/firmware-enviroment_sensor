#!/usr/bin/env python3
"""
ai_plot.py - grafico da IA de audio do EnvSens a partir do serial.

O firmware imprime uma linha por inferencia (AUDIO_ML_SERIAL_PLOT=1):
    AI,uptime_ms,n,prob,media,votos,historico,risco,limiar,mic_db,infer_ms,feature_ms,invoke_ms

Uso:
  # ao vivo, direto da porta (feche o idf.py monitor antes)
  python3 tools/ai_plot.py --port /dev/ttyACM0

  # de um log salvo, gera PNG
  python3 tools/ai_plot.py --file log.txt --png ia.png

  # de um CSV gravado pelo modo ao vivo
  python3 tools/ai_plot.py --file docs/testes-ia/ai_20261013_184636.csv --png ia.png

O eixo de tempo e continuo: se o ESP reiniciar, o grafico NAO volta para o
zero; aparece uma linha vertical cinza "reinicio" e o contador no titulo.

Dependencias: pip install pyserial matplotlib
"""
import argparse
import csv
import math
import os
import re
import sys
import time
from datetime import datetime

FIELDS = ["t_s", "uptime_ms", "n", "prob", "media", "votos", "historico",
          "risco", "limiar", "mic_db", "infer_ms", "feature_ms", "invoke_ms"]
ANSI = re.compile(r"\x1b\[[0-9;]*m")
LINE = re.compile(r"AI,(-?\d+),(\d+),([-\d.]+),([-\d.]+),(\d+),(\d+),([01]),"
                  r"([-\d.]+),([-\d.]+),([-\d.]+)(?:,([-\d.]+),([-\d.]+))?")
NAN = float("nan")
THR_ON, THR_OFF = 0.415, 0.400


def parse(line):
    """Aceita a linha do serial ('AI,...') ou uma linha do CSV gravado."""
    clean = ANSI.sub("", line).strip()
    m = LINE.search(clean)
    if not m and clean[:1].isdigit() and len(clean.split(",")) in (10, 12):
        m = LINE.search("AI," + clean)      # CSV da versao anterior do script
    if m:
        g = m.groups()
        return {
            "uptime_ms": int(g[0]), "n": int(g[1]), "prob": float(g[2]),
            "media": float(g[3]), "votos": int(g[4]), "historico": int(g[5]),
            "risco": int(g[6]), "limiar": float(g[7]), "mic_db": float(g[8]),
            "infer_ms": float(g[9]),
            "feature_ms": float(g[10]) if g[10] else NAN,
            "invoke_ms": float(g[11]) if g[11] else NAN,
        }
    parts = clean.split(",")
    if len(parts) == len(FIELDS) and parts[0] != "t_s":
        try:
            r = dict(zip(FIELDS, parts))
            for k in FIELDS:
                r[k] = float(r[k])
            for k in ("uptime_ms", "n", "votos", "historico", "risco"):
                r[k] = int(r[k])
            return r
        except ValueError:
            return None
    return None


class Timeline:
    """Monta um eixo de tempo continuo e detecta reinicios do ESP."""

    def __init__(self, use_host_clock):
        self.host = use_host_clock
        self.t_start = time.time()
        self.rows = []
        self.reboots = []          # tempos (s) em que o ESP reiniciou

    def add(self, r):
        prev = self.rows[-1] if self.rows else None
        rebooted = prev is not None and (r["uptime_ms"] < prev["uptime_ms"] or r["n"] < prev["n"])
        if "t_s" in r and not self.host:
            pass                                   # veio do CSV, ja tem tempo
        elif self.host:
            r["t_s"] = time.time() - self.t_start
        elif prev is None:
            r["t_s"] = 0.0
        elif rebooted:
            r["t_s"] = prev["t_s"] + 2.0
        else:
            r["t_s"] = prev["t_s"] + (r["uptime_ms"] - prev["uptime_ms"]) / 1000.0
        if rebooted:
            self.reboots.append(r["t_s"])
        r["_break"] = rebooted
        self.rows.append(r)
        return rebooted


# ---------------------------------------------------------------- fontes
def read_port(port, baud):
    import serial  # pyserial
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.05
    ser.dtr = False      # tenta nao resetar o ESP32 ao abrir a porta
    ser.rts = False
    ser.open()
    buf = b""
    try:
        while True:
            chunk = ser.read(1024)
            if not chunk:
                yield None
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                yield raw.decode("utf-8", "replace")
    finally:
        ser.close()      # porta caiu ou o programa terminou: libera o arquivo


def read_file(path):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        for line in f:
            yield line


# ---------------------------------------------------------------- grafico
def series(rows, key):
    """Valores com NaN nos reinicios, para a linha nao ligar boots diferentes."""
    xs, ys = [], []
    for r in rows:
        if r.get("_break"):
            xs.append(r["t_s"])
            ys.append(NAN)
        xs.append(r["t_s"])
        ys.append(r[key])
    return xs, ys


class Plot:
    def __init__(self, plt, db_range=(30, 90)):
        self.plt = plt
        self.fig, (self.ax1, self.ax2, self.ax3) = plt.subplots(
            3, 1, sharex=True, figsize=(12, 7.5),
            gridspec_kw={"height_ratios": [3, 1, 1.4]})
        self.fig.suptitle("EnvSens - IA de audio (deteccao de risco)")
        a1, a2, a3 = self.ax1, self.ax2, self.ax3
        for ax in (a1, a2, a3):
            ax.grid(alpha=0.3)
        a1.set_ylim(0, 1)
        a1.set_ylabel("probabilidade")
        self.h_on = a1.axhline(THR_ON, ls="--", lw=1, color="tab:red", label="limiar liga")
        self.h_off = a1.axhline(THR_OFF, ls=":", lw=1, color="tab:orange", label="limiar mantem")
        (self.l_prob,) = a1.plot([], [], ".", ms=4, color="tab:blue", alpha=0.6,
                                 label="probabilidade (janela de 1 s)")
        (self.l_avg,) = a1.plot([], [], "-", lw=2, color="tab:blue",
                                label="media do historico")
        a1.legend(loc="upper left", fontsize=8, ncol=2)
        (self.l_votes,) = a2.step([], [], where="post", color="tab:purple", label="votos")
        (self.l_hist,) = a2.step([], [], where="post", ls=":", color="gray",
                                 label="janelas no historico")
        a2.set_ylim(-0.2, 3.5)
        a2.set_ylabel("votos")
        a2.legend(loc="upper left", fontsize=8, ncol=2)
        (self.l_db,) = a3.plot([], [], "-", lw=1, color="tab:green")
        a3.set_ylim(*db_range)
        a3.set_ylabel("som (dB SPL)")
        a3.set_xlabel("tempo (s)")
        self.dynamic = []          # faixas de risco e marcas de reinicio

    def update(self, tl, x_min=None, x_max=None):
        rows = tl.rows
        if not rows:
            return
        if x_min is not None:
            rows = [r for r in rows if r["t_s"] >= x_min]
        on, off = thresholds(tl.rows)
        self.h_on.set_ydata([on, on])
        self.h_off.set_ydata([off, off])
        self.h_on.set_label(f"limiar liga {on:.3f}".replace(".", ","))
        self.h_off.set_label(f"limiar mantem {off:.3f}".replace(".", ","))
        self.ax1.legend(loc="upper left", fontsize=8, ncol=2)
        self.l_prob.set_data(*series(rows, "prob"))
        self.l_avg.set_data(*series(rows, "media"))
        self.l_votes.set_data(*series(rows, "votos"))
        self.l_hist.set_data(*series(rows, "historico"))
        self.l_db.set_data(*series(rows, "mic_db"))

        for art in self.dynamic:
            art.remove()
        self.dynamic = []
        start = None
        for r in rows:
            if r["risco"] and start is None:
                start = r["t_s"]
            elif (not r["risco"] or r.get("_break")) and start is not None:
                self.dynamic.append(self.ax1.axvspan(start, r["t_s"], color="tab:red", alpha=0.15, lw=0))
                start = None
        if start is not None:
            self.dynamic.append(self.ax1.axvspan(start, rows[-1]["t_s"], color="tab:red", alpha=0.15, lw=0))
        for tb in tl.reboots:
            if x_min is None or tb >= x_min:
                for ax in (self.ax1, self.ax2, self.ax3):
                    self.dynamic.append(ax.axvline(tb, color="gray", ls="--", lw=1))
                self.dynamic.append(self.ax1.text(tb, 0.97, " reinicio", fontsize=7,
                                                  color="gray", va="top"))

        lo = x_min if x_min is not None else rows[0]["t_s"]
        hi = x_max if x_max is not None else max(rows[-1]["t_s"], lo + 10)
        self.ax3.set_xlim(lo, hi)
        dbs = [r["mic_db"] for r in rows]
        lo_db, hi_db = self.ax3.get_ylim()
        if min(dbs) < lo_db or max(dbs) > hi_db:
            self.ax3.set_ylim(min(lo_db, min(dbs) - 5), max(hi_db, max(dbs) + 5))

        last = tl.rows[-1]
        self.ax1.set_title(
            f"n={last['n']}  p={last['prob']:.3f}  media={last['media']:.3f}  "
            f"votos={last['votos']}/{last['historico']}  "
            f"estado={'RISCO' if last['risco'] else 'NORMAL'}  "
            f"inferencia={last['infer_ms']:.0f} ms  reinicios={len(tl.reboots)}",
            fontsize=9)


def thresholds(rows):
    """Limiar em vigor vem da propria linha AI (coluna 'limiar')."""
    on = [r["limiar"] for r in rows if not r["risco"]]
    off = [r["limiar"] for r in rows if r["risco"]]
    t_on = on[-1] if on else THR_ON
    t_off = off[-1] if off else (THR_OFF if abs(t_on - THR_ON) < 1e-6 else t_on - 0.05)
    return t_on, t_off


def summary(tl):
    rows = tl.rows
    if not rows:
        print("Nenhuma linha 'AI,' encontrada.")
        return
    n = len(rows)
    dur = rows[-1]["t_s"] - rows[0]["t_s"]
    probs = [r["prob"] for r in rows]
    inf = [r["infer_ms"] for r in rows]
    thr_on, _ = thresholds(rows)
    above = sum(p >= thr_on for p in probs)
    starts = sum(1 for a, b in zip(rows, rows[1:]) if not a["risco"] and b["risco"])
    ordered = sorted(probs)
    p95 = ordered[min(n - 1, int(0.95 * n))]
    print(f"Inferencias: {n}  duracao: {dur:.0f} s  reinicios do ESP: {len(tl.reboots)}")
    print(f"Probabilidade: media {sum(probs)/n:.3f}  min {min(probs):.3f}  "
          f"p95 {p95:.3f}  max {max(probs):.3f}")
    print(f"Margem ate o limiar ({thr_on:.3f} - p95): {thr_on - p95:+.3f}")
    print(f"Janelas >= {thr_on:.3f}: {above} ({100*above/n:.1f} %)")
    print(f"Ativacoes de risco: {starts}"
          + (f"  ({starts / (dur/3600):.1f} por hora)" if dur > 0 else ""))
    print(f"Tempo de inferencia: media {sum(inf)/n:.0f} ms  max {max(inf):.0f} ms")
    feat = [r["feature_ms"] for r in rows if not math.isnan(r["feature_ms"])]
    inv = [r["invoke_ms"] for r in rows if not math.isnan(r["invoke_ms"])]
    if feat and inv:
        print(f"  log-mel: {sum(feat)/len(feat):.0f} ms   rede neural: {sum(inv)/len(inv):.0f} ms")
    print(f"Som: media {sum(r['mic_db'] for r in rows)/n:.1f} dB")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="porta serial, ex.: /dev/ttyACM0 ou COM5")
    src.add_argument("--file", help="log do monitor ou CSV gravado por este script")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--window", type=float, default=0,
                    help="ao vivo: mostra so os ultimos N segundos (0 = tudo, padrao)")
    ap.add_argument("--out", help="CSV de saida (padrao ao vivo: docs/testes-ia/ai_<data>.csv)")
    ap.add_argument("--png", help="salva o grafico em PNG")
    ap.add_argument("--echo", action="store_true",
                    help="ao vivo: repete no terminal as demais linhas do serial")
    args = ap.parse_args()

    if args.port and not args.out:
        args.out = datetime.now().strftime("docs/testes-ia/ai_%Y%m%d_%H%M%S.csv")
        os.makedirs(os.path.dirname(args.out), exist_ok=True)
    writer = None
    if args.out:
        fcsv = open(args.out, "w", newline="")
        writer = csv.writer(fcsv)
        writer.writerow(FIELDS)
        print(f"Gravando dados em {args.out}")

    tl = Timeline(use_host_clock=bool(args.port))

    # ---------- arquivo: grafico estatico
    if args.file:
        reasons = []
        for line in read_file(args.file):
            if "RESET," in line:
                reasons.append(ANSI.sub("", line).strip().split("RESET,", 1)[1])
            r = parse(line)
            if r:
                tl.add(r)
                if writer:
                    writer.writerow([r[k] for k in FIELDS])
        summary(tl)
        for rs in reasons:
            print(f"Boot do ESP - motivo do reset: {rs}")
        import matplotlib
        if args.png:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        p = Plot(plt)
        p.update(tl)
        p.fig.tight_layout()
        if args.png:
            p.fig.savefig(args.png, dpi=150)
            print(f"Grafico salvo em {args.png}")
        else:
            plt.show()
        return

    # ---------- ao vivo: eixo do tempo anda continuamente
    import matplotlib.pyplot as plt
    plt.ion()
    p = Plot(plt)
    p.fig.tight_layout()
    last_draw = 0.0
    try:
        for line in read_port(args.port, args.baud):
            if line is not None:
                if "RESET," in line:
                    motivo = ANSI.sub("", line).strip().split("RESET,", 1)[1]
                    print(f"[{datetime.now():%H:%M:%S}] ESP iniciou - motivo do reset: {motivo}")
                r = parse(line)
                if r:
                    if tl.add(r):
                        print(f"[{datetime.now():%H:%M:%S}] ESP reiniciou "
                              f"(total {len(tl.reboots)})")
                    if writer:
                        writer.writerow([r[k] for k in FIELDS])
                        fcsv.flush()
                elif args.echo:
                    sys.stdout.write(line + "\n")
            now = time.time()
            if now - last_draw > 0.25:
                t_now = now - tl.t_start
                if args.window > 0:
                    p.update(tl, x_min=max(0.0, t_now - args.window), x_max=max(t_now, args.window))
                else:
                    p.update(tl, x_min=None, x_max=max(t_now, 10))
                p.fig.canvas.draw_idle()
                p.fig.canvas.flush_events()
                last_draw = now
            if not plt.fignum_exists(p.fig.number):
                break
    except KeyboardInterrupt:
        pass
    print()
    summary(tl)
    if args.png and tl.rows:
        p.update(tl)
        p.fig.savefig(args.png, dpi=150)
        print(f"Grafico salvo em {args.png}")


if __name__ == "__main__":
    main()
