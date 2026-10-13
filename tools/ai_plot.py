#!/usr/bin/env python3
"""
ai_plot.py - grafico da IA de audio do EnvSens a partir do serial.

O firmware imprime uma linha por inferencia (AUDIO_ML_SERIAL_PLOT=1):
    AI,uptime_ms,n,prob,media,votos,historico,risco,limiar,mic_db,infer_ms

Uso:
  # ao vivo, direto da porta (feche o idf.py monitor antes)
  python3 tools/ai_plot.py --port /dev/ttyACM0

  # de um log salvo (ex.: idf.py monitor | tee log.txt), gera PNG
  python3 tools/ai_plot.py --file log.txt --png ia.png

  # acompanhando um log que ainda esta sendo escrito
  python3 tools/ai_plot.py --file log.txt --follow

Dependencias: pip install pyserial matplotlib
"""
import argparse
import csv
import re
import sys
import time
from collections import deque
from datetime import datetime

FIELDS = ["uptime_ms", "n", "prob", "media", "votos", "historico",
          "risco", "limiar", "mic_db", "infer_ms"]
ANSI = re.compile(r"\x1b\[[0-9;]*m")
LINE = re.compile(r"AI,(-?\d+),(\d+),([-\d.]+),([-\d.]+),(\d+),(\d+),([01]),"
                  r"([-\d.]+),([-\d.]+),([-\d.]+)")


def parse(line):
    m = LINE.search(ANSI.sub("", line))
    if not m:
        return None
    g = m.groups()
    return {
        "uptime_ms": int(g[0]), "n": int(g[1]), "prob": float(g[2]),
        "media": float(g[3]), "votos": int(g[4]), "historico": int(g[5]),
        "risco": int(g[6]), "limiar": float(g[7]), "mic_db": float(g[8]),
        "infer_ms": float(g[9]),
    }


# ---------------------------------------------------------------- fontes
def read_port(port, baud):
    import serial  # pyserial
    ser = serial.Serial()
    ser.port = port
    ser.baudrate = baud
    ser.timeout = 0.1
    ser.dtr = False      # nao resetar o ESP32 ao abrir a porta
    ser.rts = False
    ser.open()
    buf = b""
    while True:
        chunk = ser.read(512)
        if not chunk:
            yield None
            continue
        buf += chunk
        while b"\n" in buf:
            raw, buf = buf.split(b"\n", 1)
            yield raw.decode("utf-8", "replace")


def read_file(path, follow):
    with open(path, "r", encoding="utf-8", errors="replace") as f:
        while True:
            line = f.readline()
            if line:
                yield line
            elif follow:
                yield None
                time.sleep(0.1)
            else:
                return


# ---------------------------------------------------------------- grafico
def setup_axes(plt):
    fig, (ax1, ax2, ax3) = plt.subplots(
        3, 1, sharex=True, figsize=(11, 7.5),
        gridspec_kw={"height_ratios": [3, 1, 1.4]})
    fig.suptitle("EnvSens - IA de audio (deteccao de risco)")
    ax1.set_ylabel("probabilidade")
    ax1.set_ylim(0, 1)
    ax2.set_ylabel("votos")
    ax3.set_ylabel("som (dB SPL)")
    ax3.set_xlabel("tempo (s)")
    for ax in (ax1, ax2, ax3):
        ax.grid(alpha=0.3)
    return fig, (ax1, ax2, ax3)


def draw(axes, rows, title_extra=""):
    ax1, ax2, ax3 = axes
    for ax in axes:
        ax.cla()
        ax.grid(alpha=0.3)
    if not rows:
        return
    t0 = rows[0]["uptime_ms"]
    t = [(r["uptime_ms"] - t0) / 1000.0 for r in rows]

    # faixas de RISCO ativo
    start = None
    for ti, r in zip(t, rows):
        if r["risco"] and start is None:
            start = ti
        elif not r["risco"] and start is not None:
            ax1.axvspan(start, ti, color="tab:red", alpha=0.15, lw=0)
            start = None
    if start is not None:
        ax1.axvspan(start, t[-1], color="tab:red", alpha=0.15, lw=0,
                    label="risco ativo")

    ax1.plot(t, [r["prob"] for r in rows], ".", ms=4, color="tab:blue",
             alpha=0.6, label="probabilidade (janela de 1 s)")
    ax1.plot(t, [r["media"] for r in rows], "-", lw=2, color="tab:blue",
             label="media do historico")
    ax1.axhline(0.415, ls="--", lw=1, color="tab:red", label="limiar liga 0,415")
    ax1.axhline(0.400, ls=":", lw=1, color="tab:orange", label="limiar mantem 0,400")
    ax1.set_ylim(0, 1)
    ax1.set_ylabel("probabilidade")
    ax1.legend(loc="upper left", fontsize=8, ncol=2)

    ax2.step(t, [r["votos"] for r in rows], where="post", color="tab:purple",
             label="votos")
    ax2.step(t, [r["historico"] for r in rows], where="post", ls=":",
             color="gray", label="janelas no historico")
    ax2.set_ylim(-0.2, max(3, max(r["historico"] for r in rows)) + 0.5)
    ax2.set_ylabel("votos")
    ax2.legend(loc="upper left", fontsize=8, ncol=2)

    ax3.plot(t, [r["mic_db"] for r in rows], "-", lw=1, color="tab:green")
    ax3.set_ylabel("som (dB SPL)")
    ax3.set_xlabel("tempo (s)")

    last = rows[-1]
    ax1.set_title(
        f"n={last['n']}  p={last['prob']:.3f}  media={last['media']:.3f}  "
        f"votos={last['votos']}/{last['historico']}  "
        f"estado={'RISCO' if last['risco'] else 'NORMAL'}  "
        f"inferencia={last['infer_ms']:.0f} ms{title_extra}",
        fontsize=9)


def summary(rows):
    if not rows:
        print("Nenhuma linha 'AI,' encontrada.")
        return
    n = len(rows)
    dur = (rows[-1]["uptime_ms"] - rows[0]["uptime_ms"]) / 1000.0
    probs = [r["prob"] for r in rows]
    inf = [r["infer_ms"] for r in rows]
    above = sum(p >= 0.415 for p in probs)
    starts = sum(1 for a, b in zip(rows, rows[1:]) if not a["risco"] and b["risco"])
    print(f"Inferencias: {n}  duracao: {dur:.0f} s")
    print(f"Probabilidade: media {sum(probs)/n:.3f}  min {min(probs):.3f}  max {max(probs):.3f}")
    print(f"Janelas >= 0,415: {above} ({100*above/n:.1f} %)")
    print(f"Ativacoes de risco: {starts}"
          + (f"  ({starts / (dur/3600):.1f} por hora)" if dur > 0 else ""))
    print(f"Tempo de inferencia: media {sum(inf)/n:.1f} ms  max {max(inf):.1f} ms")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument("--port", help="porta serial, ex.: /dev/ttyACM0 ou COM5")
    src.add_argument("--file", help="arquivo de log do monitor")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--follow", action="store_true",
                    help="com --file: continua lendo o arquivo enquanto ele cresce")
    ap.add_argument("--window", type=float, default=300,
                    help="segundos mostrados no grafico ao vivo (padrao 300)")
    ap.add_argument("--out", help="salva os dados em CSV (padrao: ai_<data>.csv ao vivo)")
    ap.add_argument("--png", help="salva o grafico final em PNG")
    ap.add_argument("--echo", action="store_true",
                    help="repete no terminal as demais linhas do serial")
    args = ap.parse_args()

    live = bool(args.port) or args.follow
    if args.port and not args.out:
        args.out = datetime.now().strftime("ai_%Y%m%d_%H%M%S.csv")

    writer = None
    if args.out:
        fcsv = open(args.out, "w", newline="")
        writer = csv.DictWriter(fcsv, fieldnames=FIELDS)
        writer.writeheader()
        print(f"Gravando dados em {args.out}")

    source = read_port(args.port, args.baud) if args.port else read_file(args.file, args.follow)
    rows = []

    if not live:
        for line in source:
            r = parse(line)
            if r:
                rows.append(r)
                if writer:
                    writer.writerow(r)
        summary(rows)
        import matplotlib
        if args.png:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, axes = setup_axes(plt)
        draw(axes, rows)
        fig.tight_layout()
        if args.png:
            fig.savefig(args.png, dpi=150)
            print(f"Grafico salvo em {args.png}")
        else:
            plt.show()
        return

    import matplotlib.pyplot as plt
    plt.ion()
    fig, axes = setup_axes(plt)
    shown = deque()
    last_draw = 0.0
    try:
        for line in source:
            if line is not None:
                r = parse(line)
                if r:
                    rows.append(r)
                    shown.append(r)
                    if writer:
                        writer.writerow(r)
                        fcsv.flush()
                    while shown and (r["uptime_ms"] - shown[0]["uptime_ms"]) / 1000.0 > args.window:
                        shown.popleft()
                elif args.echo:
                    sys.stdout.write(line if line.endswith("\n") else line + "\n")
            now = time.time()
            if now - last_draw > 0.5:
                draw(axes, list(shown))
                fig.tight_layout()
                plt.pause(0.01)
                last_draw = now
            if not plt.fignum_exists(fig.number):
                break
    except KeyboardInterrupt:
        pass
    print()
    summary(rows)
    if args.png and rows:
        draw(axes, rows)
        fig.savefig(args.png, dpi=150)
        print(f"Grafico salvo em {args.png}")


if __name__ == "__main__":
    main()
