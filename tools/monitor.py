#!/usr/bin/env python3
"""
monitor.py - monitor completo do EnvSens: terminal + log em arquivo + graficos.

Abre a porta serial UMA vez e, ao mesmo tempo:
  1. repete no terminal tudo o que o ESP imprime (como o idf.py monitor);
  2. salva o log completo em logs/sessao_<data>.txt, com a hora do PC em cada linha;
  3. salva as linhas da IA em docs/testes-ia/ai_<data>.csv (mesmo formato do ai_plot.py);
  4. mostra tres graficos ao vivo:
       - IA de audio: probabilidade, votos e nivel sonoro (igual ao ai_plot.py);
       - sensores: temperatura (SHT40 e DPS368), umidade, VOC, luz e pressao;
       - espectro (AS7341): ultima leitura por comprimento de onda e a forma do
         espectro ao longo do tempo (precisa do F1..F8 em cada amostra: modo
         COLETA, ou TERM_PRINT_SPECTRAL_SAMPLE 1 no modo PRODUTO).

Uso (feche o idf.py monitor antes; a porta so pode ser aberta por um programa):
  python3 tools/monitor.py --port /dev/ttyACM0
  python3 tools/monitor.py --port /dev/ttyACM0 --window 600   # so os ultimos 10 min

Ctrl+C (ou fechar uma janela) termina; os graficos sao salvos em PNG ao lado do log.
Se a porta cair (cabo, PC voltando da suspensao), o monitor reabre sozinho.
Sessao longa sem o PC dormir:
  systemd-inhibit --what=sleep:idle python3 tools/monitor.py --port /dev/ttyACM0 --window 1800
Para analisar depois: python3 tools/ai_plot.py --file logs/sessao_<data>.txt --png ia.png

Dependencias: pip install pyserial matplotlib
"""
import argparse
import csv
import os
import re
import sys
import time
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ai_plot import ANSI, FIELDS, NAN, Plot, Timeline, parse, read_port, summary  # noqa: E402


def read_port_forever(port, baud):
    """Como read_port, mas se a porta cair (cabo, USB reiniciado, PC voltando
    da suspensao) espera e reabre, em vez de encerrar a sessao."""
    while True:
        try:
            yield from read_port(port, baud)
        except Exception as e:  # serial.SerialException, OSError
            msg = f"[{datetime.now():%H:%M:%S}] >>> porta {port} caiu ({e.__class__.__name__}); tentando reabrir..."
            print(msg)
            yield "#MONITOR " + msg
            # espera em passos curtos, devolvendo None para os graficos
            # continuarem respondendo (antes: sleep de 3 s congelava a janela)
            t_retry = time.time() + 2.0
            while time.time() < t_retry or not os.path.exists(port):
                time.sleep(0.2)
                yield None
            t_retry = time.time() + 1.0      # deixa o USB terminar de enumerar
            while time.time() < t_retry:
                time.sleep(0.2)
                yield None

# Linha de amostra do burst (o F1..F8 no fim e opcional):
#   "  01 | 29.48 |  65.7 | 29.24 | 1009.58 |    13.2 | 65.2 |   0 | --- |    51     5  | 9 56 60 94 124 110 105 62"
NUM = r"\s*(-?[\d.]+|---)\s*"
SAMPLE = re.compile(r"^\s*(\d{2}) \|" + r"\|".join([NUM] * 8) + r"\|\s*(\d+)\s+(\d+)"
                    r"(?:\s*\|\s*((?:-?\d+\s*){8}))?")

# Canais do AS7341: nome e comprimento de onda central (nm)
BANDS = (("F1", 415), ("F2", 445), ("F3", 480), ("F4", 515), ("F5", 555),
         ("F6", 590), ("F7", 630), ("F8", 680))
SPEC_KEYS = tuple(b.lower() for b, _ in BANDS)


def num(s):
    return NAN if s == "---" else float(s)


class Sensors:
    """Amostras de 2 Hz da tarefa de sensores, com o tempo do PC."""

    KEYS = ("t", "rh", "t_dps", "p_hpa", "lux", "db", "voc", "nox", "clr", "nir")

    def __init__(self, t_start):
        self.t_start = t_start
        self.rows = []

    def add(self, line):
        m = SAMPLE.match(ANSI.sub("", line))
        if not m:
            return False
        g = m.groups()
        r = {"t_s": time.time() - self.t_start}
        for k, v in zip(self.KEYS, g[1:11]):
            r[k] = num(v)
        spec = g[11].split() if g[11] else []
        for i, k in enumerate(SPEC_KEYS):
            v = float(spec[i]) if i < len(spec) else NAN
            r[k] = v if v >= 0 else NAN         # -9999 = leitura invalida
        self.rows.append(r)
        return True


class SensorPlot:
    def __init__(self, plt):
        self.fig, axes = plt.subplots(4, 1, sharex=True, figsize=(12, 8))
        self.fig.suptitle("EnvSens - sensores (amostras de 2 Hz)")
        self.ax_t, self.ax_voc, self.ax_lux, self.ax_p = axes
        for ax in axes:
            ax.grid(alpha=0.3)
        (self.l_t,) = self.ax_t.plot([], [], color="tab:red", label="T SHT40 (C)")
        (self.l_tdps,) = self.ax_t.plot([], [], color="tab:orange", ls="--", label="T DPS368 (C)")
        self.ax_t.set_ylabel("temperatura (C)")
        self.ax_rh = self.ax_t.twinx()
        (self.l_rh,) = self.ax_rh.plot([], [], color="tab:blue", label="UR (%)")
        self.ax_rh.set_ylabel("umidade (%)")
        self.ax_t.legend(handles=[self.l_t, self.l_tdps, self.l_rh], loc="upper left", fontsize=8, ncol=3)
        (self.l_voc,) = self.ax_voc.plot([], [], color="tab:purple", label="VOC Index (100 = media 24 h)")
        self.ax_voc.axhline(150, ls="--", lw=1, color="tab:red", label="alerta 150")
        self.ax_voc.set_ylabel("VOC")
        self.ax_voc.legend(loc="upper left", fontsize=8, ncol=2)
        (self.l_lux,) = self.ax_lux.plot([], [], color="goldenrod", label="lux (VEML7700)")
        self.ax_lux.set_ylabel("lux")
        self.ax_clr = self.ax_lux.twinx()
        (self.l_clr,) = self.ax_clr.plot([], [], color="gray", ls=":", label="CLR (AS7341)")
        self.ax_clr.set_ylabel("CLR")
        self.ax_lux.legend(handles=[self.l_lux, self.l_clr], loc="upper left", fontsize=8, ncol=2)
        (self.l_p,) = self.ax_p.plot([], [], color="tab:green", label="pressao (hPa)")
        self.ax_p.set_ylabel("hPa")
        self.ax_p.set_xlabel("tempo (s)")
        self.ax_p.legend(loc="upper left", fontsize=8)
        self.ax_p.ticklabel_format(axis="y", useOffset=False)

    def update(self, s, x_min=None, x_max=None):
        rows = [r for r in s.rows if x_min is None or r["t_s"] >= x_min]
        if not rows:
            return
        x = [r["t_s"] for r in rows]
        for line, key in ((self.l_t, "t"), (self.l_tdps, "t_dps"), (self.l_rh, "rh"), (self.l_voc, "voc"),
                          (self.l_lux, "lux"), (self.l_clr, "clr"), (self.l_p, "p_hpa")):
            line.set_data(x, [r[key] for r in rows])
        for ax in (self.ax_t, self.ax_rh, self.ax_voc, self.ax_lux, self.ax_clr, self.ax_p):
            ax.relim()
            ax.autoscale_view(scalex=False)
        lo = x_min if x_min is not None else x[0]
        hi = x_max if x_max is not None else max(x[-1], lo + 10)
        self.ax_p.set_xlim(lo, hi)
        last = rows[-1]

        def f(v, fmt):
            return "---" if v != v else fmt % v
        self.ax_t.set_title(
            f"T {f(last['t'], '%.2f')} C  UR {f(last['rh'], '%.1f')} %  VOC {f(last['voc'], '%.0f')}  "
            f"{f(last['lux'], '%.1f')} lx  {f(last['p_hpa'], '%.2f')} hPa  amostras={len(s.rows)}", fontsize=9)


# Rampa sequencial de um tom (azul, claro -> escuro) para o mapa de calor.
SEQ_BLUE = ("#cde2fb", "#9ec5f4", "#6da7ec", "#3987e5", "#256abf", "#184f95", "#0d366b")
BAR_BLUE = "#2a78d6"


class SpectrumPlot:
    """Espectro do AS7341: ultima amostra em barras (contagens por banda) e,
    embaixo, a forma do espectro no tempo (fracao de cada banda no total de
    F1..F8, para a mudanca de cor da luz nao se misturar com a de brilho)."""

    def __init__(self, plt):
        from matplotlib.colors import LinearSegmentedColormap
        self.fig, (self.ax_bar, self.ax_map) = plt.subplots(
            2, 1, figsize=(10, 7), gridspec_kw={"height_ratios": [1, 1.3]})
        self.fig.suptitle("EnvSens - espectro (AS7341)")
        self.x = list(range(len(BANDS)))
        self.labels = [f"{b}\n{nm} nm" for b, nm in BANDS]
        self.bars = self.ax_bar.bar(self.x, [0] * len(BANDS), width=0.7, color=BAR_BLUE)
        self.ax_bar.set_xticks(self.x, self.labels, fontsize=8)
        self.ax_bar.set_ylabel("contagens")
        self.ax_bar.grid(axis="y", alpha=0.3)
        self.ax_bar.spines[["top", "right"]].set_visible(False)
        self.texts = [self.ax_bar.text(i, 0, "", ha="center", va="bottom", fontsize=8) for i in self.x]
        self.cmap = LinearSegmentedColormap.from_list("seq_blue", SEQ_BLUE)
        self.img = None
        self.ax_map.set_yticks(self.x, [f"{b} {nm}" for b, nm in BANDS], fontsize=8)
        self.ax_map.set_xlabel("tempo (s)")
        self.ax_map.set_title("forma do espectro (fracao de cada banda em F1..F8)", fontsize=9)

    def update(self, s, x_min=None, x_max=None):
        rows = [r for r in s.rows if (x_min is None or r["t_s"] >= x_min) and r["f1"] == r["f1"]]
        if not rows:
            self.ax_bar.set_title("sem F1..F8 nas amostras (use o modo COLETA)", fontsize=9)
            return
        last = rows[-1]
        vals = [last[k] for k in SPEC_KEYS]
        top = max(max(vals), 1.0)
        for bar, txt, v in zip(self.bars, self.texts, vals):
            bar.set_height(v)
            txt.set_position((txt.get_position()[0], v))
            txt.set_text(f"{v:.0f}")
        self.ax_bar.set_ylim(0, top * 1.18)
        self.ax_bar.set_title(f"ultima amostra  CLR {last['clr']:.0f}  NIR {last['nir']:.0f}  "
                              f"{last['lux']:.1f} lx  ({len(rows)} amostras com espectro)", fontsize=9)
        grid = []
        for r in rows:
            tot = sum(r[k] for k in SPEC_KEYS)
            grid.append([r[k] / tot if tot > 0 else NAN for k in SPEC_KEYS])
        cols = list(map(list, zip(*grid)))          # banda x tempo
        t0, t1 = rows[0]["t_s"], max(rows[-1]["t_s"], rows[0]["t_s"] + 1)
        ext = (t0, t1, len(BANDS) - 0.5, -0.5)
        if self.img is None:
            self.img = self.ax_map.imshow(cols, aspect="auto", cmap=self.cmap, extent=ext,
                                          interpolation="nearest")
            cb = self.fig.colorbar(self.img, ax=self.ax_map, pad=0.01)
            cb.set_label("fracao do total", fontsize=8)
        else:
            self.img.set_data(cols)
            self.img.set_extent(ext)
        self.img.set_clim(0, max(max(c for c in row if c == c) for row in grid))
        if x_min is not None and x_max is not None:
            self.ax_map.set_xlim(x_min, x_max)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="ex.: /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--window", type=float, default=0, help="mostra so os ultimos N segundos (0 = tudo)")
    ap.add_argument("--quiet", action="store_true", help="nao repete o log no terminal")
    args = ap.parse_args()

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    os.makedirs("logs", exist_ok=True)
    os.makedirs("docs/testes-ia", exist_ok=True)
    log_path = f"logs/sessao_{stamp}.txt"
    csv_path = f"docs/testes-ia/ai_{stamp}.csv"
    flog = open(log_path, "w", encoding="utf-8")
    fcsv = open(csv_path, "w", newline="")
    writer = csv.writer(fcsv)
    writer.writerow(FIELDS)
    print(f"Log completo: {log_path}\nCSV da IA:    {csv_path}\nCtrl+C para terminar.\n")

    import matplotlib.pyplot as plt
    plt.ion()
    tl = Timeline(use_host_clock=True)
    sens = Sensors(tl.t_start)
    p_ai = Plot(plt)
    p_ai.fig.tight_layout()
    p_s = SensorPlot(plt)
    p_s.fig.tight_layout()
    p_sp = SpectrumPlot(plt)
    p_sp.fig.tight_layout()

    last_draw = 0.0
    try:
        for line in read_port_forever(args.port, args.baud):
            if line is not None:
                line = line.rstrip("\r")
                flog.write(f"[{datetime.now():%H:%M:%S.%f}"[:-3] + "] " + line + "\n")
                if not args.quiet:
                    sys.stdout.write(line + "\n")
                if "RESET," in line:
                    motivo = ANSI.sub("", line).strip().split("RESET,", 1)[1]
                    print(f"[{datetime.now():%H:%M:%S}] >>> ESP iniciou - motivo do reset: {motivo}")
                r = parse(line)
                if r:
                    if tl.add(r):
                        print(f"[{datetime.now():%H:%M:%S}] >>> ESP reiniciou (total {len(tl.reboots)})")
                    writer.writerow([r[k] for k in FIELDS])
                else:
                    sens.add(line)
            now = time.time()
            if now - last_draw > 0.5:
                flog.flush()
                fcsv.flush()
                t_now = now - tl.t_start
                lo = max(0.0, t_now - args.window) if args.window > 0 else None
                hi = max(t_now, args.window if args.window > 0 else 10)
                p_ai.update(tl, x_min=lo, x_max=hi)
                p_s.update(sens, x_min=lo, x_max=hi)
                p_sp.update(sens, x_min=lo, x_max=hi)
                for fig in (p_ai.fig, p_s.fig, p_sp.fig):
                    fig.canvas.draw_idle()
                    fig.canvas.flush_events()
                last_draw = now
            if not all(plt.fignum_exists(f.number) for f in (p_ai.fig, p_s.fig, p_sp.fig)):
                break
    except KeyboardInterrupt:
        pass
    finally:
        flog.close()
        fcsv.close()

    print()
    summary(tl)
    base = log_path[:-4]
    if tl.rows:
        p_ai.update(tl)
        p_ai.fig.savefig(base + "_ia.png", dpi=130)
    if sens.rows:
        p_s.update(sens)
        p_s.fig.savefig(base + "_sensores.png", dpi=130)
        p_sp.update(sens)
        p_sp.fig.savefig(base + "_espectro.png", dpi=130)
    print(f"\nLog: {log_path}\nCSV: {csv_path}\n"
          f"Graficos: {base}_ia.png, {base}_sensores.png, {base}_espectro.png")


if __name__ == "__main__":
    main()
