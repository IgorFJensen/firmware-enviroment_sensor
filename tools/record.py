#!/usr/bin/env python3
"""
record.py - grava trechos de audio do microfone da placa EnvSens para treinar a IA.

Fluxo:
  1. pergunta o conteudo do proximo trecho (ex.: "ruido ventilador",
     "podcast de fundo", "eu conversando voz normal", "grito encenado")
  2. conta 3 s e grava 5 min direto do microfone da placa (16 kHz, 16 bits)
     (Ctrl+C durante a gravacao encerra antes e salva o que ja foi gravado)
  3. salva o WAV + um CSV com o que a IA respondeu durante o trecho
  4. registra tudo em dados/recordings/index.csv e pergunta o proximo

Comandos no lugar do conteudo:
  Enter  -> repete o conteudo anterior
  d      -> descarta (apaga) a ultima gravacao
  l      -> lista os conteudos ja gravados e o total de cada um
  q      -> sai

Uso:
  python3 tools/record.py --port /dev/ttyACM0
  python3 tools/record.py --port /dev/ttyACM0 --seconds 60 --out dados/recordings

Feche o idf.py monitor antes (a porta so pode ter um dono).
Precisa do firmware com AUDIO_ML_STREAM=1. Dependencia: pip install pyserial
"""
import argparse
import base64
import binascii
import csv
import math
import os
import re
import struct
import sys
import time
import unicodedata
import wave
from collections import defaultdict, deque
from datetime import datetime
from pathlib import Path

SAMPLE_RATE = 16000
CHUNK = 512
INDEX_FIELDS = ["id", "arquivo", "conteudo", "rotulo", "inicio", "segundos",
                "blocos_perdidos", "blocos_crc_erro", "nivel_dbfs",
                "ia_n", "ia_p_media", "ia_p_max", "ia_janelas_risco"]
AI_RE = re.compile(r"AI,(-?\d+),(\d+),([-\d.]+),([-\d.]+),(\d+),(\d+),([01]),"
                   r"([-\d.]+),([-\d.]+),([-\d.]+)(?:,([-\d.]+),([-\d.]+))?")
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def slugify(text):
    t = unicodedata.normalize("NFKD", text).encode("ascii", "ignore").decode()
    t = re.sub(r"[^a-zA-Z0-9]+", "_", t.lower()).strip("_")
    return (t or "sem_rotulo")[:40]


class Board:
    def __init__(self, port):
        import serial
        self.ser = serial.Serial()
        self.ser.port = port
        self.ser.baudrate = 115200
        self.ser.timeout = 0.05
        self.ser.dtr = False          # tenta nao resetar o ESP ao abrir
        self.ser.rts = False
        self.ser.open()
        self.buf = b""

    def lines(self, timeout):
        """Gera linhas ate 'timeout' segundos sem dados."""
        last = time.time()
        while True:
            data = self.ser.read(4096)
            if data:
                last = time.time()
                self.buf += data
                while b"\n" in self.buf:
                    raw, self.buf = self.buf.split(b"\n", 1)
                    yield ANSI.sub("", raw.decode("utf-8", "replace")).strip()
            elif time.time() - last > timeout:
                return

    def send(self, cmd):
        self.ser.write(cmd)
        self.ser.flush()

    def drain(self):
        self.ser.reset_input_buffer()
        self.buf = b""


def record_block(board, seconds):
    """Grava 'seconds' segundos. Retorna (pcm bytes, linhas AI, perdidos, crc_erro)."""
    need_chunks = int(math.ceil(seconds * SAMPLE_RATE / CHUNK))
    chunks = []
    ai_rows = []
    lost = crc_err = 0
    expected = None
    t0 = None
    silence = b"\x00\x00" * CHUNK

    board.drain()
    board.send(b"S\n")
    started = False
    last_report = 0
    recent = deque(maxlen=40)          # ultimas linhas de texto (para diagnostico)
    lines = board.lines(timeout=3.0)
    while True:
        try:
            line = next(lines)
        except StopIteration:
            break
        except KeyboardInterrupt:
            print("\n  encerrado antes do fim (Ctrl+C): salvando o que foi gravado")
            need_chunks = len(chunks)
            break
        if line and not line.startswith(("AUD,", "AI,")):
            recent.append(line)
        if line.startswith("AUDSTART"):
            started = True
            t0 = time.time()
            continue
        if line.startswith("RESET,"):
            print(f"\n  ! a placa reiniciou durante a gravacao: {line}")
            crash = [l for l in recent if any(k in l for k in (
                "Guru", "panic", "Panic", "abort", "assert", "Stack", "stack",
                "Backtrace", "MEPC", "MTVAL", "Core", "rst:", "Brownout", "WDT"))]
            if crash:
                print("  --- mensagens antes do reinicio ---")
                for l in crash[-15:]:
                    print("  " + l)
                print("  ----------------------------------")
        if line.startswith("AI,"):
            m = AI_RE.search(line)
            if m and t0 is not None:
                g = m.groups()
                ai_rows.append({"t_s": round(time.time() - t0, 2), "prob": float(g[2]),
                                "media": float(g[3]), "risco": int(g[6]),
                                "mic_db": float(g[8])})
            continue
        if not line.startswith("AUD,"):
            continue
        started = True
        if t0 is None:
            t0 = time.time()
        try:
            _, seq, crc, payload = line.split(",", 3)
            seq = int(seq)
            data = base64.b64decode(payload)
        except (ValueError, binascii.Error):
            crc_err += 1
            continue
        if len(data) != CHUNK * 2 or binascii.crc_hqx(data, 0xFFFF) != int(crc, 16):
            crc_err += 1
            data = silence
        if expected is not None and seq > expected:
            gap = seq - expected
            lost += gap
            chunks.extend([silence] * gap)        # mantem o tempo certo
        expected = seq + 1
        chunks.append(data)

        done = min(len(chunks), need_chunks)
        if done - last_report >= 16 or done == need_chunks:
            last_report = done
            frac = done / need_chunks
            bar = "#" * int(frac * 30)
            el = frac * seconds
            sys.stdout.write(f"\r  gravando [{bar:<30}] {int(el//60)}:{int(el%60):02d} / "
                             f"{int(seconds//60)}:{int(seconds%60):02d}  (Ctrl+C encerra) ")
            sys.stdout.flush()
        if len(chunks) >= need_chunks:
            break
    board.send(b"X\n")
    for line in board.lines(timeout=0.5):
        if line.startswith("AUDSTOP"):
            parts = line.split(",")
            if len(parts) >= 3 and parts[2].strip().isdigit() and int(parts[2]) > 0:
                print(f"\n  (a placa descartou {parts[2]} blocos por fila cheia: "
                      f"a USB nao deu vazao)")
            break
    print()
    if not started:
        raise RuntimeError("a placa nao respondeu. O firmware tem AUDIO_ML_STREAM=1? "
                           "O idf.py monitor esta fechado?")
    if len(chunks) < need_chunks:
        print(f"  ! recebidos so {len(chunks)*CHUNK/SAMPLE_RATE:.1f} s (a placa parou de enviar)")
    return b"".join(chunks[:need_chunks]), ai_rows, lost, crc_err


def level_dbfs(pcm):
    n = len(pcm) // 2
    if n == 0:
        return -120.0
    samples = struct.unpack(f"<{n}h", pcm)
    rms = math.sqrt(sum(s * s for s in samples) / n)
    return 20 * math.log10(rms / 32768.0) if rms > 0 else -120.0


def load_index(path):
    if not path.exists():
        return []
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def save_index(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=INDEX_FIELDS)
        w.writeheader()
        w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="ex.: /dev/ttyACM0")
    ap.add_argument("--seconds", type=float, default=300.0,
                    help="duracao de cada trecho em segundos (padrao 300 = 5 min)")
    ap.add_argument("--out", default="dados/recordings", help="pasta de saida (padrao dados/recordings/)")
    ap.add_argument("--countdown", type=int, default=3, help="contagem antes de gravar (s)")
    args = ap.parse_args()

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    index_path = out / "index.csv"
    index = load_index(index_path)
    next_id = max([int(r["id"]) for r in index] + [0]) + 1

    board = Board(args.port)
    print(f"Porta {args.port} aberta. Gravacoes em {out.resolve()}")
    print("Enter = repete o conteudo anterior | d = descarta a ultima | l = lista | q = sai\n")

    last_label = None
    while True:
        dur = f"{args.seconds/60:.0f} min" if args.seconds >= 60 else f"{args.seconds:.0f} s"
        prompt = f"Conteudo dos proximos {dur}"
        if last_label:
            prompt += f" [Enter = '{last_label}']"
        try:
            text = input(prompt + ": ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            break
        if text.lower() == "q":
            break
        if text.lower() == "l":
            totals = defaultdict(float)
            for r in index:
                totals[r["conteudo"]] += float(r["segundos"])
            for k, v in sorted(totals.items(), key=lambda kv: -kv[1]):
                print(f"  {v/60:6.1f} min  {k}")
            print(f"  total: {sum(totals.values())/60:.1f} min em {len(index)} trechos")
            continue
        if text.lower() == "d":
            if not index:
                print("  nada para descartar")
                continue
            r = index.pop()
            for p in (out / r["arquivo"], out / r["arquivo"].replace(".wav", "_ia.csv")):
                if p.exists():
                    p.unlink()
            save_index(index_path, index)
            print(f"  descartado: {r['arquivo']} ({r['conteudo']})")
            continue
        if not text:
            if not last_label:
                continue
            text = last_label
        last_label = text

        try:
            for i in range(args.countdown, 0, -1):
                sys.stdout.write(f"\r  comecando em {i}... ")
                sys.stdout.flush()
                time.sleep(1)
        except KeyboardInterrupt:
            print("\n  cancelado")
            continue
        print()

        start = datetime.now()
        try:
            pcm, ai_rows, lost, crc_err = record_block(board, args.seconds)
        except RuntimeError as e:
            print(f"  ERRO: {e}")
            continue

        day = out / start.strftime("%Y%m%d")
        day.mkdir(exist_ok=True)
        name = f"{next_id:04d}_{slugify(text)}.wav"
        rel = f"{day.name}/{name}"
        with wave.open(str(out / rel), "wb") as w:
            w.setnchannels(1)
            w.setsampwidth(2)
            w.setframerate(SAMPLE_RATE)
            w.writeframes(pcm)
        with open(out / rel.replace(".wav", "_ia.csv"), "w", newline="") as f:
            wr = csv.DictWriter(f, fieldnames=["t_s", "prob", "media", "risco", "mic_db"])
            wr.writeheader()
            wr.writerows(ai_rows)

        probs = [r["prob"] for r in ai_rows]
        row = {
            "id": next_id, "arquivo": rel, "conteudo": text, "rotulo": slugify(text),
            "inicio": start.isoformat(timespec="seconds"),
            "segundos": round(len(pcm) / 2 / SAMPLE_RATE, 2),
            "blocos_perdidos": lost, "blocos_crc_erro": crc_err,
            "nivel_dbfs": round(level_dbfs(pcm), 1),
            "ia_n": len(probs),
            "ia_p_media": round(sum(probs) / len(probs), 3) if probs else "",
            "ia_p_max": round(max(probs), 3) if probs else "",
            "ia_janelas_risco": sum(r["risco"] for r in ai_rows),
        }
        index.append(row)
        save_index(index_path, index)
        next_id += 1

        aviso = ""
        if lost or crc_err:
            aviso = f"  !! perdidos {lost}, CRC {crc_err}"
        print(f"  salvo {rel}  nivel {row['nivel_dbfs']} dBFS  "
              f"IA p media {row['ia_p_media']} max {row['ia_p_max']}{aviso}\n")

    board.send(b"X\n")
    print(f"{len(index)} trechos em {index_path}")


if __name__ == "__main__":
    main()
