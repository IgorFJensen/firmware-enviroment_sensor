"""fx_logmel.py - simulacao bit-exata (numpy int64) do log-mel em ponto fixo do firmware
(components/tinyml_runtime/tinyml_runtime.cpp). Serve para validar que o firmware
entrega a mesma entrada que a rede viu no treino."""
import numpy as np
N = 512; FL = 480; FS = 320; NF = 49
HANN_Q15 = np.round((0.5 - 0.5 * np.cos(2 * np.pi * np.arange(FL) / FL)) * 32768).astype(np.int64)
k = np.arange(N // 2)
TW_RE = np.round(np.cos(-2 * np.pi * k / N) * (1 << 30)).astype(np.int64)
TW_IM = np.round(np.sin(-2 * np.pi * k / N) * (1 << 30)).astype(np.int64)
BITREV = np.array([int(f"{i:09b}"[::-1], 2) for i in range(N)])

def fx_fft(re, im):
    """re, im: int64 [F, 512] -> FFT radix-2 DIT, twiddle Q30, arredondamento como o C."""
    re = re[:, BITREV].copy(); im = im[:, BITREV].copy()
    L = 2
    while L <= N:
        h = L // 2; step = N // L
        idx = np.arange(N).reshape(-1, L)
        ev = idx[:, :h].ravel(); od = idx[:, h:].ravel()
        j = np.tile(np.arange(h), N // L) * step
        wr, wi = TW_RE[j], TW_IM[j]
        orr, oi = re[:, od], im[:, od]
        tr = (orr * wr - oi * wi + (1 << 29)) >> 30
        ti = (orr * wi + oi * wr + (1 << 29)) >> 30
        er, ei = re[:, ev], im[:, ev]
        re[:, ev] = er + tr; im[:, ev] = ei + ti
        re[:, od] = er - tr; im[:, od] = ei - ti
        L *= 2
    return re, im

def fx_logmel(pcm16, mel_w):
    """pcm16: int array [16000]; mel_w: float32 [257, 32] (mesma matriz do treino)."""
    pcm16 = pcm16.astype(np.int64)
    fr = np.stack([pcm16[f * FS:f * FS + FL] for f in range(NF)])
    x = (fr * HANN_Q15 + (1 << 10)) >> 11                # Q4: 1/16 de LSB, |x| < 2^19
    re = np.zeros((NF, N), np.int64); re[:, :FL] = x
    im = np.zeros((NF, N), np.int64)
    re, im = fx_fft(re, im)
    assert np.abs(re).max() < 2**31 and np.abs(im).max() < 2**31
    rf = re[:, :257].astype(np.float32); imf = im[:, :257].astype(np.float32)
    p = rf * rf + imf * imf                                # float32 como no C
    mel = p @ (mel_w * np.float32(2.0 ** -38))
    return np.log(mel + np.float32(1e-6)).astype(np.float32)
