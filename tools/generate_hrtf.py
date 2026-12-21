#!/usr/bin/env python3
"""Generate 48 kHz horizontal-plane minimum-phase HRTF filters + ITD delays
from MIT KEMAR diffuse.zip (or refine an existing raw KEMAR header).

Usage:
  python3 tools/generate_hrtf.py diffuse.zip > src/xreal_hrtf_data.h
  python3 tools/generate_hrtf.py --from-raw raw_hrtf_data.h > src/xreal_hrtf_data.h

Requires NumPy (and SciPy when reading diffuse.zip).
Data: https://sound.media.mit.edu/resources/KEMAR.html
"""
import io
import re
import sys
import wave
import zipfile

import numpy as np

FS = 48000
N_FFT = 4096
HRTF_TAPS = 144
HRTF_MIN_TAPS = 96
HRTF_BASE_DELAY = 20


def load_raw_hrtf(args):
    if len(args) >= 2 and args[0] == '--from-raw':
        with open(args[1]) as f:
            text = f.read()
        body = re.sub(r'/\*.*?\*/', '', text.split('xreal_hrtf[37][2][HRTF_TAPS] = {')[1])
        nums = list(map(int, re.findall(r'-?\d+', body)))
        if len(nums) != 37 * 2 * HRTF_TAPS:
            raise ValueError(f'Expected {37 * 2 * HRTF_TAPS} samples, got {len(nums)}')
        return np.array(nums, dtype=np.float64).reshape(37, 2, HRTF_TAPS) / 32768.0

    from scipy.signal import resample_poly

    raw = np.zeros((37, 2, HRTF_TAPS), dtype=np.float64)
    with zipfile.ZipFile(args[0]) as archive:
        for idx, angle in enumerate(range(0, 181, 5)):
            with wave.open(io.BytesIO(archive.read(f'elev0/H0e{angle:03}a.wav'))) as wav:
                hrir = np.frombuffer(wav.readframes(wav.getnframes()), dtype='<i2').reshape(-1, 2)
            coefficients = resample_poly(hrir.astype(float), 160, 147, axis=0)
            coefficients = np.pad(coefficients, ((0, HRTF_TAPS - len(coefficients)), (0, 0)))
            raw[idx, 0] = coefficients[:, 0] / 32768.0
            raw[idx, 1] = coefficients[:, 1] / 32768.0
    return raw


def process_hrtf(raw_hrtf):
    freqs = np.fft.rfftfreq(N_FFT, 1.0 / FS)
    H_raw = np.fft.rfft(raw_hrtf, N_FFT, axis=-1)
    raw_mag = np.abs(H_raw)

    # 1. Extract smooth low-frequency ITD (300..1500 Hz) in samples at 48 kHz
    itd = np.zeros(37, dtype=np.float64)
    lf_mask = (freqs >= 300.0) & (freqs <= 1500.0)
    w_lf = 2.0 * np.pi * freqs[lf_mask]
    for i in range(37):
        xspec = H_raw[i, 0, lf_mask] * np.conj(H_raw[i, 1, lf_mask])
        phi = np.unwrap(np.angle(xspec))
        itd[i] = (-np.sum(w_lf * phi) / np.sum(w_lf ** 2)) * FS
    itd[0] = 0.0
    itd[36] = 0.0

    # Symmetric delays around HRTF_BASE_DELAY (in Q4 = 1/16 sample)
    # Positive angle = right side -> ear 1 (right) earlier, ear 0 (left) later.
    delays_q4 = np.zeros((37, 2), dtype=int)
    for i in range(37):
        delays_q4[i, 0] = int(round((HRTF_BASE_DELAY + 0.5 * itd[i]) * 16.0))
        delays_q4[i, 1] = int(round((HRTF_BASE_DELAY - 0.5 * itd[i]) * 16.0))

    # 2. 1/3-octave power smoothing above 400 Hz to remove narrow-band KEMAR pinna glitches
    sm_mag = raw_mag.copy()
    for k, f in enumerate(freqs):
        if f < 400.0:
            continue
        frac = 0.10 + 0.25 * min(1.0, (f - 400.0) / 2600.0)
        f_lo = f * (2.0 ** (-frac / 2.0))
        f_hi = min(FS * 0.5, f * (2.0 ** (+frac / 2.0)))
        mask = (freqs >= f_lo) & (freqs <= f_hi)
        if np.any(mask):
            sm_mag[:, :, k] = np.sqrt(np.mean(raw_mag[:, :, mask] ** 2, axis=-1))

    # 3. Horizontal-plane diffuse-field equalization (removes -8.5 dB bass rolloff and +4 dB 13 kHz peak)
    weights = np.full(37, 2.0)
    weights[0] = weights[-1] = 1.0
    weights /= np.sum(weights)
    horiz_rms = np.sqrt(np.sum(weights[:, None, None] * (sm_mag ** 2), axis=(0, 1)) / 2.0)

    g17 = 1.0 / max(horiz_rms[np.argmin(np.abs(freqs - 17000.0))], 0.25)
    eq_gain = np.ones_like(freqs)
    for k, f in enumerate(freqs):
        if f <= 17000.0:
            eq_gain[k] = 1.0 / max(horiz_rms[k], 0.25)
        else:
            eq_gain[k] = g17 * np.exp(-0.5 * ((f - 17000.0) / 2000.0) ** 2)

    eq_mag = sm_mag * eq_gain[None, None, :]

    # Flatten DC..120 Hz smoothly toward unity (clean bass, exact LFE alignment)
    for k, f in enumerate(freqs):
        if f < 120.0:
            alpha = f / 120.0
            eq_mag[:, :, k] = (1.0 - alpha) * 1.0 + alpha * eq_mag[:, :, k]

    # 4. Soft ceiling on ipsilateral HF peaks (> +2.0 dB above 2.5 kHz) for open-ear glasses
    ceil_lin = 10.0 ** (2.0 / 20.0)
    hf_blend = np.clip((freqs - 2500.0) / 2500.0, 0.0, 1.0)
    for i in range(37):
        for ear in range(2):
            mag = eq_mag[i, ear]
            excess = np.maximum(mag - ceil_lin, 0.0)
            comp = np.where(mag > ceil_lin, ceil_lin + excess / (1.0 + excess / 0.22), mag)
            eq_mag[i, ear] = mag * (1.0 - hf_blend) + comp * hf_blend

    # 5. Minimum-phase reconstruction via real cepstrum (96 taps with smooth cosine tail)
    taper = np.ones(HRTF_MIN_TAPS)
    taper[80:] = 0.5 * (1.0 + np.cos(np.pi * np.arange(16) / 16.0))
    h_min = np.zeros((37, 2, HRTF_MIN_TAPS), dtype=np.float64)
    for i in range(37):
        for ear in range(2):
            log_m = np.log(np.maximum(eq_mag[i, ear], 1e-4))
            full_log = np.concatenate([log_m, log_m[-2:0:-1]])
            cep = np.fft.ifft(full_log).real
            win = np.zeros(N_FFT)
            win[0] = 1.0
            win[1:N_FFT // 2] = 2.0
            win[N_FFT // 2] = 1.0
            h = np.fft.ifft(np.exp(np.fft.fft(cep * win))).real
            h_min[i, ear] = h[:HRTF_MIN_TAPS] * taper

    q15 = np.clip(np.rint(h_min * 32768.0), -32768, 32767).astype(int)
    return q15, delays_q4


def emit_header(q15, delays_q4):
    print('/* HRTF data: Bill Gardner and Keith Martin, MIT Media Laboratory (1994).')
    print(' * Free for use with attribution: https://sound.media.mit.edu/resources/KEMAR.html')
    print(' * Horizontal-plane equalized, 1/3-octave smoothed minimum-phase HRIRs + Q4 ITD delays. */')
    print('#ifndef XREAL_HRTF_DATA_H\n#define XREAL_HRTF_DATA_H\n#include <stdint.h>')
    print(f'enum {{ HRTF_TAPS = {HRTF_TAPS}, HRTF_MIN_TAPS = {HRTF_MIN_TAPS}, HRTF_STEP = 5, HRTF_BASE_DELAY = {HRTF_BASE_DELAY} }};')
    print('/* Per-angle ear delays in 1/16 sample (Q4) centered on HRTF_BASE_DELAY. */')
    print('static const int16_t xreal_hrtf_delay[37][2] = {')
    for idx in range(37):
        print(f'    {{{delays_q4[idx, 0]:4d}, {delays_q4[idx, 1]:4d}}}, /* {idx * 5:3d} degrees */')
    print('};')
    print('static const int16_t xreal_hrtf[37][2][HRTF_MIN_TAPS] = {')
    for idx in range(37):
        print(f'    {{ /* {idx * 5} degrees */')
        for ear in range(2):
            print('        {')
            for first in range(0, HRTF_MIN_TAPS, 16):
                print('            ' + ', '.join(map(str, q15[idx, ear, first:first + 16])) + ',')
            print('        },')
        print('    },')
    print('};\n#endif')


if __name__ == '__main__':
    raw = load_raw_hrtf(sys.argv[1:])
    q15, delays_q4 = process_hrtf(raw)
    emit_header(q15, delays_q4)
