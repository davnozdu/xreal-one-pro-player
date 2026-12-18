#!/usr/bin/env python3
"""Generate 48 kHz horizontal-plane filters from MIT KEMAR diffuse.zip.

Usage: python3 tools/generate_hrtf.py diffuse.zip > src/xreal_hrtf_data.h
Requires NumPy and SciPy. Data: https://sound.media.mit.edu/resources/KEMAR.html
"""
import io
import sys
import wave
import zipfile

import numpy as np
from scipy.signal import resample_poly

print('/* HRTF data: Bill Gardner and Keith Martin, MIT Media Laboratory (1994).')
print(' * Free for use with attribution: https://sound.media.mit.edu/resources/KEMAR.html */')
print('#ifndef XREAL_HRTF_DATA_H\n#define XREAL_HRTF_DATA_H\n#include <stdint.h>')
print('enum { HRTF_TAPS = 144, HRTF_STEP = 5 };')
print('static const int16_t xreal_hrtf[37][2][HRTF_TAPS] = {')
with zipfile.ZipFile(sys.argv[1]) as archive:
    for angle in range(0, 181, 5):
        with wave.open(io.BytesIO(archive.read(f'elev0/H0e{angle:03}a.wav'))) as wav:
            hrir = np.frombuffer(wav.readframes(wav.getnframes()), dtype='<i2').reshape(-1, 2)
        coefficients = resample_poly(hrir.astype(float), 160, 147, axis=0)
        coefficients = np.pad(coefficients, ((0, 144-len(coefficients)), (0, 0)))
        coefficients = np.clip(np.rint(coefficients), -32768, 32767).astype(int)
        print(f'    {{ /* {angle} degrees */')
        for ear in range(2):
            print('        {')
            for first in range(0, 144, 16):
                print('            ' + ', '.join(map(str, coefficients[first:first+16, ear])) + ',')
            print('        },')
        print('    },')
print('};\n#endif')
