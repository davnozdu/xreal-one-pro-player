#!/usr/bin/env python3
"""Zero-sysroot ARM64 cross-builder for xreal_miniplay (Clang + LLD)."""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent
LIBC_SYMS = [
    '__libc_start_main', 'printf', 'puts', 'malloc', 'free', 'memset',
    'open', 'read', 'close', 'usleep', 'strcmp', 'strtol',
]
LIBDL_SYMS = ['dlopen', 'dlsym', 'dlerror']


def make_stub(clang, out_dir, soname, symbols):
    stem = out_dir / soname.replace('.', '_')
    stem.with_suffix('.c').write_text(''.join(f'void {s}(void) {{}}\n' for s in symbols))
    map_file = stem.with_suffix('.map')
    map_file.write_text('GLIBC_2.17 { global: ' + ' '.join(f'{s};' for s in symbols) + ' local: *; };\n')
    subprocess.run([
        clang, '--target=aarch64-linux-gnu', '-shared', '-nostdlib', '-fPIC',
        '-fno-builtin', '-w', '-fuse-ld=lld',
        str(stem.with_suffix('.c')),
        f'-Wl,-soname,{soname}',
        f'-Wl,--version-script,{map_file}',
        '-o', str(out_dir / soname),
    ], check=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--clang', default='clang')
    p.add_argument('--output', type=Path, default=ROOT / 'dist/xreal_miniplay')
    args = p.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as td:
        stubs = Path(td)
        make_stub(args.clang, stubs, 'libc.so.6', LIBC_SYMS)
        make_stub(args.clang, stubs, 'libdl.so.2', LIBDL_SYMS)
        subprocess.run([
            args.clang, '--target=aarch64-linux-gnu', '-O2', '-nostdlib', '-nostdlibinc',
            '-fuse-ld=lld', '-Wall', '-Wextra', '-Werror',
            '-mcpu=cortex-a53', '-mfix-cortex-a53-835769', '-Wl,--fix-cortex-a53-843419',
            '-Wl,--dynamic-linker,/lib/ld-linux-aarch64.so.1', '-Wl,--no-undefined',
            str(ROOT / 'src/xreal_miniplay.c'),
            '-L', str(stubs), '-l:libc.so.6', '-l:libdl.so.2',
            '-o', str(args.output),
        ], check=True)
    print(f'Built {args.output} ({args.output.stat().st_size} bytes)')


if __name__ == '__main__':
    main()
