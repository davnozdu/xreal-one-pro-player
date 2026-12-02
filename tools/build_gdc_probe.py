#!/usr/bin/env python3
"""Cross-builder for tools/gdc_probe targeting XREAL One Pro (aarch64 glibc 2.25)."""
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CLANG = '/opt/homebrew/opt/llvm/bin/clang'
LLD = '/opt/homebrew/bin/ld.lld'

STUBS = [
    ('libc.so.6', 'GLIBC_2.17', [
        '__libc_start_main', 'printf', 'puts', 'fflush', 'stdout',
        'memset', 'memcpy', 'strcmp', 'strtol', 'strtod',
        'usleep', 'clock_gettime', 'signal',
    ]),
    ('libdl.so.2', 'GLIBC_2.17', ['dlopen', 'dlsym', 'dlerror']),
    ('libm.so.6', 'GLIBC_2.17', ['sin', 'cos']),
]

CRT_START = """
extern int main(int argc, char **argv);
extern int __libc_start_main(int (*m)(int, char **), int argc, char **argv,
                             void (*init)(void), void (*fini)(void),
                             void (*rtld_fini)(void), void *stack_end);
__attribute__((naked)) void _start(void) {
    __asm__ volatile(
        "mov x29, #0\\n"
        "mov x30, #0\\n"
        "ldr x1, [sp]\\n"
        "add x2, sp, #8\\n"
        "adrp x0, main\\n"
        "add x0, x0, :lo12:main\\n"
        "mov x3, #0\\n"
        "mov x4, #0\\n"
        "mov x5, #0\\n"
        "mov x6, sp\\n"
        "b __libc_start_main\\n"
    );
}
"""


def make_stub(out_dir: Path, soname: str, version: str, symbols: list[str]) -> None:
    stem = out_dir / soname.replace('.', '_')
    lines = ['void *stdout;\n' if s == 'stdout' else f'void {s}(void) {{}}\n' for s in symbols]
    stem.with_suffix('.c').write_text(''.join(lines))
    map_file = stem.with_suffix('.map')
    map_file.write_text(f'{version} {{ global: ' + ' '.join(f'{s};' for s in symbols) + ' local: *; };\n')
    subprocess.run([
        CLANG, '--target=aarch64-linux-gnu', '-shared', '-nostdlib', '-fPIC',
        '-fno-builtin', '-w', f'--ld-path={LLD}',
        str(stem.with_suffix('.c')),
        f'-Wl,-soname,{soname}',
        f'-Wl,--version-script,{map_file}',
        '-o', str(out_dir / soname),
    ], check=True)


def main() -> None:
    targets = sys.argv[1:] or ['gdc_probe', 'vo120_probe']
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        stubs = td_path / 'stubs'
        stubs.mkdir()
        for soname, ver, syms in STUBS:
            make_stub(stubs, soname, ver, syms)
        crt = td_path / 'crt_start.c'
        crt.write_text(CRT_START)
        for name in targets:
            out = ROOT / name
            subprocess.run([
                CLANG, '--target=aarch64-linux-gnu', '-std=gnu17', '-O2', '-nostdlib',
                '-ffreestanding', f'--ld-path={LLD}', '-Wall', '-Wextra', '-Werror',
                '-mcpu=cortex-a53', '-mfix-cortex-a53-835769', '-Wl,--fix-cortex-a53-843419',
                '-Wl,--dynamic-linker,/lib/ld-linux-aarch64.so.1',
                '-Wl,--disable-new-dtags,-rpath,/usrdata/pilot/bin:/lib:/usr/lib',
                '-Wl,--no-undefined',
                str(crt), str(ROOT / f'{name}.c'),
                '-L', str(stubs),
                *[f'-l:{soname}' for soname, _, _ in STUBS],
                '-o', str(out),
            ], check=True)
            print(f'Built {out} ({out.stat().st_size} bytes)')


if __name__ == '__main__':
    main()
