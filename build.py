#!/usr/bin/env python3
"""Cross-builder for xreal_miniplay targeting XREAL One Pro (aarch64 glibc 2.25 + FFmpeg 6.0)."""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent

STUBS = [
    ('libc.so.6', 'GLIBC_2.17', [
        '__libc_start_main', 'printf', 'puts', 'fflush', 'stdout', 'malloc', 'free',
        'memset', 'memcpy', 'strcmp', 'strtol', 'open', 'read', 'close', 'usleep',
        'ioctl', 'signal', 'clock_gettime', '__errno_location',
    ]),
    ('libdl.so.2', 'GLIBC_2.17', ['dlopen', 'dlsym', 'dlerror']),
    ('libavformat.so.60', 'LIBAVFORMAT_60', [
        'avformat_open_input', 'avformat_find_stream_info', 'avformat_close_input',
        'av_read_frame', 'av_seek_frame',
    ]),
    ('libavcodec.so.60', 'LIBAVCODEC_60', [
        'avcodec_find_decoder', 'avcodec_alloc_context3', 'avcodec_parameters_to_context',
        'avcodec_open2', 'avcodec_free_context', 'avcodec_send_packet',
        'avcodec_receive_frame', 'avcodec_flush_buffers', 'av_packet_alloc',
        'av_packet_free', 'av_packet_unref',
    ]),
    ('libswscale.so.7', 'LIBSWSCALE_7', ['sws_getContext', 'sws_scale', 'sws_freeContext']),
    ('libavutil.so.58', 'LIBAVUTIL_58', ['av_frame_alloc', 'av_frame_free']),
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


def make_stub(clang, out_dir, soname, version, symbols):
    stem = out_dir / soname.replace('.', '_')
    lines = []
    for s in symbols:
        if s == 'stdout':
            lines.append('void *stdout;\n')
        else:
            lines.append(f'void {s}(void) {{}}\n')
    stem.with_suffix('.c').write_text(''.join(lines))
    map_file = stem.with_suffix('.map')
    map_file.write_text(f'{version} {{ global: ' + ' '.join(f'{s};' for s in symbols) + ' local: *; };\n')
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
    p.add_argument('--sysroot', default='/usr/aarch64-linux-gnu')
    p.add_argument('--ffmpeg-inc', default='/usr/include')
    p.add_argument('--output', type=Path, default=ROOT / 'dist/xreal_miniplay')
    args = p.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        stubs = td_path / 'stubs'
        stubs.mkdir()
        for soname, ver, syms in STUBS:
            make_stub(args.clang, stubs, soname, ver, syms)
        crt = td_path / 'crt_start.c'
        crt.write_text(CRT_START)
        # Copy/symlink only FFmpeg headers into an isolated include dir so host x86 headers never leak
        ff_inc = td_path / 'ff_inc'
        ff_inc.mkdir()
        search_dirs = [Path(args.ffmpeg_inc), Path('/usr/include/x86_64-linux-gnu'), Path('/usr/include/aarch64-linux-gnu'), Path('/usr/include')]
        for sub in ('libavcodec', 'libavformat', 'libavutil', 'libswscale'):
            src = next((d / sub for d in search_dirs if (d / sub).is_dir()), None)
            if src is None:
                raise FileNotFoundError(f'Missing FFmpeg header directory: {sub}')
            (ff_inc / sub).symlink_to(src)
        subprocess.run([
            args.clang, '--target=aarch64-linux-gnu', '-O2', '-nostdlib',
            '-fuse-ld=lld', '-Wall', '-Wextra', '-Werror',
            '-mcpu=cortex-a53', '-mfix-cortex-a53-835769', '-Wl,--fix-cortex-a53-843419',
            '-isystem', f'{args.sysroot}/include',
            '-I', str(ff_inc),
            '-Wl,--dynamic-linker,/lib/ld-linux-aarch64.so.1',
            '-Wl,-rpath,/usrdata/pilot/bin:/lib:/usr/lib',
            '-Wl,--no-undefined',
            str(crt), str(ROOT / 'src/xreal_miniplay.c'),
            '-L', str(stubs),
            *[f'-l:{soname}' for soname, _, _ in STUBS],
            '-o', str(args.output),
        ], check=True)
    print(f'Built {args.output} ({args.output.stat().st_size} bytes)')


if __name__ == '__main__':
    main()
