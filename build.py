#!/usr/bin/env python3
"""Cross-builder for xreal_miniplay targeting XREAL One Pro (aarch64 glibc 2.25 + FFmpeg 6.0)."""
import argparse
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parent

STUBS = [
    ('libc.so.6', 'GLIBC_2.17', [
        '__libc_start_main', 'printf', 'puts', 'fflush', 'stdout', 'malloc', 'calloc', 'realloc', 'free',
        'memset', 'memcpy', 'memmove', 'strcmp', 'strncmp', 'strlen', 'strchr', 'strrchr', 'strtol', 'strtod', 'strstr', 'open', 'read', 'write',
        'close', 'usleep',
        'mkdtemp', 'snprintf', 'unlink', 'rmdir', 'pipe', 'poll', 'fork', 'getpid', 'getppid', 'prctl', 'waitpid',
        'fcntl', 'flock', 'kill', '_exit', 'execl', 'execv', 'alarm', 'opendir', 'readdir', 'closedir',
        'ioctl', 'syscall', 'signal', 'clock_gettime', '__errno_location', 'mmap', 'munmap',
        'getenv', 'fopen', 'fwrite', 'fclose', 'putchar', 'fprintf', 'stderr',
        'socket', 'bind', 'connect', 'setsockopt', 'access', 'send', 'recv',
        'pwrite', 'ftruncate', 'getaddrinfo', 'freeaddrinfo', 'strcspn', 'fgets', 'inet_pton', 'getsockopt', 'sleep',
    ]),
    ('libdl.so.2', 'GLIBC_2.17', ['dlopen', 'dlsym', 'dlerror', 'dladdr']),
    ('libm.so.6', 'GLIBC_2.17', ['exp', 'atan2', 'tan', 'cos', 'sin', 'lround', 'sqrt', 'pow']),
    ('libpthread.so.0', 'GLIBC_2.17', [
        'pthread_create', 'pthread_join', 'pthread_detach',
        'pthread_mutex_init', 'pthread_mutex_destroy', 'pthread_mutex_lock', 'pthread_mutex_unlock',
        'pthread_cond_init', 'pthread_cond_destroy', 'pthread_cond_wait', 'pthread_cond_timedwait',
        'pthread_cond_broadcast', 'pthread_condattr_init', 'pthread_condattr_destroy',
        'pthread_condattr_setclock',
    ]),
    ('libavformat.so.60', 'LIBAVFORMAT_60', [
        'avformat_new_stream', 'avio_read_partial', 'avformat_alloc_context', 'avformat_open_input', 'av_find_input_format', 'avformat_find_stream_info', 'avformat_close_input',
        'av_read_frame', 'av_seek_frame', 'av_find_best_stream',
    ]),
    ('libavcodec.so.60', 'LIBAVCODEC_60', [
        'avcodec_find_decoder', 'avcodec_find_decoder_by_name', 'avcodec_alloc_context3',
        'avcodec_parameters_to_context',
        'av_parser_init', 'av_parser_close', 'av_parser_parse2', 'av_new_packet', 'avcodec_open2', 'avcodec_free_context', 'avcodec_send_packet',
        'avcodec_receive_frame', 'avcodec_flush_buffers', 'av_packet_alloc',
        'av_packet_free', 'av_packet_unref', 'avcodec_parameters_copy',
        'av_bsf_get_by_name', 'av_bsf_alloc', 'av_bsf_init', 'av_bsf_send_packet',
        'av_bsf_receive_packet', 'av_bsf_flush', 'av_bsf_free',
    ]),
    ('libswscale.so.7', 'LIBSWSCALE_7', ['sws_getCachedContext', 'sws_scale', 'sws_freeContext']),
    ('libavutil.so.58', 'LIBAVUTIL_58', [
        'av_frame_alloc', 'av_frame_free', 'av_channel_layout_compare', 'av_channel_layout_copy', 'av_dict_get', 'av_dict_set', 'av_dict_free', 'av_rescale_q', 'av_rescale_rnd', 'av_fast_malloc', 'av_mallocz', 'av_free',
    ]),
    ('libswresample.so.4', 'LIBSWRESAMPLE_4', [
        'swr_alloc_set_opts2', 'swr_init', 'swr_close', 'swr_free', 'swr_get_out_samples', 'swr_convert',
    ]),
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
    p.add_argument('--launcher', action='store_true', help='build the standalone runner for the installed player')
    p.add_argument('--output', type=Path)
    args = p.parse_args()
    output = args.output or ROOT / ('dist/xreal_standalone' if args.launcher else 'dist/xreal_miniplay')
    libraries = STUBS[:1] if args.launcher else STUBS
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as td:
        td_path = Path(td)
        stubs = td_path / 'stubs'
        stubs.mkdir()
        for soname, ver, syms in libraries:
            make_stub(args.clang, stubs, soname, ver, syms)
        crt = td_path / 'crt_start.c'
        crt.write_text(CRT_START)
        # Copy/symlink only FFmpeg headers into an isolated include dir so host x86 headers never leak
        ff_inc = td_path / 'ff_inc'
        ff_inc.mkdir()
        search_dirs = [Path(args.ffmpeg_inc), Path('/usr/include/x86_64-linux-gnu'), Path('/usr/include/aarch64-linux-gnu'), Path('/usr/include')]
        if args.launcher:
            sources = ['xreal_standalone.c', 'xreal_display_session.c']
        else:
            sources = ['xreal_miniplay.c', 'xreal_fastseek.c', 'xreal_audio.c', 'xreal_scale.c', 'xreal_vdec.c', 'xreal_imu.c', 'xreal_warp.c']
            for sub in ('libavcodec', 'libavformat', 'libavutil', 'libswscale', 'libswresample'):
                src = next((d / sub for d in search_dirs if (d / sub).is_dir()), None)
                if src is None:
                    raise FileNotFoundError(f'Missing FFmpeg header directory: {sub}')
                (ff_inc / sub).symlink_to(src)
        subprocess.run([
            args.clang, '--target=aarch64-linux-gnu', '-std=gnu17', '-O2', '-nostdlib',
            '-fuse-ld=lld', '-Wall', '-Wextra', '-Werror',
            '-mcpu=cortex-a53', '-mfix-cortex-a53-835769', '-Wl,--fix-cortex-a53-843419',
            '-isystem', f'{args.sysroot}/include',
            '-I', str(ff_inc),
            '-Wl,--dynamic-linker,/lib/ld-linux-aarch64.so.1',
            '-Wl,--disable-new-dtags,-rpath,/usrdata/opt/ffmpeg60/lib:/usrdata/pilot/bin:/lib:/usr/lib',
            '-Wl,--no-undefined',
            *([] if args.launcher else [f'-Wl,--export-dynamic-symbol={name}' for name in (
                'select', 'h264_find_nal_unit', 'h265_find_nal_unit', 'h264_nal_to_rbsp', 'h265_nal_to_rbsp')]),
            str(crt), *[str(ROOT / 'src' / source) for source in sources],
            '-L', str(stubs),
            *[f'-l:{soname}' for soname, _, _ in libraries],
            '-o', str(output),
        ], check=True)
    print(f'Built {output} ({output.stat().st_size} bytes)')


if __name__ == '__main__':
    main()
