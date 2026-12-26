"""Check CPU transitions with a simulated playback clock and sysfs writer."""
from pathlib import Path
import subprocess
import tempfile

source = (Path(__file__).resolve().parents[1] / "src/xreal_miniplay.c").read_text()
policy = source[source.index("static const char *const playback_frequencies"):
                source.index("static void report_stream(", source.index("static void tune_playback_cpu("))]
# Replace the device config reader, but exercise the real game governor.
policy = (policy[:policy.index("static int depth3d_enabled(")]
          + policy[policy.index("static int playback_cpu_floor("):])
test = """
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <assert.h>
enum { AUDIO_STEREO, AUDIO_3D, AUDIO_HEAD, XREAL_DOF_OFF=0 };
struct buttons { int paused, menu_open; };
struct playback {
    int cpu_floor, audio_channels, adaptive_cpu, cpu_step, have_frame;
    int64_t cpu_headroom_since, cpu_hold_until, paused_at_us;
    int game_step, game_behind, game_skipped;
    int64_t game_hold_until, game_check_us;
    struct buttons *buttons;
};
static struct { int audio_mode, dof_mode; } g_cfg;
static int g_no_audio, g_imu;
static int depth, backlog;
static int depth3d_enabled(void) { return depth; }
#define ioctl(fd, request, result) (*(result) = backlog, 0)
static int64_t clock_us;
static int64_t now_us(void) { return clock_us; }
static int set_cpu_max_freq(const char *s, char *prev, size_t n) { return 0; }
""" + policy + """
int main(void) {
    struct buttons b = {0};
    struct playback p = {.buttons=&b, .adaptive_cpu=1, .have_frame=1,
        .cpu_step=CPU_FAST, .cpu_floor=1, .audio_channels=2};
    g_cfg.audio_mode=AUDIO_3D;
    for (clock_us=1;clock_us<7000000;clock_us+=33333)
        tune_playback_cpu(&p,clock_us+16000,33333);
    assert(p.cpu_step==1);
    p.audio_channels=8;
    tune_playback_cpu(&p,clock_us+16000,33333);
    assert(p.cpu_step==2);
    tune_playback_cpu(&p,clock_us-5000,33333);
    assert(p.cpu_step==CPU_FAST);
    playback_cpu_drop(&p);
    assert(p.cpu_hold_until==clock_us+5000000);
    clock_us+=33333;
    playback_cpu_drop(&p);
    assert(p.cpu_hold_until==clock_us+10000000);
    for (;clock_us<p.cpu_hold_until;clock_us+=33333) {
        tune_playback_cpu(&p,clock_us+16000,33333);
        assert(p.cpu_step==CPU_FAST);
    }
    tune_playback_cpu(&p,clock_us+16000,33333);
    assert(p.cpu_step==CPU_FAST-1);
    p.cpu_floor=CPU_SW_HD;
    boost_playback_cpu(&p);
    assert(p.cpu_step==CPU_SW_HD);

    p.game_step = CPU_GAME;
    tune_game_cpu(&p, 0);
    clock_us += 3000001;
    tune_game_cpu(&p, 0);
    assert(p.cpu_step == CPU_GAME);
    backlog = 128;
    for (int i=0; i<6; i++) tune_game_cpu(&p, 0);
    assert(p.cpu_step == CPU_SW_HD);
    backlog = 0;
    depth = 1;
    clock_us += 10000001;
    tune_game_cpu(&p, 0);
    assert(p.cpu_step == CPU_SW_HD);
    depth = 0;
    clock_us += 1000001;
    tune_game_cpu(&p, 0);
    assert(p.cpu_step == CPU_GAME);
    clock_us += 1000001;
    tune_game_cpu(&p, 3);
    assert(p.cpu_step == CPU_SW_HD);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "cpu"
    subprocess.run(["cc", "-x", "c", "-", "-o", exe], input=test, text=True, check=True)
    subprocess.run([exe], check=True)
