"""Run production timing functions on the host with simulated hardware."""
from pathlib import Path
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"


def function(file, name):
    code = (src / file).read_text()
    start = code.index("static void " + name + "(")
    return code[start:code.index("\n}", start) + 2]


code = (src / "xreal_miniplay.c").read_text()
worker = code[code.index("static int pose_changed"):code.index("static struct wear_sample get_wear_sample")]
test = """
#include <stdint.h>
#include <stdio.h>
#include <assert.h>
enum { RATE=48000, AV_TIME_BASE=1000000, CPU_FAST=1 };
struct xreal_audio { int64_t next_us; int sample_remainder; };
struct buttons { int paused; };
struct playback {
    int64_t prox_next_us, prox_off_since_us, prox_on_since_us;
    int prox_off, prox_paused, prox_override, adaptive_cpu, peek, peek_paused, cpu_step;
    struct buttons *buttons;
};
struct { int prox_screen_s, prox_pause_s; } g_cfg = {8,1};
int worn, g_live;
#include <string.h>
struct wear_sample { int worn, uncertain; int64_t at, since; };
static struct wear_sample wear_latest;
static int scenario, step, g_quit;
#define pthread_mutex_lock(x) ((void)0)
#define pthread_mutex_unlock(x) ((void)0)
int64_t now_us(void) { return 1000000LL + step*100000; }
int player_is_worn(void) { return step==0 || scenario==4 || (scenario==1 && step==14); }
int read_wear_pose(float *q, int64_t now) {
    int turn = step && (scenario==2 || ((scenario==1 || scenario==4) && step<8 && step%2));
    q[0]=turn ? .6f : 0;
    q[1]=q[2]=0;
    q[3]=turn ? .8f : 1;
    return scenario!=3;
}
static struct wear_sample get_wear_sample(int64_t now) {
    if (scenario) return wear_latest;
    static int64_t since;
    if (worn || now==1000000) since=0;
    if (!worn && !since) since=now;
    return (struct wear_sample){worn,0,now,since};
}
static void tick_test(void);
#define usleep(x) tick_test()
int (*g_disp_set_screen)(int);
#define playback_cpu_step(...) ((void)0)
#define restore_eye_layers(...) ((void)0)
#define lens_signal_peek(...) ((void)0)
#define lens_kick() ((void)0)
#define set_cpu_max_freq(...) 0
""" + function("xreal_audio.c", "advance_audio_clock") + "\n" + function(
    "xreal_miniplay.c", "poll_proximity"
) + """
""" + worker + """
static struct buttons motion_buttons;
static struct playback motion;
static void tick_test(void) {
    poll_proximity(&motion,now_us());
    int expected = (scenario==2 || scenario==3) ? step>=11 : scenario==5 && step>=16;
    assert(motion_buttons.paused==expected);
    g_quit = ++step==18;
}
int main(void) {
    for (scenario=1;scenario<=5;scenario++) {
        motion_buttons.paused=0;
        motion=(struct playback){.buttons=&motion_buttons};
        g_quit=step=0;
        wear_worker(NULL);
    }
    scenario=0;
    struct xreal_audio a = {0};
    int64_t samples = 0, old = 0;
    for (int i=0; samples < 7200LL*RATE; ++i) {
        int n = 1 + (i*37)%960;
        advance_audio_clock(&a,n);
        samples += n;
        old += (int64_t)n*AV_TIME_BASE/RATE;
        assert(a.next_us == samples*AV_TIME_BASE/RATE);
    }
    printf("Previous rounding loss: %lld us\\n",(long long)(a.next_us-old));
    struct buttons early = {0};
    struct playback player = {.buttons=&early};
    for (int i=0;i<26;i++) {
        worn = i==3 || i==10 || (i>=18 && i<=20);
        if (i==16) early.paused=0;
        poll_proximity(&player,1000000LL+i*250000);
        assert(!player.prox_off);
        assert(early.paused == ((i>=8 && i<16) || i==25));
    }
    for (int mode=0; mode<4; ++mode) {
        struct buttons b = {mode==1};
        struct playback p = {.buttons=&b};
        g_cfg.prox_pause_s = mode==2 ? 0 : 1;
        g_live = mode==3;
        for (int i=0;i<=51;i++) {
            worn = i>=49;
            poll_proximity(&p,1000000LL+i*250000);
            assert(p.prox_off == (i>=32 && i<51));
            assert(b.paused == (mode==1 || (mode==0 && i>=4 && i<51)));
        }
    }
}
"""
with tempfile.TemporaryDirectory() as tmp:
    exe = Path(tmp) / "timing"
    subprocess.run(["cc", "-x", "c", "-", "-o", exe], input=test, text=True, check=True)
    subprocess.run([exe], check=True)
