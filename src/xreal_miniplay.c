/*
 * xreal_miniplay — ultra-lightweight ARM64 direct-to-OLED player for XREAL One Pro.
 * Renders directly onto both OLED eyes via libdisplayservice.so OSD hardware layer
 * (NRDisplayAllocOverlayFrame + enable_osd_vo_layer + send_frame_to_osd).
 * Works WHILE Pilot is running (no display re-init needed, OLEDs stay powered).
 */
typedef unsigned long u64;
typedef unsigned int u32;
typedef unsigned char u8;

extern int __libc_start_main(int (*main)(int, char **), int argc, char **argv,
                             void (*init)(void), void (*fini)(void),
                             void (*rtld_fini)(void), void *stack_end);
extern void *dlopen(const char *filename, int flag);
extern void *dlsym(void *handle, const char *symbol);
extern char *dlerror(void);
extern void *memset(void *s, int c, u64 n);
extern int usleep(u32 usec);
extern int printf(const char *fmt, ...);
extern long strtol(const char *s, char **end, int base);

struct __attribute__((packed)) overlay_frame {
    u32 width;     /* +0x00 */
    u32 height;    /* +0x04 */
    u32 format;    /* +0x08: 3 -> pixfmt 9 (ARGB8888) */
    u64 vir_addr;  /* +0x0c: filled by NRDisplayAllocOverlayFrame */
    u32 size;      /* +0x14: filled by NRDisplayAllocOverlayFrame */
    void *priv;    /* +0x18: filled by NRDisplayAllocOverlayFrame */
    u8 pad[64];
};

static void render_argb_demo(u32 *px, int w, int stride_px, int h, int frame_idx) {
    static const u32 bars[8] = {
        0xFFFFFFFFu, /* White */
        0xFFFFFF00u, /* Yellow */
        0xFF00FFFFu, /* Cyan */
        0xFF00FF00u, /* Green */
        0xFFFF00FFu, /* Magenta */
        0xFFFF0000u, /* Red */
        0xFF0000FFu, /* Blue */
        0xFF202020u, /* Dark grey */
    };
    int shift = (frame_idx * 10) % w;
    int bw = w / 8;
    int bx = (frame_idx * 14) % (w - 140);
    int by = (h / 3) + ((frame_idx * 6) % (h / 3));
    for (int r = 0; r < h; r++) {
        u32 *row = px + r * stride_px;
        int border = (r < 6 || r >= h - 6);
        int in_by = (r >= by && r < by + 90);
        for (int c = 0; c < w; c++) {
            if (border || c < 6 || c >= w - 6) {
                row[c] = 0xFFFFFFFFu;
            } else if (in_by && c >= bx && c < bx + 120) {
                row[c] = 0xFFFFFFFFu;
            } else {
                int idx = ((c + shift) % w) / bw;
                row[c] = bars[idx & 7];
            }
        }
    }
}

int main(int argc, char **argv) {
    int secs = 12;
    if (argc >= 3) secs = (int)strtol(argv[2], 0, 10);
    else if (argc == 2 && argv[1][0] >= '0' && argv[1][0] <= '9') secs = (int)strtol(argv[1], 0, 10);
    if (secs < 1) secs = 12;

    void *h = dlopen("/lib/libdisplayservice.so", 1 | 256);
    if (!h) {
        printf("dlopen libdisplayservice.so failed: %s\n", dlerror());
        return 1;
    }
    int (*sys_init)(void) = (int (*)(void))dlsym(h, "AR_MPI_SYS_Init");
    int (*alloc_ov)(void *) = (int (*)(void *))dlsym(h, "NRDisplayAllocOverlayFrame");
    int (*dealloc_ov)(void *) = (int (*)(void *))dlsym(h, "NRDisplayDeallocOverlayFrame");
    int (*en_osd)(int, int, int, int, int, int) = (int (*)(int, int, int, int, int, int))dlsym(h, "enable_osd_vo_layer");
    int (*dis_osd)(int) = (int (*)(int))dlsym(h, "disable_osd_vo_layer");
    int (*send_osd)(int, void *) = (int (*)(int, void *))dlsym(h, "send_frame_to_osd");
    if (!alloc_ov || !en_osd || !send_osd) {
        printf("Missing symbols\n");
        return 1;
    }
    if (sys_init) printf("AR_MPI_SYS_Init=0x%x\n", sys_init());

    int W = 960, H = 540;
    struct overlay_frame ov;
    memset(&ov, 0, sizeof(ov));
    ov.width = (u32)W;
    ov.height = (u32)H;
    ov.format = 3; /* -> pixfmt 9 (ARGB8888) */

    int arc = alloc_ov(&ov);
    printf("NRDisplayAllocOverlayFrame=%d vir=0x%lx size=%u priv=%p\n",
           arc, ov.vir_addr, ov.size, ov.priv);
    if (arc != 0 || !ov.vir_addr || !ov.priv) {
        return 1;
    }

    /* Center 960x540 on 1920x1080 OLED (x=480, y=270), pixfmt=11 (ARGB8888) */
    int stride_px = (int)(ov.size / (u32)(H * 4));
    if (stride_px < W) stride_px = W;
    int e0 = en_osd(0, 480, 270, W, H, 11);
    int e1 = en_osd(1, 480, 270, W, H, 11);
    printf("enable_osd_vo_layer(0)=0x%x (1)=0x%x stride_px=%d\n", e0, e1, stride_px);

    render_argb_demo((u32 *)ov.vir_addr, W, stride_px, H, 0);
    int s0 = send_osd(0, ov.priv);
    int s1 = send_osd(1, ov.priv);
    printf("send_osd(0)=0x%x (1)=0x%x\n", s0, s1);

    if (s0 == 0 || s1 == 0) {
        int fps = 30;
        int total = fps * secs;
        printf("Streaming %d frames (%dx%d ARGB8888) directly to OLEDs at %d fps...\n",
               total, W, H, fps);
        for (int i = 1; i < total; i++) {
            render_argb_demo((u32 *)ov.vir_addr, W, stride_px, H, i);
            send_osd(0, ov.priv);
            send_osd(1, ov.priv);
            usleep(33333);
        }
        printf("Done.\n");
    }

    if (dis_osd) { dis_osd(0); dis_osd(1); }
    if (dealloc_ov) dealloc_ov(&ov);
    return (s0 == 0 || s1 == 0) ? 0 : 1;
}

__attribute__((naked)) void _start(void) {
    __asm__ volatile(
        "mov x29, #0\n"
        "mov x30, #0\n"
        "ldr x1, [sp]\n"
        "add x2, sp, #8\n"
        "adrp x0, main\n"
        "add x0, x0, :lo12:main\n"
        "mov x3, #0\n"
        "mov x4, #0\n"
        "mov x5, #0\n"
        "mov x6, sp\n"
        "b __libc_start_main\n"
    );
}
