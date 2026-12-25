/* Included by xreal_vdec.c. Only the playback thread publishes; the
 * decoder thread remains the sole owner of vendor release calls. */
static struct xreal_frame_shm *open_scanout(void) {
    int fd = open(XREAL_FRAME_SHM, O_RDWR | O_CREAT | O_NOFOLLOW, 0644);
    if (fd < 0) return NULL;
    void *p = MAP_FAILED;
    if (!ftruncate(fd, 4096))
        p = mmap(NULL, 4096, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    close(fd);
    return p == MAP_FAILED ? NULL : p;
}

static void stop_scanout(struct xreal_vdec *d) {
    struct xreal_frame_shm *fs = d->scanout;
    if (!fs) return;
    if (fs->pid == getpid() && fs->active)
        __atomic_store_n(&fs->active, 0, __ATOMIC_RELEASE);
    /* Match libxrealcomp's handoff to the dummy frame on exit. */
    if (d->published) usleep(60000);
    munmap(fs, 4096);
    printf("[game] XRF1 direct frames: %u\n", d->published);
    d->scanout = NULL;
    d->published = 0;
}

int xreal_vdec_publish(struct xreal_vdec *d, const AVFrame *frame) {
    if (!d || !d->live_zero || d->current_slot < 0 || d->width != 1920 ||
        d->height != 1080 || d->fps < 50 || d->fps > 60)
        return 0;
    struct vdec_slot *s = &d->slots[d->current_slot];
    /* H.264 pictures have 1088 rows in memory, HEVC ones 1080. */
    uint32_t rows = (uintptr_t)s->pu == (uintptr_t)s->py + 1920*1080 ? 1080 : 1088;
    uint32_t bytes = 1920*rows*3/2;
    if (!s->held || s->py != frame->data[0] || s->sy != 1920 || s->suv != 960 ||
        s->hw.size < bytes || !s->scanout_layout ||
        (uintptr_t)s->pu != (uintptr_t)s->py + 1920*rows ||
        (uintptr_t)s->pv != (uintptr_t)s->pu + 960*rows/2 ||
        s->hw.physical_address < 0x33000000 ||
        s->hw.physical_address > 0x40000000 - bytes) return 0;
    if (!d->scanout) d->scanout = open_scanout();
    struct xreal_frame_shm *fs = d->scanout;
    if (!fs || (fs->active && fs->pid != getpid()) ||
        (fs->magic && fs->magic != XREAL_FRAME_MAGIC)) return 0;

    /* XRF1 polls every 4 ms and has no fence. Keep the visible surface
     * plus two predecessors. On bursts use the compositor's copy path
     * until the oldest has been superseded for at least 20 ms. */
    unsigned pos = d->published % 3;
    if (d->published >= 3 && vdec_now_us() - d->replaced[pos] < 20000)
        return 0;
    uint32_t odd = fs->seq | 1u;
    fs->seq = odd;
    __sync_synchronize();
    fs->magic = XREAL_FRAME_MAGIC;
    fs->pid = getpid();
    fs->w = 1920;
    fs->h = 1080;
    fs->stride_y = 1920;
    fs->stride_c = 960;
    fs->pa_y = (uint32_t)s->hw.physical_address;
    fs->pa_u = fs->pa_y + 1920*rows;
    fs->pa_v = fs->pa_u + 960*rows/2;
    fs->fmt = 2;
    fs->frame++;
    fs->active = 1;
    __atomic_store_n(&fs->seq, odd + 1, __ATOMIC_RELEASE);
    /* dpgdc sleeps on seq. Without the wake it sees the frame only at its 4 ms timeout. */
    syscall(SYS_futex, &fs->seq, FUTEX_WAKE, 1, NULL, NULL, 0);
    d->replaced[(pos + 2) % 3] = vdec_now_us();
    pthread_mutex_lock(&d->lock);
    if (d->published >= 3) free_slot(d, d->pinned[pos]);
    d->pinned[pos] = d->current_slot;
    d->current_slot = -1;
    d->published++;
    pthread_cond_broadcast(&d->cond);
    pthread_mutex_unlock(&d->lock);
    return 1;
}
