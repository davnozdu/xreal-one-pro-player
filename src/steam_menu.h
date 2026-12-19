/* A separate process owns the OLED only while choosing or pairing a host.
 * The PIN comes over an anonymous socket, never the command line. */
static int steam_menu(int argc, char **argv) {
    if (argc < 4 || argc > 13) return 1;
    int pin = !strcmp(argv[1], "--steam-pin");
    char code[5] = {0};
    if (pin && read(0, code, 4) != 4) return 1;
    signal(SIGTERM, on_sig);
    signal(SIGINT, on_sig);
    g_live = 0;
    g_rgb565 = 1;
    struct display d = {.pool = -1};
    int fd = -1, result = 1;
    int restore = game_dp_mode(1);
    if (open_display(&d, 0, OLED_WIDTH, OLED_HEIGHT, 0)) goto done;
    fd = open("/dev/input/event0", O_RDONLY | O_NONBLOCK);
    if (fd < 0 || ioctl(fd, EVIOCGRAB_REQ, 1)) goto done;
    int cursor = 0, count = argc - 3, dirty = 1;
    int64_t deadline = !strcmp(argv[1], "--steam-auto") ? now_us()+3000000 : 0;
    while (!g_quit && getppid() != 1) {
        if (dirty) {
            dirty = 0;
            d.current = (d.current + 1) % d.num_buffers;
            fill_panel(&d, 0, 0, d.width, d.height, 0);
            int x = (d.width - 1280)/2, y = (d.height - 240 - count*64)/2;
            fill_panel(&d, x, y, 1280, 240 + count*64, 24);
            draw_text(&d, x+48, y+40, "STEAM LINK", 24);
            draw_text(&d, x+48, y+94, argv[2], 49);
            for (int i=0; i<count; ++i) {
                int row = y+152+i*64;
                if (i == cursor) fill_panel(&d, x+30, row-14, 1220, 54, 80);
                draw_text(&d, x+54, row, argv[3+i], 48);
            }
            if (pin) draw_text(&d, x+1000, y+152, code, 4);
            draw_text(&d, x+48, y+176+count*64, pin ? "ALT  CANCEL" :
                deadline ? "AUTO PLAY   +/- CHANGE   X OK   ALT EXIT" : "+/- SELECT     X OK     ALT EXIT", 48);
            flush_display_frame(&d);
            if (show_frame(&d)) break;
        }
        if (deadline && now_us() >= deadline) { result = 10; break; }
        struct input_event_64 ev;
        if (read(fd,&ev,sizeof(ev)) != sizeof(ev)) { usleep(10000); continue; }
        if (ev.type != EV_KEY || ev.value != 1) continue;
        if (ev.code == KEY_ALT_CODE) break;
        if (pin) continue;
        if (ev.code == KEY_MODE_CODE) { result = 10 + cursor; break; }
        if (ev.code == KEY_UP_CODE || ev.code == KEY_DOWN_CODE) {
            cursor = (cursor + (ev.code == KEY_UP_CODE ? count-1 : 1)) % count;
            deadline = 0;
            dirty = 1;
        }
    }
done:
    if (fd >= 0) close(fd);
    close_display(&d);
    if (restore) game_dp_mode(0);
    return result;
}
