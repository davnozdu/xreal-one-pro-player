# xreal-one-pro-player

Сверхлёгкий нативный ARM64-плеер для очков **XREAL One Pro** (Artosyn Kuiper-9411, Linux 4.9.38 aarch64), выводящий графику и видео напрямую на OLED-экраны через штатную библиотеку `/lib/libdisplayservice.so`.

## Особенности
- Бинарник **~8–12 КБ**, без внешних зависимостей (линкуется только с системными `libc.so.6` и `libdl.so.2`, подгружая `/lib/libdisplayservice.so` динамически).
- Сборка полностью автоматизирована в GitHub Actions (ARM64 `cortex-a53`, Clang + LLD).
- Работает поверх аппаратного OSD-слоя (`NRDisplayAllocOverlayFrame` / `enable_osd_vo_layer` / `send_frame_to_osd`, `960×540` ARGB8888).

## Запуск на очках (по SSH)
```bash
export LD_LIBRARY_PATH="/lib:/usr/lib:/usr/usrdata/lib:/usrdata/pilot/bin"
/usr/bin/xreal_miniplay --demo 15
```
