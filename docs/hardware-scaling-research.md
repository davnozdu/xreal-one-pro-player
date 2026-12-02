# Исследование аппаратного масштабирования на XREAL One Pro (Artosyn Kuiper-9411)

Дата: 2026-12-02  
Цель: перенести масштабирование (отдаление экрана `DISTANCE: 2.00..6.00 m`) и/или конвертацию YUV420p с CPU (4× Cortex-A53) на выделенный аппаратный блок SoC Kuiper-9411.

---

## 1. Известные аппаратные блоки в прошивке (`/usr/lib/libmpi_*.so`, `/usr/lib/libhal_*.so`, `/lib/libdisplayservice.so`)

| Блок | Библиотеки | Назначение |
|---|---|---|
| **GDC0 / GDC1** | `/lib/libdisplayservice.so`, `/usr/lib/libmpi_gdc.so`, `/usr/lib/libhal_gdc.so` | Аппаратная коррекция дисторсии, 3×3 гомография (масштаб + сдвиг + 3DoF), подключены напрямую к line-buffer `VO0`/`VO1` |
| **VGS** | `/usr/lib/libmpi_vgs.so`, `/usr/lib/libhal_vgs.so` | Video Graphics Subsystem (`AR_MPI_VGS_AddScaleTask`, `Cover`, `OSD`, `Rotation`) — MMZ → MMZ |
| **SCALER** | `/usr/lib/libmpi_scaler.so`, `/usr/lib/libhal_scaler.so` | Выделенный скейлер (`AR_MPI_SCALER_CropResize`, `AR_MPI_SCALER_SetFrequency`) |
| **GE2D** | `/usr/lib/libhal_ge2d.so` | 2D-блиттер (`ar_hal_ge2d_stretch_blit`) |
| **VO (layers 1 & 17)** | `/usr/lib/libmpi_vo.so`, `/usr/lib/libhal_vo.so` | Аппаратный вывод на OLED (`AR_MPI_VO_SetVideoLayerAttr`, `AR_MPI_VO_SetChnAttr`, принимает `YUV420p=23`, `RGB565=2`, `ARGB8888=11`) |
| **NPU** | `/usr/lib/libmpi_npu.so`, `/usr/lib/libhal_npu.so` | Нейросетевой ускоритель (ML inference, не подходит для видео-ресайза) |

---

## 2. Результаты дизассемблирования и реальных замеров на очках

### 2.1. `VGS` (`AR_MPI_VGS_AddScaleTask` в `libmpi_vgs.so`)
- **Дизассемблирование:**
  - `VGS_TASK_ATTR_S`: `stImgIn` (`+0x000`, `0x288` байт), `stImgOut` (`+0x288`, `0x288` байт).
  - Поля `VIDEO_FRAME_INFO_S`: `width (+0x04)`, `height (+0x08)`, `pixel_format (+0x10)`, `video_format (+0x18)`, `compress_mode (+0x20)`, `stride[0..2] (+0x3c/0x40/0x44)`, `phy_addr[0..2] (+0xd0/0xd8/0xe0)`, `vir_addr[0..2] (+0x100/0x108/0x110)`.
  - Поддерживаемые форматы: `0x17` (23 = YUV420p), `0x1d` (29 = NV12), `0x0b` (11 = ARGB8888), `0x09` (ARGB4444), `0x08` (ARGB1555), `0x22` (YUV400), `0x38` (RGB888). **RGB565 (`0x02`) не поддерживается.**
- **Реальный тест на очках (`1920×1080 YUV420p` → `1280×720 YUV420p` по центру `1920×1080` в MMZ):**
  ```
  SYS_Init -> 0x0
  run 0: begin=0x0 scale=0x0 end=0x0 dt=133391 us | border=16 center=200
  run 1: begin=0x0 scale=0x0 end=0x0 dt=125692 us | border=16 center=200
  run 2: begin=0x0 scale=0x0 end=0x0 dt=125709 us | border=16 center=200
  run 3: begin=0x0 scale=0x0 end=0x0 dt=125667 us | border=16 center=200
  run 4: begin=0x0 scale=0x0 end=0x0 dt=125349 us | border=16 center=200
  ```
- **Вывод:** работает корректно (MMZ → MMZ, правильные пиксели `border=16 center=200`), **но 125.5 мс на кадр (~8 FPS)** — для видео 25–60 FPS не подходит.

### 2.2. `AR_MPI_SCALER` (`ar_hal_scaler_crop_resize` в `libhal_scaler.so`)
- **Дизассемблирование:**
  - `AR_MPI_SCALER_CropResize` — прямой tail-call в `ar_hal_scaler_crop_resize` → `ar_hal_scaler_rpc_crop_resize` → `ar_hal_scaler_process_frame`.
  - `AR_SCALER_IMAGE_S` (`0x58` байт): `format (+0x04)`, `width (+0x08)`, `height (+0x0c)`, `plane_num (+0x10)`, плоскости `+0x20/+0x30/+0x40/+0x50` (`{uint32_t phys, uint32_t stride}`, stride кратен 16).
- **Реальный тест на очках:**
  - Вызов `ar_hal_scaler_crop_resize` зависает в RPC к RTOS/DSP (требует активного камерного/ISP контекста).
- **Вывод:** для standalone видеоплеера непригоден.

### 2.3. `GDC` (`NRGdcInit` / `NRGdcProcess` / `do_gdc_process` в `libdisplayservice.so`)
- **Тест #1 (`gdc_probe` через `NRDisplayConfigService({4,1,0})`):**
  ```
  DisplayClient E: __initVoDevice[461] init dsi lvds failed  -2146467576! (0x800f8108 = ALREADY_ENABLED)
  DisplayClient E: initMppVo[534] init mpp vo failed
  NRDisplayConfigService -> 1
  ```
  Причина: `VO0`/`VO1` DSI/LVDS уже инициализированы `pilot`/`media_service`, повторный вызов `NRDisplayConfigService` возвращает ошибку.
- **Дизассемблирование `NRGdcInit` (`0xc968`) и `NRGdcProcess` (`0xcb40`):**
  - `NRGdcInit` **не проверяет** флаг `ctx + 0x1180` и напрямую вызывает `mpp_gdc_init`.
  - `NRGdcProcess` проверяет `ctx + 0x1180 == 1`, после чего вызывает экспортируемую функцию **`do_gdc_process(req, need_reset)`**.
- **Тест #2 (`gdc_direct_probe`: `NRGdcInit` + `do_gdc_process` напрямую, в обход `NRDisplayConfigService`):**
  - При работающем `pilot` блокируется на захваченных GDC0/GDC1; при `SIGSTOP` `pilot` — `libdisplayservice.so` блокируется в конструкторе `my_init_function` на IPC с `displayservice`.
  - **Вывод:** аппаратный GDC требует полного владения `displayservice`/VO без `pilot` (полная остановка `pilot` + переинициализация `VO0`/`VO1`), что конфликтует со штатным режимом `pilot`/DisplayPort.

---

## 3. Почему сейчас при 4 потоках NEON очкам всё ещё «тяжело» и как реально снизить нагрузку

Проверил текущий пайплайн `play_video()` в `xreal_miniplay.c`:
1. `VDEC` декодирует кадр в MMZ (`YUV420p`, 3.1 МБ) → `xreal_vdec_next()` копирует его в Linux RAM (`AVFrame`).
2. `xreal_scale_yuv420_rgb565()` будит **все 4 ядра Cortex-A53** (`SCALE_THREADS = 4`) для конвертации + ресайза в промежуточный буфер `image->pixels` (4.1 МБ).
3. `compose_video()` делает **лишний `memcpy` 4.1 МБ + очистку полей** в `d->cached_pixels[b]` на каждом кадре (режим `g_direct` сейчас включён только для `g_live`, хотя при `GYRO: OFF` сдвиг `dx=dy=0` и промежуточный буфер не нужен!).
4. `flush_display_frame()` сбрасывает 4.1 МБ кэша в DDR.

### Что можно сделать дальше (без поломки `pilot`/DP)
1. **Включить `g_direct` для Plex/YouTube при `GYRO: OFF`** — полностью убирает `compose_video()` (-4.1 МБ копирования на каждый кадр).
2. **Снизить `SCALE_THREADS` с 4 до 2** — оставляет 2 ядра Cortex-A53 в простое (меньше пикового тока и нагрева), при этом 1080p скейлится за ~4–5 мс при бюджете кадра 33–40 мс.
3. **Zero-copy `VDEC YUV420p → VO layers 1 & 17` при `DISTANCE = 2.00 m`** (как уже сделано в `play_zero_copy()` для live) — **0% CPU** на конвертацию и копирование при полном экране.
4. **Запоминание позиции в YouTube** на сервере `xreal-youtube` (SQLite + `/:/timeline` + `viewOffset`).

### 2.4. Программный 4-поточный ARM64 NEON (`xreal_scale.c`, коммит `05107c9`)
- До `05107c9`: `xreal_scale.c` отклонял `f->width > width`, из-за чего любое отдаление (`DISTANCE > 2.00 m`) падало в однопоточный `sws_scale` (~50 мс/кадр) → мгновенные тормоза.
- После `05107c9` (`vqtbl4q_u8` / `vqtbl2q_u8` на 4 потоках): тормоза исчезли, ~2–3 мс на масштабирование, но:
  - всё ещё выполняется полный пайплайн на CPU: копия VDEC MMZ → RAM (3.1 МБ) + 4 потока YUV→RGB565 (4.1 МБ) + `compose_video` копия (4.1 МБ) + `flush_cache` (4.1 МБ) = **~15 МБ DDR-трафика на каждый кадр**;
  - при 4 активных потоках ощутима нагрузка на SoC и нагрев.

---

## 4. Масштабирование силами VO и блок `mvscaler` (проверено 2026-12-02, второй системой)

Пробники: `tools/vo_scale_probe.c`, `tools/mvscaler_probe.c` (сборка: `python3 tools/build_gdc_probe.py vo_scale_probe mvscaler_probe`).

### 4.1. Почему зависают VO-пробники (важно для всех экспериментов)
- `/dev/vo`, `/dev/ar_vb`, `/dev/mvscaler_server` и т. д. — это **CUSE-устройства**, их обслуживает процесс `mpp_service.app` (`/usr/lib/libmpp_service.so`).
- Если `mpp_service` падает (в `dmesg`: `rpc_rpc_main ... unhandled level 2 translation fault`), **любой клиент VO навсегда виснет** в `request_wait_answer` (состояние `D` после `kill -9`). Помогает только переподключение очков.
- Именно это случилось с первым `/tmp/vo_scale_probe`: висящий процесс в `D` = упавший `mpp_service`.

### 4.2. VO: окно канала меньше слоя
- Если прямоугольник канала (`AR_MPI_VO_SetChnAttr`: `{priority, x, y, w, h, ...}`) не совпадает с размером слоя, VO отказывается от прямого вывода (bypass) и включает **fusion** — композицию через GE2D.
- В режиме памяти **LOW** fusion запрещён: `fusion_check_bypass` → `ar_bug_on("low memory mode must be bypass!")`, строка 1342 → **`mpp_service` падает**.
- Режим памяти = `AR_MPI_VO_SetVideoLayerAttr` `attr+0x64` (0 = DEFAULT, 1 = LOW). Плеер, `vo120_probe` и `libdisplayservice` (`enable_osd_vo_layer`) ставят 1.
- Режим **фиксируется для пары (устройство, слой) при первом включении слоя после загрузки** (`set_fusion_server_memory_mode` игнорируется, когда fusion-сервер уже запущен). Pilot включает слои 1/17 в LOW → **на слоях 1/17 масштабирование невозможно**, какой бы `attr+0x64` ни передавать.
- Слой 2/18 в DEFAULT (+ `vbtool down 6`, 78 МБ MMZ свободно): `EnableVideoLayer` возвращает 0, затем `mpp_service` падает в `ar_dma_malloc` (`ion_api.c`) — fusion в DEFAULT нужно больше DMA/CMA, чем есть (`CmaTotal: 16 MB`). Без изменения ядра/dtb путь закрыт.
- **Не делать:** `SetChnAttr` с размером, отличным от размера слоя, на включённом слое; повторять опыты с режимом памяти слоя.

### 4.3. `mvscaler` (`/usr/lib/libmpi_mvscaler.so`, `/dev/mvscaler_server`)
- Два аппаратных блока MVSCALER0/1 (IRQ 106/107), API: `AR_MPI_MVSCALER_Init/CropResize/Exit`. Перед `libmpi_mvscaler.so` нужно загрузить `libhal_mvscaler.so` с `RTLD_GLOBAL`.
- Структура `CropResize` (из `ar_hal_mvscaler_crop_resize`): `+0x04` число выходов (1–4), `+0x08` формат (4/6/7 = YUV420P → MPP 23; 0 → 24; 10 → 3; 15 → YUV400), вход с `+0x10` `{w, h, fmt, …; плоскость j: phys u32 @+0x18+16j, stride @+0x1c+16j, кратен 16}`, вход ≤ 5500 px, обрезка `+0x60 {x, y, w, h}`, выходы с `+0x70 + 0x50*i` (та же раскладка, ≤ 8191 px).
- Тест 1920×1080 → 1280×720 YUV420P (MMZ → MMZ): `Init` = 0, блок стартует (`/proc/umap/ar_irq`: `mvscaler0 3`), но статус «кадр готов» (бит 27 регистра `+8`) не приходит, **`CropResize` висит навсегда** (`mpp_service` жив, висит только клиент).
- Даже рабочий `mvscaler` почти ничего бы не дал: NEON-код совмещает уменьшение с YUV→RGB565, само уменьшение в нём почти бесплатно, а RGB565 всё равно делается на CPU.

### 4.4. Итог
| Вариант | Результат |
|---|---|
| VGS | работает, 125 мс/кадр |
| SCALER | висит (нужен камерный тракт) |
| GDC | недоступен при работающем Pilot |
| VO (окно канала) | роняет `mpp_service` (LOW у Pilot, DEFAULT не хватает CMA) |
| mvscaler | стартует, кадр не завершает |
| **NEON (`xreal_scale.c`)** | **2–3 мс, используется** |
