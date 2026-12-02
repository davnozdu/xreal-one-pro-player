# Полный технический разбор прошивки XREAL One Pro: гироскоп (IMU), увеличение/удаление экрана и аппаратный GDC без Pilot

**Источник данных:** дамп оригинальной прошивки XREAL One Pro (SoC Artosyn Kuiper-9411, Linux 4.9.38 aarch64), проанализированный через `objdump -d`, `nm -D` и разбор JSON-конфигов:
- `firmware-dump/bins/lib/libimu.so` (`/lib/libimu.so`, 60 КБ)
- `libs/libdisplayservice.so` (`/lib/libdisplayservice.so`, 138 КБ)
- `firmware-dump/usrdata/usrdata.tar.gz` -> `/usrdata/pilot/bin/libnr_flinger.so` (4.6 МБ)
- `conf/pilot_default_config.json`, `conf/flinger_user_config_normal.json`, `conf/pilot_user_config_normal.json`, `conf/glasses_config_dummy.json`
- `online_calibration/gyro_bias_drift_normal.json`

---

## 1. Архитектура системы без Pilot

Демон `/usrdata/pilot/bin/pilot` — это высокоуровневая оболочка (OSD-меню, 3DoF/6DoF-трекинг, композитинг `libnr_flinger.so`). Весь низкоуровневый доступ к железу вынесен в системные библиотеки в `/lib/` (rootfs), которые **не зависят от `pilot`** и могут вызываться напрямую любым нативным процессом:

| Системная библиотека | Назначение |
|---|---|
| `/lib/libimu.so` | Чтение IMU (ICM-45686) и магнитометра (MMC5603) через Linux IIO + опциональный Binder-сервер |
| `/lib/libdisplayservice.so` | Управление OLED (`VO0`/`VO1`), аппаратный warp (**GDC0/GDC1**), MMZ-память, OSD-оверлеи, Vsync, яркость, DP |
| `/lib/libxr_mpp_vb_config.so` | Конфигурация Video Buffer пулов Artosyn MPP |
| `/lib/libxreal_binder.so` | Локальный Binder IPC |
| `/lib/libproximity_sensor.so` | Датчик приближения (снятие/надевание очков) |
| `/lib/libproperty_service.so` | Системные свойства (`GetPropertyWrapper`, напр. `ro.bsp.buildtype`) |

---

## 2. Гироскоп, акселерометр и магнитометр (IMU) без Pilot

### 2.1. Аппаратная часть и пути Linux IIO
- **IMU (6-DoF):** InvenSense **ICM-45686**
- **Магнитометр (3-DoF):** Memsic **MMC5603**
- **Пути устройств:**
  - Идентификатор IMU читается из `/factory/imu_id` (строка `%s`)
  - Sysfs IMU: `/sys/bus/iio/devices/icm45600_<id>/`
  - Устройство IMU: `/dev/icm45600_<id>`
  - Sysfs магнитометра: `/sys/bus/iio/devices/mmc5603/`
  - Устройство магнитометра: `/dev/mmc5603`

### 2.2. Вариант А: напрямую через `/lib/libimu.so`
Экспортируемые функции (`nm -D libimu.so`):
```c
int NRImuSetCallback(NRImuCallback cb);
int NRImuSetCallbackExt(int mask, NRImuCallback cb); // требует mask & 0x2
int NRImuSetCallback_EIS(NRImuEisCallback cb);
int NRImuStart(void);
int NRImuStartExt(int mask);
int NRImuStop(void);
int NRImuStopExt(int mask);
int NRImuGetCapabilityInfo(void *out_info);
```

**Как `libimu.so` работает без `pilot` (проверено по `NRImuStart` @ `0x7460`):**
1. Запрашивает у `defaultServiceManager()` сервис `xreal.binderIMUService`.
2. Если `pilot` **запущен** — подключается к нему как Binder-клиент.
3. Если `pilot` **не запущен** — `libimu.so` **сама регистрирует сервис**, вызывает `init_iio_device()` (`0x6fc8`), настраивает ICM-45686 на **800 Гц** в режиме High-Resolution FIFO и запускает RT-поток (`prctl("libimu_cb")`, `SCHED_FIFO` с максимальным приоритетом `sched_get_priority_max(SCHED_FIFO)`), который через `poll()` читает `/dev/icm45600_<id>` и `/dev/mmc5603` и вызывает ваш `cb(pkt, 128)`.

**Точная структура 128-байтного пакета `NRImuDataBsp`** (проверено по `0x5f70..0x6144` в `libimu.so`):
```c
#include <stdint.h>

typedef struct __attribute__((packed)) {
    uint8_t  version;                // +0x00: 2
    uint32_t frame_id;               // +0x01: монотонный счётчик пакетов
    uint64_t hmd_sensor_time_nanos;  // +0x05: timestamp ядра IIO (нс)
    uint64_t hmd_hw_time;            // +0x0d: 16-битный счётчик FIFO датчика (big-endian -> host)
    uint32_t data_mask;              // +0x15: 0x0b = gyro|accel|temp, 0x0f = +mag, 0x04 = mag only
    int32_t  gyro_x, gyro_y, gyro_z; // +0x19: 20-bit signed << 4 (24-bit signed в int32)
    int32_t  acc_x,  acc_y,  acc_z;  // +0x25: 20-bit signed << 4 (24-bit signed в int32)
    int32_t  mag_x,  mag_y,  mag_z;  // +0x31: 16-bit unsigned в int32
    int32_t  temperature;            // +0x3d: int16 raw temperature в int32
    int32_t  gyro_num;               // +0x41: 8000 (0x1f40)
    int32_t  gyro_den;               // +0x45: 16777216 (0x01000000) -> ±4000 dps на ±2^23
    int32_t  acc_num;                // +0x49: 64 (0x40)
    int32_t  acc_den;                // +0x4d: 16777216 (0x01000000) -> ±32 g на ±2^23
    int32_t  mag_offset;             // +0x51: 32768 (0x8000)
    int32_t  mag_den;                // +0x55: 1024 (0x400)
    int32_t  temp_scale;             // +0x59: 950000 (0x000e7ef0)
    uint8_t  reserved[35];           // +0x5d..+0x7f (итого ровно 128 байт = 0x80)
} NRImuDataBsp;

typedef void (*NRImuCallback)(const NRImuDataBsp *data, int size /* 128 */);
```

Перевод в физические единицы:
- Гироскоп (град/с): `raw * (8000.0 / 16777216.0)` = `raw * (4000.0 / 8388608.0)`
- Акселерометр (g): `raw * (64.0 / 16777216.0)` = `raw * (32.0 / 8388608.0)`
- Магнитометр: `(raw - 32768.0) / 1024.0`

### 2.3. Вариант Б: напрямую через `/dev/icm45600_<id>` (без `libimu.so` и Binder)
Последовательность настройки sysfs (из `init_iio_device` @ `0x6fc8` и потока чтения @ `0x5a84..0x5c68`):
1. Прочитать матрицу ориентации датчика (3×3 int): `info_accel_matrix`, `info_anglvel_matrix`.
2. Отключить датчики: `in_accel_enable = 0`, `in_anglvel_enable = 0`.
3. Настроить буфер и High-Res режим:
   - `scan_elements/in_accel_en = 1`
   - `buffer/length` (напр. 2048)
   - `buffer/enable = 1`
   - `misc_batchmode_timeout = 0`
   - `in_high_res_mode = 1`
4. Задать шкалу и частоту:
   - `in_accel_scale = 4`, `in_accel_rate = 800`, `in_accel_enable = 1`
   - `in_anglvel_scale = 4`, `in_anglvel_rate = 800`, `in_anglvel_enable = 1`
5. (Опционально) для магнитометра `/sys/bus/iio/devices/mmc5603/`: включить `scan_elements/in_magn_{x,y,z}_en = 1`, `in_timestamp_en = 1`, `buffer/length`, `buffer/enable = 1`; читать по **16 байт** из `/dev/mmc5603` (`u16 mx, my, mz, pad; u64 ts`).
6. Читать поток байт из `/dev/icm45600_<id>` через `poll()` + `read()`:
   - Заголовок `uint16_t hdr = *(uint16_t *)p`:
     - `hdr == 1` или `2`: 24 байта (обычный режим)
     - `hdr == 3`: **32 байта** (High-Res FIFO пакет accel + gyro + temp + ts)
     - `hdr == 0x11` / `0x12`: 8 байт (служебный маркер FIFO)
   - Разбор 32-байтного пакета (`hdr == 3`, адреса `0x5f7c..0x604c`):
     ```c
     int32_t ax = ((int8_t)p[5]  << 16) | (p[6]  << 8) | (p[21] & 0xF0);
     int32_t ay = ((int8_t)p[7]  << 16) | (p[8]  << 8) | (p[22] & 0xF0);
     int32_t az = ((int8_t)p[9]  << 16) | (p[10] << 8) | (p[23] & 0xF0);
     int32_t gx = ((int8_t)p[11] << 16) | (p[12] << 8) | ((p[21] & 0x0F) << 4);
     int32_t gy = ((int8_t)p[13] << 16) | (p[14] << 8) | ((p[22] & 0x0F) << 4);
     int32_t gz = ((int8_t)p[15] << 16) | (p[16] << 8) | ((p[23] & 0x0F) << 4);
     int16_t temp = (int16_t)(((int8_t)p[17] << 8) | p[18]);
     uint16_t hw_ts = (uint16_t)((p[19] << 8) | p[20]); // big-endian
     uint64_t ts_ns = *(const uint64_t *)(p + 24);
     ```

### 2.4. Калибровка IMU
- **Температурный дрейф гироскопа (онлайн-калибровка):** `/usrdata/online_calibration/gyro_bias_drift_normal.json` — массив `{temp (°C), bias: [bx, by, bz] (rad/s)}` в диапазоне 16–51 °C (пример: `[-0.0114..-0.0138, -0.0009..-0.0028, +0.0007..+0.0014] rad/s`).
- **Заводская калибровка:** структура `IMU.device_1` в `glasses_config_dummy.json` (на живом устройстве — в `/factory/`): матрицы `gyro_calib_mat` (3×3), `accl_calib_mat` (3×3), смещения `gyro_bias`, `accel_bias`, шумы `imu_noises`.
- **Константы SensorFusion (EKF) из `libnr_perception.so`:** уже описаны в `xreal-one-pro-player/docs/pilot-3dof.md` (LPF 50 Гц, порог статики `0.03 rad/s`, коррекция гравитацией при `||a| - g| < 0.2 м/с²`).

---

## 3. Аппаратный GDC-движок и дисплейный тракт (`libdisplayservice.so`)

В SoC Artosyn Kuiper-9411 два независимых аппаратных блока **GDC (Geometric Distortion Correction)** — `gdc0` и `gdc1`, подключённых напрямую к line-buffer правого и левого OLED (`VO0` / `VO1`). Именно через них `libnr_flinger.so` выполняет 3DoF-поворот, масштабирование (увеличение) и поглазное смещение (удаление/глубину) на **120 Гц с 0% CPU**.

### 3.1. Ключевые функции `libdisplayservice.so`
| Группа | Экспортируемые функции |
|---|---|
| **Инициализация сервиса** | `NRDisplayConfigService`, `NRDisplayGetPipelineInfo`, `NRDisplaySetPipelineInfo`, `NRDisplaySetCurrentResolution`, `NRDisplayGetCurrentResolution` |
| **Аппаратный GDC** | `NRGdcInit`, `NRFacGdcInit`, `NRGdcProcess`, `NRGdcProcessDiscardOnBusy` |
| **Память MMZ** | `NRMmzAlloc` (-> `AR_MPI_SYS_MmzAlloc`), `NRMmzFree` (-> `AR_MPI_SYS_MmzFree`) |
| **OSD-оверлей (поглазный)** | `NRDisplayAllocOverlayFrame`, `NRDisplayDeallocOverlayFrame`, `NRDisplayStartOSDRender`, `NRDisplayStopOSDRender`, `NRDisplaySendOverlayFrame` |
| **Синхронизация** | `NRVsyncSetCallback`, `NRVsyncStart`, `NRVsyncStop` |
| **Яркость / OLED / цвет** | `NRDisplaySetLuminanceValue`, `NRDisplayGetLuminanceValue`, `NRDisplayGetLuminanceMinValue`, `NRDisplayGetLuminanceMaxValue`, `NRDisplaySetDutyValue`, `NRDisplayGetDutyValue`, `NRDisplaySetColorTemperature`, `NRDisplaySetGammaEnable`, `NRDisplaySetScreenEnableBsp` |

### 3.2. Выделение MMZ-памяти
`NRMmzAlloc` (`0x13300`) и `NRMmzFree` (`0x13308`) — прямые tail-call обёртки:
```c
int NRMmzAlloc(uint64_t *phy_addr, void **vir_addr,
               const char *mmb_name, const char *zone_name /* NULL */, uint32_t len);
int NRMmzFree(uint64_t phy_addr, void *vir_addr);
```

### 3.3. Точная структура `NRGdcInitParam` (`NRGdcInit`)
Восстановлена по `libnr_flinger.so` (`0xb3300..0xb33c8`) и `libdisplayservice.so` (`NRGdcInit` @ `0xc968`, `mpp_gdc_init` @ `0x11a48..0x11bc0`):

```c
typedef struct __attribute__((packed)) {
    uint32_t eye;              // +0x00: 0 = left (hw gdc1), 1 = right (hw gdc0)
    uint8_t  start_mode;       // +0x04: режим запуска GDC (gdc_param + 0x162)
    uint32_t lines64_enable;   // +0x05: 1 для 1080p line-buffer (отключается если height != 1080)
    uint8_t  bg_r;             // +0x09: цвет фона R (u16 @ gdc_param + 0x160)
    uint8_t  bg_g;             // +0x0a: цвет фона G (u16 @ gdc_param + 0x15e)
    uint8_t  bg_b;             // +0x0b: цвет фона B (u16 @ gdc_param + 0x15c)
    uint8_t  bg_a;             // +0x0c: pad / alpha
    uint32_t warp_mode;        // +0x0d: режим warp (gdc_param + 0xec)
    uint32_t warp_param2;      // +0x11: доп. параметр (gdc_param + 0xf0)
    uint32_t mesh_cols;        // +0x15: столбцов в сетке дисторсии (gdc_param + 0xd4)
    uint32_t mesh_rows;        // +0x19: строк в сетке дисторсии (gdc_param + 0xdc)
    uint32_t weight_stride;    // +0x1d: параметр весов (gdc_param + 0x120)
    uint64_t warp_phy_addr;    // +0x21: MMZ phys addr (обязательно != 0, иначе -2)
    uint32_t warp_size;        // +0x29: размер буфера warp
    uint64_t mesh_phy_addr;    // +0x2d: MMZ phys addr сетки (mesh_cols * mesh_rows * 8 байт, != 0)
    uint32_t mesh_size;        // +0x35: размер буфера сетки
    uint64_t weight_phy_addr;  // +0x39: MMZ phys addr весов (обязательно != 0, иначе -2)
    uint32_t weight_size;      // +0x41: размер буфера весов
} NRGdcInitParam;              // 0x45 (69) байт

int NRGdcInit(const NRGdcInitParam *cfg);
```
*Примечание:* в `GenMetadataForGDC` (`libnr_flinger.so` @ `0xc8710`) размер буфера сетки вычисляется как `mesh_cols * mesh_rows * 8` байт (`mul; lsl #3`), то есть 8 байт на узел сетки `(x, y)`.

### 3.4. Точная структура `NRGdcProcessParam` (`NRGdcProcess` / `NRGdcProcessDiscardOnBusy`)
Восстановлена по `libnr_flinger.so` (`0xb4f78..0xb5060`, проверка форматов @ `0xc4c84`) и `libdisplayservice.so` (`NRGdcProcess` @ `0xcb40`, `do_gdc_process` @ `0x12258..0x12520`):

```c
// Поддерживаемые форматы входного кадра (libnr_flinger.so @ 0xc4c84):
//   2 = YUV420p (3 плоскости: Y, U, V)
//   5 = RGB888 planar (3 плоскости: R, G, B)
typedef struct __attribute__((packed)) {
    uint32_t eye;              // +0x00: 0 = left (hw gdc1), 1 = right (hw gdc0)
    uint32_t pixel_format;     // +0x04: 2 = YUV420p, 5 = RGB888 planar (-> gdc_param + 0x08)
    uint32_t reserved0;        // +0x08
    uint32_t width;            // +0x0c: ширина входного кадра (-> gdc_param + 0x14)
    uint32_t height;           // +0x10: высота входного кадра (-> gdc_param + 0x18)
    uint32_t stride[3];        // +0x14: stride плоскостей 0..2 (-> gdc_param + 0x34/0x44/0x54)
    uint32_t pad0;             // +0x20
    uint64_t phy_addr[3];      // +0x24: MMZ phys addr плоскостей 0..2 (-> gdc_param + 0x28/0x38/0x48)
    uint64_t reserved1;        // +0x3c
    uint32_t plane_h[3];       // +0x44: высота/размер плоскостей 0..2 (-> gdc_param + 0x30/0x40/0x50)
    uint8_t  reserved2[52];    // +0x50..+0x83
    uint8_t  update_flag;      // +0x84: флаг обновления (-> gdc_param + 0x164)
    uint32_t warp_mode;        // +0x85: режим warp (-> gdc_param + 0xec)
    float    homography[9];    // +0x89..+0xac: 3x3 row-major матрица гомографии!
                               //   [m00, m01, m02, m10, m11, m12, m20, m21, m22]
                               //   дефолт в mpp_gdc_init (@ 0x1a500): [1,0,0, 0,1,0, 0,0,1]
    uint8_t  reserved3[12];    // +0xad..+0xb8
    uint64_t mesh_phy_addr;    // +0xb9: MMZ phys addr сетки дисторсии (-> gdc_param + 0xd8)
    uint8_t  reserved4[44];    // +0xc1..+0xec
    uint8_t  bg_r;             // +0xed: цвет фона R (-> gdc_param + 0x160)
    uint8_t  bg_g;             // +0xee: цвет фона G (-> gdc_param + 0x15e)
    uint8_t  bg_b;             // +0xef: цвет фона B (-> gdc_param + 0x15c)
    uint8_t  bg_a;             // +0xf0
} NRGdcProcessParam;           // 0xf1 (241) байт

int NRGdcProcess(const NRGdcProcessParam *req, uint8_t need_reset);
int NRGdcProcessDiscardOnBusy(const NRGdcProcessParam *req, uint8_t need_reset);
```

**Важные детали поведения `do_gdc_process` (`0x12258`):**
- Перед вызовом `NRGdcProcess` должен быть поднят клиент `libdisplayservice.so` (`NRDisplayConfigService`), чтобы флаг готовности VO (`ctx + 0x1180`) был равен `1` (иначе функция спит 20 мс и возвращает `1`).
- При `need_reset == 1` выполняется полный сброс пайплайна: `AR_MPI_GDC_ADV_Stop` -> `AR_MPI_VO_DisableLineBuffer` -> `AR_MPI_VO_EnableLineBuffer` -> `AR_MPI_GDC_ADV_Process` -> `AR_MPI_VO_ResetLineBufferPrs`.
- При `need_reset == 0` обновляются `homography[9]`, `mesh_phy_addr`, `bg_rgb`, `phy_addr[0..2]` и сразу вызывается `AR_MPI_GDC_ADV_Process`.

### 3.5. Поглазный OSD-оверлей (`NRDisplaySendOverlayFrame`)
Проверено по `NRDisplaySendOverlayFrame` (`0xbfa8..0xc080`):
```c
int NRDisplaySendOverlayFrame(int eye, OverlayFrame *frame);
```
- `eye == 0` -> `send_frame_to_osd(1, ...)` (**левый глаз**, `VO1` / `osd1`)
- `eye == 1` -> `send_frame_to_osd(0, ...)` (**правый глаз**, `VO0` / `osd0`)

Это позволяет без GDC/MMZ отправлять **разные** кадры (с разным горизонтальным смещением для глубины и разной перспективой) на левый и правый OLED.

---

## 4. Виртуальный экран: увеличение (`size`) и удаление (`depth`)

### 4.1. Конфигурация Pilot (`conf/pilot_default_config.json`, `conf/flinger_user_config_normal.json`)
- Базовый диагональный FOV: `marketing_diagonal_fov_degree = 50.0°`
- Дистанция (`canvas_depth_meters`): `1.0 .. 10.0 м`, дефолт `4.0 м`, шаг `1.0 м` (точный шаг `0.1 м`)
- Размер (`canvas_size_factor`):
  - `normal`: `[0.8, 0.9, 0.95, 1.0, 1.3]`, дефолт `1.0`, `maintain_fov_on_depth_change = false` (при удалении экран визуально уменьшается)
  - `3D` / `real_3D`: `[0.8, 0.9, 0.95, 1.0, 1.3]`, дефолт `0.95`, `maintain_fov_on_depth_change = true` (угловой размер сохраняется)
  - `ultra_wide`: `[0.85, 0.92, 0.96, 1.0, 1.2]`, дефолт `0.92`, `maintain_fov_on_depth_change = true`
  - `reading`: `[1.3]`, глубина фиксирована `4.0 м`
  - `thumbnail`: `[0.35, 0.4, 0.45, 0.5, 0.55]`, дефолт `0.45`, глубина `4.0 м`, отступ `40 px`
- IPD-сдвиг (программная подстройка зрачков): `pupil_adjustment_pixel_array = [0, 39.18, 78.37, 117.55, 156.73, 195.92, 235.10]`

### 4.2. Оптическая калибровка (`conf/glasses_config_dummy.json`)
- Разрешение каждого OLED: `1920 × 1080`
- Матрица левого дисплея `k_left_display`: `fx = 2485.2`, `fy = 2474.21`, `cx = 993.842`, `cy = 552.007`
- Матрица правого дисплея `k_right_display`: `fx = 2488.49`, `fy = 2476.6`, `cx = 928.145`, `cy = 555.468`
- База между глазами (IPD): `target_p_right[0] - target_p_left[0] = 0.06443 м` (**64.43 мм**)

### 4.3. Математика масштаба, глубины и 3DoF-гомографии
1. **Увеличение (масштаб $S$):**
   - Если `maintain_fov_on_depth_change == true`: $S = s$
   - Если `maintain_fov_on_depth_change == false`: $S = s \cdot \frac{D_{\text{ref}}}{D}$ (где $D_{\text{ref}} = 4.0\text{ м}$)
2. **Удаление (стереодиспаритет по горизонтали $\Delta x$):**
   В бинокулярных очках ощущение дистанции $D$ создаётся разным горизонтальным сдвигом картинки для левого и правого глаза (вергенцией):
   $$\Delta x(D) \approx \frac{\text{IPD}}{2} \cdot \frac{f_x}{D}$$
   - Левый глаз (`eye = 0`): смещение **вправо** на $+\Delta x(D)$
   - Правый глаз (`eye = 1`): смещение **влево** на $-\Delta x(D)$
   - При $\text{IPD} = 0.0644\text{ м}$, $f_x = 2485\text{ px}$:
     - $D = 1\text{ м}$ -> $\pm 80\text{ px}$
     - $D = 2\text{ м}$ -> $\pm 40\text{ px}$
     - $D = 4\text{ м}$ -> $\pm 20\text{ px}$
     - $D = 10\text{ м}$ -> $\pm 8\text{ px}$
3. **Объединённая 3×3 гомография (3DoF + увеличение + удаление):**
   Для относительного поворота головы $R = R_{\text{head}}^{-1} R_{\text{anchor}}$, вектора глаза $t_{\text{eye}} = (\pm \text{IPD}/2, 0, 0)^T$ и нормали экрана $n = (0, 0, 1)^T$:
   $$H_{\text{eye}} = K_{\text{eye}} \cdot \left( R + \frac{t_{\text{eye}} n^T}{D} \right) \cdot K_{\text{src}}^{-1}(S)$$
   - Для **аппаратного GDC**: обратная матрица $H_{\text{eye}}^{-1}$ (отображение `dst -> src`, 9 `float` row-major) записывается в `NRGdcProcessParam.homography` для `eye = 0` и `eye = 1`.
   - Для **поглазного CPU-warp (OSD)**: проецируются 4 угла виртуального экрана через $H_L$ и $H_R$ -> два квада `q_L`, `q_R`, которые рисуются и отправляются раздельно через `NRDisplaySendOverlayFrame(0, ...)` и `NRDisplaySendOverlayFrame(1, ...)`.

---

## 5. Сравнение подходов реализации без Pilot

| Критерий | Аппаратный GDC (`NRGdcProcess`) | Поглазный OSD (`NRDisplaySendOverlayFrame`) |
|---|---|---|
| Нагрузка на CPU при 3DoF | **~0%** (считает железо GDC0/GDC1) | Высокая (CPU-warp двух кадров 1920×1080) |
| Частота обновления 3DoF | До **120 Гц** синхронно с Vsync | Ограничена скоростью CPU-варпа |
| Форматы входного кадра | YUV420p (`2`) и RGB888 planar (`5`) в MMZ | BGRA8888 / ARGB4444 в OSD VB-буфере |
| Увеличение + удаление (стерео) | Полностью через `homography[9]` на глаз | Через два квада `q_L` / `q_R` (`eye=0` и `eye=1`) |
| Сложность интеграции | Нужна инициализация MMZ, mesh и `NRGdcInit` | Минимальная (доработка текущего `xreal_warp.c`) |

---

## 6. Аудит буферов и резервы оптимизации воспроизведения видео (проверено по бинарникам прошивки)

### 6.1. Точное распределение VB-пулов в MMZ (`/proc/media-mem`: всего 208 МБ, занято 142 МБ, свободно 66 МБ)
Сервис `mpp_vb_config` (`libxr_mpp_vb_config.so`) создаёт 8 статических VB-пулов (`cfg_index = 0..7`). Владелец каждого пула проверен по вызовам `xr_get_vb_pool_id(idx)` во всех бинарниках прошивки (`audio_service`, `media_service`, `libdisplayservice.so`, `libstream_xreal.so`):

| Пул (`cfg_index`) | Размер в MMZ | Кто вызывает (`objdump`) | Реальное назначение | Можно выгрузить без камеры? |
|---|---:|---|---|---|
| **Pool 0** | **200 КБ** (50 × 4 КБ) | `audio_service` (`0x40d9a4`) | Аудио (UAC / I2S) | **Нет** (нужен для звука) |
| **Pool 1** | **4 КБ** (1 × 4 КБ) | `libstream_xreal.so` (`0xc158`) | Камера (`XR_COMM_SYS_Init_User`) | **Да** (100% камера) |
| **Pool 2** | **50.8 МБ** (5 × 10.16 МБ) | `libstream_xreal.so` (`0x753c`, `0x7804`, `0xc1c0`, `0xc244`) | **Камера** (основной поток VI/ISP XREAL Eye) | **Да** (100% камера) |
| **Pool 3** | **2.6 МБ** (7 × 386 КБ) | `libstream_xreal.so` (`0x7554`, `0x7b04`, `0x93b8`, `0xc1d0`) | **Камера** (доп. поток / preview / SLAM) | **Да** (100% камера) |
| **Pool 4** | **63.5 МБ** (10 × 6.35 МБ) | `media_service` (`run_display_service` @ `0x40bd54`, `initMppVi` @ `0x40d218`) | Вход DisplayPort (`VI` в `display_service`) | **Нет, пока нужен DP** (использовать осторожно) |
| **Pool 5** | **8.4 МБ** (4 × 2.11 МБ) | `libdisplayservice.so` (`0x4e9c`) | **OSD-оверлей OLED** | **Нет** (используется плеером для вывода) |
| **Pool 6** | **12.1 МБ** (блоки 4.9 МБ) | `libstream_xreal.so` (`artosyn_get_gdc_vbpool` @ `0x99a4`) | **Камера** (GDC/EIS стабилизация видео с камеры) | **Да** (100% камера) |
| **Pool 7** | **80 КБ** (5 × 16 КБ) | `libstream_xreal.so` (`0x7564`, `0x7814`, `0x7b14`) | **Камера** (метаданные / статистика VI) | **Да** (100% камера) |

- **Итого только за счёт камеры (Pool 1, 2, 3, 6, 7):** можно безопасно освободить **~65.6 МБ MMZ** (удвоив свободную MMZ с 66 МБ до **~132 МБ**), вообще не затрагивая ни DisplayPort (`Pool 4`), ни OSD (`Pool 5`), ни аудио (`Pool 0`).
- MMZ (`0x33000000..0x3FFFFFFF`) физически отделена от Linux RAM (`mem=304m`), поэтому выгрузка пулов камеры освобождает место в MMZ под аппаратный VDEC/GDC и кадровые буферы, но не меняет Linux `MemTotal`.

### 6.2. Linux RAM (`MemTotal = 238 МБ`, `MemAvailable = 110.7 МБ`, `SwapUsed = 6.8 МБ`)
- **`media_service` (9.3 МБ RSS) — УБИВАТЬ НЕЛЬЗЯ!** По дизассемблеру бинарника `media_service` совмещает в себе **и** `start_camera_service`, **и** `run_display_service` (сервер дисплея/OLED). Без него вывод на экран не работает.
- **Что реально можно безопасно остановить для освобождения Linux RAM:**
  - **`pilot`** (**70 МБ RSS**) + **`pilot_shell_agent`** (**2.5 МБ**) -> **~72.5 МБ** + снятие фоновой нагрузки на CPU/DDR (убирает свопинг в `/usrdata/swapfile` на eMMC).
  - **`dhcpd`** (**5.5 МБ**), **`storage_service`** (**2.8 МБ**), **`usb_gadget_service`** (**2.5 МБ**), **`command_service`** (**2.5 МБ**), **`hid_report_service`** (**1.8 МБ**) -> до **~15.1 МБ**, если на время просмотра не нужен USB-обмен с хостом.
  - **`syslogd` / `klogd` / `logger`** -> ~3 МБ + меньше фоновой записи на eMMC.
  - Модули ядра камеры (`camera_plug_detect`, `camera_timestamp`, `camera_pwr_ioctl`, `aw22118_led_drv`): занимают мало RAM (~64 КБ), но выгрузка `camera_plug_detect` убирает фоновый поток ядра `plug_process_th`.

### 6.3. Главный резерв ускорения видеотракта (выше 60 FPS)
- **Переход с OSD BGRA8888 на прямой YUV420p -> аппаратный GDC (`NRGdcProcess`, `pixel_format = 2`):**
  - снижает объём одного кадра 1080p с **8.3 МБ** до **3.1 МБ** (**в 2.67× меньше трафика по шине DDR**);
  - полностью убирает CPU-конвертацию `YUV420p -> BGRA8888` (`sws_scale`);
  - переносит масштабирование, 3DoF-поворот и стерео-удаление на аппаратные блоки **GDC0/GDC1** (0% CPU, до 120 Гц).

---

## 7. Снижение энергопотребления и нагрева (прерывания, ускорители, PMIC, карта I2C)

По данным живого устройства (`/proc/interrupts`, `/sys/bus/i2c/devices/`, `/sys/devices/platform/pmic*`, `/usr/usrdata/bin/`):

### 7.1. Главные источники фоновых прерываний и пробуждений CPU
1. **Магнитометр `mmc5603` на `120a000.i2c5` (`5-0030`) — 16 627 863 прерываний на CPU0:**
   - При просмотре видео (и даже в 3DoF по гироскопу + акселерометру) магнитометр не нужен.
   - Отключение (`echo 0 > /sys/bus/iio/devices/mmc5603/buffer/enable` или работа без `pilot`) убирает постоянный шторм I2C-прерываний на CPU0.
2. **IMU `ICM-45686` на `1102000.spi` — 16 421 334 SPI + 4 105 246 GPIO DRDY (`gpio-coconut`) прерываний на CPU1:**
   - В режиме `0DoF` (`GYRO = Off`): полная остановка датчика (`in_accel_enable = 0`, `in_anglvel_enable = 0`, `buffer/enable = 0`) гасит ~20.5 млн пробуждений CPU1.
   - В режиме `3DoF`: для видео 60 FPS частоту можно снизить с 800 Гц до **200–400 Гц** либо включить пакетное чтение FIFO (`misc_batchmode_timeout`) — в 2–4 раза меньше пробуждений CPU1.
3. **Частота обновления OLED (`120 Гц -> 60 Гц`):**
   - На 120 Гц тракт `ar_vo_pack1` генерирует ~4.43 млн прерываний (в 9× больше Vsync `dc_0`/`dc_1`).
   - В `libdisplayservice.so` (`NRDisplaySetCurrentResolution` + `update_clocks_by_refresh_rate` @ `0x13fd8`) переход на **60 Гц** для фильмов 24/30/60 FPS вдвое снижает частоту сканирования обеих Sony Micro-OLED, тактовые частоты GDC/VO и чтение из DDR.

### 7.2. Простаивающие аппаратные ускорители SoC (0% загрузки по `/proc/interrupts`)
Перенос работы с CPU на эти блоки позволяет держать CPU на минимальной частоте с минимальным нагревом:
- **`ge2d`** (`IRQ 266: 0`) — аппаратный 2D-движок (блиттинг, ресайз, конвертация YUV <-> RGB).
- **`mvscaler0` / `mvscaler1`** (`IRQ 5, 269: 0`) — два аппаратных видеоскейлера.
- **`gdc0` / `gdc1`** — аппаратный 3DoF-warp, масштаб и стерео-удаление напрямую из `YUV420p`.
- **`irq-jpeg`** (`IRQ 271: 0`) — аппаратный JPEG-декодер.

### 7.3. Питание PMIC (`power_voltage_service`)
- Демон `/usr/usrdata/bin/power_voltage_service` (сокет `/tmp/power_voltage_service.sock`, команды `GET`, `SET NORMAL`, `SET PERFORMANCE`) управляет:
  - `/sys/devices/platform/pmic1-virtual-consumer` (ядро SoC, в `NORMAL` — **0.7625 В**)
  - `/sys/devices/platform/pmic2-virtual-consumer` (линия DP, в `NORMAL` — **0.7625 В**)
- При просмотре видео важно оставаться в `MODE NORMAL`, не переводя PMIC в `PERFORMANCE`.

### 7.4. Карта I2C-периферии (что можно и что нельзя трогать) и штатные утилиты
- **Можно отключать / выгружать:**
  - `5-0030` (`mmc5603`) — магнитометр (16.6 млн IRQ).
  - Камера XREAL Eye: VB-пулы MMZ `Pool 1, 2, 3, 6, 7` (**65.6 МБ**) + модули ядра `camera_plug_detect`, `camera_timestamp`, `camera_pwr_ioctl`, `aw22118_led_drv`.
  - Демоны логирования на eMMC: `syslogd`, `klogd`, `ar_logcat`, `logcat_monitor`.
  - Автономный режим без USB-хоста: `dhcpd`, `umtprd`, `adbd`, `storage_service`, `usb_gadget_service`, `hid_report_service`, `command_service`.
- **НЕ трогать:**
  - `0-0060`, `3-0060`, `5-0060` (`eta355t`) — регуляторы питания PMIC/OLED.
  - `2-0022` (`aw35615`) — USB-C PD контроллер.
  - `2-0008` (`ls98102`) — электрохромика (EC) / датчик освещённости.
  - `3-0034`, `3-0035` (`aw883xx`) — левый и правый аудио-усилители.
  - `3-0044` (`iqs323`) — датчик приближения (надеты ли очки).
  - Процесс `media_service` (содержит `run_display_service` — без него нет вывода на OLED).
- **Полезные встроенные утилиты в `/usr/usrdata/bin/` для замеров:**
  - `ddr_loading` — загрузка шины DDR в реальном времени.
  - `ar_top` — загрузка CPU/DSP/NPU.
  - `electrochromism` — CLI-управление затемнением EC.
  - `led_ctrl` — управление светодиодом.



---

## 8. Проверенные факты по матрице и живые замеры 120 Гц (XREAL One Pro, SKU `X1112011`)

### 8.1. Модель матрицы, потолок частоты и отсутствие VRR
- **Точная модель Micro-OLED:** **Sony ECX348** (`0.55"`, `1920×1080`) — подтверждено по активным узлам ядра `/dev/oled_ecx348_left`, `/dev/oled_ecx348_right`, калибровке `/factory/ecx34x_cfg.json` и символам драйвера ядра (`init_oled`, `ecx34x_write_regs`).
- **Аппаратный потолок частоты:** **120 Гц** (фиксированный тайминг Sub-LVDS / LVDS).
- **Режимы в `media_service`:** ровно 4 дискретных режима — `60 Hz`, `72 Hz`, `90 Hz`, `120 Hz` (упоминания `240Hz` в строках `media_service` относятся только к DP EDID других моделей `gina`/`glory`, не к развёртке ECX348).
- **VRR отсутствует аппаратно:** Sony ECX348 не поддерживает Variable Refresh Rate / Adaptive-Sync. В `ecx34x_screen_change_refresh_rate` (`media_service` @ `0x415dbc`) переключение частоты требует полного `ecx34x_screen_soft_reset` и переинициализации панели (`ioctl 0x40044f01` -> `init_oled`).

### 8.2. Живой бенчмарк вывода 120 Гц на слоях VO `{1, 17}` (`tools/vo120_probe.c`)
- **Рабочий и безопасный путь 120 Гц без конфликта с `pilot`:** формат **`RGB565` (`fmt = 2`)** на OSD-слоях `{1, 17}` с `AR_MPI_VO_SetDisplayBufLen(layer, 2)` и `fps = 120.0f`:
  - **120 Гц paced (5 с, `1272 MHz`):** `601` кадр за `5.00 с` -> **`120.2 FPS`**, **`errs = 0`**, отправка на оба глаза **`send_2eye`: `avg = 0.385 мс`** (`min 0.175` / `max 2.706 мс`).
  - **Нагрузка CPU (4 ядра):** простой с `pilot` = **`11.9%`** -> стереовывод `120.2 FPS 1920×1080 RGB565` = **`28.7%`** (`+16.8%`, более 70% CPU свободно).
  - **Без pacing (сырой потолок шины VO на `504 MHz`):** до **1904 FPS** (`avg 0.504 мс` на оба глаза).
  - **Простой без `pilot` (`504 MHz`):** `5.6%` CPU (но `pilot` нужен для первичной инициализации VO/OLED; без него `AR_MPI_VO_SetVideoLayerPos` возвращает `-1`).
- **В плеере (`src/xreal_miniplay.c`, ветка `feat/hardware-gdc`):** для 1080p-видео выделяются **3 буфера `RGB565`** (`12.4 МБ`), чтобы `pose_period_us = 8333` (**120 Гц**) оставался активным и для 1080p, а не откатывался на 60 Гц.

### 8.3. Ограничения и грабли (чего НЕ делать на живых очках)
- **НЕ подавать `YUV420P` (`fmt = 23`) на OSD-слои `{1, 17}` через `send_frame_to_osd`:** даже при полностью заполненных 3 плоскостях `Y/U/V` (`+0x5c`, `+0xf0`, `+0x120`) `rpc_rpc_main` внутри `mpp_service.app` падает с segfault (`...sh_surface, line 1133`), и вызывающий процесс виснет в `D`-состоянии до перезагрузки. Слои `{1, 17}` — графические OSD (`RGB565` / `BGRA8888`); прямой `YUV420P` требует видео-слоёв `{0, 16}` или GDC0/GDC1.
- **НЕ вызывать `AR_MPI_VO_SetVideoLayerPos` с отрицательными координатами на включённом слое** — роняет `mpp_service.app`.
- **НЕ вызывать `AR_MPI_GDC_ADV_Process` напрямую без полного handshake с VO** — роняет `mpp_service.app`.
- **НЕ вызывать `NRDisplayConfigService({4,1,0})` после того, как `pilot` уже занял клиентский слот `displayservice`** — блокируется на IPC.
- **Безопасная пауза/запуск сервисов runit:** `printf dk > /etc/services/<svc>/supervise/control` (пауза) и `printf u > /etc/services/<svc>/supervise/control` (запуск).
