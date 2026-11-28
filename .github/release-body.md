## XREAL MiniPlay 0.2.0

- Потоковое воспроизведение из XREAL Stream с телефона. Пауза, перемотка, громкость, стоп и статус сеанса передаются через лаунчер.
- Аппаратное декодирование совместимого H.264 до 1920 × 1080 и отображение с исходными временными метками кадров.
- Режимы гироскопа Anchor, Follow и Off. В Anchor и Follow движение продолжается во время паузы.
- Отдельный `xreal_standalone` для локального запуска с затемнением и отключением входа DisplayPort. Пять быстрых нажатий ALT перезапускают очки в этом режиме.

Потоковый режим требует [XREAL Launcher v0.2.0](https://github.com/davnozdu/xreal-launcher/releases/tag/v0.2.0) и [XREAL Stream v0.2.0](https://github.com/davnozdu/xreal-android-companion/releases/tag/v0.2.0). Установщик лаунчера кладёт `xreal_miniplay` в `/usrdata/opt/packages/player/`. Для отдельного запуска укажите этот путь с `xreal_standalone --player`.

Архитектура ARM64. В `SHA256SUMS.txt` указаны контрольные суммы обоих бинарников.
