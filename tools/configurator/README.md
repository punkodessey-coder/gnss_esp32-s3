# GNSS ESP32-S3 Web Configurator

Локальный веб-конфигуратор для проекта gnss_esp32-s3.

## Первая версия
- Русскоязычный интерфейс: обзор, GNSS, IMU/дисплей, сеть/карты, AI/ML, сборка, диагностика.
- Локальный Python HTTP-сервер на 127.0.0.1.
- Обнаружение PlatformIO environments из platformio.ini.
- Сборка через pio run -e <environment>.
- Обнаружение последовательных портов (рекомендуется pyserial).
- Прошивка через PlatformIO upload.
- Прокси к allow-list API прошивки для обхода CORS.
- Сохранение локальных настроек в ~/.gnss-esp32s3-configurator.json.

## Windows
1. Установите Python 3.10+.
2. Установите PlatformIO Core: python -m pip install -U platformio
3. Установите pyserial: python -m pip install pyserial
4. Из корня репозитория запустите: python tools/configurator/server.py
5. Откройте http://127.0.0.1:8765

Если проект расположен отдельно:
python tools/configurator/server.py --project-root "C:\path\to\gnss_esp32-s3"

## Подключение
- Подключитесь к точке доступа ESP32-GPS (текущий пароль в прошивке 12345678).
- Введите IP 192.168.4.1 и нажмите «Проверить подключение».
- Для USB-прошивки выберите COM-порт и нажмите «Собрать и прошить».

## Ограничения
Это первая инфраструктурная версия. Сборка использует текущие PlatformIO environments и не переключает compile-time функции по отдельности. Для полноценного feature-конструктора нужно внедрить типизированную схему настроек, compile-time manifest и runtime API, затем связать UI с каждым реально поддерживаемым параметром. u-blox Configuration View пока остаётся во встроенном интерфейсе устройства. Файловые выгрузки и дополнительные runtime-поля будут расширены следующим этапом.

## Безопасность
Сервер доступен только на loopback. Прокси принимает только частные IP-адреса и фиксированный список endpoint-ов ESP32; произвольные URL и команды shell из браузера не выполняются.
