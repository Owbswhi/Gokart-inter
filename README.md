# Gokart-inter

Tablero del gokart para el teléfono: velocidad (GPS del teléfono), RPM e inclinación (ESP32 por Bluetooth).

- **Página:** `index.html`, publicada con GitHub Pages. Ábrela en **Chrome** para Android, da permiso de ubicación y toca "Conectar kart".
- **ESP32:** `esp32/gokart_ble/gokart_ble.ino`. Mide RPM con un cable enrollado al cable de bujía (vía optoacoplador PC817 al GPIO27) e inclinación con un MPU6050 (SDA 21, SCL 22), y lo manda por BLE como `rpm,roll,pitch,mpuOk`.

Chrome solo permite GPS y Web Bluetooth en páginas HTTPS; por eso la página vive en GitHub Pages y no en el ESP32.
