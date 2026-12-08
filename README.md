# Firmware ROVER ESP32-CAM (Puente WiFi-UART)

Este repositorio contiene el firmware de comunicaciones para la ESP32-CAM. Actúa como puente inalámbrico, levantando una red WiFi local y traduciendo comandos a tramas binarias (`simpleprotocol`) para la placa STM32.

## 📐 Arquitectura (C Puro + FreeRTOS)

El firmware está escrito a bajo nivel en C puro utilizando la API nativa de **FreeRTOS** (Tareas, Colas) y **CMake**, exactamente igual que el firmware de la Blackpill.

```mermaid
flowchart LR
    subgraph "ESP32-CAM (FreeRTOS)"
        S[HTTP Server Task]
        Q[(xQueue)]
        C[Rover Control Task]
        U[UART0 TX=1/RX=3]
        
        S -- "HTTP GET /cmd" --> Q
        Q -- "rover_cmd_t" --> C
        C -- "simpleprotocol_encode()" --> U
    end
```

---

## 🛠️ Requisitos de Compilación

A diferencia de la Blackpill que usa un núcleo ARM (`arm-none-eabi-gcc`), la ESP32 usa la arquitectura Xtensa. Por lo tanto, necesitas el compilador y los drivers base del fabricante (SDK):

1. **ESP-IDF v5.x** (Provee el toolchain `xtensa-esp32-elf-gcc` y los drivers WiFi).
2. **CMake** y **Ninja** (o Make).

Puedes descargarlo desde: [Instalador ESP-IDF para Windows](https://dl.espressif.com/dl/esp-idf/).

---

## 🚀 Cómo compilar (Método CMake Puro)

Si bien Espressif ofrece un script de ayuda (`idf.py`), este proyecto usa CMake por debajo, por lo que puedes compilarlo "a la antigua", igual que el firmware del rover:

### 1. Usando CMake estándar
Abre tu terminal, asegurate de tener el toolchain de Xtensa en tu PATH, y ejecuta:

```bash
cd ADEPCUR-ESP
mkdir build
cd build

# Ejecutar CMake apuntando al toolchain de la ESP32
cmake -G Ninja -DCMAKE_TOOLCHAIN_FILE=C:/Ruta/A/esp-idf/tools/cmake/toolchain-esp32.cmake ..

# Compilar
ninja
```

### 2. Usando idf.py (Wrapper de CMake)
Alternativamente, el script oficial automatiza la llamada a CMake:
```bash
idf.py build
idf.py -p COM3 flash
```

---

## 🎮 Uso de la Interfaz Web (Control)

1. Una vez programada, alimentá la ESP32 (esta vez de manera normal, **sin** el puente entre IO0 y GND).
2. Desde tu celular o PC conectate a la red WiFi que genera la placa, llamada **`ROVER_WIFI`** (es abierta, no tiene contraseña).
3. Abrí tu navegador web (Chrome, Safari, etc.) e ingresá la IP por defecto:
   **`http://192.168.4.1`**
4. Vas a ver la consola de mando embebida.
   - Primero presiona el botón **ARM MOTORS** para habilitar los motores en la Blackpill.
   - Luego usa las flechas direccionales manteniéndolas apretadas para moverlo. Al soltar la pantalla, el rover frena de inmediato.

---

## 🏠 Conectarlo a la red de casa

Abrí **http://192.168.4.1/wifi** (o el link *WiFi* al pie de la página principal), tocá
*Buscar redes*, elegí la tuya, poné la clave y *Guardar y conectar*. La página muestra el
estado y la IP que le dio el router.

- La red propia **ROVER_WIFI** (192.168.4.1) sigue siempre encendida, como respaldo: si
  la red de casa no está o cambió la clave, al rover se llega igual por ahí.
- **Desde 0.5.0:** sin red guardada, la cámara se conecta sola a la red del oído
  (`ADEPCUR_OIDO`) y queda en **192.168.5.200**; "Olvidar red" vuelve a eso. Así el oído la
  encuentra sin router. Para verla desde el celular hay que estar en `ADEPCUR_OIDO` o en `ROVER_WIFI`.
- En otra red responde en **http://rovercam.local** (mDNS; antes `rover.local`, que chocaba con el oído) o en la IP que muestra
  `/wifi`. Video, control, `/update` y `/wifi` funcionan igual por cualquiera de las dos.
- Si se corta, reintenta solo cada 5 s. *Olvidar red* borra las credenciales.
- Las credenciales quedan en la NVS del ESP (no en el código). La NVS no está cifrada.
- App Android: en su configuración, cambiá el host a la IP de casa (o `rovercam.local`).
- Ojo: en la red de casa, cualquiera conectado a ella puede manejar el rover y
  actualizarle el firmware (no hay contraseña, igual que en ROVER_WIFI).

## 🌱 Pasto / no pasto (desde 0.6.0)

La cámara clasifica cada cuadro por color (`main/pasto.c`, sin dependencias del ESP; prueba en la PC:
`tests/test_pasto.c`). La imagen se achica a 80 × 60 y se divide en una grilla de 20 × 15 celdas.

- `http://<cam>:81/stream?pasto=1` — el video de siempre, y cada cuadro trae la cabecera
  `X-Pasto: <76 letras hex>;<% de pasto>;<ms de la cuenta>`. El bit `fila*20+col` (desde el bit 0 del
  primer byte) vale 1 si esa celda **no** es pasto. Sin `pasto=1` el video sale igual que antes.
- `GET /pasto` — umbrales actuales. `GET /pasto?hmin=20&hmax=85&smin=45&vmin=35&vmax=255&frac=50` los
  cambia en caliente (tono en grados/2); `&guardar=1` los deja guardados; `&def=1` vuelve a los de fábrica.
- Se ve y se ajusta desde la app Rover Panel (`ADEPCUR-APP`): Depurar → Cámara.

Límites: una manguera verde cuenta como pasto; el pasto seco o con hojas, no. Todavía nadie usa el
resultado para manejar: es para mirar y ajustar.

## 🔄 Actualizar el firmware por WiFi (OTA)

Conectado a `ROVER_WIFI`, abrí **http://192.168.4.1/update**, elegí `build/rover_esp32.bin`
y tocá *Subir y actualizar*. El ESP desarma los motores, graba el slot que no está
corriendo, verifica la imagen (checksum + SHA-256) y se reinicia. La página espera a que
vuelva y muestra la versión nueva.

- **Rollback:** la versión nueva arranca "a prueba" y se confirma cuando un navegador
  vuelve a abrir una página del rover. Si se reinicia antes (cuelgue, WiFi roto, o nadie
  se conectó), el bootloader vuelve solo a la versión anterior.
- **Versión:** `PROJECT_VER` en `CMakeLists.txt`. Subila en cada release para ver en
  `/update` qué está corriendo.
- Rechaza archivos que no sean una app de ESP32 (por ejemplo el `.bin` del Blackpill).

**Una sola vez por USB** (cambia la tabla de particiones a 4 MB con dos slots OTA, ver
`partitions.csv`): con los cables al Blackpill **desconectados** (comparten GPIO1/GPIO3
con el USB), poner el ESP en modo descarga (mantener IO0, tocar RST, soltar IO0) y
`idf.py -p COM6 flash`. Después de eso, todo por WiFi.

El Blackpill también se actualiza desde esta página (tarjeta **Blackpill**, probado en
placa): el ESP guarda la imagen en `fwstage` y la manda por UART al bootloader
`ADEPCUR-BOOT`. La placa del hoverboard también (tarjeta **Placa del hoverboard**): el
Blackpill hace de puente de bytes hacia su bootloader.

## 🔌 Conexionado con la Blackpill

* **ESP32 TX (Pin 1)**  -->  **Blackpill RX (PA10)**
* **ESP32 RX (Pin 3)**  -->  **Blackpill TX (PA9)**
* **GND**               -->  **GND**

Ambas UARTs operan a 3.3V, por lo que el cableado es directo sin conversores de nivel.
