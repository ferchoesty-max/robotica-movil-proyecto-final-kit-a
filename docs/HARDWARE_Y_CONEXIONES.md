# Ficha Técnica de Hardware y Conexiones — `PROYECTOFINAL`

> **Fuente única de verdad del robot físico.** Todo pinout, observación eléctrica y resultado USB registrado aquí fue auditado directamente contra el esquemático oficial y las 8 fotografías reales del vehículo, además de validarse por puerto serie en Windows.

---

## 1. Identificación General del Robot

- **Plataforma:** Robot diferencial 2WD — **Kit A (LaVIRIA)**
- **Laboratorio / Curso:** Laboratorio de Visión, Robótica e Inteligencia Artificial (LaVIRIA) — Curso de Robótica Móvil, Universidad de Guanajuato (UGTO)
- **Autores del esquemático oficial:** Dr. Juan Pablo I. Ramírez Paredes (profesor) y Emiliano García Pérez
- **Alumno responsable:** Fernando Daniel Tolentino Uribe (NUA: `395108`)

---

## 2. Inventario de Componentes Físicos Verificados

| Componente | Descripción / Detalle Físico Observado |
| :--- | :--- |
| **Chasis** | Plataforma MDF cortada en láser con ranuras de montaje y rueda loca trasera de nylon blanco fijada con 4 tornillos. Etiqueta lateral izquierda: `Robótica Móvil / LaVIRIA / Kit A`. |
| **Microcontrolador** | Arduino Uno clon SMD montado sobre el chasis con cinta espuma doble cara. Chip USB-Serial SOIC-16 confirmado por USB como **CH340** (`VID_1A86`, `PID_7523`). |
| **Expansión de E/S** | **Sensor Shield v5.0** montado sobre el Arduino Uno. Jumper amarillo `SEL` instalado. Bornera azul (`VCC/GND`) sin uso. |
| **Driver de motores** | Módulo puente H **L298N** (PCB rojo con disipador negro y 2 capacitores `220 uF 35V`), fijado en la parte trasera con cinta espuma doble cara. Jumpers `ENA` y `ENB` **retirados**. |
| **Actuadores** | 2 motorreductores amarillos TT DC con llantas de hule negro y rin amarillo. |
| **Encoders** | 2 encoders ópticos de ranura (módulos azules `5V / GND / OUT` fijados con cinchos blancos) + discos ranurados negros de **20 ranuras** en los ejes internos de los motores. |
| **Sensores de distancia** | 2 sensores ultrasónicos **HC-SR04** montados en el frente sobre soportes negros impresos en 3D angulados hacia afuera. |
| **Comunicación inalámbrica** | Módulo Bluetooth **HC-05** (modo datos `9600` bps) conectado a las filas `A2` y `A3` del Sensor Shield v5.0 con divisor resistivo `1 kΩ / 2 kΩ` en `RXD`. |
| **Alimentación** | Portabaterías frontal para **2 celdas Li-ion 18650** (con circuito de protección de carga/descarga) + interruptor basculante central (`I / O`). |

---

## 3. Convención de Orientación Física

Tomando como frente del robot el extremo donde se ubican los **dos HC-SR04 y el portabaterías** (mirando en sentido de avance):
- **Costado izquierdo:** lado de la etiqueta `Kit A` y del bloque digital `D0..D3` del Sensor Shield.
- **Costado derecho:** lado del conector USB-B / Jack DC del Arduino y de los pines `D13, D12, A0, A1`.

---

## 4. Tabla Exacta de Pinout y Mapeo en Código

| Pin Arduino | Dispositivo | Pin Dispositivo | Función en Código | Observación Física (Auditoría Visual Kit A) |
| :--- | :--- | :--- | :--- | :--- |
| **`D9`** (`~PWM`) | L298N | `ENB` *(ver nota)* | `PIN_EN[0]` — PWM rueda izquierda | Cable **morado** conectado al pin `ENB` físico (Canal B, motor izquierdo). |
| **`D4`** | L298N | `IN4` *(ver nota)* | `PIN_INA[0]` — Sentido izquierda | Cable **amarillo** conectado a `IN4` físico (Canal B). |
| **`D5`** | L298N | `IN3` *(ver nota)* | `PIN_INB[0]` — Sentido izquierda | Cable **naranja** conectado a `IN3` físico (Canal B). |
| **`D6`** | L298N | `IN2` *(ver nota)* | `PIN_INA[1]` — Sentido derecha | Cable **café** conectado a `IN2` físico (Canal A). |
| **`D7`** | L298N | `IN1` *(ver nota)* | `PIN_INB[1]` — Sentido derecha | Cable **rojo** conectado a `IN1` físico (Canal A). |
| **`D10`** (`~PWM`) | L298N | `ENA` *(ver nota)* | `PIN_EN[1]` — PWM rueda derecha | Cable **gris** conectado al pin `ENA` físico (Canal A, motor derecho). |
| **`D2`** (`INT0`) | Encoder izquierdo | `DO` (`OUT`) | Interrupción `RISING` (20 ticks/vuelta) | Arnés de 3 hilos (`G/V/S`: verde/rojo/amarillo) con termocontráctil **negro**. |
| **`D3`** (`INT1`) | Encoder derecho | `DO` (`OUT`) | Interrupción `RISING` (20 ticks/vuelta) | Arnés de 3 hilos (`G/V/S`: verde/rojo/amarillo) con cinta/funda **azul**. |
| **`D13`** | HC-SR04 · 1 (izq) | `Trig` | `TRIG_PIN[0]` | Cinta de 4 cables (blanco/morado/azul/verde). **Compartido con LED integrado.** |
| **`D12`** | HC-SR04 · 1 (izq) | `Echo` | `ECHO_PIN[0]` | Misma cinta de 4 cables hacia `HC-SR04 · 1` (soporte izquierdo). |
| **`A1`** | HC-SR04 · 2 (der) | `Trig` | `TRIG_PIN[1]` | Cinta de 4 cables (azul/verde/amarillo/naranja). |
| **`A0`** | HC-SR04 · 2 (der) | `Echo` | `ECHO_PIN[1]` | Misma cinta de 4 cables hacia `HC-SR04 · 2` (soporte derecho). |
| **`D8`** | Puente `S-G` | `S` (`INPUT_PULLUP`) | Volcado caja negra / EEPROM al encender | Actualmente **abierto** (sin jumper colocado entre `S` y `G`). |
| **`A2`** (`S / V / G`) | HC-05 Bluetooth | `TXD / VCC / GND` | `BT_RX_PIN` (`SoftwareSerial` RX `9600` bps) | `VCC` → `V de A2` (~5 V por jumper `SEL`), `GND` → `G de A2`, `TXD` → `S de A2` directo (lógica 3.3 V leída como HIGH en AVR). |
| **`A3`** (`S / G`) | HC-05 Bluetooth | `RXD` (vía divisor) | `BT_TX_PIN` (`SoftwareSerial` TX `9600` bps) | `S de A3` → `1 kΩ` → punto medio (`HC-05 RXD`, ~3.33 V) → `2 kΩ` → `G de A3` (`GND`). `EN/KEY` y `STATE` sin conectar. |
| **`VIN` / `GND`** | Batería / L298N | `+` / `-` | Alimentación y tierra común | Conectados directo al header `POWER` del Sensor Shield (`VIN` cable blanco con funda roja, `GND` cable morado). |

---

## 5. Alimentación y Distribución Eléctrica (Verificado vs. Esquemático)

El esquemático oficial dejaba en línea punteada (`Supuesto`) la alimentación del Arduino. En el armado físico real se confirmó:
1. **Fuente principal:** 2 celdas Li-ion 18650 en serie (~7.4 V nominal / ~8.4 V plena carga), con su positivo pasando por el **interruptor basculante central (`I / O`)**.
2. **Alimentación hacia L298N:** El cable rojo (tras el interruptor) llega a la bornera **`+12V`** del L298N y el negativo a **`GND`** del L298N. El pin **`+5V`** de salida del L298N está libre (no conectado).
3. **Alimentación hacia Arduino / Sensor Shield:** En paralelo desde el interruptor y tierra común, salen un cable **blanco** (funda termocontráctil roja) hacia **`VIN`** y un cable **morado** hacia **`GND`** dentro del header `POWER` del Sensor Shield v5.0.
4. **Riel de 5 V de sensores (`V`):** La bornera azul de 2 tornillos (`VCC/GND`) del Sensor Shield está sin uso y el **jumper amarillo `SEL` está colocado**, por lo que la línea `V` de 5 V que alimenta a ambos HC-SR04 y ambos encoders proviene del regulador de 5 V del Arduino Uno (o del USB 5 V cuando está conectado a la PC).

---

## 6. Notas Críticas de Electrónica y Hallazgos de Auditoría

1. **Cruce físico en L298N por montaje invertido (Hallazgo clave):**
   - El L298N está montado mirando hacia la parte trasera del chasis (borneras azules laterales y de potencia hacia atrás, disipador apuntando hacia el Arduino).
   - Esto dejó el **Canal A (`OUT1/OUT2`)** físicamente del lado **derecho** del robot y el **Canal B (`OUT3/OUT4`)** del lado **izquierdo**.
   - El cableado de señal compensa este giro cruzando los 6 cables (`D9/D4/D5 -> ENB/IN4/IN3` para izquierda; `D10/D6/D7 -> ENA/IN2/IN1` para derecha). Lógicamente en código se mantiene el mapeo del esquemático (`[0]` izquierda en `D9/D4/D5` y `[1]` derecha en `D10/D6/D7`), **pero se debe verificar experimentalmente el sentido de giro adelante/atrás de cada rueda antes de correr rutinas autónomas** cuando las llantas estén libres.
2. **Pin `D13` compartido:**
   - `D13` controla tanto el LED integrado de la placa como `Trig` del `HC-SR04 · 1` (izquierdo). Cualquier parpadeo de estado o error en `D13` generará pulsos de disparo en el ultrasónico izquierdo.
3. **Jumpers `ENA` y `ENB` retirados:**
   - Confirmado visualmente en el L298N: ambos jumpers de habilitación están retirados para permitir control de velocidad por PWM mediante `analogWrite` en `D9` y `D10`.
4. **Tierra común obligatoria:**
   - Confirmado `GND` compartido entre el portabaterías, bornera `GND` del L298N, `GND` del header `POWER` del Sensor Shield y los 4 sensores.
5. **Fijación mecánica con cinta espuma doble cara:**
   - Tanto el Arduino Uno como el L298N están adheridos al MDF con cinta espuma doble cara (aísla la cara inferior del PCB). Evitar hacer palanca al desconectar cables o shields.
6. **Módulo Bluetooth HC-05 (`A2` / `A3` @ `9600` bps) y divisor resistivo:**
   - El pin `RXD` del HC-05 opera a **3.3 V** (no tolera 5 V directos). Se protege con el divisor `S de A3 --[1 kΩ]--+--[2 kΩ]-- G de A3` (~3.33 V en el punto medio hacia `RXD`).
   - Verificar que `V de A2` entregue ~5 V (jumper `SEL` puesto) antes de conectar `VCC` del HC-05.
   - `SoftwareSerial` opera a `9600` bps (baudrate de fábrica en modo datos, `EN/KEY` sin conectar). Como `SoftwareSerial` deshabilita interrupciones al transmitir, el firmware solo emite telemetría Bluetooth cuando los motores están detenidos entre primitivas y restringe `PID_TEST` (40 Hz) al puerto USB (`115200` bps).

---

## 7. Resultados de Verificación Activa por USB (2026-11-25)

> **Nota de equipo:** Los puertos (`COM5`), rutas (`C:\Program Files\Arduino CLI\...`, `%LOCALAPPDATA%\Arduino15\...`) y versiones de software listadas en esta sección corresponden específicamente a la **computadora de Fernando (`ferch`, Windows)**. Si abres esta carpeta en otra computadora del equipo, revisa la subsección **7.1** para preparar tu entorno y detectar tu propio puerto.

Pruebas ejecutadas sobre el robot físico conectado a la PC de Fernando (`ferch`, llantas inmovilizadas por seguridad):

- **Puerto asignado (en la PC de Fernando `ferch`):** `COM5`
- **Identificación USB PnP:** `USB-SERIAL CH340 (COM5)` — `USB\VID_1A86&PID_7523\6&312A2F45&0&1` — Fabricante: `wch.cn` — Estado: `OK`
- **Entorno detectado y listo en la PC de Fernando (`ferch`):**
  - `arduino-cli` `1.5.1` (`C:\Program Files\Arduino CLI\arduino-cli.exe`).
  - `arduino-cli board list` detecta `COM5` (`Serial Port (USB)`).
  - **Plataformas instaladas:** `arduino:avr@1.8.8` (incluye `avr-gcc@7.3.0-atmel3.6.1-arduino7` y `avrdude@8.0.0-arduino1`) y `esp32:esp32@3.3.12`.
  - **Compilación y carga verificadas:** Compilación de prueba con `arduino-cli compile --fqbn arduino:avr:uno` exitosa (`444` bytes flash / `9` bytes RAM). Listo para subir sketches en esa PC con `arduino-cli upload -p COM5 --fqbn arduino:avr:uno`.
  - `avrdude` (`Avrdude version 8.0-arduino.1`, ubicado en `%LOCALAPPDATA%\Arduino15\packages\arduino\tools\avrdude\8.0.0-arduino1\bin\avrdude.exe` en la PC de `ferch`): verificado contra `COM5` a `115200` baudios (bootloader Optiboot HW `3`, FW `4.4`, firma MCU **`1E 95 0F`** = **ATmega328P**).
  - Arduino IDE: no encontrado en rutas estándar (no es necesario teniendo `arduino-cli` + `arduino:avr` operativos).
  - `Python 3.13.15` con `pyserial 3.5` operativo.
- **Respaldo del firmware original (solo lectura):**
  - Flash completa (`32768` bytes): `PROYECTOFINAL/firmware/backup_original_flash.hex` (`78861` bytes en disco).
  - EEPROM completa (`1024` bytes): `PROYECTOFINAL/firmware/backup_original_eeprom.hex` (`2477` bytes en disco).
- **Respuesta Serial (`COM5` en PC de Fernando @ `115200` baudios, 8N1):**
  - Al abrir el puerto (reinicio por DTR), el robot responde de inmediato con **48 bytes** correspondientes a un firmware previamente cargado:
    ```text
    cm/tick=0.942
    ticks lado=32
    ticks giro 90=12
    ```
  - Se enviaron comandos de prueba (`\n`, `?`, `h\n`, `d\n`, `s\n`) a `115200` baudios sin recibir respuesta adicional (el sketch solo imprime esa cabecera de calibración/configuración al iniciar).
  - Lectura de comprobación a `9600` baudios arrojó 4 bytes basura (`54 1d d1 ff`), confirmando que el baudrate real del firmware es **`115200`**.
- **Estado del firmware tras la inspección:** **Intacto (no sobrescrito).** No se subió ningún sketch de prueba para preservar el firmware existente en el Arduino Uno.

### 7.1 Setup rápido para otras computadoras del equipo

Si un compañero (o su agente) trabaja con el robot físico desde **otra computadora** distinta a la de Fernando (`ferch`), debe ejecutar esta preparación la primera vez:

1. **Driver USB-Serial CH340 (`VID_1A86`, `PID_7523`):**
   - **Windows:** Instalar el driver oficial **CH340/CH341** (`wch.cn`) si el puerto serie no aparece al conectar el USB.
   - **Linux:** El soporte `ch341` viene en el kernel; asegurarse de tener permisos sobre el puerto agregando el usuario al grupo `dialout` (Debian/Ubuntu) o `uucp` (Arch) y reiniciando sesión.
   - **macOS:** Usar soporte nativo de macOS reciente o instalar el driver oficial de WCH si el dispositivo no aparece en `/dev/cu.*`.
2. **Detectar su propio puerto serie (NO asumir `COM5`):**
   - En cada computadora el sistema asigna un puerto distinto (`COMx` en Windows, `/dev/ttyUSB0` en Linux, `/dev/cu.usbserial-*` en macOS).
   - Conectar el robot por USB y verificar con `arduino-cli board list` cuál es el `<PUERTO>` asignado en esa PC.
3. **Instalar `arduino-cli` y el core AVR:**
   - Instalar `arduino-cli` (`winget install ArduinoSA.CLI` en Windows, `brew install arduino-cli` en macOS o script oficial de Arduino en Linux).
   - Instalar el soporte para Arduino Uno (esto descarga automáticamente `avr-gcc` y `avrdude`):
     ```bash
     arduino-cli core update-index
     arduino-cli core install arduino:avr
     ```
4. **Python + `pyserial` (para monitor serie y scripts de prueba):**
   - Instalar `pyserial` (`pip install pyserial`) para poder leer/enviar datos por consola serial a **`115200` baudios (8N1)**.
5. **Flujo estándar de compilación, carga y respaldo:**
   - Compilar: `arduino-cli compile --fqbn arduino:avr:uno <carpeta_sketch>`
   - Subir al robot: `arduino-cli upload -p <PUERTO> --fqbn arduino:avr:uno <carpeta_sketch>`
   - Monitor serie: `115200` baudios.
   - Si en algún momento se necesita devolver el robot al estado original de laboratorio, los respaldos en `firmware/backup_original_flash.hex` y `firmware/backup_original_eeprom.hex` se pueden restaurar usando `avrdude`.

### 7.2 Conexión inalámbrica Bluetooth HC-05 por RFCOMM

Con el firmware unificado `arduino/robot_kit_a/robot_kit_a.ino` cargado, el robot escucha simultáneamente por USB (`115200` bps) y por Bluetooth HC-05 (`9600` bps):

1. **Emparejamiento inicial (PIN clásico `1234` o `0000`):**
   - Encender el robot (interruptor `I / O`; LED del HC-05 parpadea rápido esperando conexión).
   - Emparejar el módulo `HC-05` desde Configuración de Bluetooth en Windows o con `bluetoothctl` en Linux.
2. **Conexión en Windows (RFCOMM directo por MAC o puerto COM SPP):**
   - Listar dispositivos emparejados y su dirección MAC:
     ```powershell
     python pc_tools\bt_rfcomm_nav.py --scan
     ```
   - Enviar coordenadas o abrir consola interactiva RFCOMM (usa socket nativo `AF_BLUETOOTH` / `BTPROTO_RFCOMM`, canal `1`):
     ```powershell
     python pc_tools\bt_rfcomm_nav.py --mac <AA:BB:CC:DD:EE:FF> --goto 12 10
     python pc_tools\bt_rfcomm_nav.py --mac <AA:BB:CC:DD:EE:FF>
     ```
   - También es compatible con el GUI `pc_tools\visor_mapa_gui.py` seleccionando `rfcomm://<MAC>` o el puerto `COM` Bluetooth saliente en la lista superior.
3. **Conexión en Linux (`rfcomm bind` o socket RFCOMM):**
   - Opción A (nodo `/dev/rfcomm0`):
     ```bash
     sudo rfcomm bind 0 <AA:BB:CC:DD:EE:FF> 1
     python3 pc_tools/bt_rfcomm_nav.py --port /dev/rfcomm0 --goto 12 10
     ```
   - Opción B (socket RFCOMM directo):
     ```bash
     python3 pc_tools/bt_rfcomm_nav.py --mac <AA:BB:CC:DD:EE:FF> --goto 12 10
     ```
4. **Comandos principales de navegación y autocalibración por RFCOMM:**
   - `GOTO,x,y` (o simplemente `x,y`), `GOTO_CM,x_cm,y_cm`, `GOTO_REL,dx,dy`, `HOME`, `START_EXPLORE`, `DUMP_MAP`, `CLEAR_MAP`, `ALIGN_WALL`, `AUTOCAL_TURN`, `GET_POSE`, `STATUS`, `STOP`.

---

## 8. Parámetros Físicos y Mecánicos Pendientes de Medir

> **Regla:** No utilizar valores supuestos para odometría o control definitivo sin medir el robot físico real. *(Nota: aunque el firmware previo imprime `cm/tick=0.942`, equivalente nominal a $\pi \cdot 6.0\text{ cm} / 20$, la medida física exacta debe comprobarse con vernier/regla).*

| Parámetro | Símbolo | Estado Actual |
| :--- | :---: | :--- |
| Diámetro real de las llantas | $D$ | `[Pendiente medir físicamente]` |
| Radio real de las llantas | $r$ | `[Pendiente medir físicamente]` |
| Distancia entre centros de llantas (vía / track width) | $L$ (o $b$) | `[Pendiente medir físicamente]` |
| Distancia lineal real por tick ($20$ ranuras/vuelta) | $\Delta s_{\text{tick}} = \pi D / 20$ | `[Pendiente medir físicamente]` |
| Ángulo de apertura (toe-out) de cada HC-SR04 | $\theta_{\text{us}}$ | `[Pendiente medir físicamente]` |
| Posición $(x, y)$ de ambos HC-SR04 respecto al centro del eje motriz | $(x_{\text{us}}, y_{\text{us}})$ | `[Pendiente medir físicamente]` |
| Masa total del robot con baterías | $m$ | `[Pendiente medir físicamente]` |
| Voltaje real en bornes de las 2x 18650 a plena carga | $V_{\text{bat}}$ | `[Pendiente medir físicamente]` |
