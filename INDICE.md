# Índice Maestro — `PROYECTOFINAL` (Robótica Móvil - UGTO)

- **Alumno:** Fernando Daniel Tolentino Uribe (NUA: `395108`)
- **Profesor:** Dr. Juan Pablo I. Ramírez Paredes
- **Plataforma:** Robot diferencial 2WD **Kit A (LaVIRIA)** — Arduino Uno + Sensor Shield v5.0 + L298N
- **Estado actual:** Firmware único `robot_kit_a` operativo por USB (`115200` bps) y Bluetooth HC-05 RFCOMM (`9600` bps) con planificador **A\***, selector de arena `1x1 / 2x2 / 3x3 m` y tamaño de celda configurable (`15–50 cm`, auto-escalado de ticks) desde `01_compilar_y_subir_todo.bat` y las GUIs con diseño **UGTO · LaVIRIA**. Listo para calibración en piso y pruebas de exploración/navegación. Ver también [`PROMPTS_DISENO_PY.md`](PROMPTS_DISENO_PY.md).
- **Repositorio GitHub (público, rama `main`):** `https://github.com/ferchoesty-max/robotica-movil-proyecto-final-kit-a`

---

## Accesos Rápidos (Lectura Obligatoria)

1. **[`_agents/memoria_contexto.md`](_agents/memoria_contexto.md)** — Memoria persistente híbrida (estado actual, pendientes y registro histórico compacto).
2. **[`docs/HARDWARE_Y_CONEXIONES.md`](docs/HARDWARE_Y_CONEXIONES.md)** — Fuente única de verdad: pinout exacto, alimentación, notas críticas de electrónica, pruebas USB y parámetros pendientes de medir.
3. **[`_agents/rules/reglas_proyectofinal.md`](_agents/rules/reglas_proyectofinal.md)** — Reglas locales y protocolo obligatorio de arranque para futuras sesiones.
4. **[`_agents/skills/guardar_memoria/SKILL.md`](_agents/skills/guardar_memoria/SKILL.md)** — Skill para actualizar `PROYECTOFINAL/_agents/memoria_contexto.md` tras cada hito.

---

## Mapa de Carpetas y Archivos de `PROYECTOFINAL/`

```text
PROYECTOFINAL/
├── INDICE.md                                  # Este índice maestro
├── PROMPTS_DISENO_PY.md                       # Prompts listos para rediseñar visualmente pc_tools/*.py
├── _agents/
│   ├── memoria_contexto.md                    # Memoria persistente híbrida local
│   ├── rules/
│   │   └── reglas_proyectofinal.md            # Reglas y bootstrap obligatorio
│   └── skills/
│       └── guardar_memoria/
│           └── SKILL.md                       # Skill local de guardado de memoria
├── arduino/
│   ├── libraries/RobotKitA/                   # Librería compartida (config, HW, PID, primitivas, mapa, A*)
│   └── robot_kit_a/
│       ├── ArenaConfig.h                      # Arena por defecto (100/200/300 cm) generada por .bat 01
│       └── robot_kit_a.ino                    # Firmware único unificado (USB 115200 + HC-05 BT 9600)
├── docs/
│   ├── compras_electronicos.md                # Refacción requerida (Steren ARD-350 / HC-SR04) y conexión segura
│   └── HARDWARE_Y_CONEXIONES.md               # Ficha técnica verificada del robot
├── firmware/
│   ├── backup_original_flash.hex              # Respaldo flash original (32768 B)
│   └── backup_original_eeprom.hex             # Respaldo EEPROM original (1024 B)
├── pc_tools/
│   ├── robot_serial.py                        # Auto-detección CH340 + cliente USB (115200) y BT RFCOMM (9600)
│   ├── ui_widgets.py                          # Sistema de diseño UGTO LaVIRIA (HeaderBar, cards, SliderField, DistanceBar)
│   ├── banco_pruebas_gui.py                   # GUI Tkinter+Matplotlib: hardware, PID (Ess/Mp/tr/ts), velocidad y cm/celda
│   ├── visor_mapa_gui.py                      # GUI visor de mapa EEPROM, arena 1x1/2x2/3x3, cm/celda y A*
│   └── bt_rfcomm_nav.py                       # CLI RFCOMM (Windows/Linux) para explorar y enviar coordenadas
├── scripts_bat/
│   ├── 01_compilar_y_subir_todo.bat           # Selecciona mapa (1x1/2x2/3x3 m) y cm/celda, compila y sube robot_kit_a
│   ├── 02_abrir_banco_pruebas.bat             # Abre banco de pruebas PID y deslizadores de velocidad
│   ├── 03_visor_mapa_y_navegacion.bat         # Abre visor de mapa y navegación (USB o BT RFCOMM)
│   ├── 04_enviar_coordenadas_bt_rfcomm.bat    # Abre consola/CLI Bluetooth HC-05 por RFCOMM
│   └── 99_restaurar_original.bat              # Restaura respaldos originales de fábrica
└── [9 archivos gráficos originales abajo]
```

### Inventario de Imágenes y Esquemático Originales

| Archivo | Descripción |
| :--- | :--- |
| [`screencapture-file-C-Users-ferch-Downloads-Esquematico-Robokit-RM-html-2026-11-24-23_32_06.png`](screencapture-file-C-Users-ferch-Downloads-Esquematico-Robokit-RM-html-2026-11-24-23_32_06.png) | Esquemático oficial del robot diferencial (LaVIRIA - UGTO; Dr. Juan Pablo I. Ramírez Paredes y Emiliano García Pérez). |
| [`WhatsApp Image 2026-11-24 at 23.30.13.jpeg`](WhatsApp%20Image%202026-11-24%20at%2023.30.13.jpeg) | Vista superior completa del chasis (muestra etiqueta `Kit A`, L298N, Sensor Shield v5.0, encoders, interruptor, baterías 2x 18650 y 2x HC-SR04). |
| [`WhatsApp Image 2026-11-24 at 23.30.13 (1).jpeg`](WhatsApp%20Image%202026-11-24%20at%2023.30.13%20(1).jpeg) | Vista frontal: soportes negros 3D angulados con los dos HC-SR04 y portabaterías frontal. |
| [`WhatsApp Image 2026-11-24 at 23.30.13 (2).jpeg`](WhatsApp%20Image%202026-11-24%20at%2023.30.13%20(2).jpeg) | Vista inferior: motorreductores amarillos TT, discos de 20 ranuras, cableado del interruptor central y rueda loca trasera blanca. |
| [`WhatsApp Image 2026-11-24 at 23.30.13 (3).jpeg`](WhatsApp%20Image%202026-11-24%20at%2023.30.13%20(3).jpeg) | Close-up superior de Arduino Uno + Sensor Shield v5.0 y conexiones hacia L298N. |
| [`WhatsApp Image 2026-11-24 at 23.30.13 (4).jpeg`](WhatsApp%20Image%202026-11-24%20at%2023.30.13%20(4).jpeg) | Vista lateral lado `D0..D3` y `ANALOG IN`: montaje sobre cinta espuma, arneses de encoders y header `POWER`. |
| [`WhatsApp Image 2026-11-24 at 23.30.13 (5).jpeg`](WhatsApp%20Image%202026-11-24%20at%2023.30.13%20(5).jpeg) | Vista lateral lado USB-B / Jack DC: chip USB-Serial SOIC-16 (`CH340`), bornera azul sin uso y jumper amarillo `SEL`. |
| [`WhatsApp Image 2026-11-24 at 23.30.13 (6).jpeg`](WhatsApp%20Image%202026-11-24%20at%2023.30.13%20(6).jpeg) | Close-up cenital de alta nitidez sobre el Sensor Shield v5.0, jumpers `ENA`/`ENB` retirados en L298N y `D8` sin puente. |
| [`WhatsApp Image 2026-11-24 at 23.30.13 (7).jpeg`](WhatsApp%20Image%202026-11-24%20at%2023.30.13%20(7).jpeg) | Vista superior panorámica orientada con el frente hacia la izquierda; confirma distribución completa de arneses. |

---

## Resumen de Conexión PC / USB y Entorno Verificado

### En la computadora de Fernando (`ferch`, Windows — referencia ya instalada)
- **Puerto asignado en la PC de Fernando:** `COM5` (`USB-SERIAL CH340`, `USB\VID_1A86&PID_7523`, fabricante `wch.cn`, estado `OK`).
- **Comunicación Serial (`115200` baudios):** Operativa. El Arduino tiene un firmware cargado (conservado intacto) que al arrancar imprime: `cm/tick=0.942`, `ticks lado=32`, `ticks giro 90=12`.
- **Herramientas listas en la PC de Fernando:**
  - `arduino-cli` `1.5.1` (`C:\Program Files\Arduino CLI\arduino-cli.exe`) con core `arduino:avr@1.8.8` (`avr-gcc@7.3.0-atmel3.6.1-arduino7` + `avrdude 8.0-arduino.1`).
  - Bootloader y MCU verificados en `COM5` (`115200` baudios, Optiboot HW 3 / FW 4.4, firma `1E 95 0F` ATmega328P).
  - Respaldo previo guardado en `firmware/backup_original_flash.hex` y `firmware/backup_original_eeprom.hex`.
  - `Python 3.13.15` con `pyserial 3.5`.
  - Comando en la PC de Fernando: `arduino-cli compile --fqbn arduino:avr:uno <carpeta_sketch>` y `arduino-cli upload -p COM5 --fqbn arduino:avr:uno <carpeta_sketch>`.

### Para otras computadoras del equipo
- **No asumas `COM5`:** En cualquier otra PC del equipo el puerto cambia (`COMx` en Windows, `/dev/ttyUSB0` en Linux, `/dev/cu.usbserial-*` en macOS); detecta el tuyo con `arduino-cli board list`.
- **Qué instalar la primera vez:** Driver **CH340** (`wch.cn` en Windows / grupo `dialout` o `uucp` en Linux), `arduino-cli`, el core AVR (`arduino-cli core update-index && arduino-cli core install arduino:avr`, que incluye `avr-gcc` y `avrdude`) y `pyserial` (`pip install pyserial`).
- **Guía completa:** Ver subsección **7.1** de [`docs/HARDWARE_Y_CONEXIONES.md`](docs/HARDWARE_Y_CONEXIONES.md).

---

## Bitácora y Próximos Pasos

1. **Reemplazar sensor ultrasónico izquierdo (`HC-SR04 · 1`):** Comprar `ARD-350` (Steren) o `HC-SR04 5V` de 4 pines ([`docs/compras_electronicos.md`](docs/compras_electronicos.md)) y conectarlo en `G12 / V12 / S13 / S12` con el robot apagado.
2. **Validar hardware con baterías encendidas:** Abrir `scripts_bat/02_abrir_banco_pruebas.bat` (con llantas elevadas e interruptor central `I / O` encendido) para confirmar lecturas de ambos `HC-SR04`, polaridad de giro hacia el frente (portabaterías) y encoders (`D2/D3`).
2. **Medir parámetros físicos del robot:** Medir diámetro de llanta $D$, separación entre ruedas $L$, posición/ángulo de los HC-SR04 y voltaje real de las 2x 18650 (`[Pendiente medir físicamente]` en [`docs/HARDWARE_Y_CONEXIONES.md`](docs/HARDWARE_Y_CONEXIONES.md)).
3. **Sintonizar PID y calibrar primitivas:** Ajustar `Kp/Ki/Kd/FF` y ticks de celda/giro 90° en `banco_pruebas_gui.py`, guardar en EEPROM y exportar gráficas PNG/CSV.
4. **Probar exploración, visualización y navegación por Bluetooth RFCOMM:** Con el firmware único `arduino/robot_kit_a` cargado (`01_compilar_y_subir_todo.bat`), ejecutar exploración y enviar coordenadas de destino vía `03_visor_mapa_y_navegacion.bat` o `04_enviar_coordenadas_bt_rfcomm.bat`.
5. **Entrega final (solo tras visto bueno):** Redactar reporte PDF en plantilla ACM a una columna (con conclusiones por integrante) y empaquetar ZIP con `README.md`.
