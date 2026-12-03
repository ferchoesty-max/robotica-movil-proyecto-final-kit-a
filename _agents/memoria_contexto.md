# Memoria de Contexto
- **Proyecto**: Robotica_Movil - PROYECTOFINAL (Robot diferencial 2WD Kit A LaVIRIA)
- **Workspace**: PROYECTOFINAL (c:\Users\ferch\Documents\UniversidadMega\MATERIAS\Robotica_Movil\PROYECTOFINAL)
- **Guardado**: 2026-12-03 15:06

## [Core Memory]
- Alumno: Fernando Daniel Tolentino Uribe (NUA: 395108, UGTO - DICIS) y equipo; Profesor: Dr. Juan Pablo I. Ramírez Paredes; entrega: 2026-12-10 23:59 (ZIP + README + PDF ACM 1 columna, NO generar ZIP/PDF aún).
- Hardware fijo: L298N D9/D4/D5 izq y D10/D6/D7 der; encoders D2/D3; HC-SR04 D13/D12 izq y A1/A0 der; D8 INPUT_PULLUP; **HC-05 Bluetooth** en `A2` (`TXD->S`, `VCC->V`, `GND->G`) y `A3` (`S->1k->RXD->2k->G`) @ 9600 bps. Nunca usar `D13`/`LED_BUILTIN` para parpadeos.
- Repo GitHub (`main`): `https://github.com/ferchoesty-max/robotica-movil-proyecto-final-kit-a`. Mantener `[Pendiente medir físicamente]` en `docs/HARDWARE_Y_CONEXIONES.md` §8 hasta medir físicamente.

## [Conversational Memory]
- Se refactorizó todo el firmware a un **único sketch** `arduino/robot_kit_a/robot_kit_a.ino` (USB 115200 + HC-05 `SoftwareSerial` 9600) compilado con `arduino-cli` (~28.6 KB Flash / 833 B RAM).
- Se agregaron herramientas RFCOMM en `pc_tools/robot_serial.py` (`rfcomm://MAC`, BT COM, `/dev/rfcomm*`) y `pc_tools/bt_rfcomm_nav.py` para enviar coordenadas (`GOTO`, `GOTO_CM`, `x,y`), explorar y leer mapa sin cables.
- Nota hardware previa: verificar si el `HC-SR04` izquierdo ya fue reemplazado (`G12/V12/S13/S12`, `docs/compras_electronicos.md`) antes de encender pruebas en piso.

## [Pending Tasks]
- Confirmar reemplazo físico del `HC-SR04` izquierdo (`G12/V12/S13/S12`) y validar lecturas en `02_abrir_banco_pruebas.bat`.
- Medir diámetro $D$, separación $L$ y voltaje de baterías (`docs/HARDWARE_Y_CONEXIONES.md` §8); calibrar 1 celda y giros 90° en EEPROM.
- Emparejar HC-05 en PC (`bt_rfcomm_nav.py --scan`), explorar arena y validar envío de coordenadas `GOTO` por RFCOMM.
- Tras visto bueno en pruebas reales: generar PDF ACM 1 columna y ZIP final con `README.md`.

## [Archival Memory]
- Respaldos originales intactos: `firmware/backup_original_flash.hex` y `firmware/backup_original_eeprom.hex` (`scripts_bat/99_restaurar_original.bat`).
- Librería `arduino/libraries/RobotKitA/` + sketch único `arduino/robot_kit_a/robot_kit_a.ino`; PID base verificado en banco (`datos_pruebas/pid_bench_verified.png` y `.csv`).
- PC tools + `.bat`: `pc_tools/{robot_serial,banco_pruebas_gui,visor_mapa_gui,bt_rfcomm_nav}.py` y `scripts_bat/{01..04,99}_*.bat`.
