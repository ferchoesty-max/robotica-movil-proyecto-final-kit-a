# Memoria de Contexto
- **Proyecto**: Robotica_Movil - PROYECTOFINAL (Robot diferencial 2WD Kit A LaVIRIA)
- **Workspace**: PROYECTOFINAL (c:\Users\ferch\Documents\UniversidadMega\MATERIAS\Robotica_Movil\PROYECTOFINAL)
- **Guardado**: 2026-12-03 17:02

## [Core Memory]
- Alumno: Fernando Daniel Tolentino Uribe (NUA: 395108, UGTO - DICIS) y equipo; Profesor: Dr. Juan Pablo I. Ramírez Paredes; entrega: 2026-12-10 23:59 (ZIP + README + PDF ACM 1 columna, NO generar ZIP/PDF aún).
- Hardware fijo: L298N D9/D4/D5 izq y D10/D6/D7 der; encoders D2/D3; HC-SR04 D13/D12 izq y A1/A0 der; D8 INPUT_PULLUP; **HC-05 Bluetooth** en `A2` (`TXD->S`, `VCC->V`, `GND->G`) y `A3` (`S->1k->RXD->2k->G`) @ 9600 bps (MAC emparejada `98:D3:31:F5:EB:B7`). Nunca usar `D13`/`LED_BUILTIN` para parpadeos.
- Repo GitHub (`main`, commit base `cba16ce`): `https://github.com/ferchoesty-max/robotica-movil-proyecto-final-kit-a`. Mantener `[Pendiente medir físicamente]` en `docs/HARDWARE_Y_CONEXIONES.md` §8 hasta medir físicamente.

## [Conversational Memory]
- Firmware único `arduino/robot_kit_a/robot_kit_a.ino` (USB 115200 + HC-05 RFCOMM 9600): incluye reinicio limpio de mapa en EEPROM (`CLEAR_MAP` / `EXPLORE_START`), recuperación de atascos, auto-alineación frontal contra paredes (`ALIGN_WALL` + automática en exploración) y rutina `AUTOCAL_TURN` frente a pared para sintonizar `ticksTurnLeft90`/`ticksTurnRight90` en EEPROM.
- Velocidades base ajustadas en `RobotConfig.h`: `turnSpeedCmS = 9.0`, `cruiseSpeedCmS = 13.0` para reducir derrape.
- `pc_tools/robot_serial.py` estabilizado en Windows RFCOMM con `select.select` + `reconnect()`, y `banco_pruebas_gui.py` + `visor_mapa_gui.py` + `bt_rfcomm_nav.py` soportan RFCOMM inalámbrico completo.

## [Pending Tasks]
- Cuando terminen de cargar las 2x 18650: conectar USB una vez y correr `scripts_bat/01_compilar_y_subir_todo.bat` para flashear el firmware actualizado (con `ALIGN_WALL` y `AUTOCAL_TURN`).
- Desconectar USB y por `rfcomm://98:D3:31:F5:EB:B7` en `02_abrir_banco_pruebas.bat` correr `AUTOCAL_TURN` frente a una pared plana (15-20 cm) y calibrar `ticksPerCellFwd` en suelo.
- Explorar arena en `03_visor_mapa_y_navegacion.bat` y validar `GOTO` / `HOME` por RFCOMM.
- Medir $D$, $L$ y $V_{\text{bat}}$ reales en `docs/HARDWARE_Y_CONEXIONES.md` §8; al final generar PDF ACM 1 columna y ZIP.

## [Archival Memory]
- Respaldos originales intactos: `firmware/backup_original_flash.hex` y `firmware/backup_original_eeprom.hex` (`scripts_bat/99_restaurar_original.bat`).
- Librería `arduino/libraries/RobotKitA/` + sketch único `arduino/robot_kit_a/robot_kit_a.ino`; PID base verificado en banco (`datos_pruebas/pid_bench_verified.png` y `.csv`).
- PC tools + `.bat`: `pc_tools/{robot_serial,banco_pruebas_gui,visor_mapa_gui,bt_rfcomm_nav}.py` y `scripts_bat/{01..04,99}_*.bat`.
