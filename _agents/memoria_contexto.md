# Memoria de Contexto
- **Proyecto**: Robotica_Movil - PROYECTOFINAL (Robot diferencial 2WD Kit A LaVIRIA)
- **Workspace**: c:\Users\ferch\Documents\UniversidadMega\MATERIAS\Robotica_Movil\PROYECTOFINAL
- **Guardado**: 2026-12-04 13:02

## [Core Memory]
- Alumno: Fernando Daniel Tolentino Uribe (NUA: 395108, UGTO - DICIS) y equipo; Profesor: Dr. Juan Pablo I. Ramírez Paredes; entrega: 2026-12-10 23:59 (ZIP + README + PDF ACM 1 columna, NO generar ZIP/PDF aún).
- Hardware fijo: L298N (`D9/D4/D5` izq, `D10/D6/D7` der), encoders (`D2/D3`), HC-SR04 (`D13/D12` izq, `A1/A0` der; nunca parpadear `D13`), `D8` (`INPUT_PULLUP`), **HC-05** en `A2` (`TXD->S`, `V/G`) y `A3` (`S->1k->RXD->2k->G`) @ `9600` bps (MAC `98:D3:31:F5:EB:B7`).
- Repo GitHub (`main`): `https://github.com/ferchoesty-max/robotica-movil-proyecto-final-kit-a`. Mantener `[Pendiente medir físicamente]` en `docs/HARDWARE_Y_CONEXIONES.md` §8 hasta medir.

## [Conversational Memory]
- Agregado control de **cm por celda** (`15–50 cm`, presets `20/25/30/40 cm`) con auto-escalado proporcional de `ticksPerCellFwd`/`ticksPerCellRev` sin deriva por redondeo en `robot_serial.py` (`set_cell_size_cm`), `01_compilar_y_subir_todo.bat` (`cell=<cm>` + menú), `banco_pruebas_gui.py`, `visor_mapa_gui.py` y `bt_rfcomm_nav.py` (`--cell-cm`, `cell`).
- Aplicado rediseño visual integral `UGTO · LaVIRIA` en `pc_tools/` (`ui_widgets.py`, `banco_pruebas_gui.py`, `visor_mapa_gui.py`, `bt_rfcomm_nav.py`) y verificadas todas las pruebas (`py_compile`, smoke tests, exportación PNG 300 DPI y compilación firmware `2x2` `31950 B` / 0 warnings).
- Listos los cambios para commit y `git push origin main`.

## [Pending Tasks]
- Conectar USB y correr `01_compilar_y_subir_todo.bat` (elegir arena `1x1/2x2/3x3` y `cm/celda`), luego calibrar en piso por RFCOMM (`AUTOCAL_TURN` y `ticksPerCellFwd` en `02_abrir_banco_pruebas.bat`).
- Validar exploración y navegación A\* (`GOTO` / `HOME`) en `03_visor_mapa_y_navegacion.bat` o `04_enviar_coordenadas_bt_rfcomm.bat`.
- Medir $D$, $L$ y $V_{\text{bat}}$ reales en `docs/HARDWARE_Y_CONEXIONES.md` §8; al final generar PDF ACM 1 columna y ZIP.

## [Archival Memory]
- Respaldos originales intactos: `firmware/backup_original_flash.hex` y `firmware/backup_original_eeprom.hex` (`scripts_bat/99_restaurar_original.bat`).
- Firmware único `arduino/robot_kit_a/robot_kit_a.ino` + librería `RobotKitA` (PID banco verificado en `datos_pruebas/pid_bench_verified.*`, `ALIGN_WALL`, `AUTOCAL_TURN`, `recoverForwardStall`, mapa EEPROM limpio, A\* en `PathPlanner.h`, `ArenaConfig.h` y `SET_ARENA`).
- PC tools + `.bat`: `pc_tools/{robot_serial,ui_widgets,banco_pruebas_gui,visor_mapa_gui,bt_rfcomm_nav}.py` y `scripts_bat/{01..04,99}_*.bat` (selector `1x1/2x2/3x3` y `cm/celda` en `.bat 01`).
- HC-05 (`98:D3:31:F5:EB:B7`) validado por RFCOMM; log en `datos_pruebas/ultima_sesion_log.txt`; guía en `C:\Users\ferch\Downloads\GUIA_PROYECTO_ROBOT_KIT_A.md`; `PROMPTS_DISENO_PY.md`; commits previos `0a617f7`, `cba16ce` y `f7ad5ab`.
