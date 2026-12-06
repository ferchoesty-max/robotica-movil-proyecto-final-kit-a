# Memoria de Contexto
- **Proyecto**: Robotica_Movil - PROYECTOFINAL (Robot diferencial 2WD Kit A LaVIRIA)
- **Workspace**: c:\Users\ferch\Documents\UniversidadMega\MATERIAS\Robotica_Movil\PROYECTOFINAL
- **Guardado**: 2026-12-05 22:50

## [Core Memory]
- Alumno: Fernando Daniel Tolentino Uribe (NUA: 395108, UGTO - DICIS) y equipo; Profesor: Dr. Juan Pablo I. Ramírez Paredes; entrega: 2026-12-10 23:59 (ZIP + README + PDF ACM 1 columna, NO generar ZIP/PDF aún).
- Hardware fijo: L298N (`D9/D4/D5` izq, `D10/D6/D7` der), encoders (`D2/D3`), HC-SR04 (`D13/D12` izq, `A1/A0` der; nunca parpadear `D13`), `D8` (`INPUT_PULLUP`), **HC-05** en `A2` (`TXD->S`, `V/G`) y `A3` (`S->1k->RXD->2k->G`) @ `9600` bps (MAC `98:D3:31:F5:EB:B7`).
- Repo GitHub (`main`): `https://github.com/ferchoesty-max/robotica-movil-proyecto-final-kit-a`. Mantener `[Pendiente medir físicamente]` en `docs/HARDWARE_Y_CONEXIONES.md` §8 hasta medir.

## [Conversational Memory]
- Commit `c52c2f2` subido a `origin/main`: selector de arena `1x1/2x2/3x3`, `cm/celda` (`15–50 cm` con auto-escalado de ticks), deslizadores de velocidad + presets, rediseño UI `UGTO · LaVIRIA` y `PROMPTS_DISENO_PY.md`.
- Pruebas en piso (`2026-12-04`) con arena `3x3 m` (`ArenaConfig.h` = `300`) y celdas de `50 cm`; verificado encoder izquierdo funcional (`PWM 85 -> ticksL=24`; parada a `PWM 75` por fricción estática), calibración de giros (`~20` der / `~19` izq) y guía de umbrales HC-SR04 (`obsBothCm`/`obsSingleCm`).
- Identificada mejora opcional pendiente en `banco_pruebas_gui.py`: proteger `Guardar EEPROM` si `GET_CFG` falla al conectar por BT y separar deslizadores `PWM Izq/Der`.

## [Pending Tasks]
- Opcional en `banco_pruebas_gui.py`: bloquear `Guardar EEPROM` si falló `GET_CFG` al conectar, agregar botón `Recargar desde Robot` y deslizadores independientes `PWM Izq/Der`.
- Terminar validación en piso (`3x3 m`, celdas `50 cm`) con exploración y navegación A\* (`GOTO` / `HOME`) por RFCOMM.
- Medir $D$, $L$ y $V_{\text{bat}}$ reales en `docs/HARDWARE_Y_CONEXIONES.md` §8; al final generar PDF ACM 1 columna y ZIP.

## [Archival Memory]
- Respaldos originales intactos: `firmware/backup_original_flash.hex` y `firmware/backup_original_eeprom.hex` (`scripts_bat/99_restaurar_original.bat`).
- Firmware único `arduino/robot_kit_a/robot_kit_a.ino` + librería `RobotKitA` (PID banco verificado en `datos_pruebas/pid_bench_verified.*`, `ALIGN_WALL`, `AUTOCAL_TURN`, `recoverForwardStall`, mapa EEPROM limpio, A\* en `PathPlanner.h`, `ArenaConfig.h` y `SET_ARENA`).
- PC tools + `.bat`: `pc_tools/{robot_serial,ui_widgets,banco_pruebas_gui,visor_mapa_gui,bt_rfcomm_nav}.py` y `scripts_bat/{01..04,99}_*.bat` (selector `1x1/2x2/3x3` y `cm/celda` en `.bat 01`).
- HC-05 (`98:D3:31:F5:EB:B7`) validado por RFCOMM; log en `datos_pruebas/ultima_sesion_log.txt`; guía en `C:\Users\ferch\Downloads\GUIA_PROYECTO_ROBOT_KIT_A.md`; `PROMPTS_DISENO_PY.md`; commits previos `0a617f7`, `cba16ce`, `f7ad5ab` y `c52c2f2`.
