# Memoria de Contexto
- **Proyecto**: Robotica_Movil - PROYECTOFINAL (Robot diferencial 2WD Kit A LaVIRIA)
- **Workspace**: c:\Users\ferch\Documents\UniversidadMega\MATERIAS\Robotica_Movil\PROYECTOFINAL
- **Guardado**: 2026-12-07 14:40

## [Core Memory]
- Equipo (DICIS - UGTO): Alexandro Vega Ramírez (`a.vega.r@ugto.mx`), Sebastián Puga Méndez (`s.pugamendez@ugto.mx`), Fernando Daniel Tolentino Uribe (`fd.tolentinouribe@ugto.mx`, NUA `395108`), Luis Eladio Zárate Gómez (`le.zarategomez@ugto.mx`), Juan Pablo Hernández Martínez (`jp.hernandezmartinez@ugto.mx`); Profesor: Dr. Juan Pablo I. Ramírez Paredes.
- Hardware fijo: L298N (`D9/D4/D5` izq, `D10/D6/D7` der), encoders (`D2/D3`), HC-SR04 (`D13/D12` izq, `A1/A0` der; nunca parpadear `D13`), `D8` (`INPUT_PULLUP`), **HC-05** en `A2`/`A3` @ `9600` bps (MAC `98:D3:31:F5:EB:B7`).
- Repo GitHub (`main`, push `814dd67`): `https://github.com/ferchoesty-max/robotica-movil-proyecto-final-kit-a`.

## [Conversational Memory]
- Documentado con comentarios y docstrings todo el código fuente (`arduino/robot_kit_a/robot_kit_a.ino`, `arduino/libraries/RobotKitA/*.h`, `pc_tools/*.py`); recompilado sin advertencias en `arduino-cli` (`31,950` B Flash / `835` B RAM) y validado en Python (`py_compile` y `--help`).
- Recompilado `ENTREGA_TEAMS/Reporte_Proyecto_Final_KitA_LaVIRIA.pdf` a **8 páginas** limpias (3,592,693 bytes): citas `[1]`–`[7]` integradas en el texto, autores con `y` y `Contacto de los autores:` en español, `f_{\text{mín}}`, `Sobrepaso (%)`, sin referencias huérfanas, validado con `revisar_texto.py` (salida 0) y temporales LaTeX borrados.
- Reconstruido `ENTREGA_TEAMS/Codigo_Proyecto_Final_KitA_LaVIRIA.zip` (94,445 bytes, 21 archivos): `README.md` en raíz actualizado con compilación en Arduino IDE, sin `99_restaurar_original.bat` y con `datos_pruebas/` (`pid_bench_verified.csv`, `ultima_sesion_log.txt`).

## [Pending Tasks]
- Subir `ENTREGA_TEAMS/Reporte_Proyecto_Final_KitA_LaVIRIA.pdf` y `ENTREGA_TEAMS/Codigo_Proyecto_Final_KitA_LaVIRIA.zip` a Microsoft Teams antes de la fecha límite (`2026-12-10 23:59`).
- Opcional: si desean restaurar el robot al estado de fábrica tras calificar, ejecutar `scripts_bat/99_restaurar_original.bat`.

## [Archival Memory]
- Respaldos originales intactos: `firmware/backup_original_flash.hex` y `firmware/backup_original_eeprom.hex` (`scripts_bat/99_restaurar_original.bat`).
- Firmware único `arduino/robot_kit_a/robot_kit_a.ino` + librería `RobotKitA` (`ArenaConfig.h` en `300`, `SET_ARENA`, `A*`, `ALIGN_WALL`, `AUTOCAL_TURN`, PID verificado en `datos_pruebas/pid_bench_verified.*`).
- PC tools + `.bat`: `pc_tools/{robot_serial,ui_widgets,banco_pruebas_gui,visor_mapa_gui,bt_rfcomm_nav}.py` y `scripts_bat/{01..04,99}_*.bat`.
- Log completo de pruebas reales en `datos_pruebas/ultima_sesion_log.txt`; guía técnica en `docs/HARDWARE_Y_CONEXIONES.md`; commits `0a617f7`, `cba16ce`, `f7ad5ab`, `c52c2f2` y `814dd67`.
