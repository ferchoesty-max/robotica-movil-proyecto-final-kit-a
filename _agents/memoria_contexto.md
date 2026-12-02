# Memoria de Contexto
- **Proyecto**: Robotica_Movil - PROYECTOFINAL (Robot diferencial 2WD Kit A LaVIRIA)
- **Workspace**: PROYECTOFINAL (referencia PC Fernando/ferch: c:\Users\ferch\Documents\UniversidadMega\MATERIAS\Robotica_Movil\PROYECTOFINAL)
- **Guardado**: 2026-12-02 12:23

## [Core Memory]
- Alumno: Fernando Daniel Tolentino Uribe (NUA: 395108, UGTO - DICIS) y equipo; Profesor: Dr. Juan Pablo I. Ramírez Paredes; entrega: 2026-12-10 23:59 (ZIP + README + PDF ACM 1 columna, NO generar ZIP/PDF aún).
- Hardware fijo: Kit A LaVIRIA sin recolocar sensores (HC-SR04 en D13/D12 izq y A1/A0 der; L298N D9/D4/D5 izq y D10/D6/D7 der; encoders D2/D3; D8 INPUT_PULLUP). Nunca usar `D13`/`LED_BUILTIN` para parpadeos.
- Repo público GitHub (rama `main`): `https://github.com/ferchoesty-max/robotica-movil-proyecto-final-kit-a`. Mantener `[Pendiente medir físicamente]` en `docs/HARDWARE_Y_CONEXIONES.md` §8 hasta medir físicamente.

## [Conversational Memory]
- **BLOQUEADOR HARDWARE ACTUAL:** El ultrasónico izquierdo (`HC-SR04 · 1`) tenía `Echo` enchufado a `V13` (+5 V directo) y `Trig` a `S12`, generando cortocircuito y sobrecalentamiento severo (lectura fija `999.00`). Robot desconectado; debe reemplazarse el módulo.
- Se creó `docs/compras_electronicos.md` especificando el reemplazo exacto (Steren `ARD-350` / genérico `HC-SR04 5V` de 4 pines) y el pinout seguro (`GND`→`G12`, `VCC`→`V12`, `Trig`→`S13`, `Echo`→`S12`).
- Se inicializó repositorio Git en rama `main` y se publicó todo `PROYECTOFINAL/` en GitHub público bajo `ferchoesty-max`.

## [Pending Tasks]
- Comprar y reemplazar el `HC-SR04` izquierdo (Steren `ARD-350` o `HC-SR04 5V` 4 pines, ver `docs/compras_electronicos.md`) y cablearlo en `G12 / V12 / S13 / S12` antes de volver a encender.
- Verificar en `02_abrir_banco_pruebas.bat` que ambos `HC-SR04` miden en cm, que ambas llantas giran hacia el frente (portabaterías) y ajustar polaridad si alguna está invertida.
- Medir diámetro $D$, separación $L$ y voltaje de baterías (`docs/HARDWARE_Y_CONEXIONES.md` §8); calibrar en suelo 1 celda y giros de 90° + guardar en EEPROM.
- Probar `02_exploracion_mapeo`, leer el mapa con `04_visor_mapa.bat` y validar navegación con `03_navegacion_planificacion`.
- Tras el visto bueno en pruebas reales: generar reporte PDF en plantilla ACM 1 columna y ZIP final con `README.md`.

## [Archival Memory]
- Respaldos originales intactos: `firmware/backup_original_flash.hex` y `firmware/backup_original_eeprom.hex` (`scripts_bat/99_restaurar_original.bat`).
- Librería `arduino/libraries/RobotKitA/` + 3 sketches (`01_diagnostico_pid`, `02_exploracion_mapeo`, `03_navegacion_planificacion`) compilados limpios para `arduino:avr:uno`.
- Pruebas previas en banco (`COM6`, llantas elevadas): encoders aislados, `CHANGE` sin rebotes, PID independiente sintonizado en EEPROM (`datos_pruebas/pid_bench_verified.png` y `.csv`) y 4 primitivas (`F/B/L/R`) OK.
- PC tools + `.bat`: `pc_tools/robot_serial.py`, `banco_pruebas_gui.py`, `visor_mapa_gui.py`, `scripts_bat/01..05,99_*.bat`.
