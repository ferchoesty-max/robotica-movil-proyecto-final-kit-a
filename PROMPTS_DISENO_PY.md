# Prompts para Rediseñar los Programas Python (`pc_tools/`) — Kit A LaVIRIA

Este documento contiene prompts listos para copiar y pegar en otro modelo (Claude, GPT, Gemini, etc.) cuando quieras mejorar el **diseño visual / UI / UX** de las interfaces de escritorio y consola para la demostración con el **Dr. Juan Pablo I. Ramírez Paredes**.

---

## Cómo usar estos prompts

1. Abre una conversación nueva con el otro modelo dentro de la carpeta `PROYECTOFINAL`.
2. **Opción recomendada (todo coherente en una sola pasada):** pega el **Prompt 1 (Maestro)** y luego el **Prompt 5 (Auditoría)**.
3. **Opción por partes (si prefieres ir archivo por archivo o si se acaba el contexto):** pega en orden **Prompt 2** → **Prompt 3** → **Prompt 4** → **Prompt 5**.
4. Antes de cualquier prompt, no cambies nada del firmware Arduino: todo el rediseño es **exclusivamente visual/UX** sobre `pc_tools/`.

---

## Reglas de Oro que debe respetar el otro modelo (ya incluidas en los prompts)

- **NO modificar** `arduino/`, `scripts_bat/`, `firmware/`, `docs/` ni borrar/renombrar imágenes.
- **NO cambiar** el protocolo serial/RFCOMM (`PING`, `STATUS`, `MOT`, `PID_TEST`, `PRIM`, `GET_CFG`, `SET_CFG`, `SAVE_CFG`, `RESET_CFG`, `TEST_EEPROM`, `ALIGN_WALL`, `AUTOCAL_TURN`, `START_EXPLORE`, `DUMP_MAP`, `CLEAR_MAP`, `SET_ARENA`, `GET_POSE`, `RESET_POSE`, `SET_GOAL`, `PLAN`, `GOTO`, `HOME`, `STOP`).
- **Cero dependencias externas nuevas obligatorias:** usar únicamente librería estándar de Python + `tkinter`/`ttk` + `matplotlib` + `pyserial` (para que siga funcionando con los `.bat` actuales sin instalar paquetes extra).
- **Conservar intactos:** el botón rojo de **PARO DE EMERGENCIA (`STOP`)** siempre visible en la barra superior, los deslizadores (`SliderField`) y presets (`Lento / Normal / Rapido`) de velocidad, el selector de arena `1x1 / 2x2 / 3x3 m`, y el formato de exportación **PNG 300 DPI con fondo blanco** (ideal para el reporte ACM) + CSV/JSON.

---

## Prompt 1 (Maestro — Rediseño visual integral y coherente de todo `pc_tools/`)

```text
Lee primero `INDICE.md`, `_agents/memoria_contexto.md` y `_agents/rules/reglas_proyectofinal.md`.

Quiero elevar el diseño visual (UI/UX) de las herramientas Python en `pc_tools/` (`ui_widgets.py`, `banco_pruebas_gui.py`, `visor_mapa_gui.py` y `bt_rfcomm_nav.py`) para presentar el proyecto final ante el profesor Dr. Juan Pablo I. Ramírez Paredes (UGTO - LaVIRIA), haciéndolas lucir como software profesional de laboratorio de robótica.

RESTRICCIONES ESTRICTAS:
1. NO modifiques `arduino/`, `scripts_bat/`, `firmware/`, `docs/` ni el protocolo de comandos/respuestas ni las firmas públicas de `pc_tools/robot_serial.py`.
2. NO agregues dependencias `pip` nuevas obligatorias: usa únicamente `tkinter`/`ttk`, `matplotlib`, `pyserial` y librería estándar de Python (Windows y Linux compatibles).
3. Conserva el botón rojo `PARO DE EMERGENCIA (STOP)` siempre accesible en la barra superior, el guardado de log en `datos_pruebas/ultima_sesion_log.txt`, los deslizadores `SliderField` y presets de velocidad, el selector de arena `1x1 / 2x2 / 3x3 m` y la exportación PNG 300 DPI + CSV/JSON.
4. En las figuras exportadas (`savefig`), el lienzo de la gráfica/mapa DEBE exportarse limpio, legible y con fondo blanco (`facecolor="white"`) para poder incrustarlo directo en el reporte PDF ACM.

QUÉ MEJORAR EN EL DISEÑO:
1. **Sistema de diseño compartido en `pc_tools/ui_widgets.py`**:
   - Define una paleta de colores coherente (tema claro profesional de ingeniería: fondo `#F4F6F9`, tarjetas `#FFFFFF` con bordes `#D9E1EC`, acento institucional azul `#0F4C81`, éxito `#1B8A5A`, advertencia `#D97706`, peligro `#C62828`, texto `#1E293B`, texto secundario `#526071`), tipografía (`Segoe UI` / `Consolas` con fallbacks portables) y configuración centralizada de `ttk.Style` (`clam` configurado).
   - Mejora visualmente `SliderField` (etiqueta clara, barra moderna, caja numérica estilizada, unidad en badge o texto tenue) y agrega componentes reutilizables si ayudan (`StatusBadge`, `SectionCard`, `MetricCard`, `apply_lab_theme(root)`).
2. **`pc_tools/banco_pruebas_gui.py`**:
   - Barra superior limpia con título/subtítulo discreto ("Kit A LaVIRIA · UGTO"), selector de puerto/RFCOMM, badge de estado de conexión (`Desconectado` / `USB` / `BT RFCOMM`) y botón `STOP` destacado.
   - Pestaña 1 (Hardware): barras de progreso/distancia visuales en tiempo real para `HC-SR04 Izq` y `HC-SR04 Der` además del valor numérico en cm, indicador visual claro de `LIBRE` vs `OBSTACULO DETECTADO`, y tarjeta de estado CRC de EEPROM con chips de color (`OK` verde / `VACIO` gris o ámbar).
   - Pestaña 2 (PID): tarjetas KPI compactas para `Ess`, `Mp`, `tr` y `ts` de ambas ruedas (Izq y Der), y gráficas Matplotlib con estilo limpio (sin bordes superior/derecho, grillas sutiles, leyenda legible, fondo blanco al exportar).
   - Pestaña 3 (Primitivas): tarjetas bien alineadas para calibración geométrica, deck moderno de deslizadores de velocidad con botones de preset (`Lento`, `Normal`, `Rapido`) diferenciados visualmente, pad direccional tipo cruceta bien proporcionado para `F/B/L/R` y consola de primitivas con colores por tipo de evento (`PRIM_DONE`, `AUTOCAL`, `ERROR`).
3. **`pc_tools/visor_mapa_gui.py`**:
   - Aspecto de dashboard de navegación robótica (estilo RViz claro): barra superior unificada con badge de conexión y `STOP`, panel lateral organizado en tarjetas colapsables o bien espaciadas (Mapa/Arena `1x1 / 2x2 / 3x3`, Destino y Planificación A*, Exportación, Tarjetas de Pose/Celdas/Ruta A* y Consola en vivo con colores).
   - Mapa Matplotlib con estética de alta calidad: cuadrícula limpia, celdas visitadas/libres/ocupadas/desconocidas con alto contraste agradable (sin hatch agresivo en toda celda desconocida si oscurece la vista), robot orientado con icono/flecha visible, inicio marcado, meta con marcador claro, ruta A* con línea suave y nodos marcados, y coordenadas legibles.
4. **`pc_tools/bt_rfcomm_nav.py`**:
   - Consola RFCOMM con colores ANSI seguros en Windows (`os.system("")` o secuencia compatible, con `--no-color` o fallback limpio si no es TTY), banner de bienvenida ordenado, menú de comandos en tabla clara y mapa ASCII con símbolos/colores diferenciados para robot, meta, obstáculos y celdas visitadas.

Al terminar:
- Verifica `python -m py_compile` en todos los `.py` de `pc_tools/`.
- Ejecuta pruebas smoke instanciando `BancoPruebasApp` y `VisorMapaApp` con `withdraw()` verificando `SliderField`, `_plot_pid_results` con `datos_pruebas/pid_bench_verified.csv`, `_draw_map` y exportación PNG.
- Actualiza `_agents/memoria_contexto.md` usando `_agents/skills/guardar_memoria/SKILL.md`.
```

---

## Prompt 2 (Solo Banco de Pruebas — `ui_widgets.py` + `banco_pruebas_gui.py`)

```text
Lee `INDICE.md`, `_agents/memoria_contexto.md`, `pc_tools/ui_widgets.py` y `pc_tools/banco_pruebas_gui.py`.

Mejora únicamente el diseño visual y la ergonomía de `pc_tools/ui_widgets.py` y `pc_tools/banco_pruebas_gui.py` (ejecutado desde `scripts_bat/02_abrir_banco_pruebas.bat`) para presentarlo ante el profesor Dr. Juan Pablo I. Ramírez Paredes.

REGLAS:
- NO cambies `arduino/`, `robot_serial.py`, ni ningún comando del protocolo (`MOT`, `PID_TEST`, `PRIM`, `GET_CFG`, `SET_CFG`, `SAVE_CFG`, `RESET_CFG`, `TEST_EEPROM`, `ALIGN_WALL`, `AUTOCAL_TURN`, `STOP`).
- NO agregues dependencias externas fuera de `tkinter`/`ttk`, `matplotlib`, `pyserial` y stdlib.
- Mantén toda la lógica actual de `ScrollableFrame`, `SliderField`, presets `Lento/Normal/Rapido`, `_call_with_bt_retry`, `_send_cfg_async`, cálculo `compute_step_metrics` y exportación PNG 300 DPI + CSV.

MEJORAS DESEADAS:
1. Crea un tema `ttk.Style("clam")` limpio de laboratorio (paleta clara `#F4F6F9` / tarjetas blancas `#FFFFFF` / azul UGTO `#0F4C81` / botón rojo `STOP` destacado / badge de conexión USB o Bluetooth RFCOMM).
2. En Pestaña 1 (`Hardware y Polaridad`): añade medidores visuales horizontales (`ttk.Progressbar` o `tk.Canvas` graduado de 0 a 100 cm) para ambos `HC-SR04` junto al texto en cm, un indicador visual claro de `LIBRE` vs `OBSTACULO DETECTADO`, y una barra de estado visual para `Verificar EEPROM (CRC)`.
3. En Pestaña 2 (`Sintonizacion PID`): presenta las métricas `Ess`, `Mp`, `tr` y `ts` de Izq y Der en tarjetas/tabla fácil de leer durante la demo en vivo, y estiliza las gráficas Matplotlib (colores contrastados, grilla discreta, spines limpios, fondo blanco para el reporte ACM).
4. En Pestaña 3 (`Primitivas y Calibracion`): estiliza los 4 deslizadores de velocidad y botones `Lento / Normal / Rapido` para que quede claro qué preset está activo, mejora la cruceta `F / L / R / B` y colorea los mensajes clave del log (`PRIM_DONE`, `AUTOCAL_DONE`, `ERROR`).

Al terminar, verifica `python -m py_compile` y haz una prueba smoke de `BancoPruebasApp` (con `withdraw()`, probando `SliderField`, presets y `_plot_pid_results` con `datos_pruebas/pid_bench_verified.csv`).
```

---

## Prompt 3 (Solo Visor de Mapa y Navegación A* — `visor_mapa_gui.py`)

```text
Lee `INDICE.md`, `_agents/memoria_contexto.md`, `pc_tools/visor_mapa_gui.py` y `pc_tools/ui_widgets.py`.

Mejora el diseño visual de `pc_tools/visor_mapa_gui.py` (ejecutado desde `scripts_bat/03_visor_mapa_y_navegacion.bat`) manteniendo el mismo estilo profesional de laboratorio que `ui_widgets.py` / `banco_pruebas_gui.py`.

REGLAS:
- NO cambies `arduino/`, `robot_serial.py`, ni el formato del log `datos_pruebas/ultima_sesion_log.txt` ni los comandos (`DUMP_MAP`, `CLEAR_MAP`, `RESET_POSE`, `START_EXPLORE`, `SET_ARENA`, `SET_GOAL`, `PLAN`, `GOTO`, `HOME`, `STOP`).
- NO agregues dependencias externas fuera de `tkinter`/`ttk`, `matplotlib`, `pyserial` y stdlib.
- Conserva el clic izquierdo sobre el mapa para seleccionar celda destino, el selector `1x1 / 2x2 / 3x3 m` sincronizado con `arena_config.json`, y la exportación PNG 300 DPI (fondo blanco) + JSON.

MEJORAS DESEADAS:
1. Barra superior con badge de estado (`Desconectado` / `USB` / `BT RFCOMM`), botón `Conectar` y `PARO DE EMERGENCIA (STOP)` rojo prominente.
2. Panel lateral izquierdo bien jerarquizado en tarjetas (usa `ScrollableFrame` de `ui_widgets.py` si hace falta para que nada se corte en pantallas 1080p con escala 125%-150%):
   - Tarjeta de Mapa y Exploración (`Leer Mapa`, `Limpiar Mapa`, `Reiniciar Pose`, `Explorar Entorno` como botón primario).
   - Tarjeta de Tamaño de Arena (`1x1`, `2x2`, `3x3 m` + `Aplicar al robot`).
   - Tarjeta de Navegación A* (`X`, `Y`, `Solo Planificar`, `Planificar Guardado`, `Ir a Destino (GOTO)`, `HOME`).
   - Tarjeta de Telemetría rápida (pose `(x, y, dir)`, celdas visitadas/libres/ocupadas, longitud/distancia/giros de ruta A*).
   - Consola en vivo con etiquetas de color (`STEP`, `SENSE`, `BLOCKED`, `PATH_OK`, `NAV_ARRIVED`, `ERROR/AVISO`).
3. Render del mapa en Matplotlib mucho más limpio y moderno:
   - Colores armónicos para celdas desconocidas, libres, visitadas y obstáculos (legible tanto en pantalla como impreso en PDF ACM), flecha de orientación del robot y del origen bien visibles, trayectoria A* destacada con inicio/fin y leyenda ordenada fuera o en esquina sin tapar la arena.

Al terminar, verifica `python -m py_compile pc_tools\visor_mapa_gui.py` y haz una prueba smoke creando `VisorMapaApp` con `withdraw()` y dibujando un mapa de prueba con obstáculos y ruta A*.
```

---

## Prompt 4 (Solo Consola Bluetooth RFCOMM — `bt_rfcomm_nav.py`)

```text
Lee `pc_tools/bt_rfcomm_nav.py` y `pc_tools/robot_serial.py`.

Mejora la presentación en terminal de `pc_tools/bt_rfcomm_nav.py` (`scripts_bat/04_enviar_coordenadas_bt_rfcomm.bat`) usando únicamente librería estándar de Python (sin `rich`/`colorama` obligatorios).

REGLAS:
- Mantén todas las banderas CLI actuales (`--scan`, `--mac`, `--port`, `--channel`, `--goto`, `--goto-cm`, `--explore`, `--arena`, `--autocal`, `--dump-map`) y todos los comandos interactivos (`x,y`, `goto`, `goto_cm`, `goto_rel`, `explore`, `map`, `pose`, `reset_pose`, `home`, `align`, `autocal`, `arena`, `eeprom`, `status`, `stop`, `quit`).
- Habilita secuencias ANSI en Windows de forma segura (`ctypes` / VirtualTerminalProcessing con fallback automático a texto plano si no es TTY o si falla).

MEJORAS DESEADAS:
1. Banner de inicio limpio con estado de conexión, firmware detectado y tamaño de arena activo.
2. Tabla de comandos agrupada y legible al entrar al modo interactivo (y comando `help` / `?` para volverla a ver).
3. `print_ascii_map`: render más claro con colores ANSI diferenciando `.` (libre), `V` (visitada), `#` (obstáculo), `?` (desconocida), `R` (pose del robot si está disponible) y `G` (destino si es válido), más leyenda breve debajo del mapa.
4. Resaltado por color para respuestas (`NAV_ARRIVED`/`EXPLORE_DONE` en verde, `BLOCKED`/`AVISO` en amarillo, `ERR`/`ABORT` en rojo).

Verifica al final con `python -m py_compile pc_tools\bt_rfcomm_nav.py` y `python pc_tools\bt_rfcomm_nav.py --help`.
```

---

## Prompt 5 (Auditoría Final Anti-Regresiones)

```text
Ejecuta una auditoría completa de `PROYECTOFINAL` después del rediseño visual de `pc_tools/`:
1. Verifica con `git status` y `git diff --stat` que NO se modificó nada en `arduino/`, `firmware/`, `docs/` ni las imágenes originales.
2. Ejecuta `python -m py_compile` sobre todos los archivos `.py` de `pc_tools/`.
3. Ejecuta pruebas smoke sin hardware instanciando `BancoPruebasApp` y `VisorMapaApp` con `withdraw()`, probando:
   - `SliderField` y presets de velocidad (`Lento`, `Normal`, `Rapido`).
   - Gráfica PID y cálculo de métricas con `datos_pruebas/pid_bench_verified.csv`, más guardado temporal de PNG 300 DPI comprobando que el archivo se genera y tiene fondo blanco limpio.
   - Dibujo de mapa de ocupación con ruta A* y exportación PNG/JSON temporal (borrando los archivos temporales de prueba al terminar).
   - `python pc_tools\robot_serial.py --help` y `python pc_tools\bt_rfcomm_nav.py --help`.
4. Compila el firmware con `cmd /c scripts_bat\01_compilar_y_subir_todo.bat 2x2 solo nopause` para confirmar que todo sigue compilando sin warnings.
5. Actualiza `_agents/memoria_contexto.md` siguiendo `_agents/skills/guardar_memoria/SKILL.md`.
```
