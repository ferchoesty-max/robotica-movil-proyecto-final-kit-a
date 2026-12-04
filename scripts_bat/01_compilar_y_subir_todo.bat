@echo off
setlocal EnableExtensions
chcp 65001 >nul
cd /d "%~dp0.."

echo ========================================================
echo   Kit A LaVIRIA - Compilar y Subir Firmware Unificado
echo ========================================================
echo.

REM --------------------------------------------------------------
REM  Uso rapido sin menu:
REM    01_compilar_y_subir_todo.bat [1|2|3|1x1|2x2|3x3|100|200|300] [cell=30] [solo] [nopause]
REM      1 / 1x1 / 100 = arena 1 x 1 m
REM      2 / 2x2 / 200 = arena 2 x 2 m
REM      3 / 3x3 / 300 = arena 3 x 3 m
REM      cell=<15..50>  = centimetros por celda (por defecto 30)
REM      solo          = compila sin subir al Arduino
REM      nopause       = termina sin esperar tecla (para automatizacion)
REM --------------------------------------------------------------

set "SOLO_MODE=0"
set "NO_PAUSE=0"
set "ARENA_OPT="
set "CELL_CM="

:parse_args
if "%~1"=="" goto :args_done
if /i "%~1"=="solo" (
    set "SOLO_MODE=1"
    shift
    goto :parse_args
)
if /i "%~1"=="nopause" (
    set "NO_PAUSE=1"
    shift
    goto :parse_args
)
if /i "%~1"=="cell" (
    if not "%~2"=="" (
        set "CELL_CM=%~2"
        shift
    )
    shift
    goto :parse_args
)
set "ARG=%~1"
if /i "%ARG:~0,5%"=="cell:" (
    set "CELL_CM=%ARG:~5%"
    shift
    goto :parse_args
)
if not defined ARENA_OPT (
    set "ARENA_OPT=%~1"
)
shift
goto :parse_args

:args_done

REM ---------- 0) Localizar arduino-cli ----------
set "ACLI=arduino-cli"
where arduino-cli >nul 2>&1
if errorlevel 1 (
    if exist "C:\Program Files\Arduino CLI\arduino-cli.exe" (
        set "ACLI=C:\Program Files\Arduino CLI\arduino-cli.exe"
    ) else (
        echo [ERROR] No se encontro arduino-cli. Instalalo con:  winget install ArduinoSA.CLI
        echo         y despues:  arduino-cli core install arduino:avr
        if "%NO_PAUSE%"=="0" pause
        exit /b 1
    )
)

REM ---------- 1) Mostrar configuracion actual de ArenaConfig.h ----------
set "HDR=arduino\robot_kit_a\ArenaConfig.h"
set "CUR_ARENA_CM="
if exist "%HDR%" (
    for /f "tokens=3" %%a in ('findstr /c:"#define ARENA_DEFAULT_CM" "%HDR%" 2^>nul') do set "CUR_ARENA_CM=%%a"
)
if defined CUR_ARENA_CM (
    if "%CUR_ARENA_CM%"=="100" echo Configuracion actual compilada: 1 x 1 m ^(100 cm^)
    if "%CUR_ARENA_CM%"=="200" echo Configuracion actual compilada: 2 x 2 m ^(200 cm^)
    if "%CUR_ARENA_CM%"=="300" echo Configuracion actual compilada: 3 x 3 m ^(300 cm^)
    if not "%CUR_ARENA_CM%"=="100" if not "%CUR_ARENA_CM%"=="200" if not "%CUR_ARENA_CM%"=="300" (
        echo Configuracion actual compilada: %CUR_ARENA_CM% cm
    )
    echo.
)

REM ---------- 2) Elegir tamano del mapa ----------
set "INTERACTIVE_MENU=0"
if defined ARENA_OPT goto :arena_elegida
set "INTERACTIVE_MENU=1"

echo Tamano del mapa / arena que va a explorar el robot:
echo.
echo   [1]  1 x 1 m   =  100 cm
echo   [2]  2 x 2 m   =  200 cm   ^(por defecto^)
echo   [3]  3 x 3 m   =  300 cm
echo.
choice /c 123 /n /t 30 /d 2 /m "Elige 1, 2 o 3 (si no eliges en 30 s se usa 2x2): "
set "ARENA_OPT=%errorlevel%"

:arena_elegida
set "ARENA_CM="
if /i "%ARENA_OPT%"=="1"    (set "ARENA_CM=100" & set "ARENA_TXT=1x1 m")
if /i "%ARENA_OPT%"=="1x1"  (set "ARENA_CM=100" & set "ARENA_TXT=1x1 m")
if /i "%ARENA_OPT%"=="100"  (set "ARENA_CM=100" & set "ARENA_TXT=1x1 m")
if /i "%ARENA_OPT%"=="2"    (set "ARENA_CM=200" & set "ARENA_TXT=2x2 m")
if /i "%ARENA_OPT%"=="2x2"  (set "ARENA_CM=200" & set "ARENA_TXT=2x2 m")
if /i "%ARENA_OPT%"=="200"  (set "ARENA_CM=200" & set "ARENA_TXT=2x2 m")
if /i "%ARENA_OPT%"=="3"    (set "ARENA_CM=300" & set "ARENA_TXT=3x3 m")
if /i "%ARENA_OPT%"=="3x3"  (set "ARENA_CM=300" & set "ARENA_TXT=3x3 m")
if /i "%ARENA_OPT%"=="300"  (set "ARENA_CM=300" & set "ARENA_TXT=3x3 m")
if not defined ARENA_CM (
    echo [ERROR] Opcion de mapa invalida: "%ARENA_OPT%". Usa 1, 2, 3, 1x1, 2x2, 3x3, 100, 200 o 300.
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

REM ---------- 2b) Elegir centimetros por celda ----------
if defined CELL_CM goto :celda_validada
if "%INTERACTIVE_MENU%"=="0" (
    set "CELL_CM=30"
    goto :celda_validada
)

echo.
echo Tamano de cada celda de la rejilla ^(afecta resolucion y ticks por paso^):
echo.
echo   [1]  20 cm / celda
echo   [2]  25 cm / celda
echo   [3]  30 cm / celda   ^(por defecto^)
echo   [4]  40 cm / celda
echo   [5]  Personalizado ^(15 a 50 cm^)
echo.
choice /c 12345 /n /t 20 /d 3 /m "Elige 1-5 (si no eliges en 20 s se usa 30 cm): "
set "CELL_OPT=%errorlevel%"
if "%CELL_OPT%"=="1" set "CELL_CM=20"
if "%CELL_OPT%"=="2" set "CELL_CM=25"
if "%CELL_OPT%"=="3" set "CELL_CM=30"
if "%CELL_OPT%"=="4" set "CELL_CM=40"
if "%CELL_OPT%"=="5" set /p "CELL_CM=Ingresa cm por celda (15-50, Enter=30): "
if not defined CELL_CM set "CELL_CM=30"

:celda_validada
set "GRID_CELLS="
for /f "tokens=1,2" %%x in ('python -c "c=max(15,min(50,round(float('%CELL_CM%')))); print(c, max(3,min(21,%ARENA_CM%//c)))" 2^>nul') do (
    set "CELL_CM=%%x"
    set "GRID_CELLS=%%y"
)
if not defined GRID_CELLS (
    echo [ERROR] Tamano de celda invalido: "%CELL_CM%". Usa un numero entre 15 y 50.
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

echo.
echo [OK] Mapa seleccionado: %ARENA_TXT% ^(ARENA_DEFAULT_CM = %ARENA_CM%^) ^| Celda: %CELL_CM% cm ^(~%GRID_CELLS% x %GRID_CELLS% celdas^)
echo      Tip: coloca el robot cerca de una esquina/borde mirando al lado abierto para cubrir toda el area.

REM ---------- 3) Escribir configuracion para firmware y GUIs ----------
> "%HDR%" echo // ArenaConfig.h  (lo regenera scripts_bat/01_compilar_y_subir_todo.bat)
>>"%HDR%" echo // Tamano de la arena de exploracion con el que arranca el robot.
>>"%HDR%" echo //   100 = 1 x 1 m   ^|   200 = 2 x 2 m   ^|   300 = 3 x 3 m
>>"%HDR%" echo // Se puede cambiar en caliente con SET_ARENA,^<cm^> (se pierde al reiniciar).
>>"%HDR%" echo #ifndef ARENA_CONFIG_H
>>"%HDR%" echo #define ARENA_CONFIG_H
>>"%HDR%" echo #define ARENA_DEFAULT_CM %ARENA_CM%
>>"%HDR%" echo #endif

> "pc_tools\arena_config.json" echo {"arena_cm": %ARENA_CM%, "label": "%ARENA_TXT%", "cell_cm": %CELL_CM%}
echo [OK] Escrito %HDR% y pc_tools\arena_config.json

REM ---------- 4) Compilar ----------
echo.
echo [1/3] Compilando arduino\robot_kit_a ...
"%ACLI%" compile --fqbn arduino:avr:uno --warnings all --libraries arduino\libraries arduino\robot_kit_a
if errorlevel 1 (
    echo [ERROR] Fallo la compilacion.
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

if "%SOLO_MODE%"=="1" (
    echo.
    echo [LISTO] Compilado con mapa %ARENA_TXT% ^(celda %CELL_CM% cm^). No se subio ^(modo "solo"^).
    if "%NO_PAUSE%"=="0" pause
    exit /b 0
)

REM ---------- 5) Detectar robot y subir ----------
set "COMPORT="
for /f "delims=" %%p in ('python pc_tools\robot_serial.py --detect-port 2^>nul') do set "COMPORT=%%p"
if "%COMPORT%"=="" (
    echo.
    echo [AVISO] Compilo bien, pero no se detecto el robot por USB.
    echo         Conecta el cable USB ^(driver CH340^) y vuelve a ejecutar este .bat.
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)
echo.
echo [2/3] Subiendo firmware a %COMPORT% ...
"%ACLI%" upload -p %COMPORT% --fqbn arduino:avr:uno arduino\robot_kit_a
if errorlevel 1 (
    echo [ERROR] Fallo la carga al Arduino en %COMPORT%. Cierra otras ventanas que usen el puerto.
    if "%NO_PAUSE%"=="0" pause
    exit /b 1
)

REM ---------- 6) Verificar respuesta y sincronizar cm/celda en EEPROM ----------
echo.
echo [3/3] Verificando respuesta y tamano de celda (%CELL_CM% cm) ...
python pc_tools\robot_serial.py --status --set-cell-cm %CELL_CM% --port %COMPORT%
if errorlevel 1 (
    echo [AVISO] El firmware se subio pero no respondio a STATUS. Revisa el cable o reinicia el robot.
)

echo.
echo [LISTO] Firmware 'robot_kit_a' cargado en %COMPORT% con mapa %ARENA_TXT% ^(celda %CELL_CM% cm^).
echo Ahora puedes usar 02_abrir_banco_pruebas.bat, 03_visor_mapa_y_navegacion.bat
echo o 04_enviar_coordenadas_bt_rfcomm.bat sin volver a flashear.
if "%NO_PAUSE%"=="0" pause
