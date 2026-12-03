@echo off
chcp 65001 >nul
cd /d "%~dp0.."

echo ========================================================
echo   Kit A LaVIRIA - Compilar y Subir Firmware Unificado
echo ========================================================

for /f "delims=" %%p in ('python pc_tools\robot_serial.py --detect-port') do set "COMPORT=%%p"
if "%COMPORT%"=="" (
    echo [ERROR] No se detecto el robot por USB. Verifica cable y driver CH340.
    pause
    exit /b 1
)
echo [OK] Robot detectado en puerto USB: %COMPORT%

echo.
echo [1/2] Compilando arduino\robot_kit_a...
arduino-cli compile --fqbn arduino:avr:uno --warnings all --libraries arduino\libraries arduino\robot_kit_a
if errorlevel 1 (
    echo [ERROR] Fallo la compilacion.
    pause
    exit /b 1
)

echo.
echo [2/2] Subiendo firmware unificado a %COMPORT%...
arduino-cli upload -p %COMPORT% --fqbn arduino:avr:uno arduino\robot_kit_a
if errorlevel 1 (
    echo [ERROR] Fallo la carga al Arduino en %COMPORT%.
    pause
    exit /b 1
)

echo.
echo [LISTO] Firmware unificado 'robot_kit_a' cargado en %COMPORT%.
echo Puedes usar 02_abrir_banco_pruebas.bat, 03_visor_mapa_y_navegacion.bat
echo o 04_enviar_coordenadas_bt_rfcomm.bat sin volver a flashear.
pause
