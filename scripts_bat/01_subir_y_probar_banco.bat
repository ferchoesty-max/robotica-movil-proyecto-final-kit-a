@echo off
chcp 65001 >nul
cd /d "%~dp0.."

echo ========================================================
echo   Kit A LaVIRIA - Compilar, Subir y Abrir Banco PID
echo ========================================================

for /f "delims=" %%p in ('python pc_tools\robot_serial.py --detect-port') do set "COMPORT=%%p"
if "%COMPORT%"=="" (
    echo [ERROR] No se detecto el robot por USB. Verifica cable y driver CH340.
    pause
    exit /b 1
)
echo [OK] Robot detectado en puerto: %COMPORT%

echo.
echo [1/3] Compilando 01_diagnostico_pid...
arduino-cli compile --fqbn arduino:avr:uno --libraries arduino\libraries arduino\01_diagnostico_pid
if errorlevel 1 (
    echo [ERROR] Fallo la compilacion.
    pause
    exit /b 1
)

echo.
echo [2/3] Subiendo firmware a %COMPORT%...
arduino-cli upload -p %COMPORT% --fqbn arduino:avr:uno arduino\01_diagnostico_pid
if errorlevel 1 (
    echo [ERROR] Fallo la carga al Arduino en %COMPORT%.
    pause
    exit /b 1
)

echo.
echo [3/3] Abriendo Banco de Pruebas y Sintonizacion PID...
python pc_tools\banco_pruebas_gui.py
if errorlevel 1 pause
