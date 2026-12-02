@echo off
chcp 65001 >nul
cd /d "%~dp0.."

echo ========================================================
echo   Kit A LaVIRIA - Subir Sketch 03: Navegacion
echo ========================================================

for /f "delims=" %%p in ('python pc_tools\robot_serial.py --detect-port') do set "COMPORT=%%p"
if "%COMPORT%"=="" (
    echo [ERROR] No se detecto el robot por USB.
    pause
    exit /b 1
)
echo [OK] Robot detectado en puerto: %COMPORT%

echo.
echo [1/2] Compilando 03_navegacion_planificacion...
arduino-cli compile --fqbn arduino:avr:uno --libraries arduino\libraries arduino\03_navegacion_planificacion
if errorlevel 1 (
    echo [ERROR] Fallo la compilacion.
    pause
    exit /b 1
)

echo.
echo [2/2] Subiendo firmware a %COMPORT%...
arduino-cli upload -p %COMPORT% --fqbn arduino:avr:uno arduino\03_navegacion_planificacion
if errorlevel 1 (
    echo [ERROR] Fallo la carga.
    pause
    exit /b 1
)

echo.
echo [LISTO] 03_navegacion_planificacion cargado.
echo Usa 04_visor_mapa.bat para fijar el destino y verificar la ruta.
pause
