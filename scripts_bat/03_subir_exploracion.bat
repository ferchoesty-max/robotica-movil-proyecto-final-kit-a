@echo off
chcp 65001 >nul
cd /d "%~dp0.."

echo ========================================================
echo   Kit A LaVIRIA - Subir Sketch 02: Exploracion y Mapeo
echo ========================================================

for /f "delims=" %%p in ('python pc_tools\robot_serial.py --detect-port') do set "COMPORT=%%p"
if "%COMPORT%"=="" (
    echo [ERROR] No se detecto el robot por USB.
    pause
    exit /b 1
)
echo [OK] Robot detectado en puerto: %COMPORT%

echo.
echo [1/2] Compilando 02_exploracion_mapeo...
arduino-cli compile --fqbn arduino:avr:uno --libraries arduino\libraries arduino\02_exploracion_mapeo
if errorlevel 1 (
    echo [ERROR] Fallo la compilacion.
    pause
    exit /b 1
)

echo.
echo [2/2] Subiendo firmware a %COMPORT%...
arduino-cli upload -p %COMPORT% --fqbn arduino:avr:uno arduino\02_exploracion_mapeo
if errorlevel 1 (
    echo [ERROR] Fallo la carga.
    pause
    exit /b 1
)

echo.
echo [LISTO] 02_exploracion_mapeo cargado.
echo Recuerda: desconecta USB, pon el robot en la celda inicial
echo y enciende el interruptor para iniciar tras 4 s.
pause
