@echo off
chcp 65001 >nul
cd /d "%~dp0.."

echo ========================================================
echo   Kit A LaVIRIA - Restaurar Firmware Original de Fabrica
echo ========================================================
echo ADVERTENCIA: Esto sobreescribira Flash y EEPROM con los
echo respaldos originales de firmware\backup_original_*.hex
echo.
set /p "CONF=Escribe S y presiona Enter para continuar: "
if /i not "%CONF%"=="S" (
    echo Operacion cancelada.
    pause
    exit /b 0
)

for /f "delims=" %%p in ('python pc_tools\robot_serial.py --detect-port') do set "COMPORT=%%p"
if "%COMPORT%"=="" (
    echo [ERROR] No se detecto el robot por USB.
    pause
    exit /b 1
)

set "AVRDUDE_EXE="
for /f "delims=" %%a in ('dir /b /s "%LOCALAPPDATA%\Arduino15\packages\arduino\tools\avrdude\avrdude.exe" 2^>nul') do set "AVRDUDE_EXE=%%a"
if "%AVRDUDE_EXE%"=="" set "AVRDUDE_EXE=avrdude"

set "AVRDUDE_CONF="
for /f "delims=" %%c in ('dir /b /s "%LOCALAPPDATA%\Arduino15\packages\arduino\tools\avrdude\avrdude.conf" 2^>nul') do set "AVRDUDE_CONF=%%c"

echo [1/2] Restaurando Flash original en %COMPORT%...
if not "%AVRDUDE_CONF%"=="" (
    "%AVRDUDE_EXE%" -C "%AVRDUDE_CONF%" -v -patmega328p -carduino -P%COMPORT% -b115200 -D -Uflash:w:firmware\backup_original_flash.hex:i
) else (
    "%AVRDUDE_EXE%" -v -patmega328p -carduino -P%COMPORT% -b115200 -D -Uflash:w:firmware\backup_original_flash.hex:i
)
if errorlevel 1 (
    echo [ERROR] Fallo la restauracion de Flash.
    pause
    exit /b 1
)

echo [2/2] Restaurando EEPROM original en %COMPORT%...
if not "%AVRDUDE_CONF%"=="" (
    "%AVRDUDE_EXE%" -C "%AVRDUDE_CONF%" -v -patmega328p -carduino -P%COMPORT% -b115200 -Ueeprom:w:firmware\backup_original_eeprom.hex:i
) else (
    "%AVRDUDE_EXE%" -v -patmega328p -carduino -P%COMPORT% -b115200 -Ueeprom:w:firmware\backup_original_eeprom.hex:i
)
if errorlevel 1 (
    echo [ERROR] Fallo la restauracion de EEPROM.
    pause
    exit /b 1
)

echo.
echo [LISTO] Kit restaurado a su estado original.
pause
