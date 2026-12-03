@echo off
chcp 65001 >nul
cd /d "%~dp0.."

echo ========================================================
echo   Kit A LaVIRIA - Control Bluetooth HC-05 por RFCOMM
echo ========================================================
python pc_tools\bt_rfcomm_nav.py %*
if errorlevel 1 pause
