@echo off
chcp 65001 >nul
cd /d "%~dp0.."

echo ========================================================
echo   Kit A LaVIRIA - Banco de Pruebas y Sintonizacion PID
echo ========================================================
python pc_tools\banco_pruebas_gui.py
if errorlevel 1 pause
