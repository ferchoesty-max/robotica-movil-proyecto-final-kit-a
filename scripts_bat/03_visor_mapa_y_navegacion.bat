@echo off
chcp 65001 >nul
cd /d "%~dp0.."

echo ========================================================
echo   Kit A LaVIRIA - Visor de Mapa, Exploracion y Navegacion
echo ========================================================
python pc_tools\visor_mapa_gui.py
if errorlevel 1 pause
