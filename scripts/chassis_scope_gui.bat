@echo off
cd /d "%~dp0"
python -B chassis_scope_gui.py %*
if errorlevel 1 pause
