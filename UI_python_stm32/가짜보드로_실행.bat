@echo off
cd /d "%~dp0"
.venv\Scripts\python.exe dapp_plot_serial.py --sim %*
