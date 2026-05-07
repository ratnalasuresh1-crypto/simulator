@echo off
title SPC Firmware Simulator
echo Installing colorama (optional, for colours)...
pip install colorama --quiet 2>nul
echo.
python simulator.py
pause
