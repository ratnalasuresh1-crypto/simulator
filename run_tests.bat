@echo off
title SPC Test Runner
pip install colorama --quiet 2>nul
echo.
python test_runner.py
echo.
pause
