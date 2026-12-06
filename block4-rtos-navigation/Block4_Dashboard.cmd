@echo off
setlocal
python -B "%~dp0Part2\dashboard.py" %*
if errorlevel 1 pause
