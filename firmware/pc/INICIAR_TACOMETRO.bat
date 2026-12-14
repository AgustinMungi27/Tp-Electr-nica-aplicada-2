@echo off
cd /d "%~dp0"
set "PYCMD="
where py >nul 2>nul && (
  py --version >nul 2>nul && set "PYCMD=py"
)
if not defined PYCMD (
  if exist "%LOCALAPPDATA%\Programs\Python\Python312\python.exe" set "PYCMD=%LOCALAPPDATA%\Programs\Python\Python312\python.exe"
)
if not defined PYCMD (
  where python >nul 2>nul && set "PYCMD=python"
)
if not defined PYCMD (
  echo.
  echo No se encontro Python instalado. Instale Python 3 desde https://www.python.org/
  pause
  exit /b 1
)
"%PYCMD%" -m pip install -q -r requirements.txt
if errorlevel 1 (
  echo.
  echo No se pudo instalar pyserial. Verifique su conexion o instalacion de Python.
  pause
  exit /b 1
)
"%PYCMD%" tacometro_pc.py
if errorlevel 1 pause
