@echo off
title STASIS - Calibracao Extrinseca FRC (Modo Pit)
cd /d "%~dp0"
echo Iniciando STASIS em modo REAL (NT4)...
start "" cmd /c "timeout /t 2 /nobreak >nul && start http://localhost:5808"
call bin\stasis-server.bat %*
pause