@echo off
title STASIS - Calibracao Extrinseca FRC (Simulacao)
cd /d "%~dp0"
echo Iniciando STASIS em modo SIMULACAO...
start "" cmd /c "timeout /t 2 /nobreak >nul && start http://localhost:5808"
call bin\stasis-server.bat --sim %*
pause