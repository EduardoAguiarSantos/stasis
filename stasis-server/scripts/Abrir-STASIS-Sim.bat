@echo off
setlocal
title STASIS - Calibracao Extrinseca FRC (Simulacao)
cd /d "%~dp0"

set "STASIS_NATIVES=%~dp0natives\windows"
set "PATH=%STASIS_NATIVES%;%PATH%"
set "JAVA_OPTS=%JAVA_OPTS% -Djava.library.path=natives\windows"

echo Iniciando STASIS em modo SIMULACAO...
start "" cmd /c "timeout /t 2 /nobreak >nul && start http://localhost:5808"
call bin\stasis-server.bat --sim %*
pause