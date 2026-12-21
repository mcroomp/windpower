@echo off
setlocal

set "REPO=%~dp0"
set "REPO=%REPO:~0,-1%"
set "BUILD=0"
set "CONFIGURE_FIREWALL=0"
set "SETUP_DONE=0"
set "CONNECTION="
set "BAUD="
set "PORT="
set "IP_ARG="
set "CONFIG="
set "CSV_ARG="

:parse_args
if "%~1"=="" goto args_done
if /i "%~1"=="--csv-map" (
    if "%~2"=="" (
        echo ERROR: --csv-map requires a JSON mapping file.
        exit /b 2
    )
    set CSV_ARG=--csv-map "%~f2"
    shift
    shift
    goto parse_args
)
if /i "%~1"=="--config" (
    if "%~2"=="" (
        echo ERROR: --config requires a local YAML file.
        exit /b 2
    )
    set "CONFIG=%~f2"
    shift
    shift
    goto parse_args
)
if /i "%~1"=="--build" (
    set "BUILD=1"
    shift
    goto parse_args
)
if /i "%~1"=="--configure-firewall" (
    set "CONFIGURE_FIREWALL=1"
    shift
    goto parse_args
)
if /i "%~1"=="--ip" (
    set "IP_ARG=--ip"
    shift
    goto parse_args
)
if not defined CONNECTION (
    set "CONNECTION=%~1"
) else if not defined BAUD (
    set "BAUD=%~1"
) else if not defined PORT (
    set "PORT=%~1"
) else (
    echo ERROR: Unexpected argument: %~1
    exit /b 2
)
shift
goto parse_args

:args_done

if not defined CONFIG if exist "%REPO%\linkhub.local.yaml" set "CONFIG=%REPO%\linkhub.local.yaml"
if defined CONFIG goto yaml_args
if not defined BAUD set "BAUD=auto"
if not defined PORT set "PORT=8999"
set "HTTPS_PORT=9443"

if not defined CONNECTION (
    echo Usage: %~nx0 [--build] [--configure-firewall] [--ip] [--config FILE] [connection] [baud] [port]
    echo.
    echo Hardware:
    echo   %~nx0 auto
    echo   %~nx0 COM7
    echo   %~nx0 COM7 57600 8999
    echo   %~nx0 --build auto
    echo   %~nx0 --configure-firewall auto
    echo   %~nx0 --ip auto
    echo   %~nx0 ble:DroneBridge
    echo.
    echo SITL:
    echo   %~nx0 tcp:127.0.0.1:5760
    echo.
    echo Baud defaults to auto-discovery. Set it explicitly only to restrict scanning.
    echo Copy linkhub.example.yaml to linkhub.local.yaml for local service settings.
    exit /b 2
)

set "BAUD_ARG="
if /i not "%BAUD%"=="auto" set BAUD_ARG=--baud "%BAUD%"
goto check_build

:yaml_args
if not exist "%CONFIG%" (
    echo ERROR: YAML configuration not found: %CONFIG%
    exit /b 2
)
if "%CONFIGURE_FIREWALL%"=="1" (
    echo ERROR: For YAML configuration, run scripts\configure_linkhub_firewall.ps1 with the configured HTTP and HTTPS ports.
    exit /b 2
)
set "CONNECTION_ARG="
if defined CONNECTION set CONNECTION_ARG=--connection "%CONNECTION%"
set "BAUD_ARG="
if defined BAUD if /i not "%BAUD%"=="auto" set BAUD_ARG=--baud "%BAUD%"
set "PORT_ARG="
if defined PORT set PORT_ARG=--port "%PORT%"

:check_build
if "%BUILD%"=="1" goto setup
if not exist "%REPO%\linkhub\target\release\linkhub.exe" goto setup
if not exist "%REPO%\linkhub-ui\dist\index.html" goto setup
goto verify_build

:setup
if "%BUILD%"=="1" (
    call "%REPO%\setup.cmd" --linkhub-only
) else (
    call "%REPO%\setup.cmd"
)
if errorlevel 1 (
    echo ERROR: Project setup failed. LinkHub was not started.
    exit /b 1
)
set "SETUP_DONE=1"

:verify_build
if not exist "%REPO%\linkhub\target\release\linkhub.exe" (
    echo ERROR: LinkHub executable not found. Run %~nx0 --build %CONNECTION%
    exit /b 1
)

if not exist "%REPO%\linkhub-ui\dist\index.html" (
    echo ERROR: Compiled LinkHub UI not found. Run %~nx0 --build %CONNECTION%
    exit /b 1
)

call :run_linkhub --help >nul
if not errorlevel 1 goto start
if "%SETUP_DONE%"=="1" (
    echo ERROR: Built LinkHub does not accept the launcher arguments. LinkHub was not started.
    exit /b 1
)
echo [INFO] Existing LinkHub does not accept the launcher arguments. Rebuilding through setup.cmd ...
goto setup

:start
if "%CONFIGURE_FIREWALL%"=="1" (
    call powershell -NoProfile -ExecutionPolicy Bypass -File "%REPO%\scripts\configure_linkhub_firewall.ps1" -ProgramPath "%REPO%\linkhub\target\release\linkhub.exe" -HttpPort "%PORT%" -HttpsPort "%HTTPS_PORT%"
    if errorlevel 1 (
        echo ERROR: Firewall configuration failed or was cancelled. LinkHub was not started.
        exit /b 1
    )
)
if defined CONFIG (
    echo [INFO] Starting LinkHub using local YAML configuration: %CONFIG%
) else (
    echo [INFO] Starting LinkHub on http://0.0.0.0:%PORT%/ ^(all network interfaces^)
    echo [INFO] Connection: %CONNECTION%  Baud: %BAUD%
)
echo [INFO] Press Ctrl+C to stop.
call :run_linkhub

set "EXIT_CODE=%ERRORLEVEL%"
if not "%EXIT_CODE%"=="0" echo ERROR: LinkHub exited with code %EXIT_CODE%.
exit /b %EXIT_CODE%

:run_linkhub
if defined CONFIG goto run_yaml
call "%REPO%\linkhub\target\release\linkhub.exe" serve ^
    --connection "%CONNECTION%" ^
    %BAUD_ARG% ^
    --listen 0.0.0.0 ^
    --port "%PORT%" ^
    --https-port "%HTTPS_PORT%" ^
    %IP_ARG% ^
    --data-dir "%REPO%\simulation\logs\linkhub" ^
    --static-dir "%REPO%\linkhub-ui\dist" ^
    --motor-name-prefix BLDC ^
    %CSV_ARG% ^
    --no-cache %*
exit /b %ERRORLEVEL%

:run_yaml
pushd "%REPO%"
call "%REPO%\linkhub\target\release\linkhub.exe" serve --config "%CONFIG%" %CONNECTION_ARG% %BAUD_ARG% %PORT_ARG% %CSV_ARG% %IP_ARG% %*
set "EXIT_CODE=%ERRORLEVEL%"
popd
exit /b %EXIT_CODE%
