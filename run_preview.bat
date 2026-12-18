@echo off
chcp 65001 >nul
setlocal enabledelayedexpansion

cd /d "%~dp0"

:: По умолчанию запускаем нативный MCP-CAD Studio.exe без окон консоли.
:: Передайте --console, если нужны живые логи сервера в одной консоли.
set "CONSOLE_MODE=0"
if /i "%~1"=="--console" set "CONSOLE_MODE=1"

if "%CONSOLE_MODE%"=="0" (
    if exist "%~dp0MCP-CAD Studio.exe" (
        start "" "%~dp0MCP-CAD Studio.exe" %*
        exit /b 0
    )
    if exist "%~dp0target\release\mcp-cad-studio.exe" (
        start "" "%~dp0target\release\mcp-cad-studio.exe" %*
        exit /b 0
    )
)

title MCP-CAD Studio (Console Mode)

echo ====================================================================
echo   MCP-CAD Studio -- Single-Console Launcher
echo ====================================================================
echo.

:: 1. Проверяем наличие Node.js (npm)
where npm >nul 2>nul
if %errorlevel% neq 0 goto NO_NODE

:: 2. Проверяем node_modules
if not exist "%~dp0node_modules" (
    echo [INFO] Установка зависимостей Web Studio...
    call npm install
    if %errorlevel% neq 0 (
        echo [ERROR] Ошибка при установке npm пакетов!
        goto FAIL_PAUSE
    )
)

:: 3. Запускаем Web Studio (server.ts сам скрыто поднимает и останавливает Rust-ядро)
echo [OK] Запуск MCP-CAD Studio на http://localhost:3000 ...
echo [INFO] Rust CAD-ядро запускается автоматически внутри этого процесса (без второго окна).
echo [INFO] Совет: для запуска совсем без консоли используйте "MCP-CAD Studio.exe".
echo.

powershell -NoProfile -WindowStyle Hidden -Command ^
    "for ($i=0; $i -lt 60; $i++) { try { $r = Invoke-WebRequest -UseBasicParsing -Uri 'http://127.0.0.1:3000/api/health' -TimeoutSec 1; if ($r.StatusCode -eq 200) { break } } catch {}; Start-Sleep -Milliseconds 250 };" ^
    "$url = 'http://localhost:3000/?bridge=live&view=studio';" ^
    "$edge = @(${env:ProgramFiles(x86)}, $env:ProgramFiles) | ForEach-Object { Join-Path $_ 'Microsoft\Edge\Application\msedge.exe' } | Where-Object { Test-Path $_ } | Select-Object -First 1;" ^
    "if ($edge) { Start-Process $edge -ArgumentList ('--app=' + $url), '--window-size=1440,900' } else { Start-Process $url }"

call npm run dev
if %errorlevel% neq 0 goto FAIL_PAUSE
goto END

:NO_NODE
echo ====================================================================
echo   [ВНИМАНИЕ] Node.js не найден в вашей системе Windows!
echo ====================================================================
echo.
echo Скачайте и установите Node.js (LTS): https://nodejs.org/
echo После установки перезапустите run_preview.bat или MCP-CAD Studio.exe.
echo.
start https://nodejs.org/
goto FAIL_PAUSE

:FAIL_PAUSE
echo.
echo Нажмите любую клавишу для закрытия этого окна...
pause >nul

:END
