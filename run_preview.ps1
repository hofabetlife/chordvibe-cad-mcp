param(
    [switch]$Console
)

[Console]::OutputEncoding = [System.Text.Encoding]::UTF8
Set-Location $PSScriptRoot

if (-not $Console) {
    $launcherCandidates = @(
        (Join-Path $PSScriptRoot "MCP-CAD Studio.exe"),
        (Join-Path $PSScriptRoot "target\release\mcp-cad-studio.exe")
    )
    $launcher = $launcherCandidates | Where-Object { Test-Path $_ } | Select-Object -First 1
    if ($launcher) {
        Start-Process -FilePath $launcher
        exit 0
    }
}

$Host.UI.RawUI.WindowTitle = "MCP-CAD Studio (Console Mode)"

Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host "  MCP-CAD Studio -- Single-Console Launcher" -ForegroundColor Cyan
Write-Host "====================================================================" -ForegroundColor Cyan
Write-Host ""

$npm = Get-Command npm -ErrorAction SilentlyContinue
if (-not $npm) {
    Write-Host "[ВНИМАНИЕ] Node.js не найден. Установите LTS с https://nodejs.org/" -ForegroundColor Red
    Start-Process "https://nodejs.org/"
    Read-Host "Нажмите Enter для завершения..."
    exit 1
}

if (-not (Test-Path (Join-Path $PSScriptRoot "node_modules"))) {
    Write-Host "[INFO] Установка зависимостей Web Studio (npm install)..." -ForegroundColor Cyan
    npm install
    if ($LASTEXITCODE -ne 0) {
        Read-Host "Ошибка npm install. Нажмите Enter для завершения..."
        exit 1
    }
}

Write-Host "[OK] Запуск MCP-CAD Studio на http://localhost:3000 (Rust-ядро управляется автоматически)..." -ForegroundColor Green

Start-Job -ScriptBlock {
    for ($i = 0; $i -lt 60; $i++) {
        try {
            $r = Invoke-WebRequest -UseBasicParsing -Uri "http://127.0.0.1:3000/api/health" -TimeoutSec 1
            if ($r.StatusCode -eq 200) { break }
        } catch {}
        Start-Sleep -Milliseconds 250
    }
    $url = "http://localhost:3000/?bridge=live&view=studio"
    $edge = @(${env:ProgramFiles(x86)}, $env:ProgramFiles) |
        ForEach-Object { Join-Path $_ "Microsoft\Edge\Application\msedge.exe" } |
        Where-Object { Test-Path $_ } |
        Select-Object -First 1
    if ($edge) {
        Start-Process $edge -ArgumentList "--app=$url", "--window-size=1440,900"
    } else {
        Start-Process $url
    }
} | Out-Null

npm run dev
