# Ejecutar en PowerShell COMO ADMINISTRADOR en la PC Nueva
# Instala WSL2 + Ubuntu 22.04 y configura networkingMode=mirrored para Isaac Sim <-> ROS 2

Write-Host "1. Configurando %USERPROFILE%\.wslconfig (networkingMode=mirrored)..." -ForegroundColor Cyan
$wslConfigPath = Join-Path $env:USERPROFILE ".wslconfig"
if (-not (Test-Path $wslConfigPath)) {
    @"
[wsl2]
networkingMode=mirrored
dnsTunneling=true
autoProxy=true
"@ | Set-Content -Path $wslConfigPath -Encoding UTF8
    Write-Host "   Creado: $wslConfigPath" -ForegroundColor Green
} else {
    Write-Host "   Ya existe $wslConfigPath (no se sobrescribio)." -ForegroundColor Yellow
}

Write-Host "2. Instalando WSL2 + Ubuntu-22.04..." -ForegroundColor Cyan
wsl --install -d Ubuntu-22.04

Write-Host ""
Write-Host "Si Windows solicita reiniciar el equipo, reinicia ahora." -ForegroundColor Yellow
Write-Host "Al volver, abre Ubuntu 22.04, crea tu usuario (ej. investigacionnvidia) y ejecuta:" -ForegroundColor Green
Write-Host "  bash /mnt/c/Users/$env:USERNAME/.gemini/antigravity/scratch/investigacion_NVIDIA_UR3/env_config/setup_wsl_ros2_humble.sh" -ForegroundColor White
