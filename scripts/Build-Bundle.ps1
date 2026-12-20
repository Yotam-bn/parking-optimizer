# Builds the plugin in Release and copies it into the Autoloader bundle.
# Usage (from the repository root):
#   .\scripts\Build-Bundle.ps1
#   .\scripts\Build-Bundle.ps1 -Install   # also copies the bundle to %APPDATA%\Autodesk\ApplicationPlugins

param(
    [switch]$Install
)

$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot

dotnet build (Join-Path $root "ParkingOptimizer.sln") -c Release
if ($LASTEXITCODE -ne 0) { throw "Build failed." }

$output = Join-Path $root "src\ParkingOptimizer.Plugin\bin\Release\net10.0-windows\win-x64"
$bundle = Join-Path $root "bundle\ParkingOptimizer.bundle"
$target = Join-Path $bundle "Contents\Windows"

Get-ChildItem $target -File | Where-Object { $_.Name -ne ".gitkeep" } | Remove-Item -Force
Copy-Item (Join-Path $output "ParkingOptimizer.Plugin.dll") $target -Force
Copy-Item (Join-Path $output "ParkingOptimizer.Core.dll") $target -Force
Write-Host "Bundle updated: $bundle"

if ($Install) {
    $plugins = Join-Path $env:APPDATA "Autodesk\ApplicationPlugins"
    New-Item -ItemType Directory -Force -Path $plugins | Out-Null
    $installed = Join-Path $plugins "ParkingOptimizer.bundle"
    if (Test-Path $installed) { Remove-Item $installed -Recurse -Force }
    Copy-Item $bundle $plugins -Recurse -Force
    Write-Host "Installed to: $installed"
}
