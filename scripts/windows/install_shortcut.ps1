[CmdletBinding()]
param(
    [string]$ProjectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).ProviderPath
)

$ErrorActionPreference = 'Stop'
$project = (Resolve-Path -LiteralPath $ProjectRoot).ProviderPath.TrimEnd('\')
$launcher = Join-Path $project 'scripts\windows\launch_app.ps1'
if (-not (Test-Path $launcher)) {
    throw "Launcher not found: $launcher"
}

$desktop = [Environment]::GetFolderPath('Desktop')
$shortcutPath = Join-Path $desktop 'R1 Violin Dashboard.lnk'
$shell = New-Object -ComObject WScript.Shell
$shortcut = $shell.CreateShortcut($shortcutPath)
$shortcut.TargetPath = "$env:WINDIR\System32\WindowsPowerShell\v1.0\powershell.exe"
$shortcut.Arguments = "-NoProfile -ExecutionPolicy Bypass -WindowStyle Hidden -File `"$launcher`" -ProjectRoot `"$project`""
$shortcut.WorkingDirectory = $project
$shortcut.Description = 'Launch the simulation-only R1 Violin Motion Dashboard and MuJoCo viewer'
$shortcut.IconLocation = "$env:WINDIR\System32\wsl.exe,0"
$shortcut.WindowStyle = 7
$shortcut.Save()

Write-Output "shortcut=$shortcutPath"
Write-Output 'installed=true'
