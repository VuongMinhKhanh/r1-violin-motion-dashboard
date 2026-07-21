[CmdletBinding()]
param(
    [string]$ProjectRoot = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).ProviderPath,
    [int]$Port = 8791,
    [switch]$DryRun
)

$ErrorActionPreference = 'Stop'

function Convert-ProjectPath {
    param([Parameter(Mandatory = $true)][string]$WindowsPath)

    $resolved = (Resolve-Path -LiteralPath $WindowsPath).ProviderPath.TrimEnd('\')
    if ($resolved -match '^\\\\(?:wsl\.localhost|wsl\$)\\([^\\]+)\\(.*)$') {
        return [pscustomobject]@{
            Distro = $Matches[1]
            LinuxPath = '/' + ($Matches[2] -replace '\\', '/')
        }
    }

    $distro = (& wsl.exe sh -lc 'printf %s "$WSL_DISTRO_NAME"').Trim()
    if (-not $distro) {
        throw 'No default WSL distribution is available.'
    }
    $linuxPath = (& wsl.exe -d $distro -- wslpath -a -u $resolved).Trim()
    if (-not $linuxPath) {
        throw "Could not convert project path to WSL: $resolved"
    }
    return [pscustomobject]@{ Distro = $distro; LinuxPath = $linuxPath }
}

function Test-AppReady {
    param([Parameter(Mandatory = $true)][string]$StatusUrl)
    try {
        $response = Invoke-WebRequest -UseBasicParsing -Uri $StatusUrl -TimeoutSec 2
        return $response.StatusCode -eq 200
    }
    catch {
        return $false
    }
}

$spec = Convert-ProjectPath -WindowsPath $ProjectRoot
if ($spec.Distro -notmatch '^[A-Za-z0-9._-]+$') {
    throw "Unsupported WSL distribution name: $($spec.Distro)"
}
$url = "http://127.0.0.1:$Port/"
$statusUrl = "${url}healthz"
$safeLinuxPath = $spec.LinuxPath.Replace("'", "'\''")
$bashCommand = "cd -- '$safeLinuxPath' && exec env R1_VIOLIN_PORT=$Port ./scripts/launch_app.sh"
$arguments = @(
    '-d', $spec.Distro,
    'bash', '-lc', $bashCommand
)

if ($DryRun) {
    [pscustomobject]@{
        Distro = $spec.Distro
        LinuxProjectRoot = $spec.LinuxPath
        Url = $url
        WslArguments = $arguments
    } | ConvertTo-Json -Depth 3
    exit 0
}

if (Test-AppReady -StatusUrl $statusUrl) {
    Start-Process $url
    exit 0
}

$logDir = Join-Path $env:LOCALAPPDATA 'R1ViolinDashboard'
New-Item -ItemType Directory -Force -Path $logDir | Out-Null
$stdoutLog = Join-Path $logDir 'app.log'
$stderrLog = Join-Path $logDir 'app-error.log'
$argumentLine = "-d $($spec.Distro) bash -lc `"$bashCommand`""
$process = Start-Process -FilePath "$env:WINDIR\System32\wsl.exe" `
    -ArgumentList $argumentLine `
    -WindowStyle Hidden `
    -RedirectStandardOutput $stdoutLog `
    -RedirectStandardError $stderrLog `
    -PassThru

$deadline = (Get-Date).AddMinutes(5)
while ((Get-Date) -lt $deadline) {
    if (Test-AppReady -StatusUrl $statusUrl) {
        Start-Process $url
        exit 0
    }
    if ($process.HasExited) {
        break
    }
    Start-Sleep -Milliseconds 750
}

Add-Type -AssemblyName PresentationFramework
$details = if (Test-Path $stderrLog) { (Get-Content $stderrLog -Tail 20) -join "`n" } else { 'No error log was produced.' }
[System.Windows.MessageBox]::Show(
    "R1 Violin Dashboard did not start.`n`n$details`n`nLogs: $logDir",
    'R1 Violin Dashboard',
    'OK',
    'Error'
) | Out-Null
exit 1
