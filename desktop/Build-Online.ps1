param(
    [string]$MsysRoot = (Join-Path $env:TEMP 'HandEyeCalibration-msys2\msys64'),
    [string]$RunnerPath = (Join-Path $PSScriptRoot '..\build\bin\HandEyeCalibrationRunner.exe')
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
$build = [IO.Directory]::CreateDirectory((Join-Path $project 'build\online')).FullName
$cache = [IO.Directory]::CreateDirectory((Join-Path $project 'build\online-cache')).FullName
$runner = (Resolve-Path -LiteralPath $RunnerPath).Path

function Fetch-Archive($Name, $Uri, $Hash) {
    $path = Join-Path $cache $Name
    if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
        $partial = "$path.partial"
        & curl.exe -fsSL --connect-timeout 15 --max-time 180 -o $partial $Uri
        if ($LASTEXITCODE -ne 0) { throw "Cannot download $Uri" }
        if ((Get-FileHash -LiteralPath $partial).Hash -ne $Hash) { throw "SHA-256 mismatch for $Name" }
        [IO.File]::Move($partial, $path)
    }
    if ((Get-FileHash -LiteralPath $path).Hash -ne $Hash) { throw "SHA-256 mismatch for cached file $path" }
    $path
}

$pythonArchive = Fetch-Archive 'python-3.13.17-embed-amd64.zip' `
    'https://www.python.org/ftp/python/3.13.17/python-3.13.17-embed-amd64.zip' `
    '9e35319bffedab8b36ad44d8f377cb4f1733bcec257a0b6d04d94f01486ddb38'
$wheel = Fetch-Archive 'pyrealsense2-2.59.2.11152-cp313-cp313-win_amd64.whl' `
    'https://files.pythonhosted.org/packages/b1/ec/44127c67eac7a4b4f8aad00df3435bd32189d8562d44d995531adb364977/pyrealsense2-2.59.2.11152-cp313-cp313-win_amd64.whl' `
    '8a55587b672bc374b02e3e03fac07430aa4c07a4ebc4975abd4f10ab59330db6'

& (Join-Path $PSScriptRoot 'Build-Desktop.ps1') -Online -OutputDirectory $build
$runtime = Join-Path $build 'online\python'
$ready = Join-Path $runtime 'pyrealsense2-2.59.2.11152.dist-info'
if (-not (Test-Path -LiteralPath $ready -PathType Container)) {
    Add-Type -AssemblyName System.IO.Compression.FileSystem
    $pending = Join-Path $build ('.runtime-' + [guid]::NewGuid().ToString('N'))
    try {
        [IO.Compression.ZipFile]::ExtractToDirectory($pythonArchive, $pending)
        [IO.Compression.ZipFile]::ExtractToDirectory($wheel, $pending)
        & (Join-Path $pending 'python.exe') -B -c 'import pyrealsense2'
        if ($LASTEXITCODE -ne 0) { throw 'The bundled RealSense SDK failed to load.' }
        [IO.Directory]::Move($pending, $runtime)
    } finally {
        if (Test-Path -LiteralPath $pending) {
            $resolved = (Resolve-Path -LiteralPath $pending).Path
            if ($resolved -eq [IO.Path]::GetFullPath($pending) -and (Split-Path -Parent $resolved) -eq $build) {
                Remove-Item -LiteralPath $resolved -Force -Recurse
            }
        }
    }
}

& (Join-Path $PSScriptRoot 'Package-Desktop.ps1') -BinaryDirectory $build -RunnerPath $runner `
    -MsysRoot $MsysRoot -OnlineRuntimeDirectory $runtime `
    -OutputPath (Join-Path $project 'build\dist\HandEyeCalibration-online-win-x64.zip')
