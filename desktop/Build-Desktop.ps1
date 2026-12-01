param(
    [string]$OutputDirectory = (Join-Path $PSScriptRoot '..\build\desktop'),
    [switch]$Online
)

$ErrorActionPreference = 'Stop'
$framework = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319'
$compiler = Join-Path $framework 'csc.exe'
if (-not (Test-Path -LiteralPath $compiler -PathType Leaf)) {
    throw 'The Windows .NET Framework 4.x C# compiler (Framework64\v4.0.30319\csc.exe) is required.'
}

$output = [IO.Directory]::CreateDirectory([IO.Path]::GetFullPath($OutputDirectory)).FullName
$executable = Join-Path $output 'HandEyeCalibration.Desktop.exe'
$sources = @(
    (Join-Path $PSScriptRoot 'CalibrationSession.cs')
    (Join-Path $PSScriptRoot 'Program.cs')
)
$defines = @()
if ($Online) {
    $defines += '/define:ONLINE_CAPTURE'
    $sources += Get-ChildItem (Join-Path $PSScriptRoot 'online') -File -Filter '*.cs' | Select-Object -ExpandProperty FullName
}

& $compiler /nologo /target:winexe /platform:x64 /optimize+ /codepage:65001 `
    /reference:System.dll /reference:System.Core.dll /reference:System.Drawing.dll /reference:System.Windows.Forms.dll `
    "/win32manifest:$(Join-Path $PSScriptRoot 'Desktop.manifest')" "/out:$executable" @defines @sources
if ($LASTEXITCODE -ne 0) {
    throw "Desktop build failed with exit code $LASTEXITCODE."
}
if ($Online) {
    $onlineOutput = [IO.Directory]::CreateDirectory((Join-Path $output 'online')).FullName
    Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'online\camera_bridge.py') -Destination $onlineOutput
}
Write-Output $executable
