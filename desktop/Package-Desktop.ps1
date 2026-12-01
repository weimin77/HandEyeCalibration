param(
    [string]$BinaryDirectory = (Join-Path $PSScriptRoot '..\build\bin'),
    [string]$OutputPath = (Join-Path $PSScriptRoot '..\build\dist\HandEyeCalibration-win-x64.zip'),
    [string]$MsysRoot = (Join-Path $env:TEMP 'HandEyeCalibration-msys2\msys64'),
    [string]$CeresLicensePath,
    [string]$RunnerPath,
    [string]$OnlineRuntimeDirectory
)

$ErrorActionPreference = 'Stop'
$project = Split-Path -Parent $PSScriptRoot
$binary = (Resolve-Path -LiteralPath $BinaryDirectory).Path
$output = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($OutputPath)
$runtime = Join-Path $MsysRoot 'ucrt64\bin'
$packages = Join-Path $MsysRoot 'var\lib\pacman\local'
$objdump = Join-Path $runtime 'objdump.exe'
$desktopExe = Join-Path $binary 'HandEyeCalibration.Desktop.exe'
if (-not $RunnerPath) { $RunnerPath = Join-Path $binary 'HandEyeCalibrationRunner.exe' }
$runnerExe = (Resolve-Path -LiteralPath $RunnerPath).Path

if ([IO.Path]::GetExtension($output) -ne '.zip') { throw 'OutputPath must be a ZIP file.' }
if (-not (Test-Path -LiteralPath $objdump -PathType Leaf) -or -not (Test-Path -LiteralPath $packages -PathType Container)) {
    throw 'Point -MsysRoot to the MSYS2 UCRT64 environment used to build the Windows program.'
}
if (-not (Test-Path -LiteralPath $desktopExe -PathType Leaf)) { throw "Build output missing: $desktopExe" }
if ($OnlineRuntimeDirectory -and -not (Test-Path -LiteralPath (Join-Path $OnlineRuntimeDirectory 'python.exe') -PathType Leaf)) {
    throw 'The online runtime directory must contain python.exe.'
}

$outputDir = [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($output)).FullName
$work = Join-Path $outputDir ('.package-' + [guid]::NewGuid().ToString('N'))
$archive = "$work.zip"
$folderName = if ($OnlineRuntimeDirectory) { 'HandEyeCalibration-online-win-x64' } else { 'HandEyeCalibration-win-x64' }
$stage = Join-Path $work $folderName
$system = Join-Path $env:WINDIR 'System32'
$licenseRoot = Join-Path $stage 'third-party'

function Get-PackageMetadata([string]$Path) {
    $data = @{}
    $key = $null
    foreach ($line in Get-Content -LiteralPath $Path) {
        if ($line -match '^%([A-Z]+)%$') {
            $key = $Matches[1]
        } elseif ($line -eq '') {
            $key = $null
        } elseif ($key) {
            if ($data.ContainsKey($key)) { $data[$key] += " $line" } else { $data[$key] = $line }
        }
    }
    return $data
}

try {
    New-Item -ItemType Directory -Path $stage,$licenseRoot -Force | Out-Null
    Copy-Item -LiteralPath $desktopExe -Destination $stage
    Copy-Item -LiteralPath $runnerExe -Destination (Join-Path $stage 'HandEyeCalibrationRunner.exe')

    $dlls = @{}
    $pending = New-Object 'System.Collections.Generic.Queue[string]'
    $pending.Enqueue($runnerExe)
    while ($pending.Count -gt 0) {
        $file = $pending.Dequeue()
        $imports = & $objdump -p $file
        if ($LASTEXITCODE -ne 0) { throw "Cannot inspect dependencies of $file" }
        foreach ($line in $imports) {
            if ($line -notmatch 'DLL Name:\s+([^\s]+)\s*$') { continue }
            $name = $Matches[1]
            if ($dlls.ContainsKey($name)) { continue }
            $source = Join-Path $runtime $name
            if (Test-Path -LiteralPath $source -PathType Leaf) {
                $dlls[$name] = $null
                Copy-Item -LiteralPath $source -Destination $stage
                $pending.Enqueue($source)
            } elseif ($name -notmatch '^(api|ext)-ms-' -and -not (Test-Path -LiteralPath (Join-Path $system $name) -PathType Leaf)) {
                throw "Cannot resolve runtime dependency $name imported by $file"
            }
        }
    }

    $manifest = foreach ($package in Get-ChildItem -LiteralPath $packages -Directory -Filter 'mingw-w64-ucrt-x86_64-*') {
        $files = Get-Content -LiteralPath (Join-Path $package.FullName 'files')
        $owned = @(foreach ($file in $files) {
            if ($file -match '^ucrt64/bin/([^/]+\.dll)$' -and $dlls.ContainsKey($Matches[1])) { $Matches[1] }
        })
        if ($owned.Count -eq 0 -and $package.Name -notlike 'mingw-w64-ucrt-x86_64-eigen3-*') { continue }

        $info = Get-PackageMetadata (Join-Path $package.FullName 'desc')
        $notices = @($files | Where-Object { $_ -match '^ucrt64/share/licenses/.+[^/]$' })
        $target = New-Item -ItemType Directory -Path (Join-Path $licenseRoot $info.NAME) -Force
        foreach ($notice in $notices) {
            $relative = $notice.Substring('ucrt64/share/licenses/'.Length)
            $destination = Join-Path $target.FullName $relative
            [IO.Directory]::CreateDirectory([IO.Path]::GetDirectoryName($destination)) | Out-Null
            Copy-Item -LiteralPath (Join-Path $MsysRoot $notice) -Destination $destination
        }
        if ($notices.Count -eq 0 -and $info.NAME -eq 'mingw-w64-ucrt-x86_64-ceres-solver') {
            $version = $info.VERSION -replace '-[^-]+$',''
            $upstream = "https://raw.githubusercontent.com/ceres-solver/ceres-solver/$version/LICENSE"
            $destination = Join-Path $target.FullName 'LICENSE'
            $cached = Join-Path $project "build\distribution-cache\ceres-$version-LICENSE"
            if ($CeresLicensePath) {
                Copy-Item -LiteralPath $CeresLicensePath -Destination $destination
            } elseif (Test-Path -LiteralPath $cached -PathType Leaf) {
                Copy-Item -LiteralPath $cached -Destination $destination
            } else {
                & curl.exe -fsSL --max-time 30 -o $destination $upstream
                if ($LASTEXITCODE -ne 0) { throw "Download $upstream and rerun with -CeresLicensePath." }
            }
        }
        foreach ($name in $owned) { $dlls[$name] = $info.NAME }
        [PSCustomObject]@{
            Package = $info.NAME
            Version = $info.VERSION
            License = $info.LICENSE
            Files = if ($owned.Count) { $owned -join '; ' } else { 'Eigen header templates compiled into the runner' }
            PackageInfo = "https://packages.msys2.org/packages/$($info.NAME)"
            SourceArchive = "https://mirror.msys2.org/mingw/sources/$($info.BASE)-$($info.VERSION).src.tar.zst"
        }
    }
    $unknown = @($dlls.Keys | Where-Object { -not $dlls[$_] })
    if ($unknown.Count) { throw "No installed package metadata for: $($unknown -join ', ')" }
    $manifest | Sort-Object Package | Export-Csv -LiteralPath (Join-Path $licenseRoot 'packages.csv') -NoTypeInformation -Encoding UTF8

    $samplePath = Join-Path $project 'sample\SampleData'
    $sampleOutput = New-Item -ItemType Directory -Path (Join-Path $stage 'sample\SampleData') -Force
    foreach ($file in (Get-ChildItem -LiteralPath $samplePath -File -Filter 'calib_*.bmp')) {
        Copy-Item -LiteralPath $file.FullName -Destination $sampleOutput.FullName
    }
    foreach ($file in @('pose.txt', 'intrinsics.yml')) {
        Copy-Item -LiteralPath (Join-Path $samplePath $file) -Destination $sampleOutput.FullName
    }
    $eyeInHandPath = Join-Path $samplePath 'EyeInHand'
    $eyeInHandOutput = New-Item -ItemType Directory -Path (Join-Path $sampleOutput.FullName 'EyeInHand') -Force
    foreach ($file in (Get-ChildItem -LiteralPath $eyeInHandPath -File -Filter 'snapshot_*.png')) {
        Copy-Item -LiteralPath $file.FullName -Destination $eyeInHandOutput.FullName
    }
    Copy-Item -LiteralPath (Join-Path $eyeInHandPath 'pose_log.txt') -Destination $eyeInHandOutput.FullName
    Copy-Item -LiteralPath (Join-Path $project 'README.md') -Destination $stage
    if ($OnlineRuntimeDirectory) {
        $online = New-Item -ItemType Directory -Path (Join-Path $stage 'online')
        Copy-Item -LiteralPath (Join-Path $PSScriptRoot 'online\camera_bridge.py') -Destination $online.FullName
        Copy-Item -LiteralPath $OnlineRuntimeDirectory -Destination (Join-Path $online.FullName 'python') -Recurse
    }

    Compress-Archive -LiteralPath $stage -DestinationPath $archive -CompressionLevel Optimal
    if ([IO.File]::Exists($output)) {
        [IO.File]::Replace($archive, $output, [NullString]::Value)
    } else {
        [IO.File]::Move($archive, $output)
    }
    Get-Item -LiteralPath $output
} finally {
    if (Test-Path -LiteralPath $work) {
        $resolved = (Resolve-Path -LiteralPath $work).Path
        $expected = [IO.Path]::GetFullPath($work)
        if ($resolved -eq $expected -and (Split-Path -Parent $resolved) -eq $outputDir) {
            Remove-Item -LiteralPath $resolved -Recurse -Force
        }
    }
    if (Test-Path -LiteralPath $archive) { Remove-Item -LiteralPath $archive -Force }
}
