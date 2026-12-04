param(
    [ValidateSet('CIVILIAN', 'DEFENCE')]
    [string]$Mode = 'CIVILIAN',
    [string]$Sector,
    [ValidateRange(1, 500)]
    [int]$Drones = 8,
    [ValidateRange(1, 65535)]
    [int]$Port = 8000,
    [ValidateRange(1, 86400)]
    [int]$Seconds = 600,
    [switch]$Interactive
)

$ErrorActionPreference = 'Stop'
$Root = Split-Path -Parent $PSScriptRoot
Set-Location $Root

if (-not $Sector) {
    $Sector = if ($Mode -eq 'CIVILIAN') { 'MINING' } else { 'ISR' }
}

$Python = Get-Command python -ErrorAction Stop
$Dist = Join-Path $Root 'dist'
$Stamp = Get-Date -Format 'yyyyMMddHHmmss'
$PackageName = "swarmos-sitl-$($Mode.ToLowerInvariant())-$($Sector.ToLowerInvariant())-$Stamp"
$PackagePath = Join-Path $Dist $PackageName
$GcsPath = Join-Path $PackagePath 'gcs_client'
$ManifestPath = Join-Path $GcsPath 'manifest.json'
$GcsProcess = $null
$SitlProcess = $null
$InteractiveProcess = $null
$KeepProcesses = $false
$OldBuildMode = $env:SWARMOS_BUILD_MODE
$OldSectors = $env:SWARMOS_SECTORS
$OldGcsUrl = $env:SWARMOS_GCS_URL

try {
    $Compiler = Get-Command g++ -ErrorAction SilentlyContinue
    if ($Compiler) {
        $CompileDir = Join-Path $env:TEMP ("swarmos-sitl-cpp-" + [Guid]::NewGuid().ToString('N'))
        New-Item -ItemType Directory -Path $CompileDir | Out-Null
        $Cpp = Join-Path $Root 'cpp'
        foreach ($Profile in @(
            @{ Name = 'CIVILIAN'; Define = 'SWARMOS_MODE_CIVILIAN' },
            @{ Name = 'DEFENCE'; Define = 'SWARMOS_MODE_DEFENCE' }
        )) {
            $Output = Join-Path $CompileDir "$($Profile.Name.ToLowerInvariant())-nav.exe"
            $CompileArgs = @(
                '-std=c++17', '-Wall', '-Wextra', '-I', $Cpp,
                "-D$($Profile.Define)", (Join-Path $Cpp 'nav_node_main.cpp'),
                '-o', $Output
            )
            & $Compiler.Source @CompileArgs
            if ($LASTEXITCODE -ne 0) {
                throw "C++ $($Profile.Name) navigator compilation failed (exit $LASTEXITCODE)"
            }
        }
        $ObjectFile = Join-Path $CompileDir 'nav_node.o'
        & $Compiler.Source -std=c++17 -Wall -Wextra -I $Cpp -c (Join-Path $Cpp 'nav_node.cpp') -o $ObjectFile
        if ($LASTEXITCODE -ne 0) {
            throw "C++ avoidance-kernel compilation failed (exit $LASTEXITCODE)"
        }
        Remove-Item -LiteralPath $CompileDir -Recurse -Force
        Write-Host 'C++ navigator and avoidance kernels compiled for both profiles.'
    }
    else {
        Write-Warning 'g++ was not found; continuing without the optional C++ compile check.'
    }

    & $Python.Source (Join-Path $Root 'build_packager.py') `
        --mode $Mode --sector $Sector --out $Dist --package-name $PackageName
    if ($LASTEXITCODE -ne 0) {
        throw "Package build failed (exit $LASTEXITCODE)"
    }

    $GcsArgs = "-m gcs_dashboard.app --manifest manifest.json --host 127.0.0.1 --port $Port"
    $GcsProcess = Start-Process -FilePath $Python.Source -ArgumentList $GcsArgs `
        -WorkingDirectory $GcsPath -PassThru
    $BaseUrl = "http://127.0.0.1:$Port"
    $Ready = $false
    for ($Attempt = 0; $Attempt -lt 60; $Attempt++) {
        if ($GcsProcess.HasExited) {
            throw "GCS exited during startup (PID $($GcsProcess.Id))"
        }
        try {
            $ActiveManifest = Invoke-RestMethod -Uri "$BaseUrl/api/manifest" -TimeoutSec 2
            if ($ActiveManifest.mode -ne $Mode) {
                throw "GCS manifest mode mismatch: expected $Mode, got $($ActiveManifest.mode)"
            }
            $Ready = $true
            break
        }
        catch {
            Start-Sleep -Milliseconds 250
        }
    }
    if (-not $Ready) {
        throw "GCS did not become ready at $BaseUrl"
    }

    $SectorSlug = [string]$ActiveManifest.sector
    $env:SWARMOS_BUILD_MODE = $Mode
    $env:SWARMOS_SECTORS = $SectorSlug
    if ($Interactive) {
        $env:SWARMOS_GCS_URL = $BaseUrl
        $InteractiveProcess = Start-Process -FilePath $Python.Source -ArgumentList 'main.py' `
            -WorkingDirectory $Root -PassThru
    }
    else {
        $ManifestArgument = '"' + $ManifestPath + '"'
        $SitlArgs = "-m gcs_dashboard.sitl --manifest $ManifestArgument --gcs-url $BaseUrl --seconds $Seconds --drones $Drones --realtime"
        $SitlProcess = Start-Process -FilePath $Python.Source -ArgumentList $SitlArgs `
            -WorkingDirectory $Root -PassThru
    }
    Start-Process -FilePath $BaseUrl | Out-Null

    $TelemetryReady = $false
    for ($Attempt = 0; $Attempt -lt 30; $Attempt++) {
        if ($SitlProcess -and $SitlProcess.HasExited) {
            throw "SITL publisher exited during startup (PID $($SitlProcess.Id))"
        }
        if ($InteractiveProcess -and $InteractiveProcess.HasExited) {
            throw "Interactive SITL exited during startup (PID $($InteractiveProcess.Id))"
        }
        try {
            $State = Invoke-RestMethod -Uri "$BaseUrl/api/state" -TimeoutSec 2
            if (@($State.drones).Count -gt 0) {
                $TelemetryReady = $true
                break
            }
        }
        catch {
            Start-Sleep -Milliseconds 250
        }
        Start-Sleep -Milliseconds 250
    }
    if (-not $TelemetryReady) {
        throw 'SITL has not published telemetry to the local GCS'
    }

    $KeepProcesses = $true
    Write-Host "GCS ready: $BaseUrl (PID $($GcsProcess.Id))"
    Write-Host "Package: $PackagePath"
    if ($Interactive) {
        Write-Host "Interactive main.py is connected to GCS telemetry (PID $($InteractiveProcess.Id)); mode/sector=$Mode/$SectorSlug."
        Write-Host 'The interactive simulator uses config.SWARM_SIZE and runs until its window is closed.'
    }
    else {
        Write-Host "Headless SITL mode/sector: $Mode / $SectorSlug; drones=$Drones; duration=${Seconds}s (PID $($SitlProcess.Id))"
        Write-Host 'Launch main.py separately to exercise keyboard controls.'
    }
    Write-Host 'Stop the GCS with: Stop-Process -Id <GCS-PID>'
}
catch {
    if ($SitlProcess -and -not $SitlProcess.HasExited) {
        Stop-Process -Id $SitlProcess.Id
    }
    if ($InteractiveProcess -and -not $InteractiveProcess.HasExited) {
        Stop-Process -Id $InteractiveProcess.Id
    }
    if ($GcsProcess -and -not $GcsProcess.HasExited) {
        Stop-Process -Id $GcsProcess.Id
    }
    throw
}
finally {
    if ($CompileDir -and (Test-Path -LiteralPath $CompileDir)) {
        Remove-Item -LiteralPath $CompileDir -Recurse -Force
    }
    if ($null -eq $OldBuildMode) {
        Remove-Item Env:SWARMOS_BUILD_MODE -ErrorAction SilentlyContinue
    }
    else {
        $env:SWARMOS_BUILD_MODE = $OldBuildMode
    }
    if ($null -eq $OldSectors) {
        Remove-Item Env:SWARMOS_SECTORS -ErrorAction SilentlyContinue
    }
    else {
        $env:SWARMOS_SECTORS = $OldSectors
    }
    if ($null -eq $OldGcsUrl) {
        Remove-Item Env:SWARMOS_GCS_URL -ErrorAction SilentlyContinue
    }
    else {
        $env:SWARMOS_GCS_URL = $OldGcsUrl
    }
    if (-not $KeepProcesses -and $GcsProcess -and -not $GcsProcess.HasExited) {
        Stop-Process -Id $GcsProcess.Id
    }
}
