# sync_to_robot.ps1 - Sync wego-rf to remote robot via tar + scp + ssh
#
# Usage:
#   .\sync_to_robot.ps1             # sync
#   .\sync_to_robot.ps1 -DryRun     # compare with robot (SSH md5sum)
#
# Password:
#   Stored in $env:ROBOT_PASS for the current terminal session.
#   Cleared automatically when the terminal is closed.
#   To reset: Remove-Item Env:ROBOT_PASS

param(
    [switch]$DryRun
)

# $ROBOT_IP   = "192.168.0.85"
$ROBOT_IP   = "10.42.0.1"
$ROBOT_USER = "wego"
$ROBOT_DIR  = "wego-rf"
$LOCAL_DIR  = $PSScriptRoot
$TMP_TAR    = "$env:TEMP\wego-rf-sync.tar.gz"
$SYNC_STAMP = Join-Path $LOCAL_DIR ".last_sync_robot"

# ── Password (session-scoped) ─────────────────────────────────────────────────
if (-not $env:ROBOT_PASS) {
    $sec  = Read-Host "Password for ${ROBOT_USER}@${ROBOT_IP}" -AsSecureString
    $bstr = [System.Runtime.InteropServices.Marshal]::SecureStringToBSTR($sec)
    $env:ROBOT_PASS = [System.Runtime.InteropServices.Marshal]::PtrToStringAuto($bstr)
    [System.Runtime.InteropServices.Marshal]::ZeroFreeBSTR($bstr)
    Write-Host "(Password saved for this terminal session.)" -ForegroundColor Gray
} else {
    Write-Host "(Using saved password from `$env:ROBOT_PASS)" -ForegroundColor Gray
}

# ── SSH/SCP wrappers (plink preferred, ssh fallback) ─────────────────────────
$plink = @(
    'plink',
    'C:\Program Files\PuTTY\plink.exe',
    "$env:LOCALAPPDATA\Programs\PuTTY\plink.exe"
) | ForEach-Object { Get-Command $_ -ErrorAction SilentlyContinue } |
    Select-Object -First 1 -ExpandProperty Source

$pscp = if ($plink) {
    Join-Path (Split-Path $plink) 'pscp.exe'
} else { $null }
if ($pscp -and -not (Test-Path $pscp)) { $pscp = $null }

function Invoke-SSH {
    param([string]$Cmd)
    if ($plink) {
        & $plink -pw $env:ROBOT_PASS "${ROBOT_USER}@${ROBOT_IP}" $Cmd
    } else {
        # sshpass not available on Windows — SSH key auth recommended
        & ssh "${ROBOT_USER}@${ROBOT_IP}" $Cmd
    }
}

function Invoke-SCP {
    param([string]$Local, [string]$Remote)
    if ($pscp) {
        & $pscp -pw $env:ROBOT_PASS -q $Local "${ROBOT_USER}@${ROBOT_IP}:$Remote"
    } else {
        & scp $Local "${ROBOT_USER}@${ROBOT_IP}:$Remote"
    }
}

if (-not $plink) {
    Write-Warning "plink not found. Install PuTTY to avoid repeated password prompts."
    Write-Warning "  winget install PuTTY.PuTTY"
} else {
    # Cache host key in PuTTY registry so pscp can also use it without prompting
    # (host key already cached by pscp on first run)
}

# ── Exclude lists ─────────────────────────────────────────────────────────────
$excludeDirs  = @('.git','__pycache__','build','install','log','tools','.pytest_cache','.eggs')
$excludeExts  = @('.pyc','.pyo','.egg-info')
$excludeFiles = @(
    'src\lora_transponder\config\transponder.yaml',
    'src\lora_util\lora_dongle.yaml',
    'src\lora_survey\gateway_config.json',
    'src\lora_survey\robot_ui_config.json',
    'src\ble_survey\ble_survey_config.json',
    '.last_sync_robot'
)

function Get-SyncFiles {
    param([datetime]$Since = [datetime]::MinValue)
    Get-ChildItem -Path $LOCAL_DIR -Recurse -File |
        Where-Object {
            $rel   = $_.FullName.Substring($LOCAL_DIR.Length + 1)
            $parts = $rel -split '\\'
            $skip  = $false
            foreach ($p in $parts) { if ($excludeDirs -contains $p)  { $skip = $true; break } }
            foreach ($e in $excludeExts)  { if ($_.Extension -eq $e) { $skip = $true; break } }
            foreach ($f in $excludeFiles) { if ($rel -eq $f)         { $skip = $true; break } }
            -not $skip -and $_.LastWriteTime -gt $Since
        } |
        ForEach-Object { $_.FullName.Substring($LOCAL_DIR.Length + 1) }
}

# ── DryRun: compare with robot via SSH md5sum ─────────────────────────────────
if ($DryRun) {
    Write-Host "[dry-run] Comparing with ${ROBOT_USER}@${ROBOT_IP}:~/${ROBOT_DIR} ..." -ForegroundColor Yellow

    $remoteRaw = Invoke-SSH "cd ~/${ROBOT_DIR} 2>/dev/null && find . -type f | sort | xargs md5sum 2>/dev/null || echo ''"
    if ($LASTEXITCODE -ne 0) {
        Write-Warning "SSH failed - falling back to local timestamp comparison."
        $since = if (Test-Path $SYNC_STAMP) { (Get-Item $SYNC_STAMP).LastWriteTime } else { [datetime]::MinValue }
        Get-SyncFiles -Since $since
        exit 0
    }

    $remoteMap = @{}
    foreach ($line in ($remoteRaw -split "`n")) {
        if ($line -match '^([0-9a-f]{32})\s+\./(.+)$') {
            $remoteMap[$Matches[2].Trim()] = $Matches[1]
        }
    }

    Write-Host ""
    $changed = @(); $newFiles = @()
    foreach ($rel in (Get-SyncFiles)) {
        $relFwd   = $rel -replace '\\', '/'
        $localMd5 = (Get-FileHash (Join-Path $LOCAL_DIR $rel) -Algorithm MD5).Hash.ToLower()
        if (-not $remoteMap.ContainsKey($relFwd)) { $newFiles += $rel }
        elseif ($remoteMap[$relFwd] -ne $localMd5)  { $changed  += $rel }
    }

    if ($newFiles) {
        Write-Host "NEW ($($newFiles.Count)):" -ForegroundColor Green
        $newFiles | ForEach-Object { Write-Host "  + $_" -ForegroundColor Green }
        Write-Host ""
    }
    if ($changed) {
        Write-Host "MODIFIED ($($changed.Count)):" -ForegroundColor Cyan
        $changed | ForEach-Object { Write-Host "  ~ $_" -ForegroundColor Cyan }
        Write-Host ""
    }
    if (-not $newFiles -and -not $changed) {
        Write-Host "No differences - robot is up to date." -ForegroundColor Gray
    }
    Write-Host "Run without -DryRun to transfer." -ForegroundColor Yellow
    exit 0
}

# ── Create archive ────────────────────────────────────────────────────────────
Write-Host "Creating archive..." -ForegroundColor Cyan

Push-Location $LOCAL_DIR
try {
    tar czf $TMP_TAR `
        --exclude=".git" --exclude="__pycache__" `
        --exclude="*.pyc" --exclude="*.pyo" --exclude="*.egg-info" `
        --exclude=".pytest_cache" --exclude="build" --exclude="install" `
        --exclude="log" --exclude="tools" `
        --exclude="src/lora_transponder/config/transponder.yaml" `
        --exclude="src/lora_util/lora_dongle.yaml" `
        --exclude="src/lora_survey/gateway_config.json" `
        --exclude="src/lora_survey/robot_ui_config.json" `
        --exclude="src/ble_survey/ble_survey_config.json" `
        --exclude="src/beacon_scanner/build" `
        .
} finally {
    Pop-Location
}

if ($LASTEXITCODE -ne 0) { Write-Error "Failed to create archive."; exit 1 }

$sizeMB = [math]::Round((Get-Item $TMP_TAR).Length / 1MB, 2)
Write-Host "Archive size: ${sizeMB} MB" -ForegroundColor Gray

# ── Transfer ──────────────────────────────────────────────────────────────────
Write-Host "Transferring to ${ROBOT_USER}@${ROBOT_IP}:~/${ROBOT_DIR}" -ForegroundColor Cyan

Invoke-SCP $TMP_TAR "/tmp/wego-rf-sync.tar.gz"
if ($LASTEXITCODE -ne 0) {
    Write-Error "Transfer failed."
    Remove-Item $TMP_TAR -ErrorAction SilentlyContinue
    exit 1
}

# ── Extract on robot ──────────────────────────────────────────────────────────
Write-Host "Extracting on robot..." -ForegroundColor Cyan

Invoke-SSH "mkdir -p ~/${ROBOT_DIR} && tar xzf /tmp/wego-rf-sync.tar.gz -C ~/${ROBOT_DIR} && rm /tmp/wego-rf-sync.tar.gz"
if ($LASTEXITCODE -ne 0) {
    Write-Error "Extraction failed on robot."
    Remove-Item $TMP_TAR -ErrorAction SilentlyContinue
    exit 1
}

# ── Cleanup ───────────────────────────────────────────────────────────────────
Remove-Item $TMP_TAR -ErrorAction SilentlyContinue
"" | Set-Content $SYNC_STAMP

Write-Host ""
Write-Host "Done." -ForegroundColor Green
