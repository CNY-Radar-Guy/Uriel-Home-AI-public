<#
.SYNOPSIS
  Update one Bot Team row in bot-status.json (Uriel folder)

.EXAMPLE
  .\set-bot-status.ps1 -Bot "Grok Bot (CEO)" -Status working -Task "Layout review" -InProgress "BLE research" -Pending "GitHub docs repo (waiting on John)","Wally Pi rules (queued)"

.EXAMPLE
  .\set-bot-status.ps1 -DisableAutolaunch
  .\set-bot-status.ps1 -EnableAutolaunch
#>
[CmdletBinding()]
param(
  [string]$Bot,
  [ValidateSet('working','waiting','idle','')]
  [string]$Status = '',
  [string]$Task,
  [string[]]$InProgress,
  [string[]]$Pending,
  [string]$Note,
  [string]$Role,
  [switch]$DisableAutolaunch,
  [switch]$EnableAutolaunch
)

$ErrorActionPreference = 'Stop'
$Root = $PSScriptRoot
$StatusFile = Join-Path $Root 'bot-status.json'
$AutoFile = Join-Path $Root 'bot-panel-autolaunch.json'

function Save-Json($path, $obj) {
  $utf8 = New-Object System.Text.UTF8Encoding $false
  [System.IO.File]::WriteAllText($path, (($obj | ConvertTo-Json -Depth 8) + "`n"), $utf8)
}

if ($DisableAutolaunch -or $EnableAutolaunch) {
  $enabled = [bool]$EnableAutolaunch
  Save-Json $AutoFile @{ enabled = $enabled }
  Write-Output ("autolaunch enabled={0} ({1})" -f $enabled, $AutoFile)
  try {
    $r = Invoke-WebRequest -Uri 'http://localhost:8765/api/bots/autolaunch' -Method POST -Headers @{ 'X-Jarvis' = '1'; 'X-Uriel' = '1' } -ContentType 'application/json' -Body ((@{enabled=$enabled} | ConvertTo-Json)) -UseBasicParsing -TimeoutSec 3
    Write-Output ("api autolaunch HTTP {0}" -f $r.StatusCode)
  } catch { Write-Output ("api autolaunch skipped: {0}" -f $_.Exception.Message) }
  if ($DisableAutolaunch -or $EnableAutolaunch) {
    if (-not $Bot) { return }
  }
}

if (-not $Bot) { throw "Specify -Bot <name> (or use -DisableAutolaunch / -EnableAutolaunch)." }

$data = @{ updated = (Get-Date).ToString('yyyy-MM-ddTHH:mm:sszzz'); bots = @() }
if (Test-Path $StatusFile) {
  try { $data = Get-Content -Raw $StatusFile | ConvertFrom-Json } catch { }
  if (-not $data.bots) { $data.bots = @() }
}

$match = $null
foreach ($b in @($data.bots)) {
  if ($b.name -eq $Bot -or $b.name -like "*$Bot*") { $match = $b; break }
}
if (-not $match) {
  $match = [pscustomobject]@{ name = $Bot; role = $(if ($Role) { $Role } else { 'worker' }); status = 'idle'; task = ''; started = $null; note = ''; in_progress = @(); pending = @() }
  $data.bots = @($data.bots) + $match
}

if ($Role) { $match.role = $Role }
if ($PSBoundParameters.ContainsKey('Task')) { $match.task = $Task }
if ($PSBoundParameters.ContainsKey('Note')) { $match.note = $Note }
if ($PSBoundParameters.ContainsKey('InProgress')) { $match.in_progress = @($InProgress) }
if ($PSBoundParameters.ContainsKey('Pending')) { $match.pending = @($Pending) }
if ($Status) {
  $prev = [string]$match.status
  $match.status = $Status
  if ($Status -eq 'idle') { $match.started = $null }
  elseif ($prev -ne $Status -or -not $match.started) { $match.started = (Get-Date).ToString('yyyy-MM-ddTHH:mm:sszzz') }
}
$data.updated = (Get-Date).ToString('yyyy-MM-ddTHH:mm:sszzz')

# Rewrite bots array so ConvertTo-Json sees updates
$bots = @()
foreach ($b in @($data.bots)) {
  if ($b.name -eq $match.name) { $bots += $match } else { $bots += $b }
}
$data.bots = $bots
Save-Json $StatusFile $data
Write-Output ("updated {0} status={1} file={2}" -f $match.name, $match.status, $StatusFile)

$payload = @{
  name = $match.name
  role = $match.role
  status = $match.status
  task = $match.task
  started = $match.started
  note = $match.note
  in_progress = @($match.in_progress)
  pending = @($match.pending)
}
try {
  $r = Invoke-WebRequest -Uri 'http://localhost:8765/api/bots/update' -Method POST -Headers @{ 'X-Jarvis' = '1'; 'X-Uriel' = '1' } -ContentType 'application/json' -Body ($payload | ConvertTo-Json -Depth 6) -UseBasicParsing -TimeoutSec 3
  Write-Output ("api update HTTP {0}" -f $r.StatusCode)
} catch {
  Write-Output ("api update skipped (file already saved): {0}" -f $_.Exception.Message)
}
