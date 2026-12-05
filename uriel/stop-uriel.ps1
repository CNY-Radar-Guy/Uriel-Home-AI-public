# Stops the Uriel server (formerly Jarvis) only. Does not touch Ollama, loaded models, sidecars, rgbguard or the MeshCore bot.
# Added Nov 28, 2026 (JUW-14). stop-jarvis.ps1 is now a wrapper that calls this script.
# Stops only node.exe processes whose command line is exactly this server.js (real path or the uriel junction path),
# or one exact PID given with -ServerPid (checked against the same rule first).
param([int]$ServerPid = 0)
$root = $PSScriptRoot
$rx = '^"?[^"]*\\node\.exe"?\s+"?' + [regex]::Escape((Join-Path $root 'server.js')) + '"?\s*$'
$procs = @(Get-CimInstance Win32_Process -Filter "Name='node.exe'" | Where-Object { $_.CommandLine -match $rx })
if ($ServerPid) { $procs = @($procs | Where-Object { $_.ProcessId -eq $ServerPid }); if (-not $procs) { "PID $ServerPid is not the Uriel server; nothing stopped."; exit 1 } }
foreach ($p in $procs) { Stop-Process -Id $p.ProcessId -Force -ErrorAction SilentlyContinue; "Stopped Uriel server PID $($p.ProcessId)" }
if (-not $procs) { 'Uriel server was not running.' }
Remove-Item (Join-Path $root 'jarvis.pid') -ErrorAction SilentlyContinue