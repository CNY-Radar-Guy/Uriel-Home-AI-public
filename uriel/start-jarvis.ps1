# Wrapper (Nov 28, 2026, JUW-14): Jarvis is now named Uriel. This calls start-uriel.ps1 with the same arguments.
# Original kept as start-jarvis.ps1.orig-20261128.
& (Join-Path (Split-Path -Parent $MyInvocation.MyCommand.Path) 'start-uriel.ps1') @args
exit $LASTEXITCODE
