# Wrapper (Nov 28, 2026, JUW-14): Jarvis is now named Uriel. This calls stop-uriel.ps1 with the same arguments.
# Original kept as stop-jarvis.ps1.orig-20261128.
& (Join-Path (Split-Path -Parent $MyInvocation.MyCommand.Path) 'stop-uriel.ps1') @args
