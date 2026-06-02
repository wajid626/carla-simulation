<powershell>
New-Item -ItemType Directory -Force -Path C:\carla-setup | Out-Null
"Windows CARLA instance booted at $(Get-Date -Format o)" | Out-File C:\carla-setup\boot.log
shutdown.exe /s /t 5400 /c "Auto-stopping Windows CARLA test instance after 90 minutes"
</powershell>
