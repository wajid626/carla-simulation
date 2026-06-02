# Project 1 Manifest

## Main Deliverables

- `lqr_gui.py` - final CARLA controller with LQR, PID, hybrid LQR+PID, speed control, plotting, metrics, and report helper output.
- `PROJECT1_REPORT.pdf` - final technical report.
- `PROJECT1_REPORT.md` - editable source for the final technical report.
- `DEMO_INSTRUCTIONS.md` - instructions for recording the 1-2 minute demo from the AWS Windows RDP desktop.
- `project1_lqr_demo.mp4` - 1-2 minute controller demo video showing CARLA camera output and live LQR trajectory.
- `project1_submission.zip` - final submission bundle including the report, controller, Windows setup files, and demo video.
- `Project 1.pdf` - original assignment specification.

## AWS Windows Setup Files

- `aws-windows-carla-user-data.ps1` - Windows EC2 boot helper used when the AWS Windows instance was created.
- `record_windows_demo.py` - Windows/CARLA helper used to record the side-by-side camera and trajectory demo video.
- `windows-inventory-ssm.json` - SSM command payload for checking Windows/Python/GPU state.
- `windows-install-python-ssm.json` - SSM command payload for installing Python and controller dependencies.
- `windows-install-nvidia-ssm.json` - original SSM command payload for the NVIDIA driver install attempt.
- `windows-create-desktop-scripts-ssm.json` - SSM command payload that creates RDP desktop launch scripts.
- `windows-update-nvidia-shortcut-ssm.json` - SSM command payload that updates the NVIDIA installer shortcut to the verified full driver installer.

## Windows RDP Desktop Shortcuts

These shortcuts are created on the AWS Windows desktop:

- `1-install-nvidia-driver.cmd`
- `2-start-carla.cmd`
- `3-run-lqr-gui.cmd`

## Important Windows Commands

Run these from PowerShell or Command Prompt inside the AWS Windows RDP session:

```powershell
cd C:\carla-work
python .\lqr_gui.py --show-analysis
python .\lqr_gui.py --map Town04 --controller lqr --target-speed 30
python .\lqr_gui.py --map Town04 --controller pid --target-speed 30
python .\lqr_gui.py --map Town04 --controller hybrid --target-speed 30
python .\lqr_gui.py --map Town05 --controller lqr --target-speed 30
```

Use this after testing to avoid ongoing GPU billing:

```powershell
shutdown /s /t 0
```
