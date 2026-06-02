# Project 1 Demo Instructions

Use the AWS Windows RDP desktop to record the required 1-2 minute demo video.

## Start The Demo

1. Connect to the AWS Windows instance with Microsoft Remote Desktop.
2. On the Windows desktop, run `2-start-carla.cmd`.
3. Wait for the CARLA window to finish loading the map.
4. Run `3-run-lqr-gui.cmd`.

The demo should show two visible windows:

- CARLA 3D simulator view with the vehicle and map.
- Matplotlib `LQR Trajectory` window with the reference route and driven trajectory.

## Suggested Recording Script

1. Show the CARLA 3D window and the vehicle moving on the road.
2. Show the Matplotlib trajectory window.
3. Point out the orange reference route and green driven trajectory.
4. Point out the blue vehicle dot, red target waypoint, and purple ICR marker.
5. Mention the controller mode being demonstrated, for example LQR, PID, or hybrid LQR+PID.
6. Mention that the controller tracks the CARLA road centerline while maintaining the target speed.

## Windows Commands

Run Town04 LQR:

```powershell
cd C:\carla-work
python .\lqr_gui.py --map Town04 --controller lqr --target-speed 30 --duration 120
```

Run Town05 LQR:

```powershell
cd C:\carla-work
python .\lqr_gui.py --map Town05 --controller lqr --target-speed 30 --duration 120
```

Run hybrid LQR+PID:

```powershell
cd C:\carla-work
python .\lqr_gui.py --map Town04 --controller hybrid --target-speed 30 --duration 120
```

## Stop AWS Billing

When testing is complete, stop the EC2 instance from the AWS console or run:

```powershell
shutdown /s /t 0
```
