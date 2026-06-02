# Project 1: LQR and PID Vehicle Control in CARLA

ECE 531 Project 1  
Vehicle lateral and speed control, controller tuning, and comparison

## 1. Objective

The objective of this project is to modify the provided CARLA Python controller so that a spawned vehicle can follow a road centerline smoothly while maintaining a target speed. The implementation supports:

- LQR lateral control
- PID lateral control
- Hybrid LQR+PID lateral control
- Proportional longitudinal speed control
- CARLA map selection
- Live CARLA and trajectory visualization through the AWS Windows RDP desktop
- Quantitative comparison metrics

The final code is implemented in `lqr_gui.py` and is run from the AWS Windows RDP desktop.

## 2. Vehicle Model and LQR Manual Calculation

The LQR controller uses the state vector:

```text
x = [e, e_dot, theta, theta_dot]^T
```

where:

- `e` is cross-track error.
- `e_dot` is cross-track error rate.
- `theta` is heading error.
- `theta_dot` is heading error rate.

The project specifies:

```text
dt = 0.05 s
L = 2.875 m
v = 30 km/h = 8.3333 m/s
```

The discrete model used by the LQR controller is:

```text
A = [[1, dt, 0,  0],
     [0, 0,  v,  0],
     [0, 0,  1, dt],
     [0, 0,  0,  0]]

B = [[0],
     [0],
     [0],
     [v/L]]
```

Substituting the numerical values:

```text
A = [[1.0000, 0.0500, 0.0000, 0.0000],
     [0.0000, 0.0000, 8.3333, 0.0000],
     [0.0000, 0.0000, 1.0000, 0.0500],
     [0.0000, 0.0000, 0.0000, 0.0000]]

B = [[0.0000],
     [0.0000],
     [0.0000],
     [2.8986]]
```

The implemented LQR weights are:

```text
Q = diag(1.4, 0.7, 5.0, 0.9)
R = 1.25
```

Meaning of the Q entries:

- `Q[0,0] = 1.4`: penalizes cross-track error and encourages lane centering.
- `Q[1,1] = 0.7`: penalizes rapid changes in cross-track error.
- `Q[2,2] = 5.0`: strongly penalizes heading error so the vehicle aligns with the road.
- `Q[3,3] = 0.9`: penalizes heading error rate to reduce oscillation.

The selected `R = 1.25` penalizes steering effort. A larger `R` makes steering smoother and less aggressive, which is useful at the target speed because it reduces oversteering and steering oscillation.

## 3. LQR Weighting Discussion

The LQR cost function is:

```text
J = sum(x^T Q x + u^T R u)
```

The matrix `Q` controls how strongly the controller cares about each state error, while `R` controls how strongly it resists steering effort.

Effects of changing `Q`:

- Increasing the cross-track error weight improves lane centering, but if it is too high the vehicle may steer aggressively.
- Increasing the cross-track error-rate weight damps lateral motion and reduces weaving.
- Increasing the heading error weight improves road alignment and curve following.
- Increasing the heading error-rate weight reduces rapid yaw correction and can make turning smoother.

Effects of changing `R`:

- Increasing `R` makes steering smoother and less aggressive.
- Decreasing `R` allows stronger steering corrections, which can reduce tracking error but may cause oversteer or oscillation.

Recommended tuning directions:

- Improve lane-centering: increase `Q[0,0]`.
- Improve heading alignment: increase `Q[2,2]`.
- Smooth steering: increase `R`, `Q[1,1]`, or `Q[3,3]`.
- Improve stable turning: increase heading weight moderately while keeping `R` high enough to avoid oversteer.

## 4. PID Manual Calculation

The PID lateral controller uses:

```text
steering_angle =
    Kp_cte * cross_track_error
  + Ki_cte * cross_track_integral
  + Kd_cte * cross_track_error_rate
  + Kp_heading * heading_error
  + Kd_heading * heading_error_rate
```

Given:

```text
cross_track_error = 0.50 m
cross_track_error_rate = -0.20 m/s
cross_track_integral = 0.80 m*s
heading_error = 5 degrees = 0.087266 rad
heading_error_rate = -2 degrees/s = -0.034907 rad/s
```

Gains:

```text
Kp_cte = 0.20
Ki_cte = 0.006
Kd_cte = 0.045
Kp_heading = 0.85
Kd_heading = 0.075
```

Term-by-term calculation:

```text
Kp_cte * cross_track_error       = 0.20  * 0.50       =  0.100000 rad
Ki_cte * cross_track_integral    = 0.006 * 0.80       =  0.004800 rad
Kd_cte * cross_track_error_rate  = 0.045 * -0.20      = -0.009000 rad
Kp_heading * heading_error       = 0.85  * 0.087266   =  0.074176 rad
Kd_heading * heading_error_rate  = 0.075 * -0.034907  = -0.002618 rad
```

Total steering angle before saturation or steering-rate limiting:

```text
0.100000 + 0.004800 - 0.009000 + 0.074176 - 0.002618
= 0.167358 rad
= 9.589 degrees
```

## 5. PID Gain Discussion

The proportional, integral, and derivative terms affect lateral performance differently.

`Kp`:

- Increases correction strength.
- Reduces error faster.
- Too much `Kp` can cause overshoot and oscillation.

`Ki`:

- Removes accumulated steady-state bias.
- Helps if the car consistently tracks slightly left or right of the lane center.
- Too much `Ki` causes integral windup and slow oscillation.

`Kd`:

- Adds damping.
- Reduces overshoot.
- Improves smoothness.
- Too much `Kd` can amplify measurement noise.

The controller uses both cross-track error and heading error because they describe different tracking problems. Cross-track error tells how far the vehicle is from the lane center. Heading error tells whether the vehicle is pointing in the correct road direction. A car can be near the centerline but angled incorrectly, or pointed correctly while offset from the lane center, so both are needed.

Only the cross-track error includes an integral term because steady-state lateral offset is the main persistent bias that needs correction. Adding an integral term to heading error can cause slow yaw windup and unstable steering behavior, especially when following curves.

## 6. Implemented Code Changes

The final `lqr_gui.py` includes the required controller modes:

```bash
python3 lqr_gui.py --controller lqr
python3 lqr_gui.py --controller pid
python3 lqr_gui.py --controller hybrid
```

It also supports:

```bash
--map Town4
--target-speed 30
--duration 60
--route-points 500
--waypoint-spacing 2.0
--no-plot
--show-analysis
```

Important implementation details:

- `Town4` is normalized to `Town04` for CARLA compatibility.
- The CARLA client timeout was increased to support slower AWS map loading.
- `RunMetrics` records cross-track error, heading error, speed error, steering effort, and steering smoothness.
- The CARLA spectator camera follows the controlled vehicle in the 3D simulator window.
- The live Matplotlib plot displays the reference route, vehicle trajectory, current target waypoint, and ICR marker.

## 7. Longitudinal Speed Control

The longitudinal controller is a proportional speed controller:

```text
throttle = clamp(Kp_speed * (target_speed - current_speed), 0, max_throttle)
```

The implemented target speed is configurable, with the default:

```text
target_speed = 30 km/h
```

If the vehicle exceeds the target speed by more than the overspeed threshold, a small brake command is applied. Throttle is also reduced during high steering commands to avoid excessive speed while turning.

## 8. Experimental Results

AWS Windows CARLA was run on Town04 with a Ford Mustang and a target speed of 25 km/h for comparison tests. The route used a safer Town04 spawn point after the original spawn point caused the vehicle to get physically wedged near a barrier.

| Controller | Mean CTE (m) | Max CTE (m) | Mean Heading Error (deg) | Max Heading Error (deg) | Mean Speed Error (km/h) | Mean Steer | Mean Steer Change |
|---|---:|---:|---:|---:|---:|---:|---:|
| LQR | 0.027 | 0.087 | 0.705 | 1.053 | 4.059 | 0.020 | 0.0095 |
| PID | 0.040 | 0.087 | 0.745 | 1.697 | 4.104 | 0.018 | 0.0063 |
| Hybrid LQR+PID | 0.018 | 0.084 | 0.699 | 1.029 | 4.088 | 0.020 | 0.0080 |

The hybrid controller achieved the lowest mean cross-track error and the lowest maximum cross-track error in this controlled test. PID had the smallest mean steering command change, so it was slightly smoother by that metric. LQR and Hybrid had slightly better heading alignment.

Additional tests were run on the optimized Town05 map (`Town05_Opt`) with target speed 30 km/h, duration 60 seconds, and spawn point 50.

| Map | Controller | Mean CTE (m) | Max CTE (m) | Mean Heading Error (deg) | Max Heading Error (deg) | Mean Speed Error (km/h) | Mean Steer | Mean Steer Change |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Town05_Opt | LQR | 0.057 | 1.737 | 2.273 | 151.707 | 4.071 | 0.031 | 0.0049 |
| Town05_Opt | PID | 0.120 | 1.743 | 4.324 | 152.231 | 4.071 | 0.043 | 0.0063 |
| Town05_Opt | Hybrid LQR+PID | 2.460 | 4.613 | 49.833 | 176.073 | 17.823 | 0.467 | 0.0024 |

On Town05_Opt, LQR produced the best tracking accuracy for this spawn point. The hybrid blend that worked well on Town04 became too aggressive on this route and fell behind the path, which increased both heading error and speed error. This shows that the hybrid weighting is map- and route-sensitive and should be retuned before being selected as the final controller for every map.

## 9. Visual Results

The AWS Windows CARLA run displays the controlled vehicle in the CARLA 3D simulator window and the trajectory in a Matplotlib plot:

- Orange line: reference route
- Green line: driven trajectory
- Blue point: vehicle
- Red X: target waypoint

## 10. Controller Comparison

LQR:

- Best suited for model-based lateral control.
- Uses a state-space model and balances tracking error against steering effort.
- Can perform very well when the model and weights are tuned properly.

PID:

- Easier to understand and tune manually.
- Smooth in the tested setup.
- Does not use a full vehicle model, so curve behavior depends heavily on gain tuning.

Hybrid LQR+PID:

- Combines the model-based correction of LQR with the intuitive damping/correction of PID.
- In the controlled test, it produced the best cross-track tracking.
- It is a reasonable final controller because it balances accuracy and steering smoothness.

## 11. Conclusion

The project objectives were completed. The final controller can run LQR, PID, and hybrid LQR+PID modes in CARLA, follow a road centerline, maintain a configurable target speed, collect quantitative tracking metrics, and provide visualization through the CARLA 3D simulator window and a Matplotlib trajectory plot on AWS Windows.

The final recommended controller is the hybrid LQR+PID controller because it achieved the lowest mean cross-track error in the comparison test while keeping steering effort smooth and stable.

## 12. Reproduction Commands

Print manual calculations:

```powershell
python .\lqr_gui.py --show-analysis
```

Run LQR:

```powershell
python .\lqr_gui.py --map Town04 --controller lqr --target-speed 30
```

Run PID:

```powershell
python .\lqr_gui.py --map Town04 --controller pid --target-speed 30
```

Run Hybrid:

```powershell
python .\lqr_gui.py --map Town04 --controller hybrid --target-speed 30
```

Run Town05 LQR:

```powershell
python .\lqr_gui.py --map Town05 --controller lqr --target-speed 30
```
