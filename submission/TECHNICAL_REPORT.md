# CARLA Installation and Manual Operation Report

## Environment

- Local machine: macOS on Apple Silicon
- CARLA host: AWS EC2 Spot GPU instance `i-0ff4409dc28734d3c`
- Instance type: `g4dn.xlarge`
- Region: `us-east-1`
- GPU: NVIDIA Tesla T4
- CARLA version: `0.9.16`
- Public simulator endpoint: `34.228.166.145:2000`
- Browser GUI endpoint: `http://34.228.166.145:6080/vnc.html`

## Installation Summary

CARLA could not be installed as a native runnable simulator on the local Mac because the packaged simulator is intended for Windows/Linux x86_64 environments and GPU rendering depends on an NVIDIA-compatible runtime. I installed CARLA on an AWS GPU instance instead.

The server was launched with Docker:

```bash
docker run -d --cidfile /tmp/carla-gui.cid --name carla-gui --privileged --gpus all --net=host -e DISPLAY=:99 -v /tmp/.X11-unix:/tmp/.X11-unix carlasim/carla:0.9.16 /bin/bash ./CarlaUE4.sh -nosound -world-port=2000
```

The simulator was verified by checking that ports `2000`, `2001`, and `2002` were listening and that the CARLA Unreal process was using the Tesla T4 GPU. A graphical `CarlaUE4` window was captured successfully from the remote display.

## Python API Verification

The matching `carla==0.9.16` Python wheel was installed on the AWS host from the CARLA Docker image:

```bash
/home/ubuntu/carla-client-venv/bin/python -m pip install /home/ubuntu/carla-0.9.16-cp310-cp310-manylinux_2_31_x86_64.whl numpy
```

The verification script connected to the simulator and confirmed matching client/server versions:

```text
Connected to CARLA at 127.0.0.1:2000
Server version: 0.9.16
Client version: 0.9.16
Map: Carla/Maps/Town10HD_Opt
Synchronous mode: False
Actor count: 23
```

## Manual Driving Experience

CARLA's `manual_control.py` example was run in the remote browser-accessible GUI:

```bash
DISPLAY=:99 SDL_VIDEODRIVER=x11 /home/ubuntu/carla-client-venv/bin/python /home/ubuntu/manual_control.py --host 127.0.0.1 --port 2000 --res 960x540
```

The live GUI was exposed through noVNC. Keyboard input was sent to the `pygame` manual-control window to demonstrate:

- Acceleration with `W`
- Braking with `S`
- Steering with `A` and `D`
- Reverse gear with `Q`
- Weather switching with `C`
- Camera/view switching with `Tab` and `N`

Measured results included acceleration to `67.25 km/h`, brake command reaching `1.00`, left/right steering values of `-0.60` and `0.60`, reverse mode becoming `True`, and weather changing from cloudiness `10.0` to `5.0`.

## Captured Data

I captured GUI screenshots from the manual driving session and RGB camera frames from a spawned vehicle-mounted camera. The camera frames were paired with vehicle state including position, yaw, speed, throttle, brake, steering, and reverse state.

These data streams are directly useful for autonomous driving research:

- RGB images can train or test perception models.
- Vehicle state can supervise behavior cloning or evaluate control quality.
- Control commands can be used as labels for imitation learning.
- Weather and map variation can improve robustness.
- Additional CARLA sensors such as semantic cameras, depth cameras, LiDAR, radar, GNSS, IMU, collision, and lane invasion sensors can extend the dataset.

## Issues Encountered

- Native macOS CARLA simulator installation was not practical on Apple Silicon.
- AWS GPU Spot quota initially blocked launch and required a quota increase.
- Some AWS availability zones lacked `g4dn.xlarge` Spot capacity.
- The first CARLA Docker pull exceeded the systemd start timeout, so the service timeout was extended.
- PyPI did not provide a matching `carla==0.9.16` wheel for local macOS/Python, so the matching Linux wheel from the CARLA Docker image was used on AWS and in a local Linux Docker client.
- The AWS instance was headless, so a virtual X display and browser-accessible VNC bridge were added for live GUI interaction.

## Conclusion

The final setup successfully runs CARLA `0.9.16` on an AWS GPU instance, exposes a browser-based live GUI, supports manual driving, verifies Python API connectivity, and captures camera/state data for future autonomous driving workflows.
