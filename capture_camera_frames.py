#!/usr/bin/env python3
import argparse
import csv
import math
import queue
import random
from pathlib import Path

import carla


def speed_kmh(velocity: carla.Vector3D) -> float:
    return 3.6 * math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--town", default="Town03")
    parser.add_argument("--frames", type=int, default=8)
    parser.add_argument("--out", default="/tmp/carla-captures")
    parser.add_argument("--timeout", type=float, default=20.0)
    args = parser.parse_args()

    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)
    world = client.load_world(args.town)

    blueprints = world.get_blueprint_library()
    vehicle_bp = random.choice(blueprints.filter("vehicle.*"))
    camera_bp = blueprints.find("sensor.camera.rgb")
    camera_bp.set_attribute("image_size_x", "1280")
    camera_bp.set_attribute("image_size_y", "720")
    camera_bp.set_attribute("fov", "90")

    spawn_points = world.get_map().get_spawn_points()
    random.shuffle(spawn_points)

    vehicle = None
    camera = None
    image_queue: queue.Queue[carla.Image] = queue.Queue()

    try:
        for transform in spawn_points:
            vehicle = world.try_spawn_actor(vehicle_bp, transform)
            if vehicle:
                break
        if vehicle is None:
            raise RuntimeError("Could not spawn vehicle")

        vehicle.set_autopilot(True)

        camera_transform = carla.Transform(
            carla.Location(x=-5.5, z=2.8),
            carla.Rotation(pitch=-15),
        )
        camera = world.spawn_actor(camera_bp, camera_transform, attach_to=vehicle)
        camera.listen(image_queue.put)

        state_rows = []
        for _ in range(args.frames):
            image = image_queue.get(timeout=args.timeout)
            image_path = out_dir / f"camera_{image.frame:06d}.png"
            image.save_to_disk(str(image_path))

            transform = vehicle.get_transform()
            control = vehicle.get_control()
            velocity = vehicle.get_velocity()
            state_rows.append(
                {
                    "frame": image.frame,
                    "image": image_path.name,
                    "x": transform.location.x,
                    "y": transform.location.y,
                    "z": transform.location.z,
                    "yaw": transform.rotation.yaw,
                    "speed_kmh": speed_kmh(velocity),
                    "throttle": control.throttle,
                    "brake": control.brake,
                    "steer": control.steer,
                    "reverse": control.reverse,
                }
            )

        csv_path = out_dir / "vehicle_state.csv"
        with csv_path.open("w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=state_rows[0].keys())
            writer.writeheader()
            writer.writerows(state_rows)

        print(f"Saved {len(state_rows)} camera frames to {out_dir}")
        print(f"Saved vehicle state log to {csv_path}")

    finally:
        if camera is not None:
            camera.stop()
            camera.destroy()
        if vehicle is not None:
            vehicle.destroy()


if __name__ == "__main__":
    main()
