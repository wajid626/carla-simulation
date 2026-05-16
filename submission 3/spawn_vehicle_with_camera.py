#!/usr/bin/env python3
import argparse
import random
import time

import carla


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--town", default="Town03")
    parser.add_argument("--timeout", type=float, default=20.0)
    parser.add_argument("--seconds", type=float, default=10.0)
    args = parser.parse_args()

    client = carla.Client(args.host, args.port)
    client.set_timeout(args.timeout)

    print(f"Loading {args.town}...")
    world = client.load_world(args.town)

    blueprint_library = world.get_blueprint_library()
    vehicle_bp = random.choice(blueprint_library.filter("vehicle.*"))
    camera_bp = blueprint_library.find("sensor.camera.rgb")
    camera_bp.set_attribute("image_size_x", "1280")
    camera_bp.set_attribute("image_size_y", "720")
    camera_bp.set_attribute("fov", "90")

    spawn_points = world.get_map().get_spawn_points()
    if not spawn_points:
        raise RuntimeError("No vehicle spawn points found in the selected map.")

    vehicle = None
    camera = None

    try:
        random.shuffle(spawn_points)
        for spawn_point in spawn_points:
            vehicle = world.try_spawn_actor(vehicle_bp, spawn_point)
            if vehicle:
                break

        if vehicle is None:
            raise RuntimeError("Could not spawn a vehicle at any map spawn point.")

        vehicle.set_autopilot(True)

        camera_transform = carla.Transform(
            carla.Location(x=-5.5, z=2.8),
            carla.Rotation(pitch=-15),
        )
        camera = world.spawn_actor(camera_bp, camera_transform, attach_to=vehicle)

        def on_image(image: carla.Image) -> None:
            print(f"Camera frame {image.frame}: {image.width}x{image.height}")

        camera.listen(on_image)

        print(f"Spawned vehicle: {vehicle.type_id} id={vehicle.id}")
        print(f"Attached camera: {camera.type_id} id={camera.id}")
        print(f"Running for {args.seconds:.1f} seconds...")
        time.sleep(args.seconds)

    finally:
        if camera is not None:
            camera.stop()
            camera.destroy()
        if vehicle is not None:
            vehicle.destroy()
        print("Cleaned up actors.")


if __name__ == "__main__":
    main()
