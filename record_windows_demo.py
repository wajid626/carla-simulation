#!/usr/bin/env python3
import argparse
import queue
import time

import carla
import imageio.v2 as imageio
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

import lqr_gui


def carla_image_to_rgb(image):
    array = np.frombuffer(image.raw_data, dtype=np.uint8)
    array = array.reshape((image.height, image.width, 4))
    return array[:, :, :3][:, :, ::-1]


def figure_to_rgb(fig):
    fig.canvas.draw()
    width, height = fig.canvas.get_width_height()
    data = np.frombuffer(fig.canvas.buffer_rgba(), dtype=np.uint8)
    return data.reshape((height, width, 4))[:, :, :3]


def build_plot(route, controller_name, size=(9.6, 5.4), dpi=100):
    route_x = [wp.transform.location.x for wp in route]
    route_y = [wp.transform.location.y for wp in route]

    fig, ax = plt.subplots(figsize=size, dpi=dpi)
    fig.tight_layout(pad=2.0)
    ax.set_title("%s Trajectory" % controller_name)
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.3)
    ax.plot(route_x, route_y, color="tab:orange", linewidth=1.5, label="reference")
    driven_line, = ax.plot([], [], color="tab:green", linewidth=1.8, label="vehicle")
    car_point, = ax.plot([], [], "bo", markersize=6, label="car")
    target_point, = ax.plot([], [], "rx", markersize=7, label="target")
    info_text = ax.text(
        0.02,
        0.98,
        "",
        transform=ax.transAxes,
        va="top",
        bbox=dict(facecolor="white", alpha=0.75, edgecolor="none")
    )
    ax.legend(loc="best")
    ax.relim()
    ax.autoscale_view()
    return fig, ax, driven_line, car_point, target_point, info_text


def main():
    parser = argparse.ArgumentParser(description="Record a side-by-side CARLA camera and trajectory demo.")
    parser.add_argument("--map", dest="map_name", default="current")
    parser.add_argument("--controller", choices=("hybrid", "both", "lqr", "pid"), default="lqr")
    parser.add_argument("--target-speed", type=float, default=30.0)
    parser.add_argument("--spawn-index", type=int, default=0)
    parser.add_argument("--duration", type=float, default=90.0)
    parser.add_argument("--fps", type=int, default=10)
    parser.add_argument("--out", default=r"C:\carla-work\project1_lqr_demo.mp4")
    args = parser.parse_args()

    client = carla.Client("127.0.0.1", 2000)
    client.set_timeout(60.0)
    if args.map_name.lower() == "current":
        world = client.get_world()
    else:
        world = client.load_world(lqr_gui.normalize_map_name(args.map_name))
    carla_map = world.get_map()
    original_settings = world.get_settings()

    vehicle = None
    camera = None

    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = lqr_gui.DT
        world.apply_settings(settings)

        blueprint_library = world.get_blueprint_library()
        vehicle_bp = blueprint_library.filter("vehicle.ford.mustang")[0]
        spawn_points = carla_map.get_spawn_points()
        spawn_point = spawn_points[args.spawn_index % len(spawn_points)]
        vehicle = world.try_spawn_actor(vehicle_bp, spawn_point)
        if vehicle is None:
            raise RuntimeError("Could not spawn vehicle.")

        start_waypoint = carla_map.get_waypoint(vehicle.get_location(), project_to_road=True)
        route = lqr_gui.build_route(start_waypoint, count=500)
        controller, controller_name = lqr_gui.create_lateral_controller(args.controller, vehicle)

        camera_bp = blueprint_library.find("sensor.camera.rgb")
        camera_bp.set_attribute("image_size_x", "960")
        camera_bp.set_attribute("image_size_y", "540")
        camera_bp.set_attribute("fov", "90")
        camera_transform = carla.Transform(
            carla.Location(x=-7.0, z=3.2),
            carla.Rotation(pitch=-16.0),
        )
        camera = world.spawn_actor(camera_bp, camera_transform, attach_to=vehicle)
        image_queue = queue.Queue()
        camera.listen(image_queue.put)

        fig, ax, driven_line, car_point, target_point, info_text = build_plot(route, controller_name)
        xs = []
        ys = []

        writer = imageio.get_writer(args.out, fps=args.fps, quality=8)
        frame_interval = 1.0 / max(args.fps, 1)
        start = time.time()
        next_frame = start

        print("Recording demo to %s for %.1f seconds." % (args.out, args.duration))
        while time.time() - start < args.duration:
            world.tick()
            image = image_queue.get(timeout=5.0)
            now = time.time()

            target_wp = lqr_gui.get_lateral_target_waypoint(carla_map, controller)
            target_location = target_wp.transform.location
            steer, cross_track_error, heading_error = controller.steering_command(target_wp)
            steering_angle_rad = lqr_gui.compute_steering_angle(controller, steer)
            icr_location = lqr_gui.compute_icr_location(vehicle, controller.wheel_base, steering_angle_rad)

            speed_error = args.target_speed - lqr_gui.speed_kmh(vehicle)
            throttle = lqr_gui.clamp(lqr_gui.SPEED_KP * speed_error, 0.0, lqr_gui.MAX_THROTTLE)
            if abs(steer) > lqr_gui.STEERING_THROTTLE_REDUCTION_THRESHOLD:
                throttle *= lqr_gui.STEERING_THROTTLE_REDUCTION
            brake = 0.0
            if speed_error < -lqr_gui.OVERSPEED_BRAKE_THRESHOLD_KMH:
                throttle = 0.0
                brake = lqr_gui.OVERSPEED_BRAKE
            control = carla.VehicleControl(throttle=throttle, steer=steer, brake=brake)
            vehicle.apply_control(control)
            lqr_gui.update_chase_camera(world, vehicle)

            if now < next_frame:
                continue
            next_frame = now + frame_interval

            location = vehicle.get_location()
            xs.append(location.x)
            ys.append(location.y)

            driven_line.set_data(xs, ys)
            car_point.set_data([location.x], [location.y])
            target_point.set_data([target_location.x], [target_location.y])
            info_text.set_text(
                "Controller: %s\n"
                "Map: %s\n"
                "Speed: %.1f km/h\n"
                "Steering angle: %.2f deg\n"
                "Cross-track error: %.2f m\n"
                "Heading error: %.2f deg\n"
                "Vehicle: (%.1f, %.1f)\n"
                "Target: (%.1f, %.1f)" % (
                    controller_name,
                    carla_map.name,
                    lqr_gui.speed_kmh(vehicle),
                    np.degrees(steering_angle_rad),
                    cross_track_error,
                    np.degrees(heading_error),
                    location.x,
                    location.y,
                    target_location.x,
                    target_location.y,
                )
            )
            ax.relim()
            ax.autoscale_view()

            camera_rgb = carla_image_to_rgb(image)
            plot_rgb = figure_to_rgb(fig)
            plot_rgb = np.asarray(Image.fromarray(plot_rgb).resize((960, 540)))
            combined = np.concatenate([camera_rgb, plot_rgb], axis=1)
            writer.append_data(combined)

        print("Finished recording %s." % args.out)
    finally:
        if "writer" in locals():
            writer.close()
        if camera is not None:
            camera.stop()
            camera.destroy()
        if vehicle is not None:
            vehicle.destroy()
        world.apply_settings(original_settings)
        if "fig" in locals():
            plt.close(fig)


if __name__ == "__main__":
    main()
