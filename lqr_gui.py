import glob
import argparse
import math
import sys
import time

egg_candidates = glob.glob(
    "../../carla/dist/carla-*%d.%d-win-amd64.egg" % (
        sys.version_info.major,
        sys.version_info.minor,
    )
)
if not egg_candidates:
    egg_candidates = glob.glob("../../carla/dist/carla-*-py3.7-win-amd64.egg")
if egg_candidates:
    sys.path.append(egg_candidates[0])

try:
    import numpy as np
except ImportError:
    np = None

try:
    import carla
except ImportError:
    carla = None

try:
    import matplotlib.pyplot as plt
except ImportError:
    plt = None


TARGET_SPEED_KMH = 30.0
DT = 0.05
LQR_Q_DIAGONAL = (1.4, 0.7, 5.0, 0.9)
LQR_R_VALUE = 1.25
LQR_Q = np.diag(LQR_Q_DIAGONAL) if np is not None else None
LQR_R = np.array([[LQR_R_VALUE]]) if np is not None else None
PID_CROSS_TRACK_KP = 0.20
PID_CROSS_TRACK_KI = 0.006
PID_CROSS_TRACK_KD = 0.045
PID_HEADING_KP = 0.85
PID_HEADING_KD = 0.075
PID_INTEGRAL_LIMIT = 2.5
HYBRID_LQR_WEIGHT = 0.80
HYBRID_PID_WEIGHT = 0.20
SPEED_KP = 0.10
MAX_THROTTLE = 0.90
STEERING_THROTTLE_REDUCTION_THRESHOLD = 0.65
STEERING_THROTTLE_REDUCTION = 0.92
OVERSPEED_BRAKE_THRESHOLD_KMH = 8.0
OVERSPEED_BRAKE = 0.10


LQR_CONTROL_SIGN = 1.0
PID_CONTROL_SIGN = 1.0
STEER_SIGN = 1.0
PLOT_UPDATE_EVERY_N_TICKS = 3
MAX_STEER_STEP = 0.028
DEFAULT_ROUTE_WAYPOINTS = 500
DEFAULT_WAYPOINT_SPACING = 2.0
CARLA_CLIENT_TIMEOUT = 60.0


def clamp(value, low, high):
    return max(low, min(value, high))


def normalize_map_name(map_name):
    if map_name is None:
        return None
    if map_name.lower().startswith("town") and map_name[4:].isdigit():
        return "Town%02d" % int(map_name[4:])
    return map_name


def lqr_system_matrices(dt=DT, wheel_base=2.875, speed_kmh_value=TARGET_SPEED_KMH):
    velocity = speed_kmh_value / 3.6
    a_values = [
        [1.0, dt, 0.0, 0.0],
        [0.0, 0.0, velocity, 0.0],
        [0.0, 0.0, 1.0, dt],
        [0.0, 0.0, 0.0, 0.0],
    ]
    b_values = [
        [0.0],
        [0.0],
        [0.0],
        [velocity / wheel_base],
    ]
    if np is None:
        return a_values, b_values
    return np.array(a_values), np.array(b_values)


def pid_example_terms():
    cross_track_error = 0.50
    cross_track_error_rate = -0.20
    cross_track_integral = 0.80
    heading_error = math.radians(5.0)
    heading_error_rate = math.radians(-2.0)

    terms = {
        "Kp_cte * cross_track_error": PID_CROSS_TRACK_KP * cross_track_error,
        "Ki_cte * cross_track_integral": PID_CROSS_TRACK_KI * cross_track_integral,
        "Kd_cte * cross_track_error_rate": PID_CROSS_TRACK_KD * cross_track_error_rate,
        "Kp_heading * heading_error": PID_HEADING_KP * heading_error,
        "Kd_heading * heading_error_rate": PID_HEADING_KD * heading_error_rate,
    }
    return terms, sum(terms.values())


def print_project_analysis():
    a, b = lqr_system_matrices()
    terms, total = pid_example_terms()

    if np is not None:
        np.set_printoptions(precision=4, suppress=True)
    print("Project 1 manual calculation helpers")
    print("")
    print("LQR model inputs:")
    print("  dt = %.3f s" % DT)
    print("  L = 2.875 m")
    print("  v = %.2f km/h = %.4f m/s" % (TARGET_SPEED_KMH, TARGET_SPEED_KMH / 3.6))
    print("")
    print("A matrix:")
    print(a)
    print("B matrix:")
    print(b)
    print("")
    print("Selected LQR weights:")
    print("  Q = diag(%s)" % ", ".join("%.3f" % value for value in LQR_Q_DIAGONAL))
    print("  R = %.3f" % LQR_R_VALUE)
    print("  Q[0,0] penalizes cross-track error, Q[1,1] penalizes cross-track error rate,")
    print("  Q[2,2] penalizes heading error, and Q[3,3] penalizes heading error rate.")
    print("  Larger R reduces steering aggressiveness and helps avoid oversteering at speed.")
    print("")
    print("PID example terms, using heading values converted from degrees to radians:")
    for label, value in terms.items():
        print("  %-38s = %.6f rad" % (label, value))
    print("  Total steering angle before saturation/rate limiting = %.6f rad = %.3f deg" % (
        total,
        math.degrees(total)
    ))


def speed_mps(vehicle):
    velocity = vehicle.get_velocity()
    return math.sqrt(velocity.x ** 2 + velocity.y ** 2 + velocity.z ** 2)


def speed_kmh(vehicle):
    return 3.6 * speed_mps(vehicle)


def get_actor_display_name(actor):
    return " ".join(actor.type_id.replace("_", ".").title().split(".")[1:])


def normalize_angle(angle_rad):
    while angle_rad > math.pi:
        angle_rad -= 2.0 * math.pi
    while angle_rad < -math.pi:
        angle_rad += 2.0 * math.pi
    return angle_rad


class LateralErrorMixin:
    def front_axle_location(self):
        transform = self.vehicle.get_transform()
        forward = transform.get_forward_vector()
        return transform.location + 0.5 * self.wheel_base * forward

    def lateral_errors(self, target_waypoint):
        transform = self.vehicle.get_transform()
        front_axle = self.front_axle_location()
        yaw = math.radians(transform.rotation.yaw)
        path_yaw = math.radians(target_waypoint.transform.rotation.yaw)

        dx = front_axle.x - target_waypoint.transform.location.x
        dy = front_axle.y - target_waypoint.transform.location.y
        path_left_normal_x = -math.sin(path_yaw)
        path_left_normal_y = math.cos(path_yaw)
        vehicle_offset_from_path = dx * path_left_normal_x + dy * path_left_normal_y
        cross_track_error = -vehicle_offset_from_path

        heading_error = normalize_angle(path_yaw - yaw)
        if abs(cross_track_error) < 0.08:
            cross_track_error = 0.0
        if abs(heading_error) < math.radians(0.3):
            heading_error = 0.0

        return cross_track_error, heading_error


def get_max_steer_rad(vehicle):
    try:
        physics = vehicle.get_physics_control()
        max_steer_deg = max(wheel.max_steer_angle for wheel in physics.wheels)
        return math.radians(max_steer_deg)
    except RuntimeError:
        return math.radians(70.0)


class LQRController(LateralErrorMixin):
    def __init__(self, vehicle, wheel_base=2.875, dt=DT, q=None, r=None):
        if np is None:
            raise RuntimeError("numpy is required to run the LQR controller.")
        self.vehicle = vehicle
        self.wheel_base = wheel_base
        self.dt = dt
        self.q = LQR_Q if q is None else q
        self.r = LQR_R if r is None else r
        self.previous_steer = 0.0
        self.previous_cross_track_error = 0.0
        self.previous_heading_error = 0.0
        self.filtered_cross_track_error_rate = 0.0
        self.filtered_heading_error_rate = 0.0
        self.max_steer_rad = get_max_steer_rad(vehicle)

    def solve_discrete_lqr(self, velocity):
        a = np.array([
            [1.0, self.dt, 0.0, 0.0],
            [0.0, 0.0, velocity, 0.0],
            [0.0, 0.0, 1.0, self.dt],
            [0.0, 0.0, 0.0, 0.0],
        ])
        b = np.array([
            [0.0],
            [0.0],
            [0.0],
            [velocity / self.wheel_base],
        ])

        p = self.q.copy()
        for _ in range(80):
            bt_p = b.T @ p
            p_next = a.T @ p @ a - a.T @ p @ b @ np.linalg.inv(self.r + bt_p @ b) @ bt_p @ a + self.q
            if np.max(np.abs(p_next - p)) < 1e-4:
                p = p_next
                break
            p = p_next

        return np.linalg.inv(self.r + b.T @ p @ b) @ b.T @ p @ a

    def steering_command(self, target_waypoint):
        cross_track_error, heading_error = self.lateral_errors(target_waypoint)
        raw_cross_track_error_rate = (cross_track_error - self.previous_cross_track_error) / self.dt
        raw_heading_error_rate = normalize_angle(heading_error - self.previous_heading_error) / self.dt
        self.filtered_cross_track_error_rate = (
            0.85 * self.filtered_cross_track_error_rate + 0.15 * raw_cross_track_error_rate
        )
        self.filtered_heading_error_rate = (
            0.85 * self.filtered_heading_error_rate + 0.15 * raw_heading_error_rate
        )

        velocity = max(speed_mps(self.vehicle), 0.1)
        state = np.array([
            [cross_track_error],
            [self.filtered_cross_track_error_rate],
            [heading_error],
            [self.filtered_heading_error_rate],
        ])
        gain = self.solve_discrete_lqr(velocity)
        steering_angle = float(LQR_CONTROL_SIGN * (gain @ state)[0, 0])
        if abs(steering_angle) < math.radians(0.2):
            steering_angle = 0.0
        raw_steer = clamp(STEER_SIGN * steering_angle / self.max_steer_rad, -1.0, 1.0)

        max_step = MAX_STEER_STEP
        steer = clamp(raw_steer, self.previous_steer - max_step, self.previous_steer + max_step)
        self.previous_steer = steer
        self.previous_cross_track_error = cross_track_error
        self.previous_heading_error = heading_error
        return steer, cross_track_error, heading_error


class PIDLateralController(LateralErrorMixin):
    def __init__(
        self,
        vehicle,
        wheel_base=2.875,
        dt=DT,
        cte_kp=PID_CROSS_TRACK_KP,
        cte_ki=PID_CROSS_TRACK_KI,
        cte_kd=PID_CROSS_TRACK_KD,
        heading_kp=PID_HEADING_KP,
        heading_kd=PID_HEADING_KD,
        integral_limit=PID_INTEGRAL_LIMIT,
    ):
        self.vehicle = vehicle
        self.wheel_base = wheel_base
        self.dt = dt
        self.cte_kp = cte_kp
        self.cte_ki = cte_ki
        self.cte_kd = cte_kd
        self.heading_kp = heading_kp
        self.heading_kd = heading_kd
        self.integral_limit = integral_limit
        self.max_steer_rad = get_max_steer_rad(vehicle)
        self.previous_steer = 0.0
        self.previous_cross_track_error = 0.0
        self.previous_heading_error = 0.0
        self.cross_track_integral = 0.0
        self.filtered_cross_track_error_rate = 0.0
        self.filtered_heading_error_rate = 0.0

    def steering_command(self, target_waypoint):
        cross_track_error, heading_error = self.lateral_errors(target_waypoint)
        raw_cross_track_error_rate = (cross_track_error - self.previous_cross_track_error) / self.dt
        raw_heading_error_rate = normalize_angle(heading_error - self.previous_heading_error) / self.dt
        self.filtered_cross_track_error_rate = (
            0.85 * self.filtered_cross_track_error_rate + 0.15 * raw_cross_track_error_rate
        )
        self.filtered_heading_error_rate = (
            0.85 * self.filtered_heading_error_rate + 0.15 * raw_heading_error_rate
        )
        self.cross_track_integral = clamp(
            self.cross_track_integral + cross_track_error * self.dt,
            -self.integral_limit,
            self.integral_limit
        )

        steering_angle = PID_CONTROL_SIGN * (
            self.cte_kp * cross_track_error
            + self.cte_ki * self.cross_track_integral
            + self.cte_kd * self.filtered_cross_track_error_rate
            + self.heading_kp * heading_error
            + self.heading_kd * self.filtered_heading_error_rate
        )
        if abs(steering_angle) < math.radians(0.2):
            steering_angle = 0.0
        raw_steer = clamp(STEER_SIGN * steering_angle / self.max_steer_rad, -1.0, 1.0)

        max_step = MAX_STEER_STEP
        steer = clamp(raw_steer, self.previous_steer - max_step, self.previous_steer + max_step)
        self.previous_steer = steer
        self.previous_cross_track_error = cross_track_error
        self.previous_heading_error = heading_error
        return steer, cross_track_error, heading_error


class HybridLQRPIDController:
    def __init__(
        self,
        vehicle,
        lqr_weight=HYBRID_LQR_WEIGHT,
        pid_weight=HYBRID_PID_WEIGHT,
    ):
        self.lqr = LQRController(vehicle)
        self.pid = PIDLateralController(vehicle)
        self.lqr_weight = lqr_weight
        self.pid_weight = pid_weight
        self.wheel_base = self.lqr.wheel_base
        self.max_steer_rad = self.lqr.max_steer_rad
        self.previous_steer = 0.0

    def front_axle_location(self):
        return self.lqr.front_axle_location()

    def steering_command(self, target_waypoint):
        lqr_steer, lqr_cross_track_error, lqr_heading_error = self.lqr.steering_command(target_waypoint)
        pid_steer, pid_cross_track_error, pid_heading_error = self.pid.steering_command(target_waypoint)

        raw_steer = clamp(
            self.lqr_weight * lqr_steer + self.pid_weight * pid_steer,
            -1.0,
            1.0
        )
        max_step = MAX_STEER_STEP
        steer = clamp(raw_steer, self.previous_steer - max_step, self.previous_steer + max_step)
        self.previous_steer = steer

        cross_track_error = 0.5 * (lqr_cross_track_error + pid_cross_track_error)
        heading_error = 0.5 * (lqr_heading_error + pid_heading_error)
        return steer, cross_track_error, heading_error


class LivePlots:
    def __init__(self, route, controller_name):
        if plt is None:
            raise RuntimeError("matplotlib is required for live plots. Re-run with --no-plot to disable plotting.")
        plt.ion()

        self.x = []
        self.y = []
        self.controller_name = controller_name

        self.route_x = [wp.transform.location.x for wp in route]
        self.route_y = [wp.transform.location.y for wp in route]

        self.fig, self.ax_traj = plt.subplots(
            num="%s Map and Trajectory" % controller_name,
            figsize=(6, 4)
        )
        self.fig.tight_layout(pad=2.0)

        self.ax_traj.set_title("%s Trajectory" % controller_name)
        self.ax_traj.set_aspect("equal", adjustable="box")
        self.ax_traj.grid(True, alpha=0.3)
        self.ax_traj.plot(self.route_x, self.route_y, color="tab:orange", linewidth=1.5, label="reference")
        self.driven_line, = self.ax_traj.plot([], [], color="tab:green", linewidth=1.8, label="vehicle")
        self.car_point, = self.ax_traj.plot([], [], "bo", markersize=6, label="car")
        self.target_point, = self.ax_traj.plot([], [], "rx", markersize=7, label="target")
        self.icr_point, = self.ax_traj.plot([], [], "mo", markersize=6, label="ICR")
        self.radius_line, = self.ax_traj.plot([], [], color="tab:purple", linestyle="--", linewidth=1.0)
        self.info_text = self.ax_traj.text(
            0.02,
            0.98,
            "",
            transform=self.ax_traj.transAxes,
            va="top",
            bbox=dict(facecolor="white", alpha=0.75, edgecolor="none")
        )
        self.ax_traj.legend(loc="best")
        self.ax_traj.relim()
        self.ax_traj.autoscale_view()

    def update(self, elapsed, vehicle, control, target_location, icr_location, steering_angle_rad, cross_track_error, heading_error):
        location = vehicle.get_location()

        self.x.append(location.x)
        self.y.append(location.y)

        self.driven_line.set_data(self.x, self.y)
        self.car_point.set_data([location.x], [location.y])
        self.target_point.set_data([target_location.x], [target_location.y])
        if icr_location is None:
            self.icr_point.set_data([], [])
            self.radius_line.set_data([], [])
            icr_text = "ICR: straight"
        else:
            self.icr_point.set_data([icr_location.x], [icr_location.y])
            self.radius_line.set_data([location.x, icr_location.x], [location.y, icr_location.y])
            icr_text = "ICR: (%.1f, %.1f)" % (icr_location.x, icr_location.y)

        self.info_text.set_text(
            "Controller: %s\n"
            "Speed: %.1f km/h\n"
            "Steering angle: %.2f deg\n"
            "Cross-track error: %.2f m\n"
            "Heading error: %.2f deg\n"
            "Nearest target: (%.1f, %.1f)\n"
            "%s" % (
                self.controller_name,
                speed_kmh(vehicle),
                math.degrees(steering_angle_rad),
                cross_track_error,
                math.degrees(heading_error),
                target_location.x,
                target_location.y,
                icr_text
            )
        )
        self.ax_traj.relim()
        self.ax_traj.autoscale_view()

        self.fig.canvas.draw_idle()
        plt.pause(0.001)


class RunMetrics:
    def __init__(self, target_speed_kmh):
        self.target_speed_kmh = target_speed_kmh
        self.samples = 0
        self.sum_abs_cross_track_error = 0.0
        self.max_abs_cross_track_error = 0.0
        self.sum_abs_heading_error_deg = 0.0
        self.max_abs_heading_error_deg = 0.0
        self.sum_abs_speed_error = 0.0
        self.max_abs_speed_error = 0.0
        self.sum_abs_steer = 0.0
        self.sum_abs_steer_delta = 0.0
        self.previous_steer = None

    def update(self, vehicle, steer, cross_track_error, heading_error):
        speed_error = self.target_speed_kmh - speed_kmh(vehicle)
        abs_cross_track_error = abs(cross_track_error)
        abs_heading_error_deg = abs(math.degrees(heading_error))
        abs_speed_error = abs(speed_error)

        self.samples += 1
        self.sum_abs_cross_track_error += abs_cross_track_error
        self.max_abs_cross_track_error = max(self.max_abs_cross_track_error, abs_cross_track_error)
        self.sum_abs_heading_error_deg += abs_heading_error_deg
        self.max_abs_heading_error_deg = max(self.max_abs_heading_error_deg, abs_heading_error_deg)
        self.sum_abs_speed_error += abs_speed_error
        self.max_abs_speed_error = max(self.max_abs_speed_error, abs_speed_error)
        self.sum_abs_steer += abs(steer)
        if self.previous_steer is not None:
            self.sum_abs_steer_delta += abs(steer - self.previous_steer)
        self.previous_steer = steer

    def print_summary(self, elapsed, controller_name, map_name):
        if self.samples == 0:
            print("No metric samples were collected.")
            return

        print("")
        print("Run summary for %s on %s" % (controller_name, map_name))
        print("  Duration: %.1f s, samples: %d" % (elapsed, self.samples))
        print("  Mean absolute cross-track error: %.3f m" % (
            self.sum_abs_cross_track_error / self.samples
        ))
        print("  Max absolute cross-track error: %.3f m" % self.max_abs_cross_track_error)
        print("  Mean absolute heading error: %.3f deg" % (
            self.sum_abs_heading_error_deg / self.samples
        ))
        print("  Max absolute heading error: %.3f deg" % self.max_abs_heading_error_deg)
        print("  Mean absolute speed error: %.3f km/h" % (
            self.sum_abs_speed_error / self.samples
        ))
        print("  Max absolute speed error: %.3f km/h" % self.max_abs_speed_error)
        print("  Mean absolute steer command: %.3f" % (self.sum_abs_steer / self.samples))
        print("  Mean absolute steer change: %.4f per tick" % (
            self.sum_abs_steer_delta / max(self.samples - 1, 1)
        ))


def angle_difference_deg(a, b):
    diff = (a - b + 180.0) % 360.0 - 180.0
    return abs(diff)


def choose_straightest_waypoint(current_waypoint, next_waypoints):
    current_yaw = current_waypoint.transform.rotation.yaw
    return min(
        next_waypoints,
        key=lambda waypoint: angle_difference_deg(waypoint.transform.rotation.yaw, current_yaw)
    )


def build_route(start_waypoint, waypoint_spacing=DEFAULT_WAYPOINT_SPACING, count=DEFAULT_ROUTE_WAYPOINTS):
    route = [start_waypoint]
    current = start_waypoint

    for _ in range(count - 1):
        next_waypoints = current.next(waypoint_spacing)
        if not next_waypoints:
            break
        current = choose_straightest_waypoint(current, next_waypoints)
        route.append(current)

    return route


def get_lateral_target_waypoint(carla_map, controller):
    return carla_map.get_waypoint(
        controller.front_axle_location(),
        project_to_road=True,
        lane_type=carla.LaneType.Driving
    )


def update_chase_camera(world, vehicle):
    transform = vehicle.get_transform()
    forward = transform.get_forward_vector()

    camera_location = transform.location - 8.0 * forward + carla.Location(z=4.0)
    camera_rotation = carla.Rotation(
        pitch=-15.0,
        yaw=transform.rotation.yaw,
        roll=0.0
    )

    world.get_spectator().set_transform(carla.Transform(camera_location, camera_rotation))


def compute_steering_angle(controller, steer):
    return (steer / STEER_SIGN) * controller.max_steer_rad


def compute_icr_location(vehicle, wheel_base, steering_angle_rad):
    if abs(math.tan(steering_angle_rad)) < 1e-3:
        return None

    transform = vehicle.get_transform()
    yaw = math.radians(transform.rotation.yaw)
    forward = transform.get_forward_vector()
    rear_axle = transform.location - 0.5 * wheel_base * forward
    turning_radius = wheel_base / math.tan(steering_angle_rad)
    if abs(turning_radius) > 80.0:
        return None

    left_x = -math.sin(yaw)
    left_y = math.cos(yaw)
    return rear_axle + carla.Location(x=turning_radius * left_x, y=turning_radius * left_y, z=0.0)


def draw_hud(
    world,
    vehicle,
    control,
    target_location,
    elapsed,
    cross_track_error,
    icr_location,
    steering_angle_rad,
    controller_name
):
    location = vehicle.get_location()
    text_location = location + carla.Location(z=2.5)
    text = (
        "%s\n"
        "Controller: %s\n"
        "Time: %.1f s\n"
        "Speed: %.1f km/h\n"
        "Throttle: %.2f  Brake: %.2f  Steer: %.2f\n"
        "Steering angle: %.2f deg\n"
        "Path offset: %.2f m\n"
        "Location: (%.1f, %.1f, %.1f)"
    ) % (
        get_actor_display_name(vehicle),
        controller_name,
        elapsed,
        speed_kmh(vehicle),
        control.throttle,
        control.brake,
        control.steer,
        math.degrees(steering_angle_rad),
        cross_track_error,
        location.x,
        location.y,
        location.z
    )

    world.debug.draw_string(
        text_location,
        text,
        draw_shadow=True,
        color=carla.Color(255, 255, 255),
        life_time=0.06
    )
    world.debug.draw_point(
        target_location + carla.Location(z=0.5),
        size=0.15,
        color=carla.Color(255, 0, 0),
        life_time=0.06
    )
    if icr_location is not None:
        world.debug.draw_point(
            icr_location + carla.Location(z=0.5),
            size=0.18,
            color=carla.Color(255, 0, 255),
            life_time=0.06
        )
        world.debug.draw_line(
            location + carla.Location(z=0.4),
            icr_location + carla.Location(z=0.4),
            thickness=0.03,
            color=carla.Color(255, 0, 255),
            life_time=0.06
        )


def parse_args():
    parser = argparse.ArgumentParser(
        description="Run CARLA vehicle lateral control with LQR, PID, or hybrid LQR+PID and a live plot."
    )
    parser.add_argument(
        "--controller",
        choices=("hybrid", "both", "lqr", "pid"),
        default="hybrid",
        help="Lateral controller to run. Defaults to hybrid, a blended LQR+PID controller."
    )
    parser.add_argument(
        "--map",
        dest="map_name",
        default=None,
        help="CARLA map to load, for example Town01, Town03, Town4, Town04, Town05, or Town10HD. Defaults to the current map."
    )
    parser.add_argument(
        "--target-speed",
        type=float,
        default=TARGET_SPEED_KMH,
        help="Target longitudinal speed in km/h. Defaults to %.1f." % TARGET_SPEED_KMH
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Optional run duration in seconds. Use 0 to run until Ctrl+C."
    )
    parser.add_argument(
        "--route-points",
        type=int,
        default=DEFAULT_ROUTE_WAYPOINTS,
        help="Number of waypoints used for the reference route plot. Defaults to %d." % DEFAULT_ROUTE_WAYPOINTS
    )
    parser.add_argument(
        "--waypoint-spacing",
        type=float,
        default=DEFAULT_WAYPOINT_SPACING,
        help="Spacing between reference route waypoints in meters. Defaults to %.1f." % DEFAULT_WAYPOINT_SPACING
    )
    parser.add_argument(
        "--spawn-index",
        type=int,
        default=0,
        help="Spawn point index to use on the selected map. Defaults to 0."
    )
    parser.add_argument(
        "--list-maps",
        action="store_true",
        help="Print available CARLA maps and exit."
    )
    parser.add_argument(
        "--no-plot",
        action="store_true",
        help="Run without the live matplotlib trajectory plot."
    )
    parser.add_argument(
        "--show-analysis",
        action="store_true",
        help="Print the manual LQR/PID calculations requested by the project PDF and exit."
    )
    return parser.parse_args()


def create_lateral_controller(name, vehicle):
    if name in ("hybrid", "both"):
        return HybridLQRPIDController(vehicle), "LQR+PID"
    if name == "pid":
        return PIDLateralController(vehicle), "PID"
    return LQRController(vehicle), "LQR"


def main():
    args = parse_args()
    if args.show_analysis:
        print_project_analysis()
        return

    if carla is None:
        raise RuntimeError(
            "The CARLA Python API is not available. Run this from a CARLA Python environment, "
            "or use --show-analysis for the report calculations."
        )
    if np is None:
        raise RuntimeError("numpy is required to run the CARLA controller.")

    client = carla.Client("localhost", 2000)
    client.set_timeout(CARLA_CLIENT_TIMEOUT)

    if args.list_maps:
        print("Available CARLA maps:")
        for map_name in client.get_available_maps():
            print("  %s" % map_name)
        return

    requested_map_name = normalize_map_name(args.map_name)
    if requested_map_name:
        print("Loading CARLA map: %s" % requested_map_name)
        world = client.load_world(requested_map_name)
    else:
        world = client.get_world()
    carla_map = world.get_map()
    original_settings = world.get_settings()

    vehicle = None

    try:
        settings = world.get_settings()
        settings.synchronous_mode = True
        settings.fixed_delta_seconds = DT
        world.apply_settings(settings)

        blueprint_library = world.get_blueprint_library()
        vehicle_bp = blueprint_library.filter("vehicle.ford.mustang")[0]
        vehicle_bp.set_attribute("role_name", args.controller)

        spawn_points = carla_map.get_spawn_points()
        if not spawn_points:
            raise RuntimeError("The selected map has no vehicle spawn points.")
        spawn_index = args.spawn_index % len(spawn_points)
        spawn_point = spawn_points[spawn_index]
        print(
            "Using map %s with spawn point %d of %d." % (
                carla_map.name,
                spawn_index,
                len(spawn_points)
            )
        )
        vehicle = world.try_spawn_actor(vehicle_bp, spawn_point)
        if vehicle is None:
            raise RuntimeError("Could not spawn the vehicle. Re-run the script or choose another spawn point.")

        start_waypoint = carla_map.get_waypoint(vehicle.get_location(), project_to_road=True)
        route = build_route(
            start_waypoint,
            waypoint_spacing=args.waypoint_spacing,
            count=args.route_points
        )

        for waypoint in route[::5]:
            world.debug.draw_point(
                waypoint.transform.location + carla.Location(z=0.25),
                size=0.06,
                color=carla.Color(255, 165, 0),
                life_time=120.0
            )

        controller, controller_name = create_lateral_controller(args.controller, vehicle)
        plots = None if args.no_plot else LivePlots(route, controller_name)
        metrics = RunMetrics(args.target_speed)

        target_speed_kmh = args.target_speed
        tick_count = 0
        start_time = time.time()

        print(
            "Running %s lateral controller%s. "
            "Target speed is %.1f km/h. "
            "Use --controller hybrid, --controller lqr, or --controller pid to switch. "
            "Press Ctrl+C in this terminal to stop." % (
                controller_name,
                "" if plots is not None else " without live plot",
                target_speed_kmh
            )
        )

        while True:
            world.tick()

            elapsed = time.time() - start_time
            target_wp = get_lateral_target_waypoint(carla_map, controller)
            target_location = target_wp.transform.location

            steer, cross_track_error, heading_error = controller.steering_command(target_wp)
            steering_angle_rad = compute_steering_angle(controller, steer)
            icr_location = compute_icr_location(vehicle, controller.wheel_base, steering_angle_rad)
            metrics.update(vehicle, steer, cross_track_error, heading_error)

            error = target_speed_kmh - speed_kmh(vehicle)
            throttle = clamp(SPEED_KP * error, 0.0, MAX_THROTTLE)
            if abs(steer) > STEERING_THROTTLE_REDUCTION_THRESHOLD:
                throttle *= STEERING_THROTTLE_REDUCTION
            brake = 0.0
            if error < -OVERSPEED_BRAKE_THRESHOLD_KMH:
                throttle = 0.0
                brake = OVERSPEED_BRAKE

            control = carla.VehicleControl(throttle=throttle, steer=steer, brake=brake)
            vehicle.apply_control(control)

            update_chase_camera(world, vehicle)
            draw_hud(
                world,
                vehicle,
                control,
                target_location,
                elapsed,
                cross_track_error,
                icr_location,
                steering_angle_rad,
                controller_name
            )

            tick_count += 1
            if plots is not None and tick_count % PLOT_UPDATE_EVERY_N_TICKS == 0:
                plots.update(
                    elapsed,
                    vehicle,
                    control,
                    target_location,
                    icr_location,
                    steering_angle_rad,
                    cross_track_error,
                    heading_error
                )
            if args.duration > 0.0 and elapsed >= args.duration:
                print("Finished requested %.1f second run." % args.duration)
                break

    except KeyboardInterrupt:
        print("Stopped by user.")

    finally:
        elapsed = time.time() - start_time if "start_time" in locals() else 0.0
        if "metrics" in locals():
            metrics.print_summary(elapsed, controller_name, carla_map.name)
        if vehicle is not None:
            vehicle.destroy()
        world.apply_settings(original_settings)
        if "plots" in locals() and plots is not None:
            plt.ioff()
            plt.show()
        print("Cleaned up actors and restored CARLA settings.")


if __name__ == "__main__":
    main()
