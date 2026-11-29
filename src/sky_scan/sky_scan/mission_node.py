"""SKY-SCAN autonomous mission: takeoff -> explore waypoints (avoiding obstacles) -> land.

Subscribes : /sky_scan/odom (nav_msgs/Odometry), /scan (sensor_msgs/LaserScan), /imu
Publishes  : /sky_scan/cmd_vel  (Twist, yaw-aligned frame, consumed by the gz velocity controller)
             /sky_scan/enable   (Bool, arms/disarms the rotors)
             /sky_scan/status   (String, one-line telemetry)
             /sky_scan/markers  (MarkerArray: waypoints, target, chosen heading)
             /sky_scan/path     (Path flown so far)
"""
import math
from dataclasses import replace
from enum import Enum

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Point as PointMsg
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from sky_scan.nav_math import (AvoidParams, avoid_command, clamp, nearest, scan_to_points,
                               world_to_heading_frame, wrap_angle, yaw_from_quaternion)

CONTROL_HZ = 20.0
TELEMETRY_PERIOD = 1.0
TAKEOFF_SPEED = 0.5
LAND_SPEED_FAST = 0.35
LAND_SPEED_SLOW = 0.15
LAND_SLOW_HEIGHT = 0.4      # m above ground where descent slows
TOUCHDOWN_HEIGHT = 0.06     # m above the resting height = landed
ALT_GAIN = 1.2
YAW_GAIN = 1.5
MAX_YAW_RATE = 0.8
FACE_TRAVEL_MIN_SPEED = 0.15
STUCK_PROGRESS = 0.3        # m of goal-distance improvement expected ...
STUCK_TIME = 10.0           # ... within this many seconds, else escape mode
ESCAPE_TIME = 4.0           # s spent favouring open space to leave a local minimum
ESCAPE_OPENNESS = 3.0


class State(Enum):
    WAIT_SENSORS = 'WAIT_SENSORS'
    ARM = 'ARM'
    TAKEOFF = 'TAKEOFF'
    NAVIGATE = 'NAVIGATE'
    HOLD = 'HOLD'
    RETURN_HOME = 'RETURN_HOME'
    LAND = 'LAND'
    LANDED = 'LANDED'


class Mission(Node):
    def __init__(self):
        super().__init__('sky_scan_mission')
        self.alt = self.declare_parameter('cruise_altitude', 1.2).value
        speed = self.declare_parameter('cruise_speed', 0.6).value
        self.wp_tol = self.declare_parameter('waypoint_tolerance', 0.35).value
        self.wp_timeout = self.declare_parameter('waypoint_timeout', 90.0).value
        self.hold_time = self.declare_parameter('hold_time', 1.0).value
        radius = self.declare_parameter('drone_radius', 0.36).value
        margin = self.declare_parameter('safety_margin', 0.30).value
        flat = self.declare_parameter('waypoints', [5.5, 0.0, 9.0, 0.0]).value
        if len(flat) % 2:
            raise ValueError('waypoints must be a flat list of x, y pairs')
        self.waypoints = [(float(flat[i]), float(flat[i + 1])) for i in range(0, len(flat), 2)]
        self.params = AvoidParams(half_width=radius + margin, max_speed=speed)
        self.escape_params = replace(self.params, openness_weight=ESCAPE_OPENNESS)
        self.best_dist = None
        self.progress_t = 0.0
        self.escape_until = 0.0
        self.escapes = 0

        self.cmd_pub = self.create_publisher(Twist, '/sky_scan/cmd_vel', 10)
        self.enable_pub = self.create_publisher(Bool, '/sky_scan/enable', 10)
        self.status_pub = self.create_publisher(String, '/sky_scan/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/sky_scan/markers', 10)
        self.path_pub = self.create_publisher(Path, '/sky_scan/path', 10)
        self.create_subscription(Odometry, '/sky_scan/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.on_imu, qos_profile_sensor_data)

        self.state = State.WAIT_SENSORS
        self.state_t0 = None
        self.pose = None            # (x, y, z, yaw)
        self.scan = None
        self.imu_ok = False
        self.ground_z = None
        self.home = None
        self.wp_idx = 0
        self.heading = None
        self.min_clearance = math.inf   # closest lidar return seen while airborne
        self.reached, self.skipped = [], []
        self.flight_t0 = None
        self.last_cmd = None
        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.create_timer(1.0 / CONTROL_HZ, self.step)
        self.create_timer(TELEMETRY_PERIOD, self.telemetry)
        self.get_logger().info(f'SKY-SCAN mission loaded: {len(self.waypoints)} waypoints, '
                               f'altitude {self.alt} m, speed {speed} m/s')

    # ---------------------------------------------------------------- inputs
    def on_odom(self, msg: Odometry):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, p.z, yaw_from_quaternion(q.x, q.y, q.z, q.w))
        if len(self.path.poses) == 0 or self._moved_since_last_path_pose(p):
            ps = PoseStamped()
            ps.header = msg.header
            ps.header.frame_id = 'odom'
            ps.pose = msg.pose.pose
            self.path.poses.append(ps)

    def _moved_since_last_path_pose(self, p) -> bool:
        last = self.path.poses[-1].pose.position
        return math.dist((p.x, p.y, p.z), (last.x, last.y, last.z)) > 0.05

    def on_scan(self, msg: LaserScan):
        self.scan = msg

    def on_imu(self, _msg: Imu):
        self.imu_ok = True

    # ---------------------------------------------------------------- helpers
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, s: State):
        if s != self.state:
            self.get_logger().info(f'STATE {self.state.value} -> {s.value}')
        self.state = s
        self.state_t0 = self.now()
        self.best_dist = None       # new leg -> reset stuck detector

    def elapsed(self) -> float:
        return self.now() - (self.state_t0 or self.now())

    def points(self):
        s = self.scan
        if s is None or self.pose is None:
            return []
        return scan_to_points(s.ranges, s.angle_min, s.angle_increment,
                              s.range_min, s.range_max, self.pose[3])

    def send(self, vx_w=0.0, vy_w=0.0, vz=0.0, yaw_rate=0.0):
        bx, by = world_to_heading_frame(vx_w, vy_w, self.pose[3])
        t = Twist()
        t.linear.x, t.linear.y, t.linear.z = bx, by, clamp(vz, -0.6, 0.6)
        t.angular.z = clamp(yaw_rate, -MAX_YAW_RATE, MAX_YAW_RATE)
        self.cmd_pub.publish(t)
        self.last_cmd = (vx_w, vy_w, vz)

    def arm(self, on: bool):
        self.enable_pub.publish(Bool(data=on))

    def alt_hold(self) -> float:
        return ALT_GAIN * (self.alt - self.pose[2])

    def yaw_to(self, heading) -> float:
        return YAW_GAIN * wrap_angle(heading - self.pose[3])

    # ---------------------------------------------------------------- control loop
    def step(self):
        if self.state == State.WAIT_SENSORS:
            if self.pose is not None and self.scan is not None and self.imu_ok:
                self.ground_z = self.pose[2]
                self.home = (self.pose[0], self.pose[1])
                self.get_logger().info(f'Sensors OK (odom, lidar, imu). Home '
                                       f'({self.home[0]:.2f}, {self.home[1]:.2f}), '
                                       f'ground z {self.ground_z:.3f}')
                self.set_state(State.ARM)
            return

        if self.state == State.ARM:
            self.arm(True)
            self.send()
            if self.elapsed() > 1.0:
                self.flight_t0 = self.now()
                self.get_logger().info(f'TAKEOFF to {self.alt} m')
                self.set_state(State.TAKEOFF)
            return

        if self.state == State.TAKEOFF:
            self.send(vz=TAKEOFF_SPEED if self.pose[2] < self.alt - 0.3 else self.alt_hold())
            if abs(self.pose[2] - self.alt) < 0.1:
                self.get_logger().info(f'Reached cruise altitude {self.pose[2]:.2f} m')
                self.set_state(State.NAVIGATE)
            return

        if self.state in (State.NAVIGATE, State.RETURN_HOME):
            self.navigate()
            return

        if self.state == State.HOLD:
            self.send(vz=self.alt_hold())
            if self.elapsed() >= self.hold_time:
                self.set_state(State.NAVIGATE)
            return

        if self.state == State.LAND:
            self.land()
            return

        if self.state == State.LANDED:
            self.send()
            self.arm(False)

    def target(self):
        if self.state == State.RETURN_HOME:
            return self.home
        return self.waypoints[self.wp_idx]

    def navigate(self):
        tx, ty = self.target()
        x, y, z, _ = self.pose
        goal = (tx - x, ty - y)
        dist = math.hypot(*goal)
        pts = self.points()
        near_d, _ = nearest(pts)
        self.min_clearance = min(self.min_clearance, near_d)

        if dist < self.wp_tol:
            self.on_target_reached()
            return
        if self.elapsed() > self.wp_timeout and self.state == State.NAVIGATE:
            self.get_logger().warn(f'WP{self.wp_idx + 1} timed out -> skipping')
            self.skipped.append(self.wp_idx + 1)
            self.advance_waypoint()
            return

        now = self.now()
        if self.best_dist is None or dist < self.best_dist - STUCK_PROGRESS:
            self.best_dist, self.progress_t = dist, now
        elif now - self.progress_t > STUCK_TIME and now >= self.escape_until:
            self.escape_until, self.progress_t = now + ESCAPE_TIME, now
            self.escapes += 1
            self.get_logger().warn(f'No progress for {STUCK_TIME:.0f} s -> ESCAPE mode '
                                   f'(favour open space for {ESCAPE_TIME:.0f} s)')
        params = self.escape_params if now < self.escape_until else self.params

        cmd = avoid_command(pts, goal, self.heading, params)
        self.heading = cmd.heading
        speed = math.hypot(cmd.vx, cmd.vy)
        face = cmd.heading if speed > FACE_TRAVEL_MIN_SPEED else math.atan2(goal[1], goal[0])
        # Fly "forward": slow sideways motion while the nose is still turning.
        align = max(0.35, math.cos(wrap_angle(face - self.pose[3])))
        self.send(cmd.vx * align, cmd.vy * align, self.alt_hold(), self.yaw_to(face))
        if cmd.blocked:
            self.get_logger().warn('All headings blocked -> backing away', throttle_duration_sec=2.0)

    def on_target_reached(self):
        if self.state == State.RETURN_HOME:
            self.get_logger().info('Over home pad -> LAND')
            self.set_state(State.LAND)
            return
        n = self.wp_idx + 1
        x, y, z, _ = self.pose
        self.get_logger().info(f'WAYPOINT {n}/{len(self.waypoints)} reached at '
                               f'({x:.2f}, {y:.2f}, {z:.2f})')
        self.reached.append(n)
        self.advance_waypoint()

    def advance_waypoint(self):
        self.wp_idx += 1
        self.heading = None
        if self.wp_idx >= len(self.waypoints):
            self.get_logger().info('Exploration tour complete -> RETURN_HOME')
            self.wp_idx = len(self.waypoints) - 1
            self.set_state(State.RETURN_HOME)
        else:
            self.set_state(State.HOLD)

    def land(self):
        x, y, z, _ = self.pose
        hx, hy = self.home
        height = z - self.ground_z
        vz = -LAND_SPEED_SLOW if height < LAND_SLOW_HEIGHT else -LAND_SPEED_FAST
        # keep centred over the pad while descending
        self.send(0.8 * (hx - x), 0.8 * (hy - y), vz)
        if height < TOUCHDOWN_HEIGHT:
            self.arm(False)
            self.send()
            flight = self.now() - self.flight_t0
            off = math.hypot(x - hx, y - hy)
            self.get_logger().info(
                f'MISSION_COMPLETE landed=true flight_time={flight:.1f}s '
                f'waypoints_reached={len(self.reached)}/{len(self.waypoints)} '
                f'skipped={self.skipped} escapes={self.escapes} min_clearance={self.min_clearance:.2f}m '
                f'pad_offset={off:.2f}m')
            self.set_state(State.LANDED)

    # ---------------------------------------------------------------- outputs
    def telemetry(self):
        if self.pose is None:
            self.status_pub.publish(String(data=f'state={self.state.value} waiting for odom'))
            return
        x, y, z, yaw = self.pose
        near_d, _ = nearest(self.points())
        tgt = ''
        if self.state in (State.NAVIGATE, State.HOLD, State.RETURN_HOME):
            tx, ty = self.target()
            label = 'HOME' if self.state == State.RETURN_HOME else f'WP{self.wp_idx + 1}'
            tgt = f' target={label}({tx:.1f},{ty:.1f}) dist={math.hypot(tx - x, ty - y):.2f}m'
        msg = (f'state={self.state.value} pos=({x:.2f},{y:.2f},{z:.2f}) '
               f'yaw={math.degrees(yaw):.0f}deg nearest_obstacle={near_d:.2f}m{tgt}')
        self.status_pub.publish(String(data=msg))
        if self.state not in (State.LANDED,):
            self.get_logger().info(msg)
        self.publish_markers()
        self.path.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(self.path)

    def publish_markers(self):
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for i, (wx, wy) in enumerate(self.waypoints):
            done = (i + 1) in self.reached
            active = (i == self.wp_idx and self.state in (State.NAVIGATE, State.HOLD))
            color = (0.1, 0.9, 0.2) if done else (1.0, 0.8, 0.0) if active else (0.9, 0.2, 0.2)
            arr.markers.append(self._marker(i, Marker.SPHERE, (wx, wy, self.alt), 0.3, color, stamp))
            arr.markers.append(self._marker(100 + i, Marker.TEXT_VIEW_FACING,
                                            (wx, wy, self.alt + 0.4), 0.3, (1, 1, 1), stamp,
                                            text=f'WP{i + 1}'))
        if self.pose is not None and self.heading is not None:
            x, y, z, _ = self.pose
            arrow = self._marker(200, Marker.ARROW, None, 0.0, (0.0, 0.8, 1.0), stamp)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.06, 0.12, 0.12
            arrow.points = [PointMsg(x=x, y=y, z=z),
                            PointMsg(x=x + math.cos(self.heading), y=y + math.sin(self.heading), z=z)]
            arr.markers.append(arrow)
        self.marker_pub.publish(arr)

    @staticmethod
    def _marker(mid, mtype, pos, size, rgb, stamp, text=''):
        m = Marker()
        m.header.frame_id = 'odom'
        m.header.stamp = stamp
        m.ns = 'sky_scan'
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        if pos is not None:
            m.pose.position.x, m.pose.position.y, m.pose.position.z = pos
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = size
        m.color = ColorRGBA(r=float(rgb[0]), g=float(rgb[1]), b=float(rgb[2]), a=0.9)
        m.text = text
        return m


def main():
    rclpy.init()
    node = Mission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
