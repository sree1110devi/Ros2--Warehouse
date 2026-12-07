"""Multi-bay & multi-rack Warehouse Management System (WMS) mission controller."""
import json
import math
from threading import Lock
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CollisionMonitorState
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float64, String
import tf2_ros

HIGH_LIFT = 0.60
INSERT_LIFT = 0.48
TRAVEL_LIFT = 0.20
FORK_TIP = 1.2025

FLOOR_PICK_S = -0.90
RACK_PICK_S = -0.98
RACK_FRONT_S = -0.535
RACK_CLEAR_S = RACK_FRONT_S - FORK_TIP - 0.08  # -1.8175

HOME_POSE = (-1.50, -1.04, -math.pi / 2)

# All manageable warehouse locations (floor bays and lowest rack slots at 0.44m)
LOCATIONS = {
    'A': {
        'label': 'Receiving A (Floor)',
        'short': 'Recv A',
        'kind': 'floor',
        'center': (1.47, 0.50),
        'z': 0.0,
        'yaw': math.pi / 2,
        'staging': (1.47, -1.14, math.pi / 2),
        'staging_s': -1.64,
    },
    'B': {
        'label': 'Staging B (Floor)',
        'short': 'Stage B',
        'kind': 'floor',
        'center': (-2.55, 0.50),
        'z': 0.0,
        'yaw': math.pi / 2,
        'staging': (-2.55, -1.14, math.pi / 2),
        'staging_s': -1.64,
    },
    'N2E': {
        'label': 'Rack North 2 · East',
        'short': 'North 2E',
        'kind': 'rack',
        'center': (2.665, 3.36),
        'z': 0.44,
        'yaw': math.pi / 2,
        'staging': (2.665, 1.35, math.pi / 2),
        'staging_s': -2.01,
    },
    'S2W': {
        'label': 'Rack South 2 · West',
        'short': 'South 2W',
        'kind': 'rack',
        'center': (1.115, -3.36),
        'z': 0.44,
        'yaw': -math.pi / 2,
        'staging': (1.115, -1.35, -math.pi / 2),
        'staging_s': -2.01,
    },
    'S2E': {
        'label': 'Rack South 2 · East',
        'short': 'South 2E',
        'kind': 'rack',
        'center': (2.665, -3.36),
        'z': 0.44,
        'yaw': -math.pi / 2,
        'staging': (2.665, -1.35, -math.pi / 2),
        'staging_s': -2.01,
    },
}

PHASES = (
    ('nav_pickup', 'Nav2 transit to source staging'),
    ('dock_pickup', 'Align and insert forks at source'),
    ('lift_pickup', 'Lift and verify load support'),
    ('withdraw_pickup', 'Withdraw clear of source bay'),
    ('nav_drop', 'Nav2 transit to destination staging'),
    ('approach_drop', 'Align and approach destination'),
    ('place_load', 'Set load down and verify support'),
    ('withdraw_drop', 'Withdraw forks clear of destination'),
    ('nav_home', 'Nav2 return to Home/Park'),
)


def position(msg):
    p = msg.pose.pose.position
    return p.x, p.y, p.z


def yaw(msg):
    q = msg.pose.pose.orientation
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def wheel_ground_gaps(msg):
    """Estimated tire-bottom heights from the measured base pose and SDF wheel offsets."""
    pose = msg.pose.pose
    q = pose.orientation
    r31 = 2 * (q.x * q.z - q.w * q.y)
    r32 = 2 * (q.y * q.z + q.w * q.x)
    r33 = 1 - 2 * (q.x * q.x + q.y * q.y)
    return [pose.position.z + r31 * x + r32 * y + r33 * .14 - .14
            for x, y in ((.235, .324), (.235, -.324), (-.45, .324), (-.45, -.324))]


class Mission(Node):
    def __init__(self):
        super().__init__('stacker_dispatch')
        self.lock = Lock()
        self.task = None
        self.pending = False
        self.events = []
        self.ready = False
        self.data = {}
        self.received = {}
        self.source_id = None
        self.dest_id = None
        self.active_cargo = None  # '1' or '2'
        self.sub_step = 0

        self.motor = self.create_publisher(Twist, '/stacker/dock_cmd', 10)
        self.lift = self.create_publisher(Float64, '/stacker/lift_cmd', 10)
        self.floor_scan_pub = self.create_publisher(LaserScan, '/stacker/floor_pallets_scan', qos_profile_sensor_data)
        self._scan_div = 0
        self.aruco_targets = {}
        self.s_offset = 0.0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')
        self.lifecycle_future = None
        self.lifecycle_checked = 0.0

        self.goal = self.goal_future = self.result = None
        self.settled = None
        self.deadline = None
        self.sim_deadline = None

        topics = [
            ('wheel', Odometry, '/stacker/odom'),
            ('robot', Odometry, '/stacker/sim_pose'),
            ('pallet_1', Odometry, '/pallet_1/sim_pose'),
            ('pallet_2', Odometry, '/pallet_2/sim_pose'),
            ('carton_1', Odometry, '/box_1/sim_pose'),
            ('carton_2', Odometry, '/box_2/sim_pose'),
            ('joint', JointState, '/stacker/joints'),
            ('scan', LaserScan, '/stacker/scan'),
            ('guard', CollisionMonitorState, '/stacker/collision_state'),
            ('amcl', PoseWithCovarianceStamped, '/amcl_pose'),
        ]
        for key, message, topic in topics:
            self.create_subscription(
                message, topic, lambda msg, key=key: self.receive(key, msg),
                qos_profile_sensor_data if key == 'scan' else 10,
            )
        self.create_subscription(String, '/stacker/aruco_targets', self.on_aruco, 10)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_aruco(self, msg):
        try:
            self.aruco_targets = json.loads(msg.data)
        except Exception:
            pass

    def robot_map_pose(self):
        """Return (x, y, yaw) from AMCL+odom TF (map -> base_link)."""
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            heading = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            return t.x, t.y, heading
        except Exception:
            if 'robot' in self.data:
                return (*position(self.data['robot'])[:2], yaw(self.data['robot']))
            return None

    def receive(self, key, message):
        self.data[key] = message
        self.received[key] = time.monotonic()

    def fresh(self):
        now = time.monotonic()
        return all(
            now - self.received.get(key, 0) < 3.0
            for key in ('wheel', 'robot', 'pallet_1', 'pallet_2', 'joint', 'scan')
        )

    def inventory(self):
        """Return {loc_id: {'state': 'Occupied'|'Empty'|'Unknown', 'cargo': '1'|'2'|None}}."""
        if not self.fresh():
            return {k: {'state': 'Unknown', 'cargo': None, **v} for k, v in LOCATIONS.items()}
        p1 = position(self.data['pallet_1'])
        p2 = position(self.data['pallet_2'])
        out = {}
        for loc_id, spec in LOCATIONS.items():
            cx, cy = spec['center']
            cz = spec['z']
            cargo = None
            if math.dist(p1[:2], (cx, cy)) < 0.28 and abs(p1[2] - cz) < 0.08:
                cargo = '1'
            elif math.dist(p2[:2], (cx, cy)) < 0.28 and abs(p2[2] - cz) < 0.08:
                cargo = '2'
            out[loc_id] = {
                'state': 'Occupied' if cargo else 'Empty',
                'cargo': cargo,
                'label': spec['label'],
                'short': spec['short'],
                'kind': spec['kind'],
                'center': spec['center'],
                'z': spec['z'],
            }
        return out

    def submit(self, source, destination):
        with self.lock:
            if source not in LOCATIONS or destination not in LOCATIONS:
                return 422, 'Select valid source and destination locations.'
            if source == destination:
                return 422, 'Source and destination must be different.'
            if self.task is not None and self.task['status'] in ('Queued', 'Running'):
                return 409, 'A mission is already running.'
            if not self.ready or not self.fresh():
                return 503, 'The simulation or Nav2 is still starting.'

            inv = self.inventory()
            if inv[source]['state'] != 'Occupied':
                return 409, f'{LOCATIONS[source]["label"]} has no pallet.'
            if inv[destination]['state'] != 'Empty':
                return 409, f'{LOCATIONS[destination]["label"]} is already occupied.'

            self.source_id = source
            self.dest_id = destination
            self.active_cargo = inv[source]['cargo']
            self.task = {
                'id': (self.task['id'] + 1) if self.task else 1,
                'status': 'Queued',
                'phase': None,
                'source': source,
                'destination': destination,
                'cargo': self.active_cargo,
                'detail': f'Mission {source} → {destination} (Pallet {self.active_cargo}) queued.',
            }
            self.pending = True
            return 202, self.task['detail']

    def snapshot(self):
        with self.lock:
            robot = (*position(self.data['robot'])[:2], yaw(self.data['robot'])) if 'robot' in self.data else None
            wheel_gaps = wheel_ground_gaps(self.data['robot']) if 'robot' in self.data else None
            pallets = {
                '1': position(self.data['pallet_1']) if 'pallet_1' in self.data else None,
                '2': position(self.data['pallet_2']) if 'pallet_2' in self.data else None,
            }
            cartons = {
                '1': position(self.data['carton_1']) if 'carton_1' in self.data else None,
                '2': position(self.data['carton_2']) if 'carton_2' in self.data else None,
            }
            inv = self.inventory()
            return {
                'online': self.ready and self.fresh(),
                'inventory': inv,
                'bays': {k: v['state'] for k, v in inv.items()},
                'task': self.task.copy() if self.task else None,
                'phases': [{'id': k, 'label': lbl} for k, lbl in PHASES],
                'events': list(self.events[-20:]),
                'robot': robot,
                'amcl_pose': position(self.data['amcl']) if 'amcl' in self.data else None,
                'aruco': self.aruco_targets,
                'wheel_ground_gaps': wheel_gaps,
                'pallets': pallets,
                'cartons': cartons,
                'lift': self.lift_position() if 'joint' in self.data else 0.0,
            }

    def lift_position(self):
        if 'joint' not in self.data:
            return 0.0
        joint = self.data['joint']
        positions = dict(zip(joint.name, joint.position))
        for key in ('lift_joint', 'compact_stacker::lift_joint'):
            if key in positions:
                return positions[key]
        return 0.0

    def stamp(self):
        return seconds(self.data['robot'].header.stamp)

    def active_pallet_pos(self):
        return position(self.data[f'pallet_{self.active_cargo}'])

    def active_carton_pos(self):
        return position(self.data[f'carton_{self.active_cargo}'])

    def set_phase(self, phase, detail, timeout_s=60):
        self.task['phase'] = phase
        self.task['detail'] = detail
        self.events.append({'time': time.strftime('%H:%M:%S'), 'text': detail})
        self.sim_deadline = self.stamp() + timeout_s
        self.deadline = time.monotonic() + 4 * timeout_s
        self.settled = None
        self.sub_step = 0
        self.s_offset = 0.0
        print(f'[{phase}] {detail}', flush=True)

    def finish(self, status, detail):
        if status == 'Failed' and self.goal is not None:
            try:
                self.goal.cancel_goal_async()
            except Exception as exc:
                self.get_logger().warning(f'Could not cancel Nav2 goal: {exc}')
        self.motor.publish(Twist())
        self.task['status'] = status
        self.task['detail'] = detail
        self.events.append({'time': time.strftime('%H:%M:%S'), 'text': detail})
        print(f'[{status}] {detail}', flush=True)

    def hold(self, duration_s):
        self.motor.publish(Twist())
        if self.settled is None:
            self.settled = self.stamp()
        if self.stamp() - self.settled >= duration_s:
            self.settled = None
            return True
        return False

    def front_lidar_range(self):
        """Median range of the central 5 LiDAR beams straight ahead."""
        scan = self.data.get('scan')
        if scan is None or not scan.ranges:
            return None
        mid = len(scan.ranges) // 2
        vals = [r for r in scan.ranges[mid - 2:mid + 3] if scan.range_min < r < scan.range_max]
        return sorted(vals)[len(vals) // 2] if vals else None

    def drive_along_bay(self, loc_id, target_s, speed, use_aruco=False):
        """Closed-loop aisle drive using AMCL+odom TF, LiDAR rack-beam anchor, and ArUco."""
        spec = LOCATIONS[loc_id]
        cx, cy = spec['center']
        ayaw = spec['yaw']
        ux, uy = math.cos(ayaw), math.sin(ayaw)

        rx, ry, heading = self.robot_map_pose()

        s_amcl = (rx - cx) * ux + (ry - cy) * uy
        lateral = -(rx - cx) * uy + (ry - cy) * ux
        herr = math.atan2(math.sin(heading - ayaw), math.cos(heading - ayaw))

        # Anchor longitudinal s against physical sensors when aligned with the bay
        if abs(herr) < 0.08:
            if spec['kind'] == 'rack':
                fr = self.front_lidar_range()
                if fr is not None and 0.14 < fr < 1.55:
                    s_lidar = -0.875 - fr
                    self.s_offset = max(-1.20, min(1.20, s_lidar - s_amcl))
            elif use_aruco and self.active_cargo in self.aruco_targets:
                det = self.aruco_targets[self.active_cargo]
                if time.monotonic() - det.get('stamp', 0) < 0.6 and 0.65 < det.get('dist_m', 0) < 1.50:
                    s_aruco = -(det['dist_m'] + 0.628)
                    self.s_offset = max(-1.20, min(1.20, s_aruco - s_amcl))

        s = s_amcl + self.s_offset

        # Use live camera ArUco lateral offset when approaching floor pallet
        if use_aruco and self.active_cargo in self.aruco_targets:
            det = self.aruco_targets[self.active_cargo]
            if time.monotonic() - det.get('stamp', 0) < 0.6 and det.get('dist_m', 0) > 0.60:
                cam_lat = max(-0.18, min(0.18, -det['lateral_m']))
                lateral = cam_lat

        if abs(herr) > 0.08:
            cmd = Twist()
            cmd.angular.z = max(-0.45, min(0.45, -1.8 * herr))
            self.motor.publish(cmd)
            return False

        remaining = target_s - s
        if abs(remaining) <= 0.015:
            return self.hold(0.65)

        cmd = Twist()
        cmd.linear.x = math.copysign(min(speed, max(0.028, abs(remaining) * 0.85)), remaining)
        sign = 1.0 if remaining > 0 else -1.0
        correction = -1.5 * lateral * sign - 1.2 * herr
        cmd.angular.z = max(-0.18, min(0.18, correction))
        self.motor.publish(cmd)
        return False

    def turn_to_heading(self, target_yaw):
        _, _, current = self.robot_map_pose()
        error = math.atan2(math.sin(target_yaw - current), math.cos(target_yaw - current))
        if abs(error) <= 0.04:
            return self.hold(0.45)
        cmd = Twist()
        cmd.angular.z = max(-0.42, min(0.42, 1.8 * error))
        self.motor.publish(cmd)
        return False

    def send_nav_goal(self, x, y, yaw_rad):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw_rad / 2)
        goal.pose.pose.orientation.w = math.cos(yaw_rad / 2)
        self.goal_future = self.navigator.send_goal_async(goal)
        self.goal = None
        self.result = None

    def check_navigation(self):
        if self.goal is None:
            if not self.goal_future.done():
                return False
            self.goal = self.goal_future.result()
            if not self.goal or not self.goal.accepted:
                raise RuntimeError('Nav2 rejected the goal.')
            self.result = self.goal.get_result_async()
            return False
        if self.result.done():
            status = self.result.result().status
            if status != GoalStatus.STATUS_SUCCEEDED:
                raise RuntimeError(f'Nav2 goal failed with status {status}.')
            return True
        return False

    def check_carton(self, phase_name):
        p = self.active_pallet_pos()
        c = self.active_carton_pos()
        if math.dist(c[:2], p[:2]) > 0.07 or abs(c[2] - p[2] - 0.14) > 0.03:
            raise RuntimeError(f'{phase_name}: carton {self.active_cargo} lost pallet support.')

    def publish_floor_pallet_scan(self):
        """Publish virtual LaserScan of stationary floor pallets below the 1.06 m LiDAR plane."""
        scan = self.data.get('scan')
        if scan is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            t = tf.transform.translation
            q = tf.transform.rotation
            rx, ry = t.x, t.y
            ryaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        except Exception:
            return
        boxes = []
        active_phase = self.task.get('phase') if (self.task and self.task.get('status') == 'Running') else None
        carried_phases = ('nav_pickup', 'dock_pickup', 'lift_pickup', 'withdraw_pickup', 'nav_drop', 'approach_drop', 'place_load')
        for pid in ('1', '2'):
            key = f'pallet_{pid}'
            if key not in self.data:
                continue
            if active_phase in carried_phases and pid == self.active_cargo:
                continue
            px, py, pz = position(self.data[key])
            if pz < 0.22:
                # Pallet is 0.60m (X) x 0.80m (Y) when oriented along N/S, plus 4 cm safety margin
                boxes.append((px - 0.34, px + 0.34, py - 0.44, py + 0.44))

        n_rays = 360
        angle_min = -math.pi
        angle_inc = 2.0 * math.pi / n_rays
        ranges = [15.0] * n_rays
        if boxes:
            for i in range(n_rays):
                world_ang = ryaw + angle_min + i * angle_inc
                dx = math.cos(world_ang)
                dy = math.sin(world_ang)
                best = 15.0
                for xmin, xmax, ymin, ymax in boxes:
                    tmin, tmax = 0.0, best
                    for o, d, bmin, bmax in ((rx, dx, xmin, xmax), (ry, dy, ymin, ymax)):
                        if abs(d) < 1e-9:
                            if o < bmin or o > bmax:
                                tmin = tmax + 1.0
                                break
                        else:
                            t1, t2 = (bmin - o) / d, (bmax - o) / d
                            if t1 > t2:
                                t1, t2 = t2, t1
                            tmin = max(tmin, t1)
                            tmax = min(tmax, t2)
                    if tmin <= tmax and 0.15 < tmin < best:
                        best = tmin
                ranges[i] = best

        msg = LaserScan()
        msg.header.stamp = tf.header.stamp
        msg.header.frame_id = 'base_link'
        msg.angle_min = angle_min
        msg.angle_max = angle_min + (n_rays - 1) * angle_inc
        msg.angle_increment = angle_inc
        msg.range_min = 0.12
        msg.range_max = 16.0
        msg.ranges = ranges
        self.floor_scan_pub.publish(msg)

    def tick(self):
        with self.lock:
            self._scan_div = (self._scan_div + 1) % 4
            if self._scan_div == 0:
                self.publish_floor_pallet_scan()
            now = time.monotonic()
            if not self.ready:
                if (self.fresh() and self.navigator.server_is_ready()
                        and self.lifecycle.service_is_ready()):
                    if self.lifecycle_future is None and now - self.lifecycle_checked > 1.0:
                        self.lifecycle_checked = now
                        self.lifecycle_future = self.lifecycle.call_async(GetState.Request())
                    elif self.lifecycle_future and self.lifecycle_future.done():
                        if self.lifecycle_future.result().current_state.label == 'active':
                            self.ready = True
                            self.events.append({'time': time.strftime('%H:%M:%S'),
                                                'text': 'Multi-bay WMS & Nav2 active. Ready for dispatch.'})
                            print('Multi-bay WMS & Nav2 active.', flush=True)
                        self.lifecycle_future = None
                return

            if self.pending:
                self.pending = False
                self.task['status'] = 'Running'
                src = LOCATIONS[self.source_id]
                self.send_nav_goal(*src['staging'])
                self.set_phase('nav_pickup', f'Nav2 transit to {src["short"]} staging.', 95)
                return

            if self.task and self.task['status'] == 'Running':
                try:
                    self.advance()
                except Exception as exc:
                    self.finish('Failed', str(exc))
            elif self.task and self.task['status'] in ('Failed', 'Completed'):
                self.motor.publish(Twist())

    def advance(self):
        phase = self.task['phase']
        if not self.fresh():
            raise RuntimeError('Sensors or pose feedback became stale. Mission halted.')
        if self.stamp() > self.sim_deadline:
            raise RuntimeError(f'Simulation time limit reached during {phase}. Mission halted.')
        if time.monotonic() > self.deadline:
            raise RuntimeError(f'Wall-clock watchdog reached during {phase}. Mission halted.')

        src = LOCATIONS[self.source_id]
        dst = LOCATIONS[self.dest_id]

        if phase == 'nav_pickup':
            if self.check_navigation():
                if src['kind'] == 'rack':
                    self.lift.publish(Float64(data=INSERT_LIFT))
                self.set_phase('dock_pickup', f'Aligning and inserting forks at {src["short"]}.', 60)

        elif phase == 'dock_pickup':
            if src['kind'] == 'rack' and self.sub_step == 0:
                self.lift.publish(Float64(data=INSERT_LIFT))
                if self.lift_position() >= INSERT_LIFT - 0.03 and self.hold(0.5):
                    self.sub_step = 1
                return
            pick_s = FLOOR_PICK_S if src['kind'] == 'floor' else RACK_PICK_S
            if self.drive_along_bay(self.source_id, pick_s, speed=0.11, use_aruco=(src['kind'] == 'floor')):
                target_lift = HIGH_LIFT if src['kind'] == 'rack' else TRAVEL_LIFT
                self.lift.publish(Float64(data=target_lift))
                self.set_phase('lift_pickup', f'Lifting Pallet {self.active_cargo} from {src["short"]}.', 25)

        elif phase == 'lift_pickup':
            if self.hold(2.2):
                pallet = self.active_pallet_pos()
                min_z = src['z'] + 0.04
                if pallet[2] < min_z:
                    raise RuntimeError(f'Pallet {self.active_cargo} did not lift clear of {src["short"]}.')
                self.check_carton('lift_pickup')
                self.set_phase('withdraw_pickup', f'Withdrawing Pallet {self.active_cargo} from {src["short"]}.', 60)

        elif phase == 'withdraw_pickup':
            if src['kind'] == 'rack' and self.sub_step == 0:
                self.lift.publish(Float64(data=HIGH_LIFT))
                if self.drive_along_bay(self.source_id, RACK_CLEAR_S, speed=0.14):
                    self.sub_step = 1
            elif (src['kind'] == 'floor' and self.sub_step == 0) or self.sub_step == 1:
                self.lift.publish(Float64(data=TRAVEL_LIFT))
                if self.drive_along_bay(self.source_id, src['staging_s'], speed=0.16):
                    self.sub_step = 2
            else:
                rx, ry, _ = self.robot_map_pose()
                tx, ty, _ = dst['staging']
                if self.turn_to_heading(math.atan2(ty - ry, tx - rx)):
                    self.send_nav_goal(*dst['staging'])
                    self.set_phase('nav_drop', f'Nav2 carrying Pallet {self.active_cargo} to {dst["short"]}.', 95)

        elif phase == 'nav_drop':
            self.check_carton('nav_drop')
            if self.check_navigation():
                if dst['kind'] == 'rack':
                    self.lift.publish(Float64(data=HIGH_LIFT))
                self.set_phase('approach_drop', f'Aligning and approaching {dst["short"]}.', 60)

        elif phase == 'approach_drop':
            self.check_carton('approach_drop')
            if dst['kind'] == 'rack' and self.sub_step == 0:
                self.lift.publish(Float64(data=HIGH_LIFT))
                if self.lift_position() >= HIGH_LIFT - 0.06 and self.hold(0.5):
                    self.sub_step = 1
                return
            drop_s = FLOOR_PICK_S if dst['kind'] == 'floor' else RACK_PICK_S
            if self.drive_along_bay(self.dest_id, drop_s, speed=0.18):
                drop_lift = INSERT_LIFT if dst['kind'] == 'rack' else 0.0
                self.lift.publish(Float64(data=drop_lift))
                self.set_phase('place_load', f'Placing Pallet {self.active_cargo} into {dst["short"]}.', 35)

        elif phase == 'place_load':
            if dst['kind'] == 'floor':
                if self.hold(2.4):
                    pallet = self.active_pallet_pos()
                    if pallet[2] > 0.03:
                        raise RuntimeError('Pallet did not settle on floor.')
                    self.check_carton('place_load')
                    self.set_phase('withdraw_drop', f'Withdrawing forks clear of {dst["short"]}.', 45)
            else:
                if self.sub_step == 0:
                    if self.hold(2.0):
                        self.check_carton('place_load')
                        self.sub_step = 1
                elif self.sub_step == 1:
                    if self.drive_along_bay(self.dest_id, RACK_PICK_S - 0.20, speed=0.10):
                        self.sub_step = 2
                elif self.sub_step == 2:
                    if self.hold(2.0):
                        pallet = self.active_pallet_pos()
                        if abs(pallet[2] - dst['z']) > 0.025:
                            raise RuntimeError(f'Pallet {self.active_cargo} lost shelf support at {dst["short"]}.')
                        self.check_carton('shelf_hold')
                        self.set_phase('withdraw_drop', f'Withdrawing forks clear of {dst["short"]} before lowering.', 60)

        elif phase == 'withdraw_drop':
            if dst['kind'] == 'rack' and self.sub_step == 0:
                self.lift.publish(Float64(data=INSERT_LIFT))
                if self.drive_along_bay(self.dest_id, RACK_CLEAR_S, speed=0.15):
                    self.sub_step = 1
            elif (dst['kind'] == 'floor' and self.sub_step == 0) or self.sub_step == 1:
                self.lift.publish(Float64(data=0.0))
                clear_s = dst['staging_s'] - (0.25 if dst['kind'] == 'rack' else 0.0)
                if self.drive_along_bay(self.dest_id, clear_s, speed=0.15):
                    self.sub_step = 2
            else:
                exit_yaw = -dst['yaw'] if dst['kind'] == 'rack' else math.pi
                if self.turn_to_heading(exit_yaw):
                    self.send_nav_goal(*HOME_POSE)
                    self.set_phase('nav_home', 'Nav2 return to Home/Park bay.', 95)

        elif phase == 'nav_home':
            if self.check_navigation():
                self.finish(
                    'Completed',
                    f'Pallet {self.active_cargo} moved {self.source_id} → {self.dest_id}. Stacker parked at Home.',
                )
