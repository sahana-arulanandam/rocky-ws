#!/usr/bin/env python3
"""exploration_server - headless mission brain of the autonomous mapping system (runs on the Jetson).

One node owns the whole mission: preflight, initial observation, frontier or
room-by-room exploration, recovery, completion verification, return to start,
operator review, map saving.  All motion is delegated to Nav2.

Threads: the rclpy executor serves subscriptions, services and the action
server; a single mission thread runs the (sequential) mission logic.
"""
import hashlib
import math
import os
import re
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Point, PoseStamped, Twist, TwistStamped
from nav2_msgs.action import BackUp, ComputePathToPose, NavigateToPose, Spin
from nav2_msgs.srv import ClearEntireCostmap, ManageLifecycleNodes, SaveMap
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rcl_interfaces.srv import GetParameters
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from slam_toolbox.srv import Pause, SerializePoseGraph
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from autonomous_mapper.core import rooms as R
from autonomous_mapper.core.frontiers import (analyze, FrontierParams, Grid, path_metrics,
                                              score_frontiers, ScoreParams)
from autonomous_mapper.mission.blacklist import Blacklist
from autonomous_mapper_interfaces.action import ExploreMap
from autonomous_mapper_interfaces.msg import MissionStatus, RoomInfo
from autonomous_mapper_interfaces.srv import ReviewMap, SaveNamedMap

NAME_RE = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_-]{0,63}$')
OUTCOMES = ['FULLY_EXPLORED', 'PARTIALLY_EXPLORED', 'INACCESSIBLE_REGIONS_REMAIN', 'EXPLORATION_FAILED']

DEFAULTS = {
    # general
    'mode': 'global', 'autostart': False, 'planning_rate_hz': 1.0, 'return_to_start': False,
    'initial_spin': True, 'max_mission_duration_s': 0.0, 'shutdown_when_done': True,
    'map_topic': '/map', 'scan_topic': '/scan', 'global_frame': 'map',
    'robot_base_frame': 'base_footprint',
    # robot / sensor
    'robot_radius': 0.30, 'goal_clearance_m': 0.50,
    'leg_max_cells': 8, 'leg_radius_m': 0.8, 'max_legs_near_goal': 3,
    'view_radius_m': 3.5, 'view_max_hits': 1, 'view_min_gain_m2': 1.0, 'safety_margin_m': 0.05, 'preferred_clearance_m': 0.50,
    'narrow_clearance_m': 0.40, 'min_path_clearance_m': 0.32, 'tight_path_defer_s': 30.0, 'sensor_range_max_m': 0.0, 'gain_radius_m': 0.0,
    'v_nominal': 0.3, 'w_nominal': 1.0,
    # frontiers
    'free_threshold': 25, 'occupied_threshold': 65, 'min_frontier_length_m': 0.30,
    'max_frontier_length_m': 2.0, 'min_unknown_region_cells': 12, 'goal_search_radius_m': 1.2,
    'min_gain_m2': 0.50, 'min_inaccessible_area_m2': 1.0, 'min_goal_distance_m': 0.40, 'planner_candidates': 5,
    'preempt_radius_m': 0.8, 'settle_timeout_s': 4.0,
    # scoring
    'w_eff': 0.40, 'w_gain': 0.20, 'w_dist': 0.15, 'w_obs': 0.10, 'w_diff': 0.10, 'w_fail': 0.15,
    'w_keep': 0.10, 't_overhead_s': 3.0,
    # recovery
    'goal_timeout_factor': 3.0, 'goal_timeout_base_s': 25.0, 'no_progress_timeout_s': 25.0,
    'progress_epsilon_m': 0.25, 'max_attempts_per_frontier': 2, 'blacklist_radius_m': 0.6,
    'blacklist_ttl_s': 120.0, 'blacklist_permanent_min_span_s': 120.0, 'max_blacklist_entries': 200, 'max_consecutive_failures': 6, 'stuck_distance_m': 1.5,
    'health_timeout_s': 30.0, 'preflight_timeout_s': 150.0,
    # dynamic obstacles (people, carts, doors): scan points on cells the map knows to be free
    'dynamic_check_radius_m': 1.2, 'dynamic_min_points': 4, 'dynamic_wait_s': 12.0, 'dynamic_persist_s': 3.0,
    'dynamic_max_retries': 2, 'dynamic_max_extension_s': 45.0, 'dynamic_defer_s': 60.0,
    'dynamic_max_deferrals': 3, 'dynamic_memory_s': 10.0,
    # completion
    'max_final_sweeps': 4, 'final_sweep_interval_s': 30.0,
    'progress_window_goals': 6, 'progress_min_m2': 3.0,
    'completion_stable_cycles': 5, 'completion_stable_time_s': 10.0,
    'map_stable_max_changed_cells': 100, 'significant_gain_m2': 1.0, 'full_closure_ratio': 0.95,
    # rooms
    'max_door_width_m': 1.10, 'min_room_area_m2': 4.0, 'room_priority': 'nearest_first',
    'room_stable_cycles': 3, 'room_timeout_s': 600.0, 'room_max_attempts': 3,
    'return_to_doorway': False,
    # saving
    'maps_root': '/root/rocky_final/maps', 'save_pose_graph': True, 'fill_ray_gaps': True,
    'save_retries': 3, 'save_timeout_s': 15.0,
    # visualisation
    'publish_markers': True, 'publish_room_grid': True,
}


class Abort(Exception):
    """Raised inside the mission thread to unwind to the stopping sequence."""

    def __init__(self, outcome, reason):
        super().__init__(reason)
        self.outcome, self.reason = outcome, reason


def yaw_to_quat(yaw):
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def sha256(path):
    h = hashlib.sha256()
    with open(path, 'rb') as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


class ExplorationServer(Node):

    def __init__(self):
        super().__init__('exploration_server', namespace='autonomous_mapper')
        for k, v in DEFAULTS.items():
            self.declare_parameter(k, v)
        self.P = {k: self.get_parameter(k).value for k in DEFAULTS}
        cb = ReentrantCallbackGroup()
        self.cb = cb

        # ---- state shared between executor threads and the mission thread
        self.lock = threading.Lock()
        self.map_msg = None
        self.map_seq = 0
        self.map_changed_cells = 10 ** 9
        self._prev_known = None
        self.scan_time = 0.0
        self.scan_range_max = 0.0
        self.last_scan_raw = None
        self.last_dynamic_seen = -1e9
        self._dyn_seen = {}     # map cell -> last time a scan point hit it while free (see _dynamic_blockers)
        self.state = 'IDLE'
        self.sub_state = ''
        self.last_event = ''
        self.mission_thread = None
        self.stop_req = False
        self.pause_req = False
        self.review_evt = threading.Event()
        self.review_decision = None
        self.saved_evt = threading.Event()
        self.transfer_evt = threading.Event()
        self.result_evt = threading.Event()
        self.mission = {}
        self._reset_mission_data()

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # High-rate inputs (TF, scan, Nav2 action feedback) live on a second, small node with its
        # own single-threaded executor.  rclpy rebuilds the wait set on every wake-up, so keeping
        # these away from the many services of the main node keeps the CPU cost low.
        # Three helpers: sensors (TF/scan/map), the NavigateToPose client (its feedback arrives
        # at ~70 Hz) and all other clients.
        io = rclpy.create_node('exploration_io', namespace='autonomous_mapper')
        nav_node = rclpy.create_node('exploration_nav_client', namespace='autonomous_mapper')
        cl = rclpy.create_node('exploration_clients', namespace='autonomous_mapper')
        self.helper_nodes = [io, nav_node, cl]
        io.create_subscription(OccupancyGrid, self.P['map_topic'], self._on_map, latched)
        # raw subscription: only the arrival time matters (one message is decoded for range_max)
        io.create_subscription(LaserScan, self.P['scan_topic'], self._on_scan,
                               qos_profile_sensor_data, raw=True)
        self.create_subscription(String, 'transfer_confirmed', self._on_transfer, 10,
                                 callback_group=cb)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, io)

        self.status_pub = self.create_publisher(MissionStatus, 'status', latched)
        self.frontier_pub = self.create_publisher(MarkerArray, 'frontiers', 1)
        self.rooms_pub = self.create_publisher(MarkerArray, 'rooms', 1)
        self.goal_pub = self.create_publisher(PoseStamped, 'current_goal', 1)
        self.text_pub = self.create_publisher(Marker, 'status_text', 1)
        self.room_grid_pub = self.create_publisher(OccupancyGrid, 'room_grid', latched)

        self.nav = ActionClient(nav_node, NavigateToPose, '/navigate_to_pose')
        self.planner = ActionClient(cl, ComputePathToPose, '/compute_path_to_pose')
        self.spin_ac = ActionClient(cl, Spin, '/spin')
        self.backup_ac = ActionClient(cl, BackUp, '/backup')
        self.clear_global = cl.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.clear_local = cl.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.lifecycle = cl.create_client(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes')
        self.nav_active = cl.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
        self.slam_pause = cl.create_client(Pause, '/slam_toolbox/pause_new_measurements')
        self.slam_params = cl.create_client(GetParameters, '/slam_toolbox/get_parameters')
        self.slam_serialize = cl.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.map_saver = cl.create_client(SaveMap, '/map_saver/save_map')
        # only used to command a stop when motion is halted: a deactivated Nav2 stops publishing,
        # and a base driver without a command timeout would keep executing the last velocity
        # real robot: it86am85_base subscribes to a plain geometry_msgs/Twist on /cmd_vel
        # (the simulation used TwistStamped); 'stamped_cmd_vel:=true' restores the simulated behaviour
        self.stamped_cmd = bool(self.declare_parameter('stamped_cmd_vel', False).value)
        self.cmd_pub = cl.create_publisher(TwistStamped if self.stamped_cmd else Twist, '/cmd_vel', 10)

        self.create_service(Trigger, 'pause', self._srv_pause, callback_group=cb)
        self.create_service(Trigger, 'resume', self._srv_resume, callback_group=cb)
        self.create_service(Trigger, 'stop', self._srv_stop, callback_group=cb)
        self.create_service(Trigger, 'skip_transfer', self._srv_skip_transfer, callback_group=cb)
        self.create_service(ReviewMap, 'review_map', self._srv_review, callback_group=cb)
        self.create_service(SaveNamedMap, 'save_map', self._srv_save, callback_group=cb)
        self.action_server = ActionServer(
            self, ExploreMap, 'explore', execute_callback=self._execute,
            goal_callback=self._goal_cb, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=cb)

        self.create_timer(1.0, self._publish_status, callback_group=cb)
        self.get_logger().info('exploration_server ready (state IDLE). maps_root=%s' % self.P['maps_root'])
        if self.P['autostart']:
            self._start_mission(self.P['mode'], self.P['return_to_start'], self.P['initial_spin'],
                                self.P['max_mission_duration_s'])

    # ------------------------------------------------------------------ helpers
    def _reset_mission_data(self):
        self.mission = {
            'mode': self.P['mode'] if hasattr(self, 'P') else 'global', 'return_to_start': False,
            'initial_spin': True, 'max_duration': 0.0, 't0': time.monotonic(), 'elapsed': 0.0,
            'explored_area': 0.0, 'closure': 0.0, 'distance': 0.0, 'eligible': 0, 'blacklisted': 0,
            'unreachable': 0, 'sent': 0, 'ok': 0, 'failed': 0, 'goal': None, 'room': -1,
            'outcome': '', 'reason': '', 'return_status': 'NOT_REQUESTED', 'saved_name': '',
            'saved_dir': '', 'transferred': False, 'leftovers': [], 'start_pose': None,
            'dynamic_waits': 0, 'dynamic_retries': {},
        }
        self.rooms_snapshot = []

    def _event(self, text):
        self.last_event = text
        self.get_logger().info(text)

    def _set_state(self, state, sub=''):
        if state != self.state:
            self.get_logger().info('STATE %s -> %s' % (self.state, state))
        self.state, self.sub_state = state, sub
        self._publish_status()

    def _on_map(self, msg):
        data = np.frombuffer(msg.data, dtype=np.int8)
        known = int((data >= 0).sum())
        with self.lock:
            if self._prev_known is not None:
                self.map_changed_cells = abs(known - self._prev_known)
            self._prev_known = known
            self.map_msg = msg
            self.map_seq += 1

    def _on_scan(self, raw):
        self.scan_time = time.monotonic()
        self.last_scan_raw = raw                  # decoded only when a blockage is investigated
        if not self.scan_range_max:
            self.scan_range_max = float(deserialize_message(raw, LaserScan).range_max)

    def _on_transfer(self, msg):
        if msg.data == self.mission['saved_name'] and msg.data:
            self.mission['transferred'] = True
            self.transfer_evt.set()

    def _pose(self):
        """Robot pose (x, y, yaw) in the map frame, or None."""
        try:
            t = self.tf.lookup_transform(self.P['global_frame'], self.P['robot_base_frame'], Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return t.transform.translation.x, t.transform.translation.y, yaw

    def _wait_future(self, fut, timeout):
        t_end = time.monotonic() + timeout
        while not fut.done():
            if time.monotonic() > t_end:
                return False
            time.sleep(0.02)
        return True

    def _call(self, client, req, timeout=5.0):
        """Synchronous service call usable from any thread; returns the response or None."""
        if not client.wait_for_service(timeout_sec=min(timeout, 3.0)):
            return None
        fut = client.call_async(req)
        if not self._wait_future(fut, timeout):
            return None
        return fut.result()

    def _run_action(self, client, goal, timeout, on_feedback=None, watchdog=None):
        """Send an action goal and wait.  `watchdog()` may return a reason string to cancel.

        Returns (outcome, result): outcome is 'ok', 'aborted', 'rejected', 'unavailable',
        'timeout' or the watchdog's reason.
        """
        if not client.wait_for_server(timeout_sec=3.0):
            return 'unavailable', None
        fut = client.send_goal_async(
            goal, feedback_callback=(lambda m: on_feedback(m.feedback)) if on_feedback else None)
        if not self._wait_future(fut, 10.0):
            return 'unavailable', None
        handle = fut.result()
        if not handle.accepted:
            return 'rejected', None
        res_fut = handle.get_result_async()
        t_end = time.monotonic() + timeout
        reason = None
        while not res_fut.done():
            if reason is None:
                if time.monotonic() > t_end:
                    reason = 'timeout'
                elif watchdog is not None:
                    reason = watchdog()
                if reason is not None:
                    handle.cancel_goal_async()
                    t_cancel = time.monotonic() + 8.0
            elif time.monotonic() > t_cancel:
                return reason, None
            time.sleep(0.05)
        if reason is not None:
            return reason, None
        res = res_fut.result()
        return ('ok' if res.status == GoalStatus.STATUS_SUCCEEDED else 'aborted'), res.result

    def _flags(self):
        """Watchdog shared by every motion: operator stop / pause and sensor health."""
        if self.stop_req:
            return 'stop'
        if self.pause_req:
            return 'pause'
        if time.monotonic() - self.scan_time > 3.0:
            return 'health'
        return None

    # ------------------------------------------------------------------ operator services
    def _srv_pause(self, req, res):
        if self.state in ('EXPLORING', 'INITIAL_OBSERVATION', 'VERIFYING_COMPLETION',
                          'RETURNING_TO_START'):
            self.pause_req = True
            res.success, res.message = True, 'pausing'
        else:
            res.success, res.message = False, 'cannot pause in state %s' % self.state
        return res

    def _srv_resume(self, req, res):
        if self.pause_req or self.state == 'PAUSED':
            self.pause_req = False
            res.success, res.message = True, 'resuming'
        else:
            res.success, res.message = False, 'not paused (state %s)' % self.state
        return res

    def _srv_stop(self, req, res):
        if self.state in ('IDLE', 'DONE', 'CANCELLED'):
            res.success, res.message = False, 'no mission running'
        elif self.state in ('AWAITING_REVIEW', 'AWAITING_FILENAME', 'SAVING', 'AWAITING_TRANSFER'):
            res.success, res.message = False, 'exploration already ended (state %s)' % self.state
        else:
            self.stop_req = True
            self.pause_req = False
            res.success, res.message = True, 'stopping; the map will be offered for review'
        return res

    def _srv_skip_transfer(self, req, res):
        if self.state == 'AWAITING_TRANSFER':
            self.transfer_evt.set()
            res.success, res.message = True, 'transfer skipped; map remains on the Jetson only'
        else:
            res.success, res.message = False, 'not waiting for a transfer (state %s)' % self.state
        return res

    def _srv_review(self, req, res):
        if self.state != 'AWAITING_REVIEW':
            res.accepted, res.message = False, 'not awaiting review (state %s)' % self.state
            return res
        if req.decision not in (ReviewMap.Request.APPROVE, ReviewMap.Request.RESUME,
                                ReviewMap.Request.CANCEL):
            res.accepted, res.message = False, 'unknown decision'
            return res
        self.review_decision = req.decision
        self.review_evt.set()
        res.accepted = True
        res.message = {0: 'approved - now provide a map name', 1: 'resuming exploration',
                       2: 'mission cancelled, nothing saved'}[req.decision]
        return res

    def _suggest_name(self, name):
        root = self.P['maps_root']
        base = re.sub(r'_\d{3}$', '', name)
        for i in range(2, 1000):
            cand = '%s_%03d' % (base, i)
            if not os.path.exists(os.path.join(root, cand)):
                return cand
        return ''

    def _srv_save(self, req, res):
        E = SaveNamedMap.Response
        if self.state != 'AWAITING_FILENAME':
            res.success, res.error = False, E.WRONG_STATE
            res.message = 'map must be approved first (state %s)' % self.state
            return res
        name = req.name.strip()
        if not NAME_RE.match(name):
            res.success, res.error = False, E.NAME_INVALID
            res.message = 'invalid name: use letters, digits, "_" and "-" (max 64, no spaces or slashes)'
            return res
        root = self.P['maps_root']
        final = os.path.join(root, name)
        if os.path.exists(final):
            res.success, res.error = False, E.NAME_EXISTS
            res.suggested_name = self._suggest_name(name)
            res.message = 'a map named "%s" already exists; it will not be overwritten' % name
            return res
        partial = os.path.join(root, '.%s.partial' % name)
        self._set_state('SAVING')
        try:
            os.makedirs(root, exist_ok=True)
            os.mkdir(partial)                       # exclusive: fails if another save is running
        except OSError as exc:
            self._set_state('AWAITING_FILENAME')
            res.success, res.error, res.message = False, E.SAVE_FAILED, 'cannot create directory: %s' % exc
            return res
        ok, msg = self._write_map(partial, name, req.save_pose_graph and self.P['save_pose_graph'])
        if not ok:
            self._set_state('AWAITING_FILENAME')
            res.success, res.error = False, E.SAVE_FAILED
            res.message = msg + ' (incomplete files left in %s)' % partial
            return res
        os.rename(partial, final)
        self.mission['saved_name'], self.mission['saved_dir'] = name, final
        res.success, res.error, res.directory = True, E.OK, final
        res.files = sorted(os.listdir(final))
        res.message = 'map saved on the Jetson in %s' % final
        self._event(res.message)
        self.saved_evt.set()
        return res

    @staticmethod
    def _fill_ray_gaps(directory, pgm, yml):
        """Cosmetic clean-up of the saved image: thin unknown streaks between lidar rays (areas seen from
        far away) and tiny unknown specks inside free space become free.  Rough edges of real unknown
        areas and cells next to obstacles are left alone.  The untouched SLAM output is kept as
        map_raw.pgm / map_raw.yaml.  Returns the number of cells changed."""
        import cv2
        img = cv2.imread(pgm, cv2.IMREAD_UNCHANGED)
        if img is None:
            return 0
        unknown = (img > 100) & (img < 250)
        occupied = img <= 100
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        big = cv2.morphologyEx(unknown.astype(np.uint8), cv2.MORPH_OPEN, k) > 0
        n, lab, stats, _ = cv2.connectedComponentsWithStats(big.astype(np.uint8), connectivity=8)
        big_keep = np.isin(lab, [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= 12])
        cand = unknown & ~big_keep
        near_big = cv2.dilate(big_keep.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        near_occ = cv2.dilate(occupied.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
        fill = cand & ~near_big & ~near_occ
        count = int(fill.sum())
        if not count:
            return 0
        raw_pgm, raw_yml = os.path.join(directory, 'map_raw.pgm'), os.path.join(directory, 'map_raw.yaml')
        os.rename(pgm, raw_pgm)
        meta = yaml.safe_load(open(yml))
        meta_raw = dict(meta, image='map_raw.pgm')
        with open(raw_yml, 'w') as fh:
            yaml.safe_dump(meta_raw, fh, sort_keys=False)
        img[fill] = 254
        cv2.imwrite(pgm, img)
        return count

    def _write_map(self, directory, name, pose_graph):
        with self.lock:
            ref = self.map_msg
        req = SaveMap.Request()
        req.map_topic = self.P['map_topic']
        req.map_url = os.path.join(directory, 'map')
        req.image_format, req.map_mode = 'pgm', 'trinary'
        req.free_thresh, req.occupied_thresh = 0.25, 0.65
        pgm, yml = req.map_url + '.pgm', req.map_url + '.yaml'
        ok = False
        for attempt in range(int(self.P['save_retries'])):
            resp = self._call(self.map_saver, req, timeout=self.P['save_timeout_s'])
            if resp is not None and resp.result and os.path.getsize(pgm) > 0 and os.path.getsize(yml) > 0:
                ok = True
                break
            self.get_logger().warn('map save attempt %d failed, retrying' % (attempt + 1))
            time.sleep(1.5)
        if not ok:
            return False, 'the Nav2 map saver did not write the map'
        # verify the image header against the live map
        try:
            with open(pgm, 'rb') as fh:
                tokens = fh.read(64).split()
            w, h = int(tokens[1]), int(tokens[2])
            meta = yaml.safe_load(open(yml))
            if ref is not None and (w, h) != (ref.info.width, ref.info.height):
                return False, 'saved image is %dx%d but the map is %dx%d' % (
                    w, h, ref.info.width, ref.info.height)
            if 'image' not in meta or 'resolution' not in meta:
                return False, 'saved YAML is incomplete'
        except Exception as exc:
            return False, 'saved map could not be verified: %s' % exc
        gap_cells = 0
        if self.P['fill_ray_gaps']:
            gap_cells = self._fill_ray_gaps(directory, pgm, yml)
        if pose_graph:
            sreq = SerializePoseGraph.Request()
            sreq.filename = os.path.join(directory, 'posegraph')
            if self._call(self.slam_serialize, sreq, timeout=15.0) is None:
                self.get_logger().warn('pose graph could not be serialised (map itself is saved)')
        m = self.mission
        files = sorted(f for f in os.listdir(directory) if f != 'metadata.yaml')
        info = {
            'name': name, 'saved_at': time.strftime('%Y-%m-%d %H:%M:%S %z'),
            'mode': m['mode'], 'outcome': m['outcome'], 'outcome_reason': m['reason'],
            'return_to_start': m['return_status'], 'duration_s': round(m['elapsed'], 1),
            'explored_area_m2': round(m['explored_area'], 2),
            'boundary_closure': round(m['closure'], 3),
            'distance_travelled_m': round(m['distance'], 2),
            'goals': {'sent': m['sent'], 'succeeded': m['ok'], 'failed': m['failed']},
            'dynamic_obstacle_waits': m['dynamic_waits'],
            'unexplored_regions': m['leftovers'],
            'rooms': [{'id': r.id, 'state': r.state, 'area_m2': round(r.area, 2),
                       'coverage': round(r.coverage, 3), 'attempts': r.attempts}
                      for r in self.rooms_snapshot],
            'map': {'resolution': meta['resolution'], 'origin': meta.get('origin'),
                    'width': w, 'height': h,
                    'ray_gap_cells_filled': int(gap_cells),
                    'raw_slam_map': 'map_raw.pgm / map_raw.yaml' if gap_cells else 'identical to map.pgm'},
            'files': {f: {'bytes': os.path.getsize(os.path.join(directory, f)),
                          'sha256': sha256(os.path.join(directory, f))} for f in files},
        }
        with open(os.path.join(directory, 'metadata.yaml'), 'w') as fh:
            yaml.safe_dump(info, fh, sort_keys=False)
        return True, 'ok'

    # ------------------------------------------------------------------ action server
    def _goal_cb(self, goal):
        if self.state not in ('IDLE', 'DONE', 'CANCELLED') or (
                self.mission_thread is not None and self.mission_thread.is_alive()):
            self.get_logger().warn('ExploreMap goal rejected: a mission is already active')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, handle):
        g = handle.request
        mode = 'room' if g.mode == ExploreMap.Goal.MODE_ROOM else 'global'
        self._start_mission(mode, g.return_to_start, g.initial_spin, g.max_duration_s)
        while not self.result_evt.is_set() and rclpy.ok():
            if handle.is_cancel_requested:
                self.stop_req = True
            fb = ExploreMap.Feedback()
            fb.status = self._status_msg()
            handle.publish_feedback(fb)
            time.sleep(1.0)
        res = ExploreMap.Result()
        m = self.mission
        res.outcome = OUTCOMES.index(m['outcome']) if m['outcome'] in OUTCOMES else 3
        res.outcome_name, res.reason = m['outcome'], m['reason']
        res.return_status = {'NOT_REQUESTED': 0, 'REACHED': 1, 'FAILED': 2, 'SKIPPED': 3}.get(m['return_status'], 0)
        res.final_status = self._status_msg()
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.succeed()
        return res

    def _start_mission(self, mode, return_to_start, initial_spin, max_duration):
        self._reset_mission_data()
        self.mission.update(mode=mode, return_to_start=bool(return_to_start),
                            initial_spin=bool(initial_spin), max_duration=float(max_duration))
        self.stop_req = self.pause_req = False
        for e in (self.review_evt, self.saved_evt, self.transfer_evt, self.result_evt):
            e.clear()
        self.mission_thread = threading.Thread(target=self._mission_main, daemon=True)
        self.mission_thread.start()

    # ------------------------------------------------------------------ status / visualisation
    def _status_msg(self):
        m = self.mission
        s = MissionStatus()
        s.header.stamp = self.get_clock().now().to_msg()
        s.header.frame_id = self.P['global_frame']
        s.state, s.sub_state, s.mode, s.last_event = self.state, self.sub_state, m['mode'], self.last_event
        if self.state not in ('IDLE', 'AWAITING_REVIEW', 'AWAITING_FILENAME', 'SAVING',
                              'AWAITING_TRANSFER', 'DONE', 'CANCELLED'):
            m['elapsed'] = time.monotonic() - m['t0']
        s.elapsed_s = float(m['elapsed'])
        s.explored_area_m2, s.boundary_closure = float(m['explored_area']), float(m['closure'])
        s.distance_travelled_m = float(m['distance'])
        s.frontiers_eligible, s.frontiers_blacklisted = int(m['eligible']), int(m['blacklisted'])
        s.frontiers_unreachable = int(m['unreachable'])
        s.goals_sent, s.goals_succeeded, s.goals_failed = int(m['sent']), int(m['ok']), int(m['failed'])
        if m['goal'] is not None:
            s.current_goal = self._pose_msg(*m['goal'])
        s.current_room_id = int(m['room'])
        for r in self.rooms_snapshot:
            ri = RoomInfo()
            ri.id, ri.state = int(r.id), r.state
            ri.centroid = Point(x=float(r.centroid[0]), y=float(r.centroid[1]))
            ri.area_m2, ri.coverage = float(r.area), float(r.coverage)
            ri.attempts, ri.open_frontiers = int(r.attempts), int(r.open_frontiers)
            s.rooms.append(ri)
        s.outcome, s.outcome_reason, s.return_status = m['outcome'], m['reason'], m['return_status']
        s.saved_map_name, s.saved_map_directory = m['saved_name'], m['saved_dir']
        s.transferred = bool(m['transferred'])
        return s

    def _publish_status(self):
        try:
            self.status_pub.publish(self._status_msg())
        except Exception:
            return
        pose = self._pose()
        if pose is None or not self.P['publish_markers']:
            return
        mk = Marker()
        mk.header.frame_id = self.P['global_frame']
        mk.ns, mk.id, mk.type, mk.action = 'status', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
        mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = pose[0], pose[1], 1.0
        mk.pose.orientation.w = 1.0
        mk.scale.z = 0.35
        mk.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        m = self.mission
        mk.text = '%s %s\n%.0f m2  goals %d/%d' % (self.state, self.sub_state, m['explored_area'],
                                                  m['ok'], m['sent'])
        self.text_pub.publish(mk)

    def _pose_msg(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = self.P['global_frame']
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = yaw_to_quat(yaw)
        return p

    COLORS = {'eligible': (0.1, 0.9, 0.1), 'selected': (1.0, 0.0, 1.0), 'blacklisted': (1.0, 0.1, 0.1),
              'unreachable': (1.0, 0.55, 0.0), 'small': (0.5, 0.5, 0.5), 'deferred': (0.2, 0.6, 1.0)}

    def _publish_frontiers(self, a, selected=None):
        if not self.P['publish_markers']:
            return
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        cells = Marker()
        cells.header.frame_id = self.P['global_frame']
        cells.ns, cells.id, cells.type = 'frontier_cells', 0, Marker.POINTS
        cells.scale.x = cells.scale.y = a.grid.res
        cells.pose.orientation.w = 1.0
        goals = Marker()
        goals.header.frame_id = self.P['global_frame']
        goals.ns, goals.id, goals.type = 'frontier_goals', 0, Marker.SPHERE_LIST
        goals.scale.x = goals.scale.y = goals.scale.z = 0.18
        goals.pose.orientation.w = 1.0
        for f in a.frontiers:
            st = 'selected' if f is selected else f.status
            c = self.COLORS.get(st, (1.0, 1.0, 1.0))
            col = ColorRGBA(r=c[0], g=c[1], b=c[2], a=0.9)
            step = max(1, len(f.cells) // 40)
            for r, cc in f.cells[::step]:
                x, y = a.grid.c2w(int(r), int(cc))
                cells.points.append(Point(x=x, y=y, z=0.05))
                cells.colors.append(col)
            if f.goal is not None:
                goals.points.append(Point(x=f.goal[0], y=f.goal[1], z=0.1))
                goals.colors.append(col)
        if cells.points:
            arr.markers.append(cells)
        if goals.points:
            arr.markers.append(goals)
        self.frontier_pub.publish(arr)

    ROOM_COLORS = {R.UNEXPLORED: (0.8, 0.8, 0.8), R.EXPLORING: (1.0, 1.0, 0.0),
                   R.PARTIALLY_EXPLORED: (1.0, 0.55, 0.0), R.COMPLETED: (0.1, 0.9, 0.1),
                   R.INACCESSIBLE: (1.0, 0.1, 0.1)}

    def _publish_rooms(self, a, registry):
        self.rooms_snapshot = [r for _, r in sorted(registry.rooms.items())]
        if not self.P['publish_markers']:
            return
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for rid, room in registry.rooms.items():
            mk = Marker()
            mk.header.frame_id = self.P['global_frame']
            mk.ns, mk.id, mk.type = 'room_labels', int(rid), Marker.TEXT_VIEW_FACING
            mk.pose.position.x, mk.pose.position.y, mk.pose.position.z = room.centroid[0], room.centroid[1], 0.6
            mk.pose.orientation.w = 1.0
            mk.scale.z = 0.4
            c = self.ROOM_COLORS[room.state]
            mk.color = ColorRGBA(r=c[0], g=c[1], b=c[2], a=1.0)
            mk.text = 'R%d %s\n%.0f m2' % (rid, room.state, room.area)
            arr.markers.append(mk)
        doors = Marker()
        doors.header.frame_id = self.P['global_frame']
        doors.ns, doors.id, doors.type = 'doorways', 0, Marker.SPHERE_LIST
        doors.scale.x = doors.scale.y = doors.scale.z = 0.25
        doors.pose.orientation.w = 1.0
        doors.color = ColorRGBA(r=0.0, g=0.8, b=1.0, a=0.9)
        for (_, _), (r, c, _) in registry.doors.items():
            x, y = a.grid.c2w(r, c)
            doors.points.append(Point(x=x, y=y, z=0.1))
        if doors.points:
            arr.markers.append(doors)
        self.rooms_pub.publish(arr)
        if self.P['publish_room_grid'] and registry.labels is not None:
            g = OccupancyGrid()
            g.header.frame_id = self.P['global_frame']
            g.info.resolution = a.grid.res
            g.info.width, g.info.height = a.grid.shape[1], a.grid.shape[0]
            g.info.origin.position.x, g.info.origin.position.y = a.grid.ox, a.grid.oy
            g.info.origin.orientation.w = 1.0
            lab = registry.labels
            img = np.where(lab > 0, (lab * 37) % 90 + 5, -1).astype(np.int8)
            g.data = img.flatten().tolist()
            self.room_grid_pub.publish(g)

    # ------------------------------------------------------------------ mission thread
    def _mission_main(self):
        m = self.mission
        m['t0'] = time.monotonic()
        try:
            self._mission_body()
        except Exception as exc:                               # never leave the robot unmanaged
            self.get_logger().error('mission crashed: %r' % exc)
            import traceback
            self.get_logger().error(traceback.format_exc())
            m['outcome'], m['reason'] = 'EXPLORATION_FAILED', 'internal error: %s' % exc
            try:
                self._send_zero_velocity()
            except Exception:
                pass
            self.result_evt.set()
            self._set_state('IDLE')

    def _mission_body(self):
        m = self.mission
        P = self.P
        self.blacklist = Blacklist(P['max_attempts_per_frontier'], P['blacklist_radius_m'],
                                   P['blacklist_ttl_s'], P['max_blacklist_entries'],
                                   min_permanent_span=P['blacklist_permanent_min_span_s'])
        self.registry = R.RoomRegistry(R.RoomParams(P['max_door_width_m'], P['min_room_area_m2']))
        self.active_room = None
        self.breadcrumbs = []
        self.spun_initially = False
        self.last_pose = None
        self.rooms_map_seq = -1

        try:
            self._preflight()
            preflight_ok = True
        except Abort as ab:
            preflight_ok = False
            m['outcome'], m['reason'] = ab.outcome, ab.reason

        while True:
            if preflight_ok:
                try:
                    outcome, reason = self._explore()
                except Abort as ab:
                    outcome, reason = ab.outcome, ab.reason
                m['outcome'], m['reason'] = outcome, reason
                self._event('exploration ended: %s - %s' % (outcome, reason))
                if m['return_to_start'] and outcome != 'EXPLORATION_FAILED' and m['start_pose']:
                    if self.stop_req:
                        m['return_status'] = 'SKIPPED'      # the operator asked to stop now
                        self._event('return to start skipped: the operator stopped the mission')
                    else:
                        self._return_to_start()
            self._set_state('STOPPING')
            self._halt_motion()
            m['goal'] = None
            self._set_state('AWAITING_REVIEW')
            self.result_evt.set()
            self._event('Inspect the map in RViz, then approve, resume or cancel.')
            self.review_evt.wait()
            self.review_evt.clear()
            decision = self.review_decision
            if decision == ReviewMap.Request.RESUME:
                self._event('operator rejected the map: resuming exploration')
                self._resume_motion()
                self.blacklist.clear_temporary()
                self.stop_req = self.pause_req = False
                m['outcome'] = m['reason'] = ''
                m['t0'] = time.monotonic() - m['elapsed']
                self.result_evt.clear()
                if not preflight_ok:
                    try:
                        self._preflight()
                        preflight_ok = True
                    except Abort as ab:
                        m['outcome'], m['reason'] = ab.outcome, ab.reason
                continue
            if decision == ReviewMap.Request.CANCEL:
                self._event('mission cancelled by the operator; no map saved')
                self._set_state('CANCELLED')
                break
            self._set_state('AWAITING_FILENAME')
            self._event('map approved: waiting for a map name')
            self.saved_evt.wait()
            self._set_state('AWAITING_TRANSFER')
            self._event('saved "%s" on the Jetson; waiting for the laptop to fetch it' % m['saved_name'])
            self.transfer_evt.wait()
            self._event('map "%s": Jetson copy %s; laptop copy %s' % (
                m['saved_name'], m['saved_dir'],
                'transferred and verified' if m['transferred'] else 'NOT transferred (skipped)'))
            self._set_state('DONE')
            break

        if P['shutdown_when_done']:
            self._event('mission finished - shutting down the mapping stack in 5 s')
            time.sleep(5.0)
            rclpy.try_shutdown()

    def _preflight(self):
        self._set_state('PREFLIGHT')
        t_start = time.monotonic()
        t_end = t_start + self.P['preflight_timeout_s']
        missing = []
        restarted = False
        while time.monotonic() < t_end:
            if self.stop_req:
                raise Abort('EXPLORATION_FAILED', 'stopped during preflight')
            missing = []
            if self.map_msg is None:
                missing.append('map on %s' % self.P['map_topic'])
            if time.monotonic() - self.scan_time > 2.0:
                missing.append('laser scan on %s' % self.P['scan_topic'])
            if self._pose() is None:
                missing.append('TF %s->%s' % (self.P['global_frame'], self.P['robot_base_frame']))
            if not self.nav.server_is_ready():
                missing.append('Nav2 navigate_to_pose')
            if not self.planner.server_is_ready():
                missing.append('Nav2 compute_path_to_pose')
            if not missing or all(x.startswith('Nav2') for x in missing):
                # the action servers exist before Nav2 is active: wait for the lifecycle manager
                r = self._call(self.nav_active, Trigger.Request(), timeout=3.0)
                if r is None or not r.success:
                    missing.append('Nav2 active (lifecycle)')
                    # a lost configure/activate request can leave Nav2 down for good: if the lifecycle
                    # manager is idle (it answers, "not active") after 60 s, ask it to start Nav2 again.
                    # Never while it is still busy starting up (then it does not answer at all).
                    if r is not None and not restarted and time.monotonic() - t_start > 60.0:
                        restarted = True
                        self.get_logger().warn('Nav2 is not active after 60 s: asking the lifecycle manager '
                                               'to start it again')
                        req = ManageLifecycleNodes.Request()
                        req.command = ManageLifecycleNodes.Request.STARTUP
                        self._call(self.lifecycle, req, timeout=30.0)
            if not missing:
                break
            self.sub_state = 'waiting for: ' + ', '.join(missing)
            time.sleep(1.0)
        if missing:
            hint = ''
            if any(x.startswith('Nav2') for x in missing):
                hint = (' - Nav2 did not finish starting (a node can hang in start-up when a DDS reply is '
                        'lost; restart the mapping stack, and see the README about socket buffer sizes)')
            raise Abort('EXPLORATION_FAILED', 'preflight timed out, missing: ' + ', '.join(missing) + hint)
        time.sleep(1.0)
        self.mission['start_pose'] = self._pose()
        self._event('preflight passed; start pose (%.2f, %.2f)' % self.mission['start_pose'][:2])

    def _halt_motion(self):
        """Robot stopped, Nav2 paused, SLAM frozen - but /map stays available for review."""
        req = ManageLifecycleNodes.Request()
        req.command = ManageLifecycleNodes.Request.PAUSE
        r = self._call(self.lifecycle, req, timeout=20.0)
        self.nav_paused = bool(r is not None and r.success)
        if not self.nav_paused:
            self.get_logger().warn('Nav2 could not be paused (no goals are active, robot is idle)')
        self._send_zero_velocity()
        self._set_slam_paused(True)

    def _new_cmd(self):
        """(message to publish, the Twist inside it) for the configured /cmd_vel type"""
        if self.stamped_cmd:
            m = TwistStamped()
            m.header.frame_id = self.P['robot_base_frame']
            return m, m.twist
        m = Twist()
        return m, m

    def _stamp_cmd(self, m):
        if self.stamped_cmd:
            m.header.stamp = self.get_clock().now().to_msg()

    def _send_zero_velocity(self):
        stop, _ = self._new_cmd()
        for _ in range(5):
            self._stamp_cmd(stop)
            self.cmd_pub.publish(stop)
            time.sleep(0.1)

    def _resume_motion(self):
        self._set_slam_paused(False)
        if getattr(self, 'nav_paused', False):
            req = ManageLifecycleNodes.Request()
            req.command = ManageLifecycleNodes.Request.RESUME
            self._call(self.lifecycle, req, timeout=30.0)
            self.nav_paused = False
            time.sleep(3.0)

    def _set_slam_paused(self, want):
        """slam_toolbox's pause service is a toggle: read the current state first."""
        greq = GetParameters.Request()
        greq.names = ['paused_new_measurements']
        r = self._call(self.slam_params, greq, timeout=5.0)
        current = bool(r.values[0].bool_value) if r is not None and r.values else None
        if current is None or current != want:
            self._call(self.slam_pause, Pause.Request(), timeout=5.0)

    # ------------------------------------------------------------------ exploration
    def _frontier_params(self):
        P = self.P
        rng = P['sensor_range_max_m'] or self.scan_range_max or 8.0
        gain_r = P['gain_radius_m'] or min(0.6 * rng, 4.0)
        return FrontierParams(P['free_threshold'], P['occupied_threshold'], P['robot_radius'],
                              P['safety_margin_m'], P['preferred_clearance_m'],
                              P['min_frontier_length_m'], P['max_frontier_length_m'],
                              P['min_unknown_region_cells'], P['goal_search_radius_m'], gain_r,
                              P['min_gain_m2'], P['min_inaccessible_area_m2'],
                              P['goal_clearance_m'], int(P['leg_max_cells']), P['leg_radius_m'],
                              int(P['max_legs_near_goal']), P['view_radius_m'], int(P['view_max_hits']),
                              P['view_min_gain_m2'])

    def _analyze(self):
        with self.lock:
            msg = self.map_msg
        pose = self._pose()
        if msg is None or pose is None:
            return None, pose
        data = np.frombuffer(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        grid = Grid(data, msg.info.resolution, msg.info.origin.position.x, msg.info.origin.position.y)
        a = analyze(grid, pose[:2], self._frontier_params())
        self.mission['explored_area'], self.mission['closure'] = a.explored_area, a.boundary_closure
        return a, pose

    def _track_distance(self):
        p = self._pose()
        if p is None:
            return
        if self.last_pose is not None:
            d = math.hypot(p[0] - self.last_pose[0], p[1] - self.last_pose[1])
            if d < 1.0:
                self.mission['distance'] += d
        self.last_pose = p

    def _plan(self, goal):
        """Planner path to a goal: (length, narrow_share, points) or None when no path exists."""
        g = ComputePathToPose.Goal()
        g.goal = self._pose_msg(*goal)
        g.planner_id = 'GridBased'
        g.use_start = False
        t0 = time.monotonic()
        out, res = self._run_action(self.planner, g, 8.0)
        self.plan_times = (getattr(self, 'plan_times', []) + [time.monotonic() - t0])[-50:]
        self.last_plan_error = getattr(res, 'error_code', None) if res is not None else None
        if out != 'ok' or res is None or len(res.path.poses) < 2:
            return None
        return [(p.pose.position.x, p.pose.position.y) for p in res.path.poses]

    def _classify(self, a):
        """Apply blacklist state to the frontiers; returns the eligible ones."""
        now = time.monotonic()
        elig = []
        for f in a.frontiers:
            if f.status != 'eligible':
                continue
            st = self.blacklist.state(f.goal[0], f.goal[1], now)
            if st:
                f.status = 'blacklisted'
                f.terms['blacklist'] = st
            else:
                elig.append(f)
        return elig

    def _update_counts(self, a, elig):
        m = self.mission
        m['eligible'] = len(elig)
        m['blacklisted'] = sum(1 for f in a.frontiers if f.status == 'blacklisted')
        m['unreachable'] = sum(1 for f in a.frontiers if f.status == 'unreachable')

    def _select(self, a, pose, elig):
        """Score the candidates (planner-verified for the best few) and return the winner."""
        P = self.P
        sp = ScoreParams(P['w_eff'], P['w_gain'], P['w_dist'], P['w_obs'], P['w_diff'], P['w_fail'],
                         P['w_keep'], P['t_overhead_s'], P['v_nominal'], P['w_nominal'],
                         P['preferred_clearance_m'])
        attempts = lambda f: self.blacklist.attempts(f.goal[0], f.goal[1])   # noqa: E731
        for f in elig:
            f.path_length = math.hypot(f.goal[0] - pose[0], f.goal[1] - pose[1]) * 1.3
            f.difficulty = 0.0
        ranked = score_frontiers(elig, pose, sp, attempts, self.mission['goal'])
        top = ranked[:int(P['planner_candidates'])]
        verified = []
        now = time.monotonic()
        self.select_blocked = False
        for f in top:
            if self._flags() in ('stop', 'pause'):
                return None
            path = self._plan(f.goal)
            pinned = False
            if path is None and f is top[0]:
                clr = self._footprint_clearance()
                pinned = clr is not None and clr < 0.06
            if path is None and (pinned or self.last_plan_error == ComputePathToPose.Result.START_OCCUPIED):
                # the robot's own footprint touches an obstacle (a person next to it, a tight spot):
                # no goal is to blame - free the start instead of blacklisting frontiers
                self.select_blocked = True
                self._unstick_start()
                return None
            if path is None and now - getattr(self, 'last_clear', 0.0) > 15.0:
                # stale obstacle marks in the global costmap can hide a real path: clear and retry
                self.last_clear = now
                self._call(self.clear_global, ClearEntireCostmap.Request(), 3.0)
                time.sleep(2.5)
                path = self._plan(f.goal)
            if path is None:
                st = self.blacklist.add_failure(f.goal[0], f.goal[1], now, 'no path')
                f.status = 'blacklisted' if st != 'counted' else 'unreachable'
                self.get_logger().info('no path to frontier at (%.2f, %.2f) [%s]' % (
                    f.goal[0], f.goal[1], st))
                continue
            tight = self._path_min_clearance(path, a)
            if tight is not None and tight < P['min_path_clearance_m']:
                # the planner would squeeze the robot through a gap it cannot turn in: not now
                # set aside for a while (not a failure): other frontiers get their turn, and if the gap is
                # a person standing in the way it is gone when the goal comes back
                f.status = 'blacklisted'
                f.terms['tight_path'] = round(tight, 2)
                self.blacklist.defer(f.goal[0], f.goal[1], now, P['tight_path_defer_s'], 'tight path')
                self.get_logger().info('path to (%.2f, %.2f) squeezes through a %.2f m gap: set aside for %.0f s'
                                       % (f.goal[0], f.goal[1], 2 * tight, P['tight_path_defer_s']))
                continue
            length, narrow = path_metrics(path, a, P['narrow_clearance_m'])
            straight = max(0.1, math.hypot(f.goal[0] - pose[0], f.goal[1] - pose[1]))
            f.path_length = max(length, 0.05)
            f.difficulty = 0.6 * narrow + 0.4 * min(1.0, max(0.0, length / straight - 1.0))
            verified.append(f)
        if not verified:
            return None
        best = score_frontiers(verified, pose, sp, attempts, self.mission['goal'])[0]
        t = best.terms
        self.get_logger().info(
            'target (%.2f, %.2f)%s score %.3f | eff %.2f gain %.2f(%.1f m2) dist %.2f(%.1f m) obs %.2f '
            'diff %.2f fail %.2f keep %.0f | %d candidates | plan %.2f s avg' % (
                best.goal[0], best.goal[1], ' viewpoint' if best.viewpoint else '', best.score, t['eff'],
                t['gain'], best.gain, t['dist'], best.path_length, t['obs'], t['diff'], t['fail'], t['keep'],
                len(elig), float(np.mean(self.plan_times)) if getattr(self, 'plan_times', None) else 0.0))
        return best

    def _path_min_clearance(self, path, a):
        """Smallest obstacle clearance along a planned path, ignoring the first 0.5 m (the robot may
        stand in a tight spot) and the last 0.3 m (goals have their own clearance check)."""
        if len(path) < 3:
            return None
        pts = np.asarray(path)
        seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        s_ = np.concatenate([[0.0], np.cumsum(seg)])
        keep = (s_ > 0.5) & (s_ < s_[-1] - 0.3)
        if not keep.any():
            return None
        g = a.grid
        rows = np.floor((pts[keep, 1] - g.oy) / g.res).astype(int)
        cols = np.floor((pts[keep, 0] - g.ox) / g.res).astype(int)
        ok = (rows >= 0) & (rows < g.shape[0]) & (cols >= 0) & (cols < g.shape[1])
        if not ok.any():
            return None
        return float(a.clearance[rows[ok], cols[ok]].min())

    FOOT = (0.245, 0.25)          # footprint half-length / half-width (nav2_exploration.yaml)

    def _scan_base_points(self):
        """Latest scan as (x, y) arrays in the robot base frame, or None."""
        raw = self.last_scan_raw
        if raw is None:
            return None
        try:
            scan = deserialize_message(raw, LaserScan)
            t = self.tf.lookup_transform(self.P['robot_base_frame'], scan.header.frame_id, Time())
        except Exception:
            return None
        r = np.asarray(scan.ranges, dtype=np.float32)
        ang = scan.angle_min + scan.angle_increment * np.arange(len(r), dtype=np.float32)
        ok = np.isfinite(r) & (r > scan.range_min) & (r < scan.range_max)
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        lx, ly = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        x = t.transform.translation.x + math.cos(yaw) * lx - math.sin(yaw) * ly
        y = t.transform.translation.y + math.sin(yaw) * lx + math.cos(yaw) * ly
        return x, y

    def _footprint_clearance(self):
        """Distance from the footprint rectangle to the nearest scan point (m), or None."""
        pts = self._scan_base_points()
        if pts is None or not len(pts[0]):
            return None
        x, y = pts
        ex = np.maximum(np.abs(x) - self.FOOT[0], 0.0)
        ey = np.maximum(np.abs(y) - self.FOOT[1], 0.0)
        return float(np.min(np.hypot(ex, ey)))

    def _escape(self):
        """Last resort when the robot is pinned (every Nav2 motion refuses because the footprint already
        touches something): creep straight forward or backward - whichever the live scan shows freer -
        by at most 0.3 m at 6 cm/s, stopping 3 cm before anything.  Commands /cmd_vel directly."""
        def room(direction):
            pts = self._scan_base_points()
            if pts is None:
                return 0.0
            x, y = pts
            sel = (np.sign(x) == direction) & (np.abs(y) < self.FOOT[1] + 0.03)
            return float(np.min(np.abs(x[sel]) - self.FOOT[0])) if sel.any() else 1.0
        fwd, back = room(1), room(-1)
        d, free = (1, fwd) if fwd >= back else (-1, back)
        if free < 0.06:
            self._event('pinned with no room ahead (%.2f m) or behind (%.2f m): cannot escape' % (fwd, back))
            return False
        self._event('pinned: creeping %s %.2f m to get clear (room ahead %.2f m, behind %.2f m)' % (
            'forward' if d > 0 else 'backward', min(0.3, free - 0.03), fwd, back))
        cmd, twist = self._new_cmd()
        start, moved = self._pose(), 0.0
        t_end = time.monotonic() + 8.0
        while time.monotonic() < t_end and moved < min(0.3, free - 0.03) and not self.stop_req:
            if room(d) < 0.03:
                break
            self._stamp_cmd(cmd)
            twist.linear.x = 0.06 * d
            self.cmd_pub.publish(cmd)
            time.sleep(0.1)
            p = self._pose()
            if p is not None and start is not None:
                moved = math.hypot(p[0] - start[0], p[1] - start[1])
        self._send_zero_velocity()
        return True

    def _unstick_start(self):
        """The planner reports the start pose as occupied: clear stale marks, wait for people, back off."""
        now = time.monotonic()
        streak = getattr(self, 'start_blocked_streak', 0)
        if now - getattr(self, 'last_start_blocked', 0.0) > 20.0:
            streak = 0
        self.last_start_blocked, self.start_blocked_streak = now, streak + 1
        self._event('the planner sees the robot itself in collision (attempt %d): freeing the start' % (streak + 1))
        self._call(self.clear_local, ClearEntireCostmap.Request(), 3.0)
        self._call(self.clear_global, ClearEntireCostmap.Request(), 3.0)
        time.sleep(1.5)
        clr = self._footprint_clearance()
        if self._dynamic_present():
            self._wait_for_dynamic('the start pose')
        elif clr is not None and clr < 0.06:
            self._escape()
        elif streak >= 1:
            g = BackUp.Goal()
            g.target.x, g.speed = 0.15, 0.08
            self._run_action(self.backup_ac, g, 15.0, watchdog=self._flags)
            if streak >= 2:
                self._spin(math.pi / 2)

    # ---- room mode -----------------------------------------------------------------
    def _room_filter(self, a, elig):
        """Restrict candidates to the active room.  Returns (candidates, waiting)."""
        reg, P = self.registry, self.P
        if self.rooms_map_seq != self.map_seq or reg.labels is None or reg.labels.shape != a.grid.shape:
            reg.update(a.grid, a.free, a.unknown, a.accessible)
            self.rooms_map_seq = self.map_seq
        for f in a.frontiers:
            # a frontier with no reachable goal belongs to the room it lies in
            cell = f.goal_cell if f.goal_cell is not None else (
                int(f.cells[len(f.cells) // 2][0]), int(f.cells[len(f.cells) // 2][1]))
            f.room = reg.room_at(cell)
        robot_room = reg.room_at(a.robot_cell)
        if robot_room in reg.rooms:
            reg.rooms[robot_room].visited = True
        for f in a.frontiers:
            if f.room == 0:
                f.room = robot_room
        for rid, room in reg.rooms.items():
            room.open_frontiers = sum(1 for f in elig if f.room == rid)
            # a finished room that shows a new frontier is reopened, a limited number of times
            # reopen only for a significant new frontier (doorway slivers flip between rooms)
            big_new = sum(1 for f in elig if f.room == rid and f.gain >= P['significant_gain_m2'])
            if room.state in R.TERMINAL and big_new and room.attempts < P['room_max_attempts']:
                self._event('room R%d (%s) has %d new frontier(s): reopened' % (
                    rid, room.state, room.open_frontiers))
                room.state = R.UNEXPLORED
                room.frozen = False
                reg._frozen.pop(rid, None)
        now = time.monotonic()

        def usable(f):
            room = reg.rooms.get(f.room)
            return room is not None and room.state not in R.TERMINAL

        active = self.active_room
        if active is not None and (active not in reg.rooms or reg.rooms[active].state in R.TERMINAL):
            active = None
        if active is not None:
            room = reg.rooms[active]
            mine = [f for f in elig if f.room == active]
            if mine:
                room.empty_cycles = 0
                if now - room.started_at > P['room_timeout_s']:
                    self._event('room R%d timed out' % active)
                    self._finish_room(a, active, timed_out=True)
                    active = None
            else:
                room.empty_cycles += 1
                if room.empty_cycles < P['room_stable_cycles']:
                    self.active_room = active
                    self._publish_rooms(a, reg)
                    return [], True
                self._finish_room(a, active)
                active = None
        if active is None:
            pool = [f for f in elig if usable(f)]
            if not pool:
                self.active_room = None
                self.mission['room'] = -1
                self._publish_rooms(a, reg)
                return [], False
            rx, ry = a.grid.c2w(*a.robot_cell)
            if robot_room in reg.rooms and any(f.room == robot_room for f in pool):
                active = robot_room
            elif P['room_priority'] == 'largest_gain_first':
                gains = {}
                for f in pool:
                    gains[f.room] = gains.get(f.room, 0.0) + f.gain
                active = max(gains, key=gains.get)
            else:
                active = min(pool, key=lambda f: math.hypot(f.goal[0] - rx, f.goal[1] - ry)).room
            room = reg.rooms[active]
            room.state, room.started_at, room.empty_cycles = R.EXPLORING, now, 0
            self._event('room R%d selected (%.1f m2, %d open frontiers)' % (
                active, room.area, room.open_frontiers))
        self.active_room = active
        self.mission['room'] = active
        mine = [f for f in elig if f.room == active]
        interior = [f for f in mine if not f.portal]
        chosen = interior or mine                    # doorways are looked through last
        for f in elig:
            if f not in chosen:
                f.status = 'deferred'
        self._publish_rooms(a, reg)
        return chosen, False

    def _finish_room(self, a, rid, timed_out=False, diminishing=False):
        reg = self.registry
        room = reg.rooms.get(rid)
        if room is None:
            return
        sig = self.P['significant_gain_m2']
        # a doorway (portal) frontier that cannot be reached leads into another region: it does not
        # make this room incomplete (that region is reported on its own)
        bad = [f for f in a.frontiers if f.room == rid and f.status in ('blacklisted', 'unreachable')
               and f.gain >= sig and not (f.portal and f.status == 'unreachable')]
        room.attempts += 1
        if diminishing:
            room.attempts = max(room.attempts, int(self.P['room_max_attempts']))   # do not reopen it
        # A room is inaccessible only when the robot cannot get into it: (almost) none of its free
        # space is part of the region reachable with the robot's clearance.  Planner failures on a
        # reachable room leave it PARTIALLY_EXPLORED instead.
        reach_share = 0.0
        if reg.labels is not None and reg.labels.shape == a.reach.shape:
            mask = reg.labels == rid
            n = int(mask.sum())
            reach_share = float((mask & a.reach).sum()) / n if n else 0.0
        # significant frontiers that were never visited (time-out, diminishing returns, mission end)
        open_left = [f for f in a.frontiers if f.room == rid and f.status in ('eligible', 'deferred')
                     and f.gain >= sig]
        if reach_share < 0.10 and not room.visited and any(f.room == rid for f in a.frontiers):
            room.state = R.INACCESSIBLE          # the robot cannot get in (it may still look in from outside)
        elif timed_out or open_left:
            room.state = R.PARTIALLY_EXPLORED
        elif bad:
            room.state = R.PARTIALLY_EXPLORED
        else:
            room.state = R.COMPLETED
            reg.freeze(rid, a.grid)
        self._event('room R%d -> %s (%.1f m2, coverage %.0f%%)' % (
            rid, room.state, room.area, 100 * room.coverage))
        if self.P['return_to_doorway'] and room.visited:
            pose = self._pose()
            doors = [v for k, v in reg.doors.items() if rid in k]
            if pose and doors:
                pts = [a.grid.c2w(d[0], d[1]) for d in doors]
                x, y = min(pts, key=lambda q: math.hypot(q[0] - pose[0], q[1] - pose[1]))
                self._event('returning to the doorway of room R%d' % rid)
                g = NavigateToPose.Goal()
                g.pose = self._pose_msg(x, y, pose[2])
                self._run_action(self.nav, g, 120.0, watchdog=self._flags)

    def _finish_all_rooms(self, a):
        for rid, room in list(self.registry.rooms.items()):
            if room.state not in R.TERMINAL:
                self._finish_room(a, rid)
        self._publish_rooms(a, self.registry)

    # ---- motion ----------------------------------------------------------------------
    def _spin(self, angle=2 * math.pi):
        g = Spin.Goal()
        g.target_yaw = float(angle)
        out, _ = self._run_action(self.spin_ac, g, 60.0, watchdog=self._flags)
        return out

    def _dynamic_blockers(self):
        """Scan points near the robot that fall on cells the SLAM map knows to be free (with no mapped
        obstacle within 0.25 m): something moved into previously free space - a person, a cart, a
        door.  Returns the number of such points within `dynamic_check_radius_m`."""
        raw = self.last_scan_raw
        with self.lock:
            msg = self.map_msg
        pose = self._pose()
        if raw is None or msg is None or pose is None:
            return 0
        try:
            scan = deserialize_message(raw, LaserScan)
            t = self.tf.lookup_transform(self.P['global_frame'], scan.header.frame_id, Time())
        except Exception:
            return 0
        r = np.asarray(scan.ranges, dtype=np.float32)
        ang = scan.angle_min + scan.angle_increment * np.arange(len(r), dtype=np.float32)
        ok = np.isfinite(r) & (r > max(scan.range_min, 0.3)) & (r < self.P['dynamic_check_radius_m'] + 0.5)
        if not ok.any():
            return 0
        q = t.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        lx, ly = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        px = t.transform.translation.x + math.cos(yaw) * lx - math.sin(yaw) * ly
        py = t.transform.translation.y + math.sin(yaw) * lx + math.cos(yaw) * ly
        near = np.hypot(px - pose[0], py - pose[1]) < self.P['dynamic_check_radius_m']
        if not near.any():
            return 0
        px, py = px[near], py[near]
        res, ox, oy = msg.info.resolution, msg.info.origin.position.x, msg.info.origin.position.y
        w, h = msg.info.width, msg.info.height
        data = np.frombuffer(msg.data, dtype=np.int8).reshape(h, w)
        col = np.floor((px - ox) / res).astype(int)
        row = np.floor((py - oy) / res).astype(int)
        inb = (row >= 5) & (row < h - 5) & (col >= 5) & (col < w - 5)
        # Only points on cells that were NOT hit in the last dynamic_persist_s seconds count as moving.
        # Furniture, clutter and walls that the map does not show keep hitting the same cells every scan,
        # so they are static; a person or cart crossing free space hits new cells each time.
        now = time.monotonic()
        persist = self.P['dynamic_persist_s']
        seen = self._dyn_seen
        n = 0
        for rr, cc in zip(row[inb], col[inb]):
            v = data[rr, cc]
            if 0 <= v <= self.P['free_threshold'] and not (data[rr - 5:rr + 6, cc - 5:cc + 6] >= self.P['occupied_threshold']).any():
                key = (int(rr), int(cc))
                last = seen.get(key)
                if last is None or now - last > persist:
                    n += 1
                seen[key] = now
        if len(seen) > 20000:
            cutoff = now - 3.0 * persist
            for k in [k for k, t in seen.items() if t < cutoff]:
                del seen[k]
        return n

    def _dynamic_present(self):
        present = self._dynamic_blockers() >= self.P['dynamic_min_points']
        if present:
            self.last_dynamic_seen = time.monotonic()
        return present

    def _dynamic_recent(self):
        """A moving obstacle is near now, or was seen near the robot within dynamic_memory_s."""
        return self._dynamic_present() or \
            time.monotonic() - self.last_dynamic_seen < self.P['dynamic_memory_s']

    def _wait_for_dynamic(self, what):
        """Hold still while a moving obstacle blocks the way (up to dynamic_wait_s)."""
        m = self.mission
        m['dynamic_waits'] += 1
        self.sub_state = 'WAITING_FOR_MOVING_OBSTACLE'
        self._event('%s blocked by a moving obstacle (not in the map): waiting up to %.0f s' % (
            what, self.P['dynamic_wait_s']))
        t_end = time.monotonic() + self.P['dynamic_wait_s']
        clear_since = None
        while time.monotonic() < t_end and not (self.stop_req or self.pause_req):
            if self._dynamic_present():
                clear_since = None
            elif clear_since is None:
                clear_since = time.monotonic()
            elif time.monotonic() - clear_since > 1.5:
                self._event('way is clear again')
                return True
            time.sleep(0.5)
        return False

    def _navigate(self, f, a):
        """Drive to a frontier goal.  Returns 'ok', 'preempted', 'stop', 'pause', 'health' or a failure."""
        P = self.P
        m = self.mission
        m['goal'] = f.goal
        m['sent'] += 1
        self.goal_pub.publish(self._pose_msg(*f.goal))
        goal = NavigateToPose.Goal()
        goal.pose = self._pose_msg(*f.goal)
        timeout = P['goal_timeout_factor'] * f.path_length / P['v_nominal'] + P['goal_timeout_base_s']
        st = {'anchor': self._pose(), 't_prog': time.monotonic(), 't_check': time.monotonic(), 'dyn_ext': 0.0,
              'seq': self.map_seq, 'gone': 0}

        def watchdog():
            self._track_distance()
            flag = self._flags()
            if flag:
                return flag
            now = time.monotonic()
            # progress = the robot has moved (Nav2's distance_remaining is 0 until the first plan)
            p_now = self.last_pose
            if p_now is not None and (st['anchor'] is None or math.hypot(
                    p_now[0] - st['anchor'][0], p_now[1] - st['anchor'][1]) >= P['progress_epsilon_m']):
                st['anchor'], st['t_prog'] = p_now, now
            if now - st['t_prog'] > 3.0 and now - st.get('t_dyn', 0.0) > 2.0:
                st['t_dyn'] = now
                self._dynamic_present()            # remembers when a person was last next to the robot
            if now - st['t_prog'] > P['no_progress_timeout_s']:
                # stalled because a person (not the building) is in the way: keep waiting, capped
                if (st['dyn_ext'] < P['dynamic_max_extension_s'] and self._dynamic_present()):
                    if st['dyn_ext'] == 0.0:
                        self.mission['dynamic_waits'] += 1
                        self._event('stalled next to a moving obstacle: extending patience')
                    st['dyn_ext'] += now - st['t_prog']
                    st['t_prog'] = now
                    return None
                return 'no_progress'
            if now - st['t_check'] > 1.5 and self.map_seq != st['seq']:
                st['t_check'], st['seq'] = now, self.map_seq
                cur, _ = self._analyze()
                if cur is not None:
                    # the goal was chosen on an older map: if newly seen obstacles leave too little
                    # room to turn there (furniture next to a wall, ...), abandon it before the robot
                    # drives into a spot it cannot get out of
                    gr, gc = cur.grid.w2c(f.goal[0], f.goal[1])
                    if (0 <= gr < cur.clearance.shape[0] and 0 <= gc < cur.clearance.shape[1]
                            and (cur.clearance[gr, gc] < P['goal_clearance_m'] - 0.05
                                 or (P['max_legs_near_goal'] > 0
                                     and cur.legs[gr, gc] >= P['max_legs_near_goal'] + 1))):
                        return 'goal_unsafe'
                    r = P['preempt_radius_m']
                    near = any(math.hypot(o.centroid[0] - f.centroid[0], o.centroid[1] - f.centroid[1]) < r
                               for o in cur.frontiers)
                    st['gone'] = 0 if near else st['gone'] + 1
                    if st['gone'] >= 2:
                        return 'preempted'
            return None

        out, _ = self._run_action(self.nav, goal, timeout, None, watchdog)
        return out

    def _wait_while_paused(self):
        """Handle pause / health holds.  Returns when exploration may continue."""
        if self.pause_req:
            self._set_state('PAUSED', 'operator')
            self._event('paused by the operator')
            while self.pause_req and not self.stop_req:
                time.sleep(0.2)
            if not self.stop_req:
                self._event('resumed')
        if time.monotonic() - self.scan_time > 3.0 and not self.stop_req:
            self._set_state('PAUSED', 'no laser data')
            self._event('laser data lost - holding position')
            t_end = time.monotonic() + self.P['health_timeout_s']
            while time.monotonic() - self.scan_time > 3.0 and not self.stop_req:
                if time.monotonic() > t_end:
                    raise Abort('EXPLORATION_FAILED', 'laser data lost for more than %.0f s'
                                % self.P['health_timeout_s'])
                time.sleep(0.5)
            self._event('laser data restored')
        if self.stop_req:
            raise Abort('PARTIALLY_EXPLORED', 'stopped by the operator')
        self._set_state('EXPLORING')

    def _recover(self, n_fail):
        """Escalating recovery after consecutive goal failures."""
        self.sub_state = 'RECOVERING'
        clr = self._footprint_clearance()
        if clr is not None and clr < 0.06:
            self._escape()                 # Nav2 behaviours refuse to move a robot that is pinned
        if n_fail == 2:
            self._event('recovery: clearing costmaps, backing off and looking around')
            self._call(self.clear_local, ClearEntireCostmap.Request(), 3.0)
            self._call(self.clear_global, ClearEntireCostmap.Request(), 3.0)
            time.sleep(2.0)
            g = BackUp.Goal()
            g.target.x, g.speed = 0.2, 0.1
            self._run_action(self.backup_ac, g, 15.0, watchdog=self._flags)
            self._spin()
        elif n_fail == 4:
            self._event('recovery: backing up and retreating to the last good position')
            g = BackUp.Goal()
            g.target.x, g.speed = 0.3, 0.1
            self._run_action(self.backup_ac, g, 20.0, watchdog=self._flags)
            if self.breadcrumbs:
                x, y, yaw = self.breadcrumbs[-1]
                ng = NavigateToPose.Goal()
                ng.pose = self._pose_msg(x, y, yaw)
                self._run_action(self.nav, ng, 90.0, watchdog=self._flags)

    def _explore(self):
        P, m = self.P, self.mission
        period = 1.0 / max(0.1, P['planning_rate_hz'])
        if m['initial_spin'] and not self.spun_initially:
            self._set_state('INITIAL_OBSERVATION')
            self._event('initial 360 degree observation')
            out = self._spin()
            if out in ('stop', 'pause', 'health'):
                self._wait_while_paused()
            self.spun_initially = True
            time.sleep(P['settle_timeout_s'] / 2)
        self._set_state('EXPLORING')
        fails = 0
        fail_anchor, fail_spread = None, 0.0
        sweeps = 0
        last_sweep = 0.0
        suspicious = 0
        gains = []
        empty_since, empty_cycles, last_seq = None, 0, -1

        while True:
            self._track_distance()
            if self.stop_req or self.pause_req or time.monotonic() - self.scan_time > 3.0:
                self._wait_while_paused()
            if m['max_duration'] > 0 and time.monotonic() - m['t0'] > m['max_duration']:
                raise Abort('PARTIALLY_EXPLORED', 'mission time limit of %.0f s reached' % m['max_duration'])
            a, pose = self._analyze()
            if a is None:
                self.sub_state = 'waiting for map / TF'
                time.sleep(period)
                continue
            elig = self._classify(a)
            self._update_counts(a, elig)
            waiting = False
            if m['mode'] == 'room':
                elig, waiting = self._room_filter(a, elig)
            # goals right under the robot: just look around instead of "navigating"
            target = None
            self.select_blocked = False
            if elig:
                self.sub_state = 'SELECT_TARGET'
                target = self._select(a, pose, elig)
                self._update_counts(a, [f for f in elig if f.status in ('eligible',)])
            self._publish_frontiers(a, target)

            if target is None:
                if waiting or getattr(self, 'select_blocked', False) or self._flags() in ('stop', 'pause'):
                    time.sleep(period)
                    continue
                if any(f.status == 'eligible' for f in a.frontiers) and m['mode'] != 'room':
                    time.sleep(period)        # candidates exist but none verified this cycle
                    continue
                # ---- nothing left to do: verify completion
                self._set_state('VERIFYING_COMPLETION')
                now = time.monotonic()
                temp, _ = self.blacklist.counts(now)
                # extra sweeps (spaced out) while temporarily blocked goals remain: in a building with
                # people a goal blocked a minute ago is often free now
                extra = (temp and sweeps < P['max_final_sweeps'])
                if extra and sweeps >= 2 and now - last_sweep < P['final_sweep_interval_s']:
                    self.sub_state = 'waiting %.0f s before re-checking %d blocked goal(s)' % (
                        P['final_sweep_interval_s'] - (now - last_sweep), temp)
                    time.sleep(period)
                    continue
                if (sweeps < 2 and (temp or sweeps == 0)) or extra:
                    sweeps += 1
                    last_sweep = now
                    n = self.blacklist.release_temporary(now)
                    self._event('final sweep %d: re-checking %d blocked frontier(s) and looking around'
                                % (sweeps, n))
                    if self._spin() in ('stop', 'pause', 'health'):
                        self._wait_while_paused()
                    empty_since, empty_cycles = None, 0
                    time.sleep(P['settle_timeout_s'])
                    self._set_state('EXPLORING')
                    continue
                # sanity guard: "nothing reachable" while the reachable area is a small part of the
                # mapped free space and big frontiers remain usually means the robot stands in a tight
                # spot or next to a person - look around and re-check before believing it
                big_left = sum(1 for f in a.frontiers if f.gain >= P['significant_gain_m2']
                               and f.status in ('unreachable', 'blacklisted'))
                reach_share = float(a.reach.sum()) / max(1.0, float(a.free.sum()))
                if big_left and reach_share < 0.5 and suspicious < 3:
                    suspicious += 1
                    self._event('only %.0f%% of the mapped free space looks reachable from here with %d big '
                                'frontier(s) left: looking around and re-checking (%d/3)' % (
                                    100 * reach_share, big_left, suspicious))
                    if self._spin() in ('stop', 'pause', 'health'):
                        self._wait_while_paused()
                    time.sleep(P['settle_timeout_s'])
                    self._set_state('EXPLORING')
                    continue
                if empty_since is None:
                    empty_since, empty_cycles, last_seq = now, 0, self.map_seq
                empty_cycles += 1
                stable = self.map_changed_cells <= P['map_stable_max_changed_cells']
                enough_maps = self.map_seq - last_seq >= 2
                self.sub_state = 'stable %d/%d' % (empty_cycles, P['completion_stable_cycles'])
                if (empty_cycles >= P['completion_stable_cycles'] and stable and enough_maps
                        and now - empty_since >= P['completion_stable_time_s']):
                    if m['mode'] == 'room':
                        self._finish_all_rooms(a)
                    return self._classify_outcome(a)
                if now - empty_since > 60.0:       # the map never settles: decide anyway
                    if m['mode'] == 'room':
                        self._finish_all_rooms(a)
                    return self._classify_outcome(a)
                time.sleep(period)
                continue

            empty_since, empty_cycles = None, 0
            suspicious = 0
            self._set_state('EXPLORING', 'NAVIGATING')
            dist = math.hypot(target.goal[0] - pose[0], target.goal[1] - pose[1])
            if dist < P['min_goal_distance_m']:
                out = self._spin(math.pi)
                out = 'ok' if out == 'ok' else out
                m['sent'] += 1
            else:
                out = self._navigate(target, a)
            if out in ('stop', 'pause', 'health'):
                continue
            if out == 'goal_unsafe':
                # not a failure: the next cycle picks a goal that fits the updated map
                self._event('goal (%.2f, %.2f) abandoned: newly seen obstacles leave no room to turn there'
                            % (target.goal[0], target.goal[1]))
                m['goal'] = None
                continue
            now = time.monotonic()
            if out in ('ok', 'preempted'):
                m['ok'] += 1
                fails = 0
                # diminishing returns: the last N goals together revealed almost nothing
                gains.append(m['explored_area'])
                n_win = int(P['progress_window_goals'])
                if n_win > 0 and len(gains) > n_win and gains[-1] - gains[-1 - n_win] < P['progress_min_m2']:
                    if m['mode'] == 'room' and self.active_room is not None:
                        # room by room: finish this room and move on, the mission goes on
                        self._event('the last %d goals in room R%d revealed only %.1f m2: diminishing '
                                    'returns, finishing the room' % (n_win, self.active_room,
                                                                     gains[-1] - gains[-1 - n_win]))
                        self._finish_room(a, self.active_room, diminishing=True)
                        self.active_room = None
                        gains = []
                    else:
                        self._event('the last %d goals revealed only %.1f m2: diminishing returns, finishing'
                                    % (n_win, gains[-1] - gains[-1 - n_win]))
                        if m['mode'] == 'room':
                            self._finish_all_rooms(a)
                        return self._classify_outcome(a, diminishing=True)
                p = self._pose()
                if p is not None:
                    self.breadcrumbs = (self.breadcrumbs + [p])[-20:]
                # wait for a map that includes what was just seen
                self.sub_state = 'OBSERVING'
                seq, t_end = self.map_seq, now + P['settle_timeout_s']
                while self.map_seq == seq and time.monotonic() < t_end and not self.stop_req:
                    time.sleep(0.1)
                if out == 'ok':
                    cur, _ = self._analyze()
                    if cur is not None and any(
                            g.status == 'eligible' and math.hypot(
                                g.goal[0] - target.goal[0], g.goal[1] - target.goal[1]) < 0.35
                            for g in cur.frontiers):
                        st = self.blacklist.add_failure(target.goal[0], target.goal[1], now,
                                                        'reached but frontier remained')
                        self.get_logger().info('goal reached but the frontier is still there [%s]' % st)
            else:
                key = (round(target.goal[0], 1), round(target.goal[1], 1))
                tries = m['dynamic_retries'].get(key, 0)
                if self._dynamic_recent():
                    if tries < P['dynamic_max_retries']:
                        m['dynamic_retries'][key] = tries + 1
                        self._wait_for_dynamic('goal (%.2f, %.2f)' % target.goal[:2])
                        m['goal'] = None
                        continue                  # same target is re-scored next cycle; no failure
                    dk = ('defer',) + key
                    if m['dynamic_retries'].get(dk, 0) < P['dynamic_max_deferrals']:
                        # people keep blocking it: explore elsewhere first and come back later
                        m['dynamic_retries'][dk] = m['dynamic_retries'].get(dk, 0) + 1
                        m['dynamic_retries'][key] = 0
                        m['dynamic_waits'] += 1
                        self.blacklist.defer(target.goal[0], target.goal[1], now, P['dynamic_defer_s'])
                        self._event('goal (%.2f, %.2f) keeps being blocked by moving obstacles: deferred '
                                    'for %.0f s, exploring elsewhere first' % (
                                        target.goal[0], target.goal[1], P['dynamic_defer_s']))
                        m['goal'] = None
                        continue
                m['failed'] += 1
                fails += 1
                p_now = self._pose()
                if fails == 1 or fail_anchor is None:
                    fail_anchor, fail_spread = p_now, 0.0
                elif p_now is not None and fail_anchor is not None:
                    fail_spread = max(fail_spread, math.hypot(p_now[0] - fail_anchor[0], p_now[1] - fail_anchor[1]))
                st = self.blacklist.add_failure(target.goal[0], target.goal[1], now, out)
                self._event('goal (%.2f, %.2f) failed: %s [%s], consecutive failures %d' % (
                    target.goal[0], target.goal[1], out, st, fails))
                if fails >= P['max_consecutive_failures']:
                    moved = fail_spread                 # net displacement, not odometry jitter
                    if moved < P['stuck_distance_m']:
                        raise Abort('EXPLORATION_FAILED', '%d consecutive navigation failures and the robot '
                                    'stayed within %.1f m: it is stuck' % (fails, moved))
                    # cluttered or busy surroundings: goals fail but the robot is not stuck - the
                    # blacklist takes those goals out, exploration continues elsewhere
                    self._event('%d goals failed in a row but the robot got %.1f m away meanwhile: not '
                                'stuck, continuing' % (fails, moved))
                    fails, fail_anchor = 0, None
                self._recover(fails)
            m['goal'] = None

    def _classify_outcome(self, a, diminishing=False):
        P, m = self.P, self.mission
        elig = self._classify(a)
        self._update_counts(a, elig)
        sig = P['significant_gain_m2']
        left = [f for f in a.frontiers
                if f.status in ('blacklisted', 'unreachable', 'eligible', 'deferred') and f.gain >= sig]
        reasons = {'blacklisted': 'navigation or planning failed repeatedly',
                   'unreachable': 'no safe reachable goal position',
                   'eligible': 'not attempted (room attempts exhausted)',
                   'deferred': 'not attempted (room attempts exhausted)'}
        if diminishing:
            reasons['eligible'] = reasons['deferred'] = 'not visited: exploration stopped after diminishing returns'
        # frontiers within 2 m of each other (or, in room mode, in the same room) border the same
        # unexplored region: report it once
        groups = []
        for f in sorted(left, key=lambda f: -f.gain):
            for g in groups:
                if any(math.hypot(f.centroid[0] - o.centroid[0], f.centroid[1] - o.centroid[1]) < 2.0
                       or (m['mode'] == 'room' and getattr(f, 'room', 0) and
                           getattr(f, 'room', 0) == getattr(o, 'room', -1))
                       for o in g):
                    g.append(f)
                    break
            else:
                groups.append([f])
        m['leftovers'] = [{'x': round(float(g[0].centroid[0]), 2), 'y': round(float(g[0].centroid[1]), 2),
                           'unknown_area_m2': round(float(max(f.gain for f in g)), 2),
                           'frontiers': len(g), 'reason': reasons[g[0].status]} for g in groups]
        if m['mode'] == 'room':
            for d, g in zip(m['leftovers'], groups):
                d['room'] = int(getattr(g[0], 'room', 0))
        left = groups
        rooms = list(self.registry.rooms.values()) if m['mode'] == 'room' else []
        n_inacc = sum(1 for r in rooms if r.state == R.INACCESSIBLE)
        n_part = sum(1 for r in rooms if r.state == R.PARTIALLY_EXPLORED)
        unreached = [g for g in left if g[0].status in ('blacklisted', 'unreachable')]
        skipped = len(left) - len(unreached)
        if unreached or n_inacc:
            return ('INACCESSIBLE_REGIONS_REMAIN',
                    '%d unexplored region(s) could not be reached%s%s' % (
                        len(unreached), (', %d room(s) inaccessible' % n_inacc) if n_inacc else '',
                        (', %d small region(s) not visited (diminishing returns)' % skipped) if skipped else ''))
        if skipped:
            return ('PARTIALLY_EXPLORED', '%d small region(s) not visited: exploration stopped after '
                    'diminishing returns' % skipped)
        if n_part:
            return 'PARTIALLY_EXPLORED', '%d room(s) only partially explored' % n_part
        if a.boundary_closure < P['full_closure_ratio']:
            return ('PARTIALLY_EXPLORED',
                    'no usable frontier remains but only %.0f%% of the outline is closed'
                    % (100 * a.boundary_closure))
        return ('FULLY_EXPLORED', 'no reachable frontier remains; %.0f%% of the outline is closed, '
                '%.1f m2 mapped' % (100 * a.boundary_closure, a.explored_area))

    def _return_to_start(self):
        m = self.mission
        self._set_state('RETURNING_TO_START')
        m['return_status'] = 'PENDING'
        x, y, yaw = m['start_pose']
        self._event('returning to the start pose (%.2f, %.2f)' % (x, y))
        for attempt in range(3):
            if self.stop_req:
                break
            g = NavigateToPose.Goal()
            g.pose = self._pose_msg(x, y, yaw)
            m['goal'] = (x, y, yaw)
            def watchdog():
                self._track_distance()
                return 'stop' if self.stop_req else None

            out, _ = self._run_action(self.nav, g, 600.0, watchdog=watchdog)
            if out == 'ok':
                m['return_status'] = 'REACHED'
                self._event('returned to the start pose')
                return
            if self._dynamic_present():
                self._wait_for_dynamic('return to start')
            else:
                clr = self._footprint_clearance()
                if clr is not None and clr < 0.06:
                    self._escape()
            self._call(self.clear_local, ClearEntireCostmap.Request(), 3.0)
            self._call(self.clear_global, ClearEntireCostmap.Request(), 3.0)
            time.sleep(2.0)
        p = self._pose()
        d = math.hypot(p[0] - x, p[1] - y) if p else float('nan')
        m['return_status'] = 'FAILED'
        self._event('RETURN TO START FAILED: robot is %.2f m from the start pose' % d)


def main():
    rclpy.init()
    node = ExplorationServer()
    for helper in node.helper_nodes:
        hex_ = SingleThreadedExecutor()
        hex_.add_node(helper)
        threading.Thread(target=hex_.spin, daemon=True).start()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
