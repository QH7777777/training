"""Sequential NavigateToPose goals. Only STATUS_SUCCEEDED means arrival."""
import argparse
import json
import math
import signal
import sys
import time
from pathlib import Path

import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener, TransformException


STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
          GoalStatus.STATUS_CANCELED: 'CANCELED',
          GoalStatus.STATUS_ABORTED: 'FAILED'}


def load_config(path):
    cfg = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(cfg, dict) or cfg.get('frame_id') != 'map':
        raise ValueError('frame_id must be map')
    points, route = cfg.get('waypoints'), cfg.get('route')
    if not isinstance(points, dict) or not isinstance(route, list) or not route:
        raise ValueError('waypoints must be a mapping and route a nonempty list')
    for name in route:
        if not isinstance(name, str) or name not in points:
            raise ValueError(f'unknown waypoint: {name!r}')
        xyz = points[name]
        if (not isinstance(xyz, list) or len(xyz) != 3 or
                any(isinstance(v, bool) or not isinstance(v, (float, int))
                    or not math.isfinite(v) for v in xyz)):
            raise ValueError(f'{name}: expected finite [x, y, yaw_radians]')
    for key in ('server_timeout_sec', 'goal_timeout_sec', 'cancel_timeout_sec'):
        value = cfg.get(key, 60.0)
        if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{key} must be finite and positive')
        cfg[key] = float(value)
    return cfg


class Patrol(Node):
    def __init__(self, cfg, log_path):
        super().__init__('patrol_node', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.cfg = cfg
        self.stop_requested = False
        self.goal_handle = None
        self.result_future = None
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.log = open(log_path, 'w', encoding='utf-8') if log_path else None
        self.t0 = time.monotonic()

    def emit(self, event, **fields):
        record = dict(event=event, elapsed_sec=round(time.monotonic()-self.t0, 3), **fields)
        line = json.dumps(record, ensure_ascii=False)
        print(line, flush=True)
        if self.log:
            self.log.write(line+'\n')
            self.log.flush()

    def wait(self, future, timeout, allow_stop=True):
        deadline = time.monotonic()+timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if future.done():
                return future.result()
            if allow_stop and self.stop_requested:
                return None
            rclpy.spin_once(self, timeout_sec=0.1)
        return None

    def ready(self):
        deadline = time.monotonic()+self.cfg['server_timeout_sec']
        for node in ('amcl', 'planner_server', 'controller_server', 'bt_navigator'):
            client = self.create_client(GetState, f'/{node}/get_state')
            active = False
            while time.monotonic() < deadline and not self.stop_requested:
                if client.wait_for_service(timeout_sec=0.5):
                    response = self.wait(client.call_async(GetState.Request()), min(3.0, max(.1, deadline-time.monotonic())))
                    if response and response.current_state.id == 3:
                        active = True
                        break
                rclpy.spin_once(self, timeout_sec=0.1)
            self.destroy_client(client)
            if not active:
                self.emit('NOT_READY', node=node, hint='check initial pose and Lifecycle active')
                return False
        while time.monotonic() < deadline and not self.stop_requested:
            rclpy.spin_once(self, timeout_sec=.1)
            if self.client.server_is_ready() and self.tf.can_transform('map', 'base_link', rclpy.time.Time()):
                self.emit('READY', use_sim_time=self.get_parameter('use_sim_time').value)
                return True
        self.emit('NOT_READY', hint='missing action server or map -> base_link TF')
        return False

    def cancel(self):
        if self.goal_handle is None or self.result_future is None:
            return None
        if not self.result_future.done():
            self.emit('CANCEL_REQUEST')
            response = self.wait(self.goal_handle.cancel_goal_async(), self.cfg['cancel_timeout_sec'], allow_stop=False)
            self.emit('CANCEL_RESPONSE', acknowledged=bool(response and response.goals_canceling))
        result = self.wait(self.result_future, self.cfg['cancel_timeout_sec'], allow_stop=False)
        if result is None:
            self.emit('CANCEL_UNCONFIRMED', hint='no next goal will be sent; inspect Nav2 terminal')
        return result

    def pose_now(self):
        try:
            p = self.tf.lookup_transform('map', 'base_link', rclpy.time.Time()).transform.translation
            return [round(p.x, 3), round(p.y, 3)]
        except TransformException:
            return None

    def run(self):
        self.emit('CONFIG', config=self.cfg)
        if not self.ready():
            self.emit('PATROL_FAILED', reason='not ready')
            return 1
        reached = []
        for index, name in enumerate(self.cfg['route'], 1):
            if self.stop_requested:
                self.emit('PATROL_CANCELED', reached=reached)
                return 2
            x, y, yaw = self.cfg['waypoints'][name]
            pose = PoseStamped()
            pose.header.frame_id = self.cfg['frame_id']
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            goal = NavigateToPose.Goal()
            goal.pose = pose
            self.emit('GOAL_SENT', index=index, waypoint=name, target=[x,y,yaw])
            # Await the bounded goal response even after Ctrl+C, then cancel any accepted goal.
            future = self.client.send_goal_async(goal)
            self.goal_handle = self.wait(future, self.cfg['server_timeout_sec'], allow_stop=False)
            if self.goal_handle is None:
                self.emit('PATROL_FAILED', waypoint=name, reason='goal response timeout; acceptance unknown, no further goals')
                return 1
            if not self.goal_handle.accepted:
                self.goal_handle = None
                self.emit('SEGMENT_RESULT', waypoint=name, outcome='REJECTED')
                self.emit('PATROL_FAILED', reached=reached)
                return 1
            self.result_future = self.goal_handle.get_result_async()
            result = self.wait(self.result_future, self.cfg['goal_timeout_sec'])
            timed_out = result is None and not self.stop_requested
            if result is None:
                self.emit('INTERRUPTED' if self.stop_requested else 'TIMEOUT', waypoint=name)
                result = self.cancel()
            status = result.status if result else None
            outcome = STATUS.get(status, 'UNKNOWN')
            actual = self.pose_now()
            distance = round(math.hypot(actual[0]-x, actual[1]-y),3) if actual else None
            self.emit('SEGMENT_RESULT', index=index, waypoint=name, outcome=outcome,
                      action_status=status, final_xy=actual, distance_to_target_m=distance,
                      timed_out=timed_out)
            self.goal_handle = self.result_future = None
            # A success racing a stop/timeout must not turn the whole run into a success.
            if self.stop_requested:
                self.emit('PATROL_CANCELED', reached=reached)
                return 2
            if status != GoalStatus.STATUS_SUCCEEDED or timed_out:
                self.emit('PATROL_FAILED', waypoint=name, reached=reached, policy='stop; no retry; no next goal')
                return 1
            reached.append(name)
        self.emit('PATROL_SUCCEEDED', reached=reached)
        return 0


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--log', help='JSONL result log (outside source tree recommended)')
    parsed = parser.parse_args(args)
    try:
        cfg = load_config(parsed.config)
    except (ValueError, OSError, yaml.YAMLError) as exc:
        parser.error(str(exc))
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = Patrol(cfg, parsed.log)
    previous = {}
    for sig in (signal.SIGINT, signal.SIGTERM):
        previous[sig] = signal.signal(sig, lambda *_: setattr(node, 'stop_requested', True))
    code = 1
    try:
        code = node.run()
    except Exception as exc:
        node.emit('PATROL_FAILED', reason=f'{type(exc).__name__}: {exc}')
        node.cancel()
    finally:
        for sig, handler in previous.items():
            signal.signal(sig, handler)
        if node.log:
            node.log.close()
        node.destroy_node()
        rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
