"""Coordinate scanner pauses, stow and return with the navigation mission."""

import math
import time

from geometry_msgs.msg import Twist
from inspection_mission import InspectionMission


class NavigationScanMission(InspectionMission):
    def __init__(self, guard, bridge, ramp, settings, session, return_bridge_path):
        super().__init__(guard, bridge, ramp, settings)
        self.scan_session = session
        self.return_bridge_path = return_bridge_path
        self.corner_ramp = None
        self.turn_pause_distance_m = float(session.cfg.get('turn_pause_distance_m', .60))
        self.scan_paused_corner = None
        self.return_bridge_restarts = 0
        self.return_bridge_restart_limit = 2
        self.return_bridge_disconnected_since = None

    def check_session(self):
        returning = self.phase == 'return_home' and self.scan_session.complete
        if returning:
            if self.guard.cutoff:
                raise RuntimeError('Inspection cancelled before return completed')
            exit_code = self.bridge.poll() if self.bridge is not None else 0
            connected = bool(self.guard.output.get_num_connections())
            if exit_code is not None:
                self._restart_return_bridge(exit_code)
            elif not connected:
                now = time.monotonic()
                if self.return_bridge_disconnected_since is None:
                    self.return_bridge_disconnected_since = now
                    print('NAV_SCAN_RETURN_BRIDGE_WAIT reason=no_command_subscriber', flush=True)
                elif now - self.return_bridge_disconnected_since >= 2.0:
                    raise RuntimeError('Return chassis bridge is alive but command connection stayed down')
            else:
                self.return_bridge_disconnected_since = None
        else:
            super().check_session()
        if (self.scan_session.started and not self.scan_session.complete
                and getattr(self.guard, 'teleop_state', 'AUTO') != 'AUTO'):
            raise RuntimeError('Remote takeover interrupted integrated task')
        if not self.scan_session.complete:
            if self.scan_session.command == 'finish':
                self.scan_session.tick_control()
            else:
                self.scan_session.tick()

    def _restart_return_bridge(self, exit_code):
        if self.return_bridge_restarts >= self.return_bridge_restart_limit:
            raise RuntimeError(
                f'Return chassis bridge exited repeatedly, last_exit_code={exit_code}, '
                f'restarts={self.return_bridge_restarts}'
            )
        self.return_bridge_restarts += 1
        execution = getattr(self.guard, 'nav_execution', None) or {}
        goal = getattr(self.guard, 'goal', None)
        target = None
        remaining = 'unknown'
        if goal is not None:
            target = (goal.pose.position.x, goal.pose.position.y)
        try:
            _, position, _ = self.guard.local_state(
                self.guard.perception(), max_feedback_speed=float('inf'), max_feedback_yaw=float('inf'))
            pose = f'({position[0]:.3f},{position[1]:.3f})'
            if target is not None:
                remaining = f'{math.dist(position, target):.3f}'
        except (RuntimeError, ValueError, KeyError, TypeError, AttributeError):
            pose = 'unavailable'
        print(f'NAV_SCAN_RETURN_BRIDGE_RESTART attempt={self.return_bridge_restarts} '
              f'exit_code={exit_code} pose_xy={pose} target_xy={target} '
              f'remaining_m={remaining} '
              f'goal_stamp={execution.get("goal_source_stamp_ns", "unknown")}', flush=True)
        self.bridge = self.guard.attach(
            str(self.return_bridge_path), self.scan_session.run, False,
            log_name=f'return-bridge-restart-{self.return_bridge_restarts}.log',
        )
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            if self.guard.cutoff:
                raise RuntimeError('Inspection cancelled while restoring return bridge')
            if self.bridge.poll() is not None:
                raise RuntimeError(
                    f'Restarted return chassis bridge exited, exit_code={self.bridge.returncode}'
                )
            if self.guard.output.get_num_connections():
                self.return_bridge_disconnected_since = None
                print(f'NAV_SCAN_RETURN_BRIDGE_RESTORED attempt={self.return_bridge_restarts}',
                      flush=True)
                return
            time.sleep(.04)
        raise RuntimeError('Return chassis bridge restart did not connect to ROS command topic')

    def hold_base(self):
        self.read()
        self.send(Twist())

    def pause_scan_for_corner(self, corner_number):
        if self.scan_paused_corner == corner_number:
            return False
        self.scan_session.request_turn_pause()
        self.approach_cap = math.inf
        self.scan_paused_corner = corner_number
        return True

    def on_turn_approach(self, corner_number, remaining_m):
        if (self.scan_paused_corner == corner_number or not math.isfinite(remaining_m)
                or remaining_m > self.turn_pause_distance_m):
            return False
        print(f'NAV_SCAN_PAUSE_BEFORE_TURN corner={corner_number} remaining_m={remaining_m:.3f} '
              f'threshold_m={self.turn_pause_distance_m:.3f}', flush=True)
        return self.pause_scan_for_corner(corner_number)

    def limit_turn_speed(self, speed, remaining):
        # Smoothly reduce the ceiling. A lower perception limit always wins.
        if self.scan_paused_corner is None:
            return speed
        u = min(1., max(0., remaining / max(self.turn_pause_distance_m, .001)))
        ceiling = .045 + (self.settings.cruise_mps - .045) * u*u*(3.-2.*u)
        if speed > 0.:
            self.approach_cap = min(self.approach_cap, ceiling, max(.045, speed))
            return min(speed, self.approach_cap)
        return speed

    def on_box_ready(self):
        self.settle()
        self.scan_session.wait_ready(self.hold_base)

    def send_checked(self, command, sensors, pose, **kwargs):
        # Ramp only the start of a corner rotation or the next forward move.
        # Never delay a stop or increase the planner's requested speed.
        if self.corner_ramp:
            axis, start = self.corner_ramp
            value = command.angular.z if axis == "yaw" else command.linear.x
            if value:
                now = time.monotonic()
                if start is None:
                    start = now
                u = min(1., (now-start)/.6)
                scale = u*u*(3.-2.*u)
                command.angular.z *= scale
                command.linear.x *= scale
                self.corner_ramp = (axis, start) if u < 1. else None
            else:
                self.corner_ramp = (axis, None)
        return super().send_checked(command, sensors, pose, **kwargs)

    def turn_to_next_face(self, corner_number, yaw):
        self.pause_scan_for_corner(corner_number)
        self.scan_session.pause_for_turn(self.hold_base)
        print(f'NAV_SCAN_TURN corner={corner_number} scan=paused', flush=True)
        self.corner_ramp = ("yaw", None)
        super().turn_to_next_face(corner_number, yaw)
        self.scan_session.resume_after_turn(self.hold_base)
        self.corner_ramp = ("forward", None)
        self.scan_paused_corner = None

    def on_box_finished(self, box):
        self.phase = 'finish_scan'
        self.settle()
        self.scan_session.finish(self.hold_base)
        print(f'NAV_SCAN_FINAL_CORNER_REACHED box={box.name} corner=1', flush=True)

    def return_home(self, return_pose):
        if not self.scan_session.complete:
            raise RuntimeError('Scanner stow was not confirmed')
        if not self.guard.stop_bridge(self.bridge, verify=True):
            raise RuntimeError('Could not confirm chassis stop before switching to the return bridge')
        self.bridge = None
        if self.guard.cutoff:
            raise RuntimeError('Inspection cancelled before return')
        self.guard.teleop_state = 'UNKNOWN'
        self.ramp.reset()
        self.bridge = self.guard.attach(str(self.return_bridge_path), self.scan_session.run,
                                        False, log_name='return-bridge.log')
        deadline = time.monotonic() + 4.
        while not self.guard.output.get_num_connections():
            if self.guard.cutoff or time.monotonic() >= deadline:
                raise RuntimeError('Return chassis bridge connection failed')
            exit_code = self.bridge.poll()
            if exit_code is not None:
                self._restart_return_bridge(exit_code)
                break
            time.sleep(.04)
        print('NAV_SCAN_RETURN_BRIDGE_READY', flush=True)
        super().return_home(return_pose)

    def run(self, boxes, return_pose):
        try:
            super().run(boxes, return_pose)
        except BaseException:
            if not self.scan_session.complete:
                self.scan_session.abort()
            raise
