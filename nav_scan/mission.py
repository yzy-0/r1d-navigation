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
        self.turn_pause_distance_m = float(session.cfg.get('turn_pause_distance_m', .50))
        self.scan_paused_corner = None

    def check_session(self):
        super().check_session()
        if (self.scan_session.started and not self.scan_session.complete
                and getattr(self.guard, 'teleop_state', 'AUTO') != 'AUTO'):
            raise RuntimeError('Remote takeover interrupted integrated task')
        if self.scan_session.command == 'finish':
            self.scan_session.tick_control()
        else:
            self.scan_session.tick()

    def hold_base(self):
        self.read()
        self.send(Twist())

    def pause_scan_for_corner(self, corner_number):
        if self.scan_paused_corner == corner_number:
            return False
        self.scan_session.pause_for_turn(self.hold_base)
        self.scan_paused_corner = corner_number
        return True

    def on_turn_approach(self, corner_number, remaining_m):
        if (self.scan_paused_corner == corner_number or not math.isfinite(remaining_m)
                or remaining_m > self.turn_pause_distance_m):
            return False
        print(f'NAV_SCAN_PAUSE_BEFORE_TURN corner={corner_number} remaining_m={remaining_m:.3f} '
              f'threshold_m={self.turn_pause_distance_m:.3f}', flush=True)
        return self.pause_scan_for_corner(corner_number)

    def on_box_ready(self):
        self.settle()
        self.scan_session.wait_ready(self.hold_base)

    def turn_to_next_face(self, corner_number, yaw):
        self.pause_scan_for_corner(corner_number)
        print(f'NAV_SCAN_TURN corner={corner_number} scan=paused', flush=True)
        super().turn_to_next_face(corner_number, yaw)
        self.scan_session.resume_after_turn(self.hold_base)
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
            if (self.guard.cutoff or self.bridge.poll() is not None
                    or time.monotonic() >= deadline):
                raise RuntimeError('Return chassis bridge connection failed')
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
