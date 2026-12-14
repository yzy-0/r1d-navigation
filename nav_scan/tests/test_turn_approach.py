"""Exercise the production edge loop with synthetic poses and box observations."""
import ast
from collections import deque
import contextlib
import io
import math
from pathlib import Path
import time
from types import SimpleNamespace
import unittest

import numpy as np

from test_workflow import NavigationScanMission,FakeSession,source


class Face:
    stamp=100.0
    yaw=0.0
    def __init__(self,*args): pass
    def distance(self,position):return 0.0
    def gap(self,position,yaw):return 0.25


class Run:
    def __init__(self,target,*args,**kwargs):
        self.target=target
        self.control_gap=0.25
    def remaining(self,position):return round(self.target[0]-position[0],6)
    def motion(self,*args):return 0.1,0.0


class Command:
    def __init__(self):
        self.linear=SimpleNamespace(x=0.0)
        self.angular=SimpleNamespace(z=0.0)


class TurnApproachTest(unittest.TestCase):
    def run_edge(self,index=0,confirmed_after=1,integrated=True):
        scanner=FakeSession()
        scanner.cfg={"turn_pause_distance_m":0.6}
        nav=NavigationScanMission(None,None,None,None,scanner,"/return-bridge")
        nav.guard.edge_surface=Face()
        nav.pose_epoch=0
        nav.last_scan_sample=None
        nav.settings=SimpleNamespace(offset=0.25,corner_advance_m=0.05,cruise_mps=0.25,
            target_gap_m=0.25,gap_band=(0.18,0.34),scan_grace_s=0.5,
            gap_min_m=0.18,gap_max_m=0.34)
        trace=[]
        remaining=iter([0.70,0.61,0.60,0.48,0.25,0.02])
        count=[0]
        position=[(0.0,0.0)]
        current=[0.0]

        def read():
            try:current[0]=next(remaining)
            except StopIteration:raise AssertionError("Production edge loop did not reach the target")
            count[0]+=1
            position[0]=(1.0-current[0],0.0)
            trace.append(("read",current[0]))
            feedback=SimpleNamespace(twist=SimpleNamespace(linear=SimpleNamespace(x=0.1)))
            return {"feedback":feedback},(100.0,position[0],0.0)

        def pause():
            trace.append(("pause",current[0]))

        scanner.request_turn_pause=pause
        nav.read=read
        nav.scan=lambda:(100.0,(0.0,0.0),[])
        nav.observe_surface=lambda *args:Face()
        nav.fresh_surface=lambda face:True
        nav.wait_for_surface=lambda *args,**kwargs:True
        nav.resume=lambda *args:None
        nav.hold=lambda *args:None
        nav.send_checked=lambda *args,**kwargs:trace.append(("drive",current[0]))
        nav.settle=lambda:(100.0,position[0],0.0)
        if not integrated:
            nav.on_turn_approach=lambda *_: False

        # Compile the actual deployed edge method so the test executes its target
        # selection, early hook, refresh, and arrival logic without ROS hardware.
        path=source
        tree=ast.parse(path.read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=="InspectionMission")
        method=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=="edge")
        code=ast.Module(body=[method],type_ignores=[])
        namespace=dict(deque=deque,np=np,math=math,time=time,Twist=Command,EdgeRun=Run,Surface=Face,
            BODY_FRONT=0.4,MIN_CORNER_FINISH_DISTANCE_M=0.3,CORNER_FINISH_SPEED_MPS=0.08,
            rospy=SimpleNamespace(Time=SimpleNamespace(now=lambda:SimpleNamespace(to_sec=lambda:100.0))),
            direction=lambda yaw:np.array([1.0,0.0]),left=lambda yaw:np.array([0.0,1.0]),
            face_stopping_distance=lambda speed:0.0,
            supported_face_station=lambda *args,**kwargs:1.0,
            fit_face=lambda *args,**kwargs:SimpleNamespace(yaw=math.pi/2),
            face_intersection=lambda *args:(1.0,0.0),face_end=lambda *args,**kwargs:(1.0,0.0),
            confirmed_corner=lambda samples:(1.0,0.0) if count[0]>=confirmed_after else None,
            outside_turn=lambda *args,**kwargs:(1.0,0.0),angle_delta=lambda a,b:a-b)
        exec(compile(code,str(path),"exec"),namespace)
        with contextlib.redirect_stdout(io.StringIO()):
            namespace["edge"](nav,SimpleNamespace(name="test", corners=(1, 2, 3, 4)),index,np.array([0.0,0.0]),0.0)
        return trace

    def test_pause_at_sixty_cm_without_stopping_and_finish_remaining_travel(self):
        trace=self.run_edge()
        self.assertEqual([r for event,r in trace if event=="pause"],[0.6])
        paused=trace.index(("pause",0.6))
        # Refresh perception after requesting the scanner pause, then continue
        # from the newly measured remaining distance.
        resumed_drives=[entry for entry in trace[paused+1:] if entry[0]=="drive"]
        self.assertEqual(resumed_drives[0],("drive",0.48))
        self.assertIn(("drive",0.25),trace[paused+1:])

    def test_cap_cannot_rebound_after_perception_slowdown(self):
        nav=NavigationScanMission(None,None,None,None,FakeSession(),"/return-bridge")
        nav.settings=SimpleNamespace(cruise_mps=.25)
        nav.on_turn_approach(2,.6)
        values=[nav.limit_turn_speed(v,d) for v,d in
                [(.25,.6),(.25,.45),(.08,.4),(.25,.31),(.25,.1),(.0,.06)]]
        self.assertEqual(values,sorted(values,reverse=True))
        self.assertLess(values[1],.25)
        self.assertEqual(values[3],.08)
        self.assertEqual(values[-1],0.)

    def test_provisional_edge_target_does_not_trigger_early_pause(self):
        trace=self.run_edge(confirmed_after=3)
        self.assertEqual([r for event,r in trace if event=="pause"],[0.6])

    def test_pause_before_corner_four(self):
        trace=self.run_edge(index=2)
        self.assertEqual([r for event,r in trace if event=="pause"],[0.6])

    def test_final_waypoint_does_not_pause_for_a_turn(self):
        trace=self.run_edge(index=3)
        self.assertFalse(any(event=="pause" for event,_ in trace))

    def test_navigation_without_scanner_hook_keeps_driving(self):
        trace=self.run_edge(integrated=False)
        self.assertFalse(any(event=="pause" for event,_ in trace))
        self.assertIn(("drive",0.6),trace)


if __name__=="__main__":
    unittest.main()
