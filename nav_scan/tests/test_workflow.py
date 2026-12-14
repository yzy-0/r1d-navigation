"""Exercise production mission hooks and handshake failures without ROS or DDS."""
import json
from pathlib import Path
import sys
import tempfile
import time
import types
import unittest
from unittest.mock import Mock,patch

HERE=Path(__file__).resolve().parents[1]
HAS_SCANNER_RUNTIME = (HERE / 'session.py').is_file()
sys.path.insert(0,str(HERE))
sys.path.insert(0,str(HERE/"scanner"))
sys.path.append(str(HERE.parent/"r1d-scan/r1d_scan"))
class Twist: pass
geometry=types.ModuleType("geometry_msgs")
geometry.msg=types.ModuleType("geometry_msgs.msg")
geometry.msg.Twist=Twist

events=[]
class BaseMission:
    def __init__(self, guard, bridge, ramp, settings):
        self.guard=types.SimpleNamespace(inspection_direct_mode=False, cutoff=False,
            stop_bridge=Mock(side_effect=lambda *args, **kwargs: events.append("stop_scan_bridge") or True),
            attach=Mock(side_effect=lambda *args, **kwargs: events.append("attach_return_bridge")),
            output=types.SimpleNamespace(get_num_connections=lambda: 1))
        self.bridge=bridge
        self.ramp=types.SimpleNamespace(reset=lambda: None)
    def check_session(self):pass
    def turn_to_next_face(self, corner, yaw):
        self.rotate(yaw)
    def return_home(self, pose):
        events.append(("return_home", pose))
    def approach(self,b):events.append("approach")
    def find_start(self,b):events.append("find1");return 1,0
    def align_start(self,c,y):events.append("align1");return y
    def settle(self):events.append("stopped")
    def edge(self,b,index,c,y):
        events.append("edge"+str(index+1))
        if index < 3:
            self.on_turn_approach(index+2,0.75)
            self.on_turn_approach(index+2,0.50)
            events.append("remaining_edge"+str(index+1))
            self.on_turn_approach(index+2,0.20)
        return index+2,y+1
    def rotate(self,y):events.append("turn")
    def approach_box_face(self,*a,**kw):events.append("next_face");return 1
import ast
source = HERE.parent / "ros_pkg_r1d/command/g1/inspection_mission.py"
if not source.is_file():
    source = HERE.parent / "command/g1/inspection_mission.py"
tree = ast.parse(source.read_text(encoding="utf-8"))
mission = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "InspectionMission")
route = next(node for node in mission.body if isinstance(node, ast.FunctionDef) and node.name == "run")
namespace = {}
exec(compile(ast.Module(body=[route], type_ignores=[]), str(source), "exec"), namespace)
BaseMission.run = namespace["run"]
with patch.dict(sys.modules, {"geometry_msgs": geometry, "geometry_msgs.msg": geometry.msg,
                             "inspection_mission": types.SimpleNamespace(InspectionMission=BaseMission)}):
    from mission import NavigationScanMission

class FakeSession:
    command="navigate"
    started=False
    complete=False
    cfg={"turn_pause_distance_m":0.60}
    run=None
    def abort(self):self.command="abort"
    def wait_ready(self,hold):events.extend(["prepare","ready","start"])
    def request_turn_pause(self):events.append("pause")
    def pause_for_turn(self,hold):events.append("confirmed")
    def resume_after_turn(self,hold):events.append("resume")
    def finish(self,hold):
        events.extend(["finish_cycle","stowed"])
        self.complete=True

BOX = types.SimpleNamespace(name="test", corners=(1, 2, 3, 4))
HOME = ((0., 0.), 0.)

class WorkflowTest(unittest.TestCase):
    def setUp(self):events.clear()
    def test_scan_pauses_for_each_turn_and_resumes_afterward(self):
        nav=NavigationScanMission(None,None,None,None,FakeSession(),"/return-bridge")
        nav.run([BOX], HOME)
        self.assertEqual(events,["approach","find1","align1","stopped",
            "prepare","ready","start","edge1","pause","remaining_edge1","confirmed","turn","resume","next_face",
            "edge2","pause","remaining_edge2","confirmed","turn","resume","next_face",
            "edge3","pause","remaining_edge3","confirmed","turn","resume","next_face",
            "edge4","stopped","finish_cycle","stowed","stop_scan_bridge","attach_return_bridge",
            ("return_home", HOME)])
        self.assertEqual(events.count("prepare"),1)
        self.assertEqual(events.count("pause"),3)
        self.assertEqual(events.count("resume"),3)
    def test_return_bridge_is_never_started_when_stow_fails(self):
        scanner = FakeSession()
        scanner.finish = Mock(side_effect=RuntimeError("stow failed"))
        nav = NavigationScanMission(None, None, None, None, scanner, "/return-bridge")
        with self.assertRaisesRegex(RuntimeError, "stow failed"):
            nav.run([BOX], HOME)
        self.assertIn("edge4", events)
        nav.guard.attach.assert_not_called()
        self.assertEqual(scanner.command, "abort")

    def test_return_bridge_is_never_started_without_verified_stop(self):
        scanner = FakeSession()
        nav = NavigationScanMission(None, None, None, None, scanner, "/return-bridge")
        nav.guard.stop_bridge.side_effect = None
        nav.guard.stop_bridge.return_value = False
        with self.assertRaisesRegex(RuntimeError, "confirm chassis stop"):
            nav.run([BOX], HOME)
        self.assertTrue(scanner.complete)
        nav.guard.attach.assert_not_called()

    def test_return_leg_restarts_exited_bridge_and_keeps_return_active(self):
        scanner = FakeSession()
        scanner.complete = True
        scanner.run = "/tmp/test-return"
        scanner.tick = Mock()
        nav = NavigationScanMission(None, types.SimpleNamespace(poll=lambda: 17), None,
                                    None, scanner, "/return-bridge")
        nav.phase = "return_home"
        nav.guard.nav_execution = {"goal_source_stamp_ns": "1234"}
        nav.guard.local_state = Mock(side_effect=RuntimeError("no pose fixture"))
        nav.guard.perception = Mock()
        replacement = types.SimpleNamespace(poll=lambda: None)
        nav.guard.attach.side_effect = None
        nav.guard.attach.return_value = replacement

        nav.check_session()

        self.assertIs(nav.bridge, replacement)
        nav.guard.attach.assert_called_once_with(
            "/return-bridge", "/tmp/test-return", False,
            log_name="return-bridge-restart-1.log")
        self.assertEqual(nav.return_bridge_restarts, 1)
        self.assertIsNone(nav.return_bridge_disconnected_since)
        scanner.tick.assert_not_called()

    def test_stowed_scanner_is_not_polled_during_return(self):
        scanner = FakeSession()
        scanner.complete = True
        scanner.command = "finish"
        scanner.tick_control = Mock()
        nav = NavigationScanMission(None, types.SimpleNamespace(poll=lambda: None), None,
                                    None, scanner, "/return-bridge")
        nav.phase = "return_home"

        nav.check_session()

        scanner.tick_control.assert_not_called()

    def test_return_leg_stops_after_bounded_bridge_restarts(self):
        scanner = FakeSession()
        scanner.complete = True
        nav = NavigationScanMission(None, types.SimpleNamespace(poll=lambda: 9), None,
                                    None, scanner, "/return-bridge")
        nav.phase = "return_home"
        nav.return_bridge_restarts = nav.return_bridge_restart_limit
        with self.assertRaisesRegex(RuntimeError, "exited repeatedly.*last_exit_code=9"):
            nav.check_session()
        nav.guard.attach.assert_not_called()

    def test_return_bridge_startup_exit_is_recovered_before_sending_home_goal(self):
        scanner = FakeSession()
        scanner.complete = True
        scanner.run = "/tmp/test-return"
        nav = NavigationScanMission(None, types.SimpleNamespace(poll=lambda: None), None,
                                    None, scanner, "/return-bridge")
        exited = types.SimpleNamespace(poll=lambda: 23)
        replacement = types.SimpleNamespace(poll=lambda: None)
        bridges = iter((exited, replacement))
        nav.guard.attach.side_effect = lambda *args, **kwargs: next(bridges)
        nav.guard.output.get_num_connections = Mock(side_effect=(0, 1))

        nav.return_home(HOME)

        self.assertIs(nav.bridge, replacement)
        self.assertEqual(nav.return_bridge_restarts, 1)
        self.assertIn(("return_home", HOME), events)

    def test_sixty_cm_threshold_and_single_pause_per_corner(self):
        nav=NavigationScanMission(None,None,None,None,FakeSession(),"/return-bridge")
        for distance in (float("inf"),float("nan"),0.80,0.601):
            self.assertFalse(nav.on_turn_approach(2,distance))
        self.assertNotIn("pause",events)
        self.assertTrue(nav.on_turn_approach(2,0.60))
        for distance in (0.49,0.70,0.20,0.0):
            self.assertFalse(nav.on_turn_approach(2,distance))
        nav.turn_to_next_face(2, 0.)
        self.assertEqual(events.count("pause"),1)
    def test_configured_distance_and_arrival_fallback(self):
        scanner=FakeSession()
        scanner.cfg={"turn_pause_distance_m":0.25}
        nav=NavigationScanMission(None,None,None,None,scanner,"/return-bridge")
        self.assertFalse(nav.on_turn_approach(2,0.50))
        self.assertTrue(nav.on_turn_approach(2,0.25))
        nav.turn_to_next_face(2, 0.)
        self.assertEqual(events.count("pause"),1)
        nav.turn_to_next_face(3, 0.)
        self.assertEqual(events.count("pause"),2)
    def test_pause_failure_prevents_remaining_travel_and_turn(self):
        scanner=FakeSession()
        scanner.request_turn_pause=Mock(side_effect=RuntimeError("scanner did not pause"))
        nav=NavigationScanMission(None,None,None,None,scanner,"/return-bridge")
        with self.assertRaisesRegex(RuntimeError,"scanner did not pause"):
            nav.run([BOX], HOME)
        self.assertEqual(scanner.command,"abort")
        self.assertIsNone(nav.scan_paused_corner)
        self.assertNotIn("remaining_edge1",events)
        self.assertNotIn("turn",events)
    def test_preparation_failure_never_enters_first_edge(self):
        scanner=FakeSession()
        def fail(hold):raise RuntimeError("arm not ready")
        scanner.wait_ready=fail
        scanner.tick_control=Mock()
        nav=NavigationScanMission(None,None,None,None,scanner,"/return-bridge")
        with self.assertRaises(RuntimeError):
            nav.run([BOX], HOME)
        self.assertEqual(scanner.command,"abort")
        self.assertNotIn("edge1",events)
    @unittest.skipUnless(HAS_SCANNER_RUNTIME, 'requires the deployed scanner runtime')
    def test_status_wrong_session_and_stale(self):
        from protocol import read_status, write_status
        with tempfile.TemporaryDirectory(dir=HERE/"runtime/tmp") as tmp:
            p=Path(tmp)/"control.json"
            write_status(p,"correct",command="start")
            self.assertEqual(read_status(p,"correct")["command"],"start")
            with self.assertRaises(RuntimeError):read_status(p,"other")
            data=json.loads(p.read_text());data["heartbeat"]=time.monotonic()-2
            p.write_text(json.dumps(data))
            with self.assertRaises(RuntimeError):read_status(p,"correct")
    @unittest.skipUnless(HAS_SCANNER_RUNTIME, 'requires the deployed scanner runtime')
    def test_final_completion_requires_stow_report(self):
        from session import ScanSession
        from protocol import write_status
        scanner=object.__new__(ScanSession)
        scanner.command="start";scanner.cfg={"finish_timeout_s":2}
        scanner.token="token";scanner.last_write=0
        scanner.complete=False;scanner.log=Mock()
        scanner.tick_control=Mock()
        scanner.process=types.SimpleNamespace(poll=lambda:0)
        with tempfile.TemporaryDirectory(dir=HERE/"runtime/tmp") as tmp:
            scanner.run=Path(tmp)
            (scanner.run/"scan").mkdir()
            write_status(scanner.run/"scanner.json","token",phase="stowed")
            report=scanner.run/"scan/continuous_report.json"
            report.write_text(json.dumps({"complete":False}))
            with self.assertRaises(RuntimeError):scanner.finish(lambda:None)
            self.assertFalse(scanner.complete)
            report.write_text(json.dumps({"complete":True}))
            scanner.finish(lambda:None)
            self.assertTrue(scanner.complete)


@unittest.skipUnless(HAS_SCANNER_RUNTIME, 'requires the deployed scanner runtime')
class HandshakeTest(unittest.TestCase):
    def setUp(self):
        transport = patch.dict(sys.modules, {"transport": types.SimpleNamespace(ControlFault=RuntimeError)})
        transport.start()
        self.addCleanup(transport.stop)

    def test_spawned_feedback_import_does_not_start_scanner(self):
        import runpy
        fake=types.SimpleNamespace(main=Mock())
        with patch.dict(sys.modules,{"scan_loop":fake}):
            runpy.run_path(str(HERE/"scanner/entry.py"),run_name="__mp_main__")
        fake.main.assert_not_called()

    def test_host_ready_start_and_timeout(self):
        from session import ScanSession
        session=object.__new__(ScanSession)
        session.cfg={"prepare_timeout_s":1.}
        session.run=HERE/"runtime"
        session.start=Mock()
        statuses=iter([{"phase":"preparing"},{"phase":"ready","ready":True},{"phase":"scanning"}])
        session.tick=lambda **kw: next(statuses) if not kw else None
        held=[]
        session.wait_ready(lambda:held.append(True))
        self.assertEqual(session.command,"start")
        self.assertTrue(held)
        session.cfg["prepare_timeout_s"]=0.
        with self.assertRaises(RuntimeError):session.wait_ready(lambda:None)

    def test_turn_pause_and_resume_wait_for_scanner_acknowledgements(self):
        from session import ScanSession
        session=object.__new__(ScanSession)
        session.cfg={"turn_pause_timeout_s":1.,"turn_resume_timeout_s":1.}
        session.command="scanning"
        session.last_write=0.
        session.tick=Mock(side_effect=[None,{"phase":"pausing"},{"phase":"paused"},
                                       None,{"phase":"resuming"},{"phase":"scanning"}])
        held=[]
        session.pause_for_turn(lambda:held.append("hold"))
        self.assertEqual(session.command,"pause")
        session.resume_after_turn(lambda:held.append("hold"))
        self.assertEqual(session.command,"resume")
        self.assertEqual(held,["hold","hold"])

    def test_scanner_measured_ready_requires_start(self):
        import os
        import threading
        sys.path.insert(0,str(HERE/"scanner"))
        from integration import ScanContext,NavigationConfirmation
        import integration
        from protocol import read_status, write_status
        with tempfile.TemporaryDirectory(dir=HERE/"runtime/tmp") as tmp:
            directory=Path(tmp)
            with patch.dict(os.environ,{"R1D_NS_SESSION":tmp,"R1D_NS_TOKEN":"token"}):
                write_status(directory/"control.json","token",command="prepare")
                integration._context=ScanContext()
                integration._context.graceful_stop=threading.Event()
                confirmation=NavigationConfirmation()
                confirmation.begin(time.monotonic())
                self.assertEqual(read_status(directory/"scanner.json","token")["phase"],"ready")
                self.assertFalse(confirmation.poll(time.monotonic()))
                write_status(directory/"control.json","token",command="start")
                integration._context.last_poll=0.
                self.assertTrue(confirmation.poll(time.monotonic()))
                write_status(directory/"control.json","token",command="finish")
                integration._context.last_poll=0.
                integration._context.update()
                self.assertTrue(integration._context.graceful_stop.is_set())
                write_status(directory/"control.json","token",command="abort")
                integration._context.last_poll=0.
                with self.assertRaises(RuntimeError):integration._context.update()
        integration._context=None

    def test_lift_only_udp_and_explicit_stop(self):
        import os,socket
        from integration import LiftRequestPublisher
        import integration
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as receiver:
            receiver.bind(("127.0.0.1",0))
            receiver.settimeout(1.)
            port=receiver.getsockname()[1]
            with patch.dict(os.environ,{"R1D_NS_LIFT_PORT":str(port),"R1D_NS_TOKEN":"token"}):
                previous=integration._context
                integration._context=types.SimpleNamespace(update=lambda:None)
                link=types.SimpleNamespace(assert_exclusive=Mock(),report=lambda:{})
                publisher=LiftRequestPublisher(link,HERE)
                axes=lambda **kw:types.SimpleNamespace(x=kw.get("x",0.),y=0.,z=kw.get("z",0.))
                message=types.SimpleNamespace(linear=axes(z=.4),angular=axes())
                self.assertTrue(publisher.Write(message))
                packet=receiver.recv(256).decode().split()
                self.assertEqual(packet[0],"token")
                self.assertAlmostEqual(float(packet[2]),.4)
                message.linear.x=.1
                with self.assertRaises(RuntimeError):publisher.Write(message)
                publisher.Stop()
                packet=receiver.recv(256).decode().split()
                self.assertEqual(packet[2:],[ "0.000000000","1"])
                publisher.Close()
                integration._context=previous

if __name__=="__main__":
    unittest.main()
