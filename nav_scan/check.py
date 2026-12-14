#!/usr/bin/env python3
"""Offline validation only: no ROS node, DDS participant, or robot commands."""
import ast
import json
import os
import shlex
from pathlib import Path
import subprocess
import sys
import tempfile
from config import ROOT,load,lio_map_directory
HERE=Path(__file__).resolve().parent

def main():
    cfg=load(sys.argv[1] if len(sys.argv)>1 else HERE/"config/task.json")
    for p in list(HERE.glob("*.py"))+list((HERE/"scanner").glob("*.py")):
        ast.parse(p.read_text(),filename=str(p))
    for name in ["scan_app.py","scan_engine.py"]:
        p=ROOT/"r1d-scan/r1d_scan"/name
        ast.parse(p.read_text(),filename=str(p))
    for p in HERE.glob("*.sh"):
        subprocess.run(["bash","-n",str(p)],check=True)
    binary=HERE/"build/r1d_bridge_navscan"
    if not binary.is_file():
        raise RuntimeError("Build integration bridge first: "+str(HERE/"build.sh"))
    return_bridge = ROOT / "ros_pkg_r1d/bridge_ws/devel/lib/r1d_bridge/r1d_bridge"
    for bridge in (binary, return_bridge):
        if not os.access(bridge, os.X_OK):
            raise RuntimeError("Missing executable chassis bridge: " + str(bridge))
        missing = subprocess.check_output(["ldd", str(bridge)], text=True)
        if "not found" in missing:
            raise RuntimeError(missing)
    print("LIO_MAP_DIRECTORY="+lio_map_directory(cfg))
    sys.path.insert(0,str(ROOT/"ros_pkg_r1d/command/g1"))
    from inspection import load_inspection_route
    boxes, _, return_pose = load_inspection_route(cfg["route_file"])
    for box in boxes:
        print(json.dumps(dict(task=cfg["name"],map_profile=cfg["navigation_profile"],
              approach=box.approach,scan_start_corner=1,scan_end_corner=1,
              visit_order=[1,2,3,4,1],corners=box.corners,scan_during_turn=False,
              pause_at_turn_waypoints=[2,3,4],
              turn_pause_distance_m=cfg["turn_pause_distance_m"],
              return_to_first=True, return_to_home=True,
              return_source="start_pose" if return_pose is None else "route"),ensure_ascii=False,indent=2))
    subprocess.run([sys.executable,"-B",str(HERE/"tests/test_workflow.py")],check=True,
                   env=dict(os.environ,PYTHONPATH=str(HERE)))
    subprocess.run([sys.executable,"-B",str(HERE/"tests/test_turn_approach.py")],check=True)
    docker=["docker"]
    if subprocess.run(docker+["info"],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL).returncode:
        docker=["sudo","-n","docker"]
    with tempfile.TemporaryDirectory(prefix="scan-pause-",dir=HERE/"runtime/tmp") as tmp:
        for test in ("test_scan_remote_policy.py","test_scan_pause.py"):
            subprocess.run(docker+["run","--rm","--network","none","--read-only",
                "--user",str(os.getuid())+":"+str(os.getgid()),
                "--entrypoint","/opt/venv/bin/python3",
                "--mount","type=bind,source="+str(ROOT)+",target=/work,readonly",
                "--mount","type=bind,source="+tmp+",target=/test-output",
                "-e","R1D_PAUSE_TEST_ROOT=/work","-e","R1D_PAUSE_TEST_OUTPUT=/test-output",
                cfg["image"],"-B","/work/nav_scan/tests/"+test],check=True)
    ros_env=ROOT/"ros_pkg_r1d/command/g1/environment.sh"
    import_probe="import run; print('NAV_SCAN_ENTRY_IMPORT_OK', run.__file__, 'motion_commands_published=0')"
    command=("source /opt/ros/noetic/setup.bash; source "+shlex.quote(str(ros_env))+
             "; source \"$G1_BUILD/pp_devel/setup.bash\" --extend; "
             "source \"$ROOT/bridge_ws/devel/setup.bash\" --extend; "
             "python3 -B -c "+shlex.quote(import_probe))
    subprocess.run(["bash","-c",command],cwd=HERE,
                   env=dict(os.environ,PYTHONDONTWRITEBYTECODE="1"),check=True)
    subprocess.run([sys.executable,"-B",str(HERE/"tests/test_launcher.py")],check=True)
    subprocess.run([str(HERE/"build/test_lift_receiver")],check=True)
    subprocess.run([str(HERE/"build/test_remote_policy")],check=True)
    print("OFFLINE_CHECK_OK motion_commands_published=0")
if __name__=="__main__":
    main()
