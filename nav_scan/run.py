#!/usr/bin/env python3
"""Use the existing guard and algorithms, replacing only mission coordination."""
import json
import os
from pathlib import Path
import signal
import sys
import time
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
sys.path.insert(0,str(ROOT/"ros_pkg_r1d/command/g1"))
sys.path.insert(0,str(ROOT/"ros_pkg_r1d/command"))
sys.path.insert(0,str(HERE))
from config import load
from session import ScanSession
from mission import NavigationScanMission
import drive_guard

def main():
    cfg=load(sys.argv[1])
    run=Path(sys.argv[2]).resolve()
    return_bridge = ROOT / "ros_pkg_r1d/bridge_ws/devel/lib/r1d_bridge/r1d_bridge"
    if not os.access(return_bridge, os.X_OK):
        raise RuntimeError("Missing executable return chassis bridge: " + str(return_bridge))
    session=ScanSession(cfg,run)
# DIAG_BEGIN
    os.environ["R1D_NS_FRAME_CAPTURE"]=str(run/"lowstate_cpp.jsonl")
    crc_capture=None
    try:
        from frame_capture_launcher import FrameCaptureSession
        crc_capture=FrameCaptureSession(cfg,run,session.docker)
        crc_capture.start()
    except Exception as exc:
        print("NAVSCAN_REFERENCE_CAPTURE_ERROR "+type(exc).__name__,flush=True)
# DIAG_END
    os.environ.update(R1D_NS_TOKEN=session.token,R1D_NS_LIFT_PORT=str(cfg["lift_port"]),
                      R1D_NS_NETWORK=cfg["network"])
    class Mission(NavigationScanMission):
        def __init__(self,guard,bridge,ramp,settings):
            super().__init__(guard, bridge, ramp, settings, session, return_bridge)
    drive_guard.InspectionMission=Mission
    sys.argv=[str(ROOT/"ros_pkg_r1d/command/g1/drive_guard.py"),"drive",
              str(HERE/"build/r1d_bridge_navscan"),str(run),"--inspect",cfg["route_file"]]
    code=1
    try:
        code=drive_guard.main()
        return code
    finally:
        session.close()
# DIAG_BEGIN
        if crc_capture is not None:crc_capture.close()
# DIAG_END
        (run/"result.json").write_text(json.dumps(dict(exit_code=code,scan_complete=session.complete,
             config=cfg,finished_at=time.time()),ensure_ascii=False,indent=2)+"\n")
if __name__=="__main__":
    raise SystemExit(main())
