"""Demo lifecycle gates must not bypass sensors or fill a fresh root directory."""
import json
from pathlib import Path
import tempfile
import unittest
import subprocess
from infra.demo_phase2 import log_path,viewer_ready

class Phase2Demo(unittest.TestCase):
    def test_runtime_console_is_outside_fresh_evidence_directory(self):
        run=Path('/tmp/evidence/demo-unique')
        self.assertEqual(log_path(run,'demo-runtime'),run.parent/'demo-unique.demo-runtime.log')
        self.assertFalse(log_path(run,'demo-runtime').is_relative_to(run))
        self.assertTrue(log_path(run,'demo-rviz').is_relative_to(run))
    def test_real_heartbeat_request_does_not_invent_received_state(self):
        root=Path(__file__).resolve().parents[1]
        code=r"""
import sys
sys.path.insert(0,'infra')
from unittest.mock import Mock,patch
from flight_gps_denied import Pilot,mavutil
p=Pilot.__new__(Pilot);p.last_heartbeat=0;p.state={};p.record=Mock();p.conn=Mock()
now=[10.]
def receive(**kwargs):now[0]+=.1;return None
p.conn.recv_match.side_effect=receive
with patch('flight_gps_denied.time.monotonic',side_effect=lambda:now[0]):p.pump(.05)
a=p.conn.mav.command_long_send.call_args.args
assert a[2]==mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE and a[4]==0,a
assert p.state=={},'No received state may be fabricated by requesting heartbeat'
assert p.record.call_args.kwargs=={'event':'HEARTBEAT_REQUEST','message_id':0}
"""
        r=subprocess.run([str(root/'.cache/px4-venv/bin/python'),'-c',code],cwd=root,text=True,capture_output=True)
        self.assertEqual(r.returncode,0,r.stdout+r.stderr)
    def make(self,root,path,value):
        p=root/path;p.parent.mkdir(parents=True,exist_ok=True);p.write_text(json.dumps(value))
    def test_no_viewers_before_actual_sensor_and_map_readiness(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            self.assertFalse(viewer_ready(root,'hover'))
            self.make(root,'sensor-health.json',{'pass':False})
            self.make(root,'mapping-observation/status.json',{'ready':True})
            self.assertFalse(viewer_ready(root,'hover'))
            self.make(root,'sensor-health.json',{'pass':True})
            self.assertFalse(viewer_ready(root,'hover'))
            self.make(root,'flight/mavlink.jsonl',{'phase':'takeoff'})
            self.assertFalse(viewer_ready(root,'hover'))
            self.make(root,'flight/mavlink.jsonl',{'phase':'hover'})
            self.assertTrue(viewer_ready(root,'hover'))
            self.make(root,'mapping-observation/status.json',{'ready':False})
            self.assertFalse(viewer_ready(root,'hover'))
    def test_explicit_sensor_stage_still_requires_passed_all_stream_gate(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            self.make(root,'sensor-health.json',{'pass':True})
            self.make(root,'mapping-observation/status.json',{'ready':True})
            self.assertTrue(viewer_ready(root,'sensors'))
            self.make(root,'sensor-health.json',{'pass':False})
            self.assertFalse(viewer_ready(root,'sensors'))
if __name__=='__main__':unittest.main()
