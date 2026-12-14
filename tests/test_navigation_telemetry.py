"""Protocol requests improve observations; no fake state/watchdog relaxation."""
from pathlib import Path
import subprocess
import unittest
ROOT=Path(__file__).resolve().parents[1]

class ActualProtocolRequests(unittest.TestCase):
    def test_bounded_standard_heartbeat_requests_preserve_real_receive_pump(self):
        source=r'''
from unittest.mock import patch
from navigation.pilot import NavigationPilot, Pilot, mavutil
p=NavigationPilot.__new__(NavigationPilot);p.last_heartbeat_poll=0
calls=[];records=[]
p.command=lambda *a:calls.append(a)
p.record=lambda **k:records.append(k)
with patch.object(Pilot,'pump') as receive:
 for now in [10.,10.2,10.41]:
  with patch('navigation.pilot.time.monotonic',return_value=now):p.pump(.05)
 assert receive.call_count==3
assert calls==[(mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE,0)]*2,calls
assert len(records)==2 and all(x['event']=='HEARTBEAT_REQUEST' for x in records)
'''
        result=subprocess.run([str(ROOT/'.cache/px4-venv/bin/python'),'-c',source],cwd=ROOT,text=True,capture_output=True)
        self.assertEqual(result.returncode,0,result.stdout+result.stderr)
if __name__=='__main__':unittest.main()
