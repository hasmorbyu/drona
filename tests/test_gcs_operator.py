"""Exercise the test operator without a server or simulator."""
import json
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch, MagicMock


class OperatorTests(unittest.TestCase):
    def test_start_race_requires_new_ready_observation(self):
        html = ("const token='" + "a"*48 + "'").encode()
        def poll(ready):
            return json.dumps(dict(mission=dict(ready=True),state=dict(ready=ready),
                                   map={'width':1},rescue={'tags':[]})).encode()
        responses = iter([
            ('/',200,html),('/start',403,b''),('/waypoint',404,b''),
            ('/observations',200,poll(True)),('/camera.jpg',200,b'\xff\xd8'),
            ('/start',409,b''),('/observations',200,poll(False)),
            ('/observations',200,poll(True)),('/camera.jpg',200,b'\xff\xd8'),
            ('/start',204,b''),('/start',409,b'')])
        def connection(*args, **kwargs):
            try:
                path,status,body = next(responses)
            except StopIteration:
                raise ConnectionRefusedError()
            conn = MagicMock()
            conn.request.side_effect = lambda method,url,headers: self.assertEqual(url,path)
            conn.getresponse.return_value.status = status
            conn.getresponse.return_value.read.return_value = body
            return conn
        with patch('http.client.HTTPConnection',connection),patch('time.sleep'), \
             patch('sys.argv',['gcs_operator.py','start']):
            runpy.run_path(str(Path(__file__).with_name('gcs_operator.py')))
        self.assertIsNone(next(responses,None))
