"""Offline SITL test operator. Uses only the two visible GCS controls."""
import argparse
import http.client
import json
import re
import time

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('action',choices=['start','abort','disconnect'])
args=parser.parse_args()
host='127.0.0.1:8765'
headers={'Origin':'http://'+host}
def request(method,path,status=200):
    conn=http.client.HTTPConnection(host,timeout=2)
    try:
        conn.request(method,path,headers=headers)
        result=conn.getresponse()
        assert result.status==status,(method,path,result.status)
        return result.read()
    finally:
        conn.close()

deadline=time.monotonic()+100
while True:
    try:
        html=request('GET','/').decode()
        break
    except OSError:
        if time.monotonic()>deadline:raise
        time.sleep(.25)
request('POST','/start',403)
headers['X-Drona']=re.search("const token='([a-f0-9]{48})'",html).group(1)
request('POST','/waypoint',404)
started=False
while time.monotonic()<deadline+480:
    try:
        data=json.loads(request('GET','/observations'))
    except OSError:
        if started:break
        raise
    state=data['mission'] or {}
    if not started and state.get('ready'):
        assert data['map'] and data['state']['ready'] and data['rescue']
        assert request('GET','/camera.jpg').startswith(b'\xff\xd8')
        request('POST','/start',204)
        request('POST','/start',409)
        started=True
        print('GCS start accepted, duplicate and unauthorized commands rejected',flush=True)
    if state.get('phase')=='navigate' and args.action!='start':
        if args.action=='abort':request('POST','/abort',204)
        print(args.action,flush=True)
        break
    time.sleep(.3)
assert started
