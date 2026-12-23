"""Offline SITL test operator. Uses only the two visible GCS controls."""
import argparse
import http.client
import json
import re
import time

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('action',choices=['start','abort','disconnect'])
parser.add_argument('--live')
args=parser.parse_args()
display=None
if args.live:
    from live_panel import Panel
    display=Panel(args.live,lambda: request('POST','/abort',204))
host='127.0.0.1:8765'
headers={'Origin':'http://'+host}
def request(method,path,status=200):
    conn=http.client.HTTPConnection(host,timeout=2)
    try:
        conn.request(method,path,headers=headers)
        result=conn.getresponse()
        if status is None:
            if result.status not in (204,409):
                raise RuntimeError((method,path,result.status))
            return result.status
        assert result.status==status,(method,path,result.status)
        return result.read()
    finally:
        conn.close()

deadline=time.monotonic()+100
while True:
    if display:display.events()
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
    if display:
        display.update(data,request('GET','/camera.jpg') if data['rescue'] else None)
    if (not started and state.get('ready') and data['map']
            and (data['state'] or {}).get('ready') and data['rescue']):
        assert request('GET','/camera.jpg').startswith(b'\xff\xd8')
        # A readiness change between poll and POST must not authorize
        # flight. Recheck all observations before a fresh request.
        if request('POST','/start',None)==409:
            time.sleep(.3)
            continue
        request('POST','/start',409)
        started=True
        print('GCS start accepted, duplicate and unauthorized commands rejected',flush=True)
    if state.get('phase')=='navigate' and args.action!='start':
        if args.action=='abort':request('POST','/abort',204)
        print(args.action,flush=True)
        break
    time.sleep(.3)
assert started
