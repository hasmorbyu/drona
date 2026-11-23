#!/usr/bin/env python3
"""Read-only loopback MAVLink observations and message-rate requests; never arms."""
import argparse,json,math,time
from pathlib import Path
from pymavlink import mavutil
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--duration',type=float,default=12);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
if not 0<a.duration<=120:p.error('duration must be (0,120]')
a.output.mkdir(parents=True,exist_ok=True)
conn=mavutil.mavlink_connection('udpin:127.0.0.1:14540',source_system=245)
start=time.monotonic();heartbeat=0;requested=False;counts={};latest={};quality=[]
def serial(x):
 if isinstance(x,float) and not math.isfinite(x):return None
 if isinstance(x,dict):return {k:serial(v) for k,v in x.items()}
 if isinstance(x,list):return [serial(v) for v in x]
 return x
try:
 with (a.output/'state.jsonl').open('w') as log:
  while time.monotonic()-start<a.duration:
   now=time.monotonic()
   if now-heartbeat>.5:
    conn.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,mavutil.mavlink.MAV_AUTOPILOT_INVALID,0,0,0);heartbeat=now
   m=conn.recv_match(blocking=True,timeout=.05)
   if not m or m.get_srcSystem()!=1 or m.get_srcComponent()!=1:continue
   if not requested:
    for msgid in [32,30,106,132,230]:conn.mav.command_long_send(1,1,mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,0,msgid,50000,0,0,0,0,0)
    requested=True
   if m.get_type() in ['HEARTBEAT','ESTIMATOR_STATUS','OPTICAL_FLOW_RAD','DISTANCE_SENSOR','LOCAL_POSITION_NED','ATTITUDE','STATUSTEXT']:
    d=serial(m.to_dict());latest[m.get_type()]=d;counts[m.get_type()]=counts.get(m.get_type(),0)+1
    log.write(json.dumps({'wall_elapsed':now-start,'message':d},allow_nan=False)+'\n')
    if m.get_type()=='OPTICAL_FLOW_RAD':quality.append(m.quality)
finally:conn.close()
r={'scope':'Read-only PX4 sensor/health probe; no flight verdict','counts':counts,'latest':latest,'flow_quality_max':max(quality,default=None),'flow_positive_samples':sum(q>0 for q in quality)}
(a.output/'summary.json').write_text(json.dumps(r,indent=2,allow_nan=False)+'\n');print(json.dumps(r,indent=2))
