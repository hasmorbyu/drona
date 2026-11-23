#!/usr/bin/env python3
"""Summarize actual Phase 1 MAVLink probe logs; does not infer physics acceptance."""
import argparse,json,math
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('log',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
rows=[json.loads(x) for x in a.log.read_text().splitlines() if x.strip()]
result={'source':'PX4 MAVLink estimates; independent physics evaluator required','results':[x for x in rows if 'result'in x],'phases':{}}
for phase in sorted({x['phase']for x in rows}):
 ps=[x['message']for x in rows if x['phase']==phase and x.get('message',{}).get('mavpackettype')=='LOCAL_POSITION_NED'];ats=[x['message']for x in rows if x['phase']==phase and x.get('message',{}).get('mavpackettype')=='ATTITUDE']
 summary={}
 if ps:summary={'position_samples':len(ps),'x_range':[min(q['x']for q in ps),max(q['x']for q in ps)],'z_range':[min(q['z']for q in ps),max(q['z']for q in ps)],'max_xy_speed_m_s':max(math.hypot(q['vx'],q['vy'])for q in ps),'last_position_ned':[ps[-1][k]for k in ['x','y','z']]}
 if ats:summary['last_yaw_ned_rad']=ats[-1]['yaw']
 result['phases'][phase]=summary
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(result,indent=2)+'\n');print(a.output)
