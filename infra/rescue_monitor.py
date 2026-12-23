#!/usr/bin/env python3
"""Offline development monitor for navigation and rescue observation files."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import secrets
import time
from pathlib import Path


PAGE = b"""<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>DRONA Rescue Monitor</title><style>
body{background:#102221;color:#eef4ec;font:16px system-ui;margin:0 auto;padding:24px;max-width:1100px}
h1{margin-top:0}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:18px}
section{background:#1b3430;padding:16px;border-radius:8px}canvas,img{width:100%;max-height:440px;object-fit:contain}
canvas{image-rendering:pixelated;background:#35413d}p{color:#c0d3c8}
button{font:inherit;padding:12px 24px;margin-right:12px;border:0;border-radius:6px;background:#79e3ae}
button:disabled{opacity:.45}#abort{background:#ff927c}button:focus-visible{outline:3px solid white}
@media(max-width:700px){#start{display:none}}
</style><h1>DRONA Rescue Monitor</h1><p id="status" role="status">Waiting for observations</p>
<p id="flight"></p><div id="controls" hidden>
<button id="start" disabled>Start mission</button><button id="abort">Abort and land</button>
<span role="alert" id="notice"></span></div><main><section><h2>Live map</h2><canvas id="map" aria-label="Occupancy grid"></canvas>
<p id="tags"></p></section><section><h2>Forward camera</h2>
<img id="camera" alt="Latest forward camera frame"></section></main>
<script>
const canvas=document.querySelector('#map'), ctx=canvas.getContext('2d');
const token='__TOKEN__', start=document.querySelector('#start'), abort=document.querySelector('#abort');
const notice=document.querySelector('#notice');
document.querySelector('#controls').hidden=!token;
async function command(action){
  start.disabled=true;
  try{
    const result=await fetch('/'+action,{method:'POST',headers:{'X-Drona':token}});
    notice.textContent=result.ok ? action+' requested' : 'Request rejected. Check mission state.';
  }catch{notice.textContent='Link unavailable. Use the supervisor terminal to abort.'}
}
start.onclick=()=>command('start');abort.onclick=()=>command('abort');
async function poll() {
  try {
    const response=await fetch('/observations',{cache:'no-store',headers:{'X-Drona':token},signal:AbortSignal.timeout(1800)});
    if(!response.ok) throw Error('unavailable');
    const {map,state,rescue,mission}=await response.json();
    start.disabled=!(mission && mission.ready && state && state.ready && rescue);
    document.querySelector('#flight').textContent=mission ?
      [mission.policy,mission.phase,Math.floor(mission.elapsed)+' s','Battery '+(mission.battery==null?'unknown':mission.battery+'%'),'Local link active',state && state.map_pose ? 'XY '+state.map_pose.slice(0,2).map(x=>x.toFixed(2)).join(', ')+' m':'Pose unavailable'].join(' | ') : '';
    if(!rescue) document.querySelector('#camera').removeAttribute('src');
    document.querySelector('#status').textContent = state && state.ready
      ? 'Navigation observations ready' : 'Waiting for healthy navigation observations';
    const tags=(rescue && rescue.tags)||[];
    document.querySelector('#tags').textContent=tags.length
      ? 'Grid tags '+tags.map(tag=>tag.grid_box.join(', ')).join(' / ') : 'Awaiting grid tags';
    if(rescue) document.querySelector('#camera').src='/camera.jpg?t='+rescue.stamp_sim_s;
    if(!map) return;
    canvas.width=map.width; canvas.height=map.height;
    const pixels=ctx.createImageData(map.width,map.height);
    map.data.forEach((value,i)=>{
      const p=((map.height-1-Math.floor(i/map.width))*map.width+i%map.width)*4;
      const c=value<0?104:value>=50?19:230;
      pixels.data.set([c,c,c,255],p);
    });
    ctx.putImageData(pixels,0,0);
    const [ox,oy]=map.origin.position, [,,z,w]=map.origin.quaternion_xyzw;
    const angle=Math.atan2(2*z*w,1-2*z*z);
    const point=(xy,color)=>{
      const [x,y]=[xy[0]-ox,xy[1]-oy];
      const gx=(Math.cos(angle)*x+Math.sin(angle)*y)/map.resolution;
      const gy=(-Math.sin(angle)*x+Math.cos(angle)*y)/map.resolution;
      ctx.beginPath();ctx.arc(gx,map.height-gy,Math.max(2,.14/map.resolution),0,2*Math.PI);
      ctx.fillStyle=color;ctx.fill();
    };
    if(state && state.map_pose) point(state.map_pose,'#0b8cff');
    tags.forEach(tag=>point(tag.xy,'#ff5a35'));
  } catch {
    start.disabled=true;
    document.querySelector('#flight').textContent='Link lost';
    document.querySelector('#camera').removeAttribute('src');
    document.querySelector('#status').textContent='Observation feed unavailable';
  } finally { setTimeout(poll,500); }
}
poll();
</script></html>"""


def snapshot(path):
    try:
        payload = path.read_bytes()
        if len(payload) <= 2_000_000:
            return json.loads(payload)
    except (OSError, ValueError):
        return None


def fresh(path,age=2.):
    try:
        modified = path.stat().st_mtime
        if 0 <= time.time()-modified <= age:
            return snapshot(path)
    except OSError:
        pass
    return None


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--navigation',type=Path,required=True)
    p.add_argument('--rescue',type=Path,required=True)
    p.add_argument('--port',type=int,default=8765)
    p.add_argument('--control',type=Path)
    a = p.parse_args()
    token = secrets.token_hex(24) if a.control else ''
    if a.control:
        a.control.mkdir(exist_ok=False)

    class Handler(BaseHTTPRequestHandler):
        def valid_host(self):
            return self.headers.get('Host') == f'127.0.0.1:{self.server.server_port}'

        def do_POST(self):
            if (not token or not self.valid_host() or
                self.headers.get('Origin') != 'http://'+self.headers['Host'] or
                not secrets.compare_digest(self.headers.get('X-Drona',''),token)):
                return self.send_error(403)
            if self.path not in ('/start','/abort'):
                return self.send_error(404)
            if self.path == '/start' and (not (fresh(a.control/'state.json') or {}).get('ready')
                    or not (fresh(a.navigation/'state.json',1) or {}).get('ready')
                    or not fresh(a.rescue/'current.json',1)
                    or (a.control/'abort').exists()):
                return self.send_error(409)
            try:
                (a.control/self.path[1:]).touch(exist_ok=False)
            except FileExistsError:
                return self.send_error(409)
            self.send_response(204)
            self.end_headers()

        def do_GET(self):
            if token and not self.valid_host():
                return self.send_error(403)
            route = self.path.split('?',1)[0]
            if route == '/':
                payload,content_type = PAGE.replace(b'__TOKEN__',token.encode()),'text/html; charset=utf-8'
            elif route == '/observations':
                if token and secrets.compare_digest(self.headers.get('X-Drona',''),token):
                    (a.control/'link').touch()
                payload = json.dumps({
                    'map':(snapshot(a.navigation.parent/'mapping-observation'/'map.json') if token else None) or snapshot(a.navigation/'map.json'),
                    'mission':fresh(a.control/'state.json') if token else None,
                    'state':fresh(a.navigation/'state.json'),
                    'rescue':fresh(a.rescue/'current.json'),
                }).encode()
                content_type = 'application/json'
            elif route == '/camera.jpg':
                try:
                    payload = (a.rescue/'camera.jpg').read_bytes()
                except OSError:
                    self.send_error(404)
                    return
                content_type = 'image/jpeg'
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('X-Frame-Options','DENY')
            self.send_header('Cross-Origin-Resource-Policy','same-origin')
            self.send_header('Content-Type',content_type)
            self.send_header('Content-Length',str(len(payload)))
            self.send_header('Cache-Control','no-store')
            self.end_headers()
            self.wfile.write(payload)

    with ThreadingHTTPServer(('127.0.0.1',a.port),Handler) as server:
        print(f'DRONA monitor on http://127.0.0.1:{server.server_port}',flush=True)
        server.serve_forever()


if __name__ == '__main__':
    main()
