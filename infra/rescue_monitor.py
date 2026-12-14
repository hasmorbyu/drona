#!/usr/bin/env python3
"""Offline development monitor for navigation and rescue observation files."""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path


PAGE = b"""<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>DRONA Rescue Monitor</title><style>
body{background:#102221;color:#eef4ec;font:16px system-ui;margin:0 auto;padding:24px;max-width:1100px}
h1{margin-top:0}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:18px}
section{background:#1b3430;padding:16px;border-radius:8px}canvas,img{width:100%;max-height:440px;object-fit:contain}
canvas{image-rendering:pixelated;background:#35413d}p{color:#c0d3c8}
</style><h1>DRONA Rescue Monitor</h1><p id="status" role="status">Waiting for observations</p>
<main><section><h2>Live map</h2><canvas id="map" aria-label="Occupancy grid"></canvas>
<p id="tags"></p></section><section><h2>Forward camera</h2>
<img id="camera" alt="Latest forward camera frame"></section></main>
<script>
const canvas=document.querySelector('#map'), ctx=canvas.getContext('2d');
async function poll() {
  try {
    const response=await fetch('/observations',{cache:'no-store'});
    if(!response.ok) throw Error('unavailable');
    const {map,state,rescue}=await response.json();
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


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--navigation',type=Path,required=True)
    p.add_argument('--rescue',type=Path,required=True)
    p.add_argument('--port',type=int,default=8765)
    a = p.parse_args()

    class Handler(BaseHTTPRequestHandler):
        def do_GET(self):
            route = self.path.split('?',1)[0]
            if route == '/':
                payload,content_type = PAGE,'text/html; charset=utf-8'
            elif route == '/observations':
                payload = json.dumps({
                    'map':snapshot(a.navigation/'map.json'),
                    'state':snapshot(a.navigation/'state.json'),
                    'rescue':snapshot(a.rescue/'current.json'),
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
