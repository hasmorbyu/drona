#!/usr/bin/env python3
"""Read-only actual Gazebo camera captures for visual review; no flight inputs."""
import argparse
import base64
import hashlib
import json
import os
from pathlib import Path
import subprocess
from PIL import Image


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--launch',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    launch=json.loads(args.launch.read_text())
    env=dict(os.environ,GZ_PARTITION=launch['partition'],GZ_IP='127.0.0.1')
    streams={'flow':('flow_link','flow_camera'),'forward':('base_link','camera')}
    for name,(link,sensor) in streams.items():
        topic=f"/world/{launch['world']}/model/drona_quad_0/link/{link}/sensor/{sensor}/image"
        if name=='forward':topic='/drona/sensors/camera'
        command=['gz','topic','-e','-t',topic,'-n','1','--json-output']
        message=json.loads(subprocess.check_output(command,env=env,text=True,timeout=15))
        if message.get('pixelFormatType')!='RGB_INT8':raise ValueError('unsupported camera encoding')
        image=Image.frombytes('RGB',(message['width'],message['height']),base64.b64decode(message.pop('data')))
        image.save(args.output/(name+'.png'))
        message.update(capture_command=command,launch_sha256=hashlib.sha256(args.launch.read_bytes()).hexdigest())
        (args.output/(name+'.json')).write_text(json.dumps(message,indent=2)+'\n')


if __name__=='__main__':main()
