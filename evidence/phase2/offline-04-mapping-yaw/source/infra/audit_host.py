#!/usr/bin/env python3
"""Read-only host audit. Does not install or change host configuration."""
import argparse, datetime, json, os, shutil, subprocess
from pathlib import Path
p=argparse.ArgumentParser(); p.add_argument('--output', type=Path, required=True); a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=True)
commands=[['cat','/etc/os-release'],['uname','-a'],['id'],['cmake','--version'],['gcc','--version'],['python3','--version'],['gz','sim','--versions'],['nvidia-smi'],['lspci','-nn'],['df','-h','.'],['free','-h'],['ss','-lunt']]
results=[]
for cmd in commands:
 try:
  r=subprocess.run(cmd,capture_output=True,text=True,timeout=20)
  results.append(dict(command=cmd,returncode=r.returncode,stdout=r.stdout,stderr=r.stderr))
 except (OSError,subprocess.TimeoutExpired) as e: results.append(dict(command=cmd,error=str(e)))
report=dict(utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),commands=results,executables={n:shutil.which(n) for n in ['ros2','gz','docker','podman','lxc','bwrap','unshare','ninja','QGroundControl']},environment={k:os.getenv(k) for k in ['ROS_DISTRO','AMENT_PREFIX_PATH','GZ_CONFIG_PATH','DISPLAY','WAYLAND_DISPLAY','XDG_SESSION_TYPE']})
(a.output/'host-audit.json').write_text(json.dumps(report,indent=2)+'\n')
r=subprocess.run(['dpkg-query','-W','-f=${Package}\t${Version}\n'],capture_output=True,text=True)
(a.output/'host-packages.tsv').write_text(r.stdout)
print(a.output/'host-audit.json')
