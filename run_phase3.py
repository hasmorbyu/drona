#!/usr/bin/env python3
"""Phase3 development navigation entrypoint; no explorer/mission/hardware operation."""
import argparse
from pathlib import Path
import subprocess
import sys

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--goals',type=Path,required=True)
    p.add_argument('--execute-sitl-navigation',action='store_true',required=True)
    args,remaining=p.parse_known_args()
    if '--navigation-goals' in remaining or '--execute-development-flight' in remaining or '--maneuvers' in remaining:
        p.error('only one navigation authority may run')
    command=[sys.executable,str(Path(__file__).with_name('run_phase2.py')),
             '--navigation-goals',str(args.goals),*remaining]
    # Replace this wrapper so the orchestrator receives owner signals directly.
    import os
    os.execv(sys.executable,command)

if __name__=='__main__':main()
