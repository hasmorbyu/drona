#!/usr/bin/env python3
"""Render evaluator-only measured trajectory; never used by vehicle controls."""
import argparse
import json
import math
from pathlib import Path
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trajectory',type=Path)
    parser.add_argument('--absolute-height',action='store_true',help='plot model-origin world Z when recording begins airborne')
    args=parser.parse_args()
    path=args.trajectory.resolve()
    if not path.is_relative_to(ROOT/'evidence/evaluator'):parser.error('input must remain evaluator-only')
    samples=[json.loads(line) for line in path.read_text().splitlines() if line.strip()]
    if len(samples)<2:parser.error('need at least two actual trajectory samples')
    time=[s['sim_s']-samples[0]['sim_s'] for s in samples]
    xyz=[[s['xyz_m'][i]-samples[0]['xyz_m'][i] for s in samples] for i in range(3)]
    yaw=[0.]
    for a,b in zip(samples,samples[1:]):
        delta=b['yaw_rad']-a['yaw_rad']
        yaw.append(yaw[-1]+math.atan2(math.sin(delta),math.cos(delta)))
    fig,axes=plt.subplots(3,1,figsize=(10,7),sharex=True,layout='constrained')
    axes[0].plot(time,[s['xyz_m'][2] for s in samples] if args.absolute_height else xyz[2],color='#0072B2')
    axes[0].set_ylabel('Model world Z (m)' if args.absolute_height else 'Model rise (m)')
    axes[1].plot(time,xyz[0],label='world X',color='#D55E00')
    axes[1].plot(time,xyz[1],label='world Y',color='#009E73')
    axes[1].set_ylabel('Displacement (m)');axes[1].legend(loc='upper left')
    axes[2].plot(time,yaw,color='#CC79A7');axes[2].set_ylabel('Yaw change (rad)')
    axes[2].set_xlabel('Simulation seconds since first observed sample')
    for axis in axes:axis.grid(alpha=.25)
    fig.suptitle('DRONA — independent Gazebo physics observation\nEVALUATOR ONLY • model origin, not ground clearance')
    fig.savefig(path.with_suffix('.png'),dpi=160)
    fig.savefig(path.with_suffix('.svg'))

if __name__=='__main__':main()
