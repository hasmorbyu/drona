#!/usr/bin/env python3
"""Evaluator-only standalone plots of recorded physics, odometry and SLAM."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from phase2_metrics import paired, rotation, trajectory_metrics, yaw


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--evaluator',type=Path,required=True)
    args=parser.parse_args()
    if not args.evaluator.resolve().is_relative_to(Path(__file__).resolve().parents[1]/'evidence/evaluator'):
        parser.error('plots must remain under evaluator evidence')
    records=[json.loads(line) for line in (args.run/'mapping-observation/observations.jsonl').read_text().splitlines()]
    truth=[json.loads(line) for line in (args.evaluator/'trajectory.jsonl').read_text().splitlines()]
    pairs=paired([row for row in records if row['kind']=='odom'],truth)
    metrics,alignment,offset=trajectory_metrics(pairs)
    odom=np.array([alignment@np.array(row['position'][:2])+offset for row,_ in pairs])
    physical=np.array([row['xyz_m'][:2] for _,row in pairs])
    statuses=[row for row in records if row['kind']=='status' and row.get('ready')]
    initial=statuses[0]['frames']['map->odom']
    world_from_map=alignment@rotation(yaw(initial['quaternion_xyzw'])).T
    world_offset=offset-world_from_map@np.array(initial['translation'][:2])
    mapped=[]
    for row in statuses:
        frames=row['frames'];frame=frames['map->odom']
        point=rotation(yaw(frame['quaternion_xyzw']))@np.array(frames['odom->base_link']['translation'][:2])+np.array(frame['translation'][:2])
        mapped.append(point)
    mapped=np.asarray(mapped);world_mapped=(world_from_map@mapped.T).T+world_offset
    fig,axes=plt.subplots(1,2,figsize=(12,5),layout='constrained')
    axes[0].plot(*physical.T,label='Gazebo physics (evaluation only)',linewidth=2)
    axes[0].plot(*odom.T,label='PX4 odometry, fixed initial alignment',alpha=.8)
    axes[0].plot(*world_mapped.T,label='SLAM robot position',alpha=.8)
    axes[0].set(title=f'Physical vs estimated path; odom RMSE {metrics["horizontal_rmse_m"]:.3f} m',xlabel='World X (m)',ylabel='World Y (m)')
    axes[0].legend(fontsize=8);axes[0].grid(alpha=.2)
    grid=json.loads((args.run/'mapping-observation/map.json').read_text())
    cells=np.array(grid['data']).reshape(grid['height'],grid['width'])
    image=np.where(cells<0,.55,1-cells/100)
    origin=grid['origin'];x,y=origin['position'][:2];resolution=grid['resolution']
    if abs(yaw(origin['quaternion_xyzw']))>1e-6:raise ValueError('plot supports axis-aligned map origins only')
    axes[1].imshow(image,cmap='gray',vmin=0,vmax=1,origin='lower',extent=[x,x+grid['width']*resolution,y,y+grid['height']*resolution],interpolation='nearest')
    axes[1].plot(*mapped.T,color='tab:orange',label='SLAM robot position',linewidth=1)
    axes[1].set(title='Actual SLAM occupancy map (unknown = gray)',xlabel='Map X (m)',ylabel='Map Y (m)')
    axes[1].legend(fontsize=8)
    for axis in axes:axis.set_aspect('equal',adjustable='datalim')
    fig.suptitle(args.run.name+' — recorded simulation evidence; no hardware claim')
    fig.savefig(args.evaluator/'overview.png',dpi=160)
    plt.close(fig)


if __name__=='__main__':main()
