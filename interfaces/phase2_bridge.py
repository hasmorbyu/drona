#!/usr/bin/env python3
"""Render the explicit observations-only allowlist for a Phase 2 world."""
import argparse
from pathlib import Path

WORLDS = ('test_chamber', 'm01_straight', 'm02_l_bend', 'm03_t_junction', 'm06_ring', 'm08_symmetric')

RESCUE_WORLDS = tuple(f'rescue_m{i:02d}' for i in range(1,16))
WORLDS += RESCUE_WORLDS

def render(world):
    if world not in WORLDS:
        raise ValueError('Unsupported Phase 2 world')
    source = Path(__file__).with_name('ros_gz_bridge.yaml').read_text()
    source = source.replace('/world/test_chamber/', f'/world/{world}/')
    source = source.replace('frame_id: camera_link', 'frame_id: camera_optical_frame')
    return source.replace('frame_id: optical_flow_link', 'frame_id: optical_flow_optical_frame')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', choices=WORLDS, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(render(args.world))


if __name__ == '__main__':
    main()
