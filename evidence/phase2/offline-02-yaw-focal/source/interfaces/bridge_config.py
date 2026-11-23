#!/usr/bin/env python3
"""Render the observations-only bridge allowlist for one approved world."""
import argparse
from pathlib import Path


def render(world):
    if world not in ('test_chamber', 'straight_corridor'):
        raise ValueError('unsupported Phase 1 world')
    source = Path(__file__).with_name('ros_gz_bridge.yaml').read_text()
    return source.replace('/world/test_chamber/', f'/world/{world}/')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--world', choices=['test_chamber', 'straight_corridor'], default='test_chamber')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(render(args.world))


if __name__ == '__main__':
    main()
