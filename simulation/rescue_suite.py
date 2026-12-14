"""Gazebo-only room graphs for the M01–M15 rescue series."""
from pathlib import Path
import argparse
from airmouse_arenas import generate

# Each string starts at the entry room. Shared segments are deduplicated.
ROUTES = {
    1: ['EEE'],
    2: ['EENN'],
    3: ['EENN','EESS'],
    4: ['EEE','EEN','EES'],
    5: ['EEE','EN','EES'],
    6: ['EENNWWSS'],
    7: ['EENNWWSSEESSWWNN'],
    8: ['EEE','EN','ES','EEEN','EEES'],
    9: ['ENENE','ENNW'],
    10: ['EEENWWWNEEENWWW','NNN','ENNN','EENNN','EEENNN'],
    11: ['EEEEN'],
    12: ['EENNWWS','EESW'],
    13: ['EEEN','EESW','ENNW','EENN'],
    14: ['EEEENNNNWWWWSSS','EENNNN','NNEEEE'],
    15: ['EENWW','EENNE','EESSW','ENN'],
}
DIRECTIONS = {'E':(1,0),'W':(-1,0),'N':(0,1),'S':(0,-1)}


def graph(number):
    edges=set()
    rooms={(0,0)}
    for route in ROUTES[number]:
        current=(0,0)
        for letter in route:
            dx,dy=DIRECTIONS[letter]
            other=current[0]+dx,current[1]+dy
            edges.add(tuple(sorted((current,other))))
            rooms.add(other)
            current=other
    return rooms,sorted(edges)


def build(root,number):
    name=f'rescue_m{number:02d}'
    return generate(root/name,'rescue',7100+number,6 if number==12 else 1,
                    geometry=graph(number),world_name=name)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    seen=set()
    for number in ROUTES:
        result=build(args.output,number)
        if result['topology_sha256'] in seen:
            raise ValueError('duplicate layout')
        seen.add(result['topology_sha256'])
        print(result['world'],result['arena_m'],flush=True)
