"""Reuse unchanged SLAM rows while keeping the flat JSON evidence format."""
from functools import lru_cache
import json


@lru_cache(maxsize=1024)
def _encode(row):
    return json.dumps(row, separators=(',', ':'), allow_nan=False)[1:-1].encode()


def encode_cells(values):
    # int-only cache keys prevent bool/float equality from masking bad cells.
    if type(values) in (list, tuple) and set(map(type, values)) == {int}:
        return b',\n'.join(_encode(tuple(values[i:i+512]))
                           for i in range(0, len(values), 512))
    return json.dumps(values, separators=(',', ':'), allow_nan=False)[1:-1].encode()


def dump_map(snapshot):
    metadata = dict(snapshot)
    cells = encode_cells(metadata.pop('data'))
    return json.dumps(metadata, allow_nan=False).encode()[:-1] + b',"data":[\n' + cells + b'\n]}\n'


@lru_cache(maxsize=1024)
def _decode(line):
    values = json.loads(b'[' + line + b']')
    if not values or set(map(type, values)) != {int} or min(values) < -1 or max(values) > 100:
        raise ValueError('invalid occupancy cells')
    return tuple(values)


def load_map(raw):
    head, marker, tail = raw.partition(b',"data":[\n')
    if not marker or not tail.endswith(b'\n]}\n'):
        return json.loads(raw)
    result = json.loads(head + b'}')
    cells = []
    for line in tail[:-4].split(b',\n'):
        cells.extend(_decode(line))
    result['data'] = cells
    return result
