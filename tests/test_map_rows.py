"""Compatibility and invalidation checks for live SLAM transport."""
import hashlib
import json
import unittest

from navigation.grid import Grid
from navigation.map_rows import dump_map, load_map


class MapRows(unittest.TestCase):
    def test_snapshot_identity_and_invalidation(self):
        m = dict(frame_id='map', width=35, height=30, resolution=.024,
                 origin=dict(position=[-1., 0., 0.], quaternion_xyzw=[0., 0., 0., 1.]),
                 data=[-1, 0, 100]*350)
        revisions = set()
        for index in (0, 512, 1049):
            m['data'][index] = 47
            raw = dump_map(m)
            self.assertEqual(json.loads(raw), m)
            self.assertEqual(load_map(raw), m)
            self.assertEqual(load_map(json.dumps(m).encode()), m)
            geometry, revision = Grid.snapshot_geometry(load_map(raw))
            canonical = json.dumps(geometry, sort_keys=True, separators=(',', ':'))
            self.assertEqual(revision, hashlib.sha256(canonical.encode()).hexdigest())
            revisions.add(revision)
        self.assertEqual(len(revisions), 3)

    def test_bad_cells_after_valid_cache_entry(self):
        self.assertEqual(load_map(dump_map(dict(width=1, data=[1])))['data'], [1])
        for bad in (True, 1., -2, 101):
            with self.assertRaises(ValueError):
                load_map(dump_map(dict(width=1, data=[bad])))
