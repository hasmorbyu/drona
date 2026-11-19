"""Generation reproducibility and invalid-profile rejection in temporary dirs."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT=Path(__file__).resolve().parents[1]


class GeneratorChecks(unittest.TestCase):
    def run_generator(self, config, output):
        return subprocess.run([sys.executable,str(ROOT/'simulation/generate.py'),
            '--config',str(config),'--output',str(output)],capture_output=True,text=True,timeout=15)

    def test_repeat_generation_matches_checked_in_assets(self):
        with tempfile.TemporaryDirectory() as tmp:
            first, second = Path(tmp)/'one', Path(tmp)/'two'
            for output in [first,second]:
                result=self.run_generator(ROOT/'simulation/config/default.json',output)
                self.assertEqual(result.returncode,0,result.stderr)
            for path in first.rglob('*'):
                if path.is_file():
                    relative=path.relative_to(first)
                    self.assertEqual(path.read_bytes(),(second/relative).read_bytes(),str(relative))
                    self.assertEqual(path.read_bytes(),(ROOT/'simulation'/relative).read_bytes(),str(relative))

    def test_invalid_profiles_rejected_before_emitting_assets(self):
        cases = [('guarded_width_m',.7),('mass_kg',11),('mass_kg',-1),
                 ('motor_constant',0),('lidar_rate_hz',0),('rotor_radius_m',.2),
                 ('camera_width',1.5),('lidar_stddev_m',-.1),('range_stddev_m',float('nan'))]
        for key,value in cases:
            with self.subTest(key=key,value=value), tempfile.TemporaryDirectory() as tmp:
                directory=Path(tmp)
                config=json.loads((ROOT/'simulation/config/default.json').read_text())
                config[key]=value
                path=directory/'invalid.json'
                path.write_text(json.dumps(config))
                result=self.run_generator(path,directory/'output')
                self.assertNotEqual(result.returncode,0)
                self.assertFalse((directory/'output').exists())


if __name__=='__main__':
    unittest.main()
