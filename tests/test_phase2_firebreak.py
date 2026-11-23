"""Prevent operational localisation/mapping/piloting from importing evaluator truth."""
import ast
from pathlib import Path
import unittest
ROOT=Path(__file__).resolve().parents[1]


class TruthFirebreak(unittest.TestCase):
    def test_operational_sources_have_no_truth_or_layout_inputs(self):
        paths=list((ROOT/'localization').glob('*.py'))+list((ROOT/'mapping').glob('*.py'))+[ROOT/'infra/flight_gps_denied.py',ROOT/'infra/development_interlock.py']
        forbidden=['/pose/info','set_pose','phase2_scenarios','phase2_metrics','scenarios.json','world_file','trajectory.jsonl','/evaluation/']
        for path in paths:
            source=path.read_text();tree=ast.parse(source)
            for text in forbidden:self.assertNotIn(text,source,str(path))
            imports=[node for node in ast.walk(tree) if isinstance(node,(ast.Import,ast.ImportFrom))]
            for node in imports:
                names=[entry.name for entry in node.names]
                if isinstance(node,ast.ImportFrom):names.append(node.module or '')
                self.assertFalse(any(name.startswith(('gz.','simulation.','tests.')) for name in names),str(path))

if __name__=='__main__':unittest.main()
