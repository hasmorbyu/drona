"""Suite naming, sequential exposure and cooperative ownership checks; no flight."""
import importlib.util
import json
from pathlib import Path
import signal
import tempfile
import unittest
from unittest.mock import patch

spec=importlib.util.spec_from_file_location('run_phase2_suite',Path(__file__).with_name('run_phase2_suite.py'))
suite=importlib.util.module_from_spec(spec);spec.loader.exec_module(suite)


class SuitePlanChecks(unittest.TestCase):
    def test_fixed_five_component_worlds_have_manual_plans_and_separate_outputs(self):
        root=Path('/isolated/project');rows,aggregate=suite.build_plan('measured-v2',root)
        self.assertEqual([row['world'] for row in rows],['m01_straight','m02_l_bend','m03_t_junction','m06_ring','m08_symmetric'])
        self.assertEqual([row['duration_s'] for row in rows],[240,270,300,330,360])
        self.assertEqual(len({row['run'] for row in rows}),5)
        self.assertEqual(aggregate,root/'evidence/evaluator/phase2/measured-v2-suite.json')
        for row in rows:
            command=suite.root_command(row,root)
            self.assertIn('--headless',command);self.assertIn('--execute-development-flight',command)
            self.assertEqual(row['maneuvers'],root/'tests/development'/f"{row['world']}.json")
            self.assertEqual(row['run'].name,row['evaluator'].name)

    def test_prefix_cannot_escape_evidence_or_create_shell_fragments(self):
        for prefix in ['', '../run','a/b','-option','a b','a;command','é','a'*49]:
            with self.subTest(prefix=prefix),self.assertRaises(ValueError):suite.build_plan(prefix)

    def test_existing_even_empty_run_or_evaluator_and_sidecars_are_preserved(self):
        for collision in ['run','evaluator','runtime_log','aggregate']:
            with self.subTest(collision=collision),tempfile.TemporaryDirectory() as temp:
                rows,aggregate=suite.build_plan('fresh',Path(temp))
                target=aggregate if collision=='aggregate' else rows[0][collision]
                if collision in ('run','evaluator'):target.mkdir(parents=True)
                else:target.parent.mkdir(parents=True);target.write_text('preserve')
                with self.assertRaisesRegex(ValueError,'preserving existing evidence'):suite.ensure_fresh(rows,aggregate)


class CooperativeStopChecks(unittest.TestCase):
    class OwnedRoot:
        def __init__(self):self.returncode=None;self.signals=[]
        def poll(self):return self.returncode
        def send_signal(self,signum):self.signals.append(signum)

    def state(self,root):
        return {'root':root,'stop_reason':None,'signal':None,'forwarded':False,'cleanup_deadline':None}

    def test_only_one_sigint_reaches_owned_root_even_for_repeated_termination(self):
        root=self.OwnedRoot();state=self.state(root)
        with patch.object(suite.time,'monotonic',return_value=100):
            suite.forward_stop(state,'SIGTERM',signal.SIGTERM)
            suite.forward_stop(state,'SIGINT',signal.SIGINT)
        self.assertEqual(root.signals,[signal.SIGINT])
        self.assertEqual(state['cleanup_deadline'],100+suite.ROOT_CLEANUP_TIMEOUT_S)
        self.assertEqual(state['signal'],signal.SIGTERM)

    def test_stop_before_spawn_is_forwarded_after_child_is_owned(self):
        state=self.state(None);suite.forward_stop(state,'SIGINT',signal.SIGINT)
        root=self.OwnedRoot();state['root']=root;suite.forward_stop(state,state['stop_reason'])
        self.assertEqual(root.signals,[signal.SIGINT])
        root.returncode=0;suite.forward_stop(state,'again')
        self.assertEqual(root.signals,[signal.SIGINT])


class CleanupGateChecks(unittest.TestCase):
    def test_process_group_descendant_blocks_continuation_even_after_launcher_exits(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);run=root/'run';run.mkdir()
            (run/'processes.json').write_text(json.dumps([{'pid':77}]))
            proc=root/'proc';child=proc/'99';child.mkdir(parents=True)
            (child/'stat').write_text('99 (name with ) parentheses) S 1 77 0 0')
            (child/'cmdline').write_bytes(b'/usr/bin/python3\0remaining_child.py\0')
            with patch.object(suite.socket,'socket') as socket:
                socket.return_value.__enter__.return_value.bind.return_value=None
                result=suite.cleanup_status(run,root,proc)
            self.assertFalse(result['pass'])
            self.assertEqual(result['live_processes'][0]['pid'],99)
            self.assertEqual(result['live_processes'][0]['group'],77)

    def test_simulator_detection_matches_arguments_not_incidental_text(self):
        self.assertTrue(suite.simulator_process({'arguments':['ruby','/opt/ros/bin/gz','sim','-s']}))
        self.assertTrue(suite.simulator_process({'arguments':['/cache/bin/px4','-d']}))
        self.assertFalse(suite.simulator_process({'arguments':['python3','-c','text about gz sim']}))


if __name__=='__main__':unittest.main()
