from pathlib import Path
import subprocess
import unittest


class RescueSelection(unittest.TestCase):
    def preview(self, *args):
        return subprocess.run([str(Path(__file__).resolve().parents[1]/'rescue'),
                               '--list', *args], capture_output=True, text=True)

    def test_full_selection(self):
        row = self.preview()
        self.assertEqual(row.returncode, 0)
        self.assertEqual(len(set(row.stdout.split()[2:])), 30)

    def test_filtered(self):
        self.assertEqual(self.preview('3','11','--policy','v7').stdout.strip(),
                         '2 flights M03/v7 M11/v7')

    def test_sample(self):
        args = ('--random','5','--seed','42')
        a = self.preview(*args)
        self.assertEqual(a.stdout, self.preview(*args).stdout)
        self.assertIn('10 flights', a.stdout)

    def test_invalid(self):
        for args in [('16',),('3','3'),('--random','0'),('--new','1','3')]:
            self.assertNotEqual(self.preview(*args).returncode,0)
