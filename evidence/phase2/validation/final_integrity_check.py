#!/usr/bin/env python3
"""Read-only release-evidence audit; writes only its own JSON report."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'tests'))
from run_phase2_suite import cleanup_status

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    suite=json.loads((ROOT/'evidence/evaluator/phase2/phase2-acceptance-01-suite.json').read_text())
    rows=suite['runs']
    extras=['negative-03-current-low-texture','negative-04-current-dds-stop','offline-05-current-mapping-yaw']
    errors=[]
    if not suite['pass'] or len(rows)!=5: errors.append('five-world suite incomplete/failed')
    mismatches=[name for name,expected in suite['source_sha256'].items() if digest(ROOT/name)!=expected]
    if mismatches:errors.append('frozen suite inputs changed: '+str(mismatches))
    run_reports={}
    for basename in [Path(row['run']).name for row in rows]+extras:
        run=ROOT/'evidence/phase2'/basename
        sources=json.loads((run/'source_sha256.json').read_text())
        changed=[name for name,expected in sources.items() if digest(ROOT/name)!=expected]
        launch=json.loads((run/'runtime/launch.json').read_text())
        model_match=launch['model_sha256']==suite['source_sha256']['simulation/phase2/models/drona_quad/model.sdf']
        state=cleanup_status(run)
        run_reports[basename]={'source_mismatches':changed,'model_matches_suite':model_match,'cleanup':state}
        if changed or not model_match or not state['pass']: errors.append('provenance/cleanup failure: '+basename)
    for basename in extras[:2]:
        report=json.loads((ROOT/'evidence/evaluator/phase2'/basename/'fault-check.json').read_text())
        if not report['expected_negative_pass'] or report['runtime_pass']:errors.append('bad negative: '+basename)
    off=ROOT/'evidence/evaluator/phase2'/extras[-1]
    for filename in ['accuracy.json','offline-yaw-check.json']:
        if not json.loads((off/filename).read_text())['pass']:errors.append('offline failed: '+filename)
    if not json.loads((ROOT/'evidence/phase2/phase1-regression-01/result.json').read_text())['pass']:
        errors.append('Phase1 regression failed')
    references=json.loads((ROOT/'evidence/phase2/audit/reference-sha256.json').read_text())
    reference_mismatches=[name for name,expected in references.items() if digest(ROOT/name)!=expected]
    if reference_mismatches:errors.append('reference bytes changed: '+str(reference_mismatches))
    preserved=['reference','simulation/models','simulation/worlds','simulation/config','simulation/generate.py']
    baseline=subprocess.run(['git','diff','--exit-code','f6191f6','--',*preserved],cwd=ROOT,text=True,capture_output=True)
    if baseline.returncode:errors.append('Phase1/source baseline differs: '+baseline.stdout)
    package_before=(ROOT/'evidence/phase2/audit/host-packages.tsv').read_bytes()
    package_now=subprocess.check_output(['dpkg-query','-W','-f=${Package}\t${Version}\n'])
    packages_unchanged=package_before==package_now
    if not packages_unchanged:errors.append('host package inventory changed')
    head=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    stage=subprocess.check_output(['git','diff','--cached','--name-only'],cwd=ROOT,text=True).splitlines()
    if not head.startswith('f6191f6') or stage:errors.append('HEAD/index changed')
    diff_check=subprocess.run(['git','diff','--check'],cwd=ROOT,text=True,capture_output=True)
    if diff_check.returncode:errors.append('diff whitespace: '+diff_check.stdout)
    report={'scope':'Read-only current Phase2 release provenance; no Git mutations',
        'pass':not errors,'errors':errors,'suite_source_mismatches':mismatches,
        'runs':run_reports,'reference_mismatches':reference_mismatches,
        'phase1_original_assets_unchanged':baseline.returncode==0,
        'packages_byte_identical':packages_unchanged,'package_inventory_sha256':hashlib.sha256(package_now).hexdigest(),
        'head':head,'staged_paths':stage,'git_diff_check_pass':diff_check.returncode==0}
    (Path(__file__).parent/'final-integrity.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))
    return 0 if report['pass'] else 1

if __name__=='__main__':raise SystemExit(main())
