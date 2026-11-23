#!/usr/bin/env python3
"""Download a pinned, hash-verified QGC into project cache, without host installs."""
import hashlib
from pathlib import Path
import shutil
import subprocess
import tempfile
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
VERSION = '5.1.5'
SHA256 = '9a47e4cf269d9e4f897f582f6b19aa7ebf1e9e67c9d68a532a45b541354bc344'


def main():
    cache = ROOT / '.cache/qgc'
    cache.mkdir(parents=True, exist_ok=True)
    artifact = cache / 'QGroundControl-x86_64.AppImage'
    if not artifact.exists():
        url = f'https://github.com/mavlink/qgroundcontrol/releases/download/v{VERSION}/{artifact.name}'
        with urllib.request.urlopen(url, timeout=120) as source, artifact.with_suffix('.partial').open('wb') as target:
            shutil.copyfileobj(source, target)
        artifact.with_suffix('.partial').replace(artifact)
    digest = hashlib.file_digest(artifact.open('rb'), 'sha256').hexdigest()
    if digest != SHA256:
        raise SystemExit('QGC checksum mismatch; refusing execution')
    artifact.chmod(0o700)
    if not (cache / 'app/AppRun').exists():
        with tempfile.TemporaryDirectory(dir=cache) as directory:
            subprocess.run([str(artifact), '--appimage-extract'], cwd=directory, stdout=subprocess.DEVNULL, check=True, timeout=120)
            Path(directory, 'squashfs-root').rename(cache / 'app')
    subprocess.run([str(cache / 'app/AppRun'), '--version'], check=True, timeout=15)


if __name__ == '__main__':
    main()
