#!/usr/bin/env python3
"""Capture one live Gazebo camera image and metadata; never synthesize a sample."""
import argparse
import base64
import json
from pathlib import Path
import subprocess
from PIL import Image

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('--topic', default='/drona/sensors/camera')
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--timeout', type=float, default=20)
args = parser.parse_args()
result = subprocess.run(['gz', 'topic', '-e', '-t', args.topic, '-n', '1', '--json-output'],
                        text=True, capture_output=True, timeout=args.timeout, check=True)
sample = json.loads(result.stdout)
width, height = int(sample['width']), int(sample['height'])
encoding = sample.get('pixelFormatType', sample.get('pixel_format_type'))
if encoding != 'RGB_INT8':
    raise ValueError(f'Unsupported encoding {encoding}; preserve original bytes rather than guess')
data = base64.b64decode(sample['data'], validate=True)
step = int(sample['step'])
if len(data) != step * height or step < width * 3:
    raise ValueError('Invalid image length or row stride')
args.output.parent.mkdir(parents=True, exist_ok=True)
Image.frombytes('RGB', (width, height), data, 'raw', 'RGB', step).save(args.output)
metadata = {key: value for key, value in sample.items() if key != 'data'}
metadata['topic'] = args.topic
metadata['capture_command'] = result.args
args.output.with_suffix('.json').write_text(json.dumps(metadata, indent=2)+'\n')
print(json.dumps({'path': str(args.output), 'width': width, 'height': height, 'encoding': encoding}))
