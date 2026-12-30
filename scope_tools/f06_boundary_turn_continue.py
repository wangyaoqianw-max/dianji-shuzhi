import json
import subprocess
import sys
from pathlib import Path

for index in range(3, 15):
    result = subprocess.run([sys.executable, 'scope_tools/f06_fixed_first_round.py', '90',
                             '--sweep', '--ma', '1500', '--hold', '306',
                             '--turn-index', str(index), '--thermal-limit', '32', '30',
                             '--port', 'COM8'], text=True, capture_output=True)
    folder = Path(result.stdout.splitlines()[0]) if result.stdout else None
    report_path = folder / 'summary.json' if folder else None
    report = json.loads(report_path.read_text(encoding='utf-8')) if report_path and report_path.exists() else {}
    print(json.dumps({'index': index, 'folder': str(folder), 'exit': result.returncode,
                      'stop': report.get('stop'), 'fault': report.get('fault'),
                      'segment': report.get('turn_segment'), 'error': report.get('error')}), flush=True)
    if result.returncode != 0 or report.get('stop') != 14 or report.get('fault') != 0 or report.get('error'):
        if result.stderr:
            print(result.stderr, flush=True)
        sys.exit(1)
