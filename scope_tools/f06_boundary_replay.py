import glob
import json
import os
import statistics

def candidate_trip(samples, origin, baseline):
    delta = lambda raw: (raw - origin + 8192) % 16384 - 8192
    return any(abs(delta(s['raw'])) >= 1792 or
               (s['elapsed_ms'] < 600 and abs(delta(s['raw'])) >= 384) or
               (s['elapsed_ms'] >= 600 and abs(delta(s['raw']) - baseline) >= 1404)
               for s in samples)

assert not candidate_trip([{'elapsed_ms': 100, 'raw': 383}], 0, 0)
assert candidate_trip([{'elapsed_ms': 100, 'raw': 384}], 0, 0)
assert not candidate_trip([{'elapsed_ms': 600, 'raw': 1403}], 0, 0)
assert candidate_trip([{'elapsed_ms': 600, 'raw': 1404}], 0, 0)
assert candidate_trip([{'elapsed_ms': 600, 'raw': 1792}], 0, 500)
assert candidate_trip([{'elapsed_ms': 100, 'raw': 16000}], 0, 0)
assert candidate_trip([{'elapsed_ms': 600, 'raw': 1220}], 16200, 0)
print('synthetic boundary and encoder wrap checks PASS')

for path in glob.glob('scope_tools/query_logs/cal_20261230_11*/summary.json'):
    with open(path, encoding='utf-8') as source:
        data = json.load(source)
    samples = data.get('sweep_samples', [])
    origin = data.get('origin')
    if not samples or origin is None:
        continue
    delta = lambda raw: (raw - origin + 8192) % 16384 - 8192
    alignment = [delta(s['raw']) for s in samples if 500 <= s['elapsed_ms'] < 600]
    if not alignment:
        continue
    baseline = statistics.mean(alignment)
    initial = [abs(delta(s['raw'])) for s in samples if s['elapsed_ms'] < 600]
    scanning = [abs(delta(s['raw']) - baseline) for s in samples if s['elapsed_ms'] >= 600]
    total = [abs(delta(s['raw'])) for s in samples]
    print(os.path.basename(os.path.dirname(path)), 'stop', data.get('stop'),
          'fault', data.get('fault'), 'samples', len(samples),
          'alignment', round(baseline, 1), 'alignment_peak', max(initial),
          'alignment_span', max(alignment) - min(alignment),
          'scan_peak', round(max(scanning), 1) if scanning else None,
          'total_peak', max(total), 'candidate_trip',
          candidate_trip(samples, origin, baseline))
