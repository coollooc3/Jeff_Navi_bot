"""Run the station exercise against the saved Gazebo report."""

import argparse
import json
from pathlib import Path

from station_result import station_result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('report', type=Path, help='report.json from inspect_station.py verify')
    args = parser.parse_args()
    report = json.loads(args.report.read_text(encoding='utf-8'))

    # The mission asks for ID 7 throughout. The scene changes between these two captures.
    expected_id = 7
    cases = [
        ('example: no fresh camera frames', None, None, 'camera_no_data'),
        ('example: no marker detected', [], None, 'marker_not_detected'),
        ('example: expected marker among several IDs', [9, 7], None, 'marker_ok'),
    ]
    for capture, expected_status in (('before_swap', 'marker_ok'),
                                     ('after_swap', 'marker_mismatch')):
        observation = report[capture]
        evidence = args.report.parent / observation['marked_image']
        if not evidence.is_file():
            parser.error(f'Missing evidence image {evidence}')
        cases.append((f'Gazebo: {capture}', observation['observed_ids'], str(evidence),
                      expected_status))

    passed = True
    for label, observed_ids, evidence, expected_status in cases:
        result = station_result('B', expected_id, observed_ids, evidence)
        if result['status'] != expected_status:
            print(f'FAIL {label}: expected {expected_status}, got {result["status"]}')
            passed = False
            continue
        print(f'PASS {label}: {json.dumps(result)}')
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
