#!/usr/bin/env python3
"""Run both parts on CSV fixtures and retain a compact, auditable summary."""

import argparse
import csv
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/cg_navigation'))

from cg_navigation.offline import run_demo
from cg_navigation.workflow import write_json


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--maps', type=Path, nargs='+',
                        default=sorted((ROOT / 'src/cg/maps').glob('*.csv')))
    parser.add_argument('--output', type=Path, default=ROOT / 'results/offline')
    options = parser.parse_args()
    summary = {'execution_backend': 'headless',
               'live_ros_validated': False, 'maps': []}
    for path in options.maps:
        with path.open(newline='', encoding='utf-8') as stream:
            matrix = list(csv.reader(stream))
        first, second = run_demo(matrix, options.output / path.stem)
        item = {'map': path.name, 'status': second['status'],
                'part1_distance': first['distance'],
                'part2_distance': second['distance'],
                'exploration_moves': second['exploration_moves'],
                'visited_count': second['visited_count'],
                'full_map_reads_during_part2': second['full_map_reads_during_part2'],
                'comparison_passed': second['comparison']['passed']}
        summary['maps'].append(item)
        print(f'{path.name}: {item["status"]}, distância={item["part1_distance"]}, '
              f'exploração={item["exploration_moves"]}, comparação=OK')
    summary['passed'] = bool(summary['maps']) and all(
        item['comparison_passed'] and item['full_map_reads_during_part2'] == 0
        for item in summary['maps'])
    write_json(options.output / 'summary.json', summary)
    return 0 if summary['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
