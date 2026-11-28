"""Artifacts and verification shared by the real and headless executions."""

import json
from pathlib import Path

from .core import DIRECTIONS, add, bfs, explore, follow, grid_cells, valid_path


def write_json(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n',
                    encoding='utf-8')


def read_json(path):
    return json.loads(Path(path).read_text(encoding='utf-8'))


def part1(io):
    grid = io.full_map()
    cells = grid_cells(grid)
    start = next(p for p, value in cells.items() if value == 'r')
    target = next(p for p, value in cells.items() if value == 't')
    path = bfs(cells, start, target)
    if path is not None:
        follow(io, path)
    return {'schema_version': 1, 'neighbor_order': list(DIRECTIONS),
            'map': grid, 'start': start, 'target': target, 'path': path,
            'distance': len(path) - 1 if path is not None else None,
            'status': 'reached' if path is not None else 'unreachable'}


def discovery_artifact(discovery):
    rows = [p[0] for p in discovery.cells]
    cols = [p[1] for p in discovery.cells]
    origin = min(rows), min(cols)
    grid = [[discovery.cells.get((r, c), '?')
             for c in range(min(cols), max(cols) + 1)]
            for r in range(min(rows), max(rows) + 1)]
    return {'schema_version': 1, 'coordinate_system': 'relative_to_start',
            'start': (0, 0), 'target': discovery.target,
            'grid_origin': origin, 'map': grid,
            'cells': [{'position': p, 'value': value}
                      for p, value in sorted(discovery.cells.items())],
            'visited_count': len(discovery.visited),
            'exploration_moves': len(discovery.trace) - 1,
            'trace': discovery.trace}


def compare(reference, discovery, path):
    """Use the complete map only after exploration, for independent validation."""
    full = grid_cells(reference['map'])
    start = next(p for p, value in full.items() if value == 'r')
    target = next(p for p, value in full.items() if value == 't')
    expected = bfs(full, start, target)
    stored_path = reference.get('path')
    stored_path = [tuple(p) for p in stored_path] if stored_path is not None else None
    expected_distance = len(expected) - 1 if expected is not None else None
    reference_consistent = (
        tuple(reference['start']) == start
        and tuple(reference['target']) == target
        and stored_path == expected
        and reference.get('distance') == expected_distance
        and reference.get('status') == ('reached' if expected else 'unreachable')
        and reference.get('neighbor_order') == list(DIRECTIONS))
    global_path = [add(p, start) for p in path] if path is not None else None
    cells_match = all(
        ('f' if full.get(add(p, start)) == 'r' else full.get(add(p, start), 'b')) == value
        for p, value in discovery.cells.items())
    target_matches = (expected is None if discovery.target is None
                      else add(discovery.target, start) == target)
    same_route = global_path == expected
    route_valid = (expected is None and global_path is None
                   or valid_path(full, global_path, start, target))
    return {'reference_consistent': reference_consistent,
            'observed_cells_match_reference': cells_match,
            'target_matches': target_matches,
            'route_valid': route_valid,
            'same_route': same_route,
            'same_distance': (len(path) - 1 if path is not None else None)
            == expected_distance,
            'reference_distance': expected_distance,
            'passed': all((reference_consistent, cells_match, target_matches,
                           same_route, route_valid))}


def part2(io, output, reference=None, max_moves=100000):
    output = Path(output)
    discovery = explore(io, max_moves)
    artifact = discovery_artifact(discovery)
    write_json(output / 'discovered_map.json', artifact)
    path = bfs(discovery.cells, (0, 0), discovery.target)
    report = {'schema_version': 1, 'neighbor_order': list(DIRECTIONS),
              'start': (0, 0), 'target': discovery.target, 'path': path,
              'distance': len(path) - 1 if path is not None else None,
              'exploration_moves': artifact['exploration_moves'],
              'visited_count': artifact['visited_count'],
              'status': 'planned' if path is not None else 'unreachable',
              'comparison': compare(reference, discovery, path)
              if reference is not None else None}
    # Persist evidence even when comparison fails. Do not execute a bad route.
    write_json(output / 'part2.json', report)
    if report['comparison'] is not None and not report['comparison']['passed']:
        raise RuntimeError('A comparação falhou; consulte part2.json.')
    if path is not None:
        io.reset()
        follow(io, path)
        report['status'] = 'reached'
        write_json(output / 'part2.json', report)
    return report
