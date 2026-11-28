"""Behavioral checks runnable with Python's standard library, without ROS."""

from collections import deque
import importlib
from pathlib import Path
import random
import sys
import tempfile
import threading
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/cg_navigation'))
sys.path.insert(0, str(ROOT / 'src/cg'))

from cg_navigation.core import (DIRECTIONS, SENSORS, add, bfs, explore,
                                grid_cells, valid_path)
from cg_navigation.offline import HeadlessMaze, run_demo
from cg_navigation.workflow import compare, part1, part2, read_json


def grid(*rows):
    return [list(row) for row in rows]


CASES = {
    'corridor': grid('bbbbbbb', 'brffftb', 'bbbbbbb'),
    'dead_ends': grid('bbbbbbbbb', 'brffffffb', 'bfbfbfbbb',
                     'bfbfbfftb', 'bbbbbbbbb'),
    'cycles': grid('bbbbbbb', 'brffffb', 'bfbfbfb', 'bfffftb', 'bbbbbbb'),
    'unreachable': grid('bbbbbbb', 'brfbftb', 'bbbbbbb'),
    'invisible_target': grid('bbbbbbbbb', 'brfbbbbtb', 'bbbbbbbbb'),
    'target_gateway': grid('bbbbbbbbb', 'brftffffb', 'bbbbbbbbb'),
    'open_boundary': grid('rff', 'fbf', 'fft'),
    'adjacent_target': grid('bbbb', 'brtb', 'bbbb'),
}


def reachable_without_target(cells, start):
    # Independent flood fill used as an exploration coverage oracle.
    found = {start}
    pending = [start]
    while pending:
        r, c = pending.pop()
        for neighbor in ((r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)):
            if cells.get(neighbor) in ('r', 'f') and neighbor not in found:
                found.add(neighbor)
                pending.append(neighbor)
    return found


def distance_oracle(matrix):
    """Independent distance wave, without using the production BFS function."""
    cells = grid_cells(matrix)
    start = next(p for p, v in cells.items() if v == 'r')
    distances = {start: 0}
    queue = deque([start])
    while queue:
        r, c = queue.popleft()
        if cells[(r, c)] == 't':
            return distances[(r, c)]
        for p in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
            if cells.get(p) in ('r', 'f', 't') and p not in distances:
                distances[p] = distances[(r, c)] + 1
                queue.append(p)
    return None


class AlgorithmTests(unittest.TestCase):
    def test_known_shortest_distance(self):
        world = HeadlessMaze(CASES['cycles'])
        result = part1(world)
        self.assertEqual(result['distance'], 6)
        self.assertTrue(world.won)
        self.assertTrue(valid_path(world.cells, result['path'],
                                   tuple(result['start']), tuple(result['target'])))

    def test_tie_break_is_reproducible_and_unknown_is_blocked(self):
        cells = grid_cells(grid('rff', 'fff', 'fft'))
        self.assertEqual(bfs(cells, (0, 0), (2, 2)),
                         [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2)])
        self.assertIsNone(bfs({(0, 0): 'f', (0, 2): 't'}, (0, 0), (0, 2)))

    def test_exploration_covers_component_returns_home_and_avoids_goal(self):
        for name, matrix in CASES.items():
            with self.subTest(name=name):
                world = HeadlessMaze(matrix)
                start = world.position
                expected = reachable_without_target(world.cells, start)

                class SensorsOnly:
                    observe = world.observe
                    move = world.move

                discovered = explore(SensorsOnly())
                self.assertEqual(world.map_reads, 0)
                self.assertEqual(world.position, start)
                self.assertFalse(world.won)
                self.assertEqual({add(p, start) for p in discovered.visited}, expected)
                self.assertEqual(len(discovered.trace) - 1, 2 * (len(expected) - 1))
                self.assertEqual(discovered.trace[-1], (0, 0))

    def test_full_workflow_all_cases(self):
        for name, matrix in CASES.items():
            with self.subTest(name=name), tempfile.TemporaryDirectory() as output:
                first, second = run_demo(matrix, output)
                self.assertTrue(second['comparison']['passed'])
                self.assertEqual(first['distance'], distance_oracle(matrix))
                self.assertEqual(first['distance'], second['distance'])
                self.assertEqual(second['full_map_reads_during_part2'], 0)
                self.assertEqual(read_json(Path(output) / 'part2.json')['status'],
                                 first['status'])
                self.assertTrue((Path(output) / 'discovered_map.json').is_file())

    def test_random_cyclic_and_disconnected_grids(self):
        rng = random.Random(20261125)
        for index in range(80):
            matrix = [['b' if rng.random() < 0.35 else 'f' for _ in range(8)]
                      for _ in range(7)]
            matrix[0][0], matrix[6][7] = 'r', 't'
            with self.subTest(index=index), tempfile.TemporaryDirectory() as output:
                first, second = run_demo(matrix, output)
                self.assertEqual(first['distance'], distance_oracle(matrix))
                self.assertTrue(second['comparison']['passed'])

    def test_bad_map_and_sensor_data(self):
        for matrix in ([], [['r', 't'], ['f']], grid('rrt'), grid('rf?'), grid('rff')):
            with self.subTest(matrix=matrix), self.assertRaises(ValueError):
                grid_cells(matrix)
        with self.assertRaises(ValueError):
            explore(SimpleNamespace(observe=lambda: {}, move=lambda _: True))

    def test_failed_move_and_budget_stop_exploration(self):
        world = HeadlessMaze(CASES['corridor'])
        with self.assertRaisesRegex(RuntimeError, 'recusado'):
            explore(SimpleNamespace(observe=world.observe, move=lambda _: False))
        with self.assertRaisesRegex(RuntimeError, 'Limite'):
            explore(world, max_moves=0)
        self.assertEqual(world.position, (1, 1))

    def test_mismatched_reference_leaves_evidence_and_does_not_replay(self):
        world = HeadlessMaze(CASES['corridor'])
        reference = part1(world)
        reference['distance'] = 999
        world.reset()
        with tempfile.TemporaryDirectory() as output:
            with self.assertRaisesRegex(RuntimeError, 'comparação falhou'):
                part2(world, output, reference)
            self.assertFalse(read_json(Path(output) / 'part2.json')['comparison']['passed'])
            self.assertFalse(world.won)
            self.assertEqual(world.position, (1, 1))

    def test_actual_map_mismatch_is_detected(self):
        world = HeadlessMaze(CASES['corridor'])
        reference = part1(world)
        different = HeadlessMaze(grid('bbbbbbb', 'brfbftb', 'bbbbbbb'))
        discovery = explore(different)
        result = compare(reference, discovery, bfs(discovery.cells, (0, 0), discovery.target))
        self.assertFalse(result['passed'])
        self.assertFalse(result['observed_cells_match_reference'])


def module(name, **attributes):
    result = ModuleType(name)
    result.__dict__.update(attributes)
    return result


class SimulatorHandlersTests(unittest.TestCase):
    """Real Game/Robot/Maze methods, replacing only unavailable ROS/GUI imports."""

    @classmethod
    def setUpClass(cls):
        # These are import stubs, not a substitute for a live ROS integration run.
        stubs = {
            'pygame': module('pygame'),
            'rclpy': module('rclpy'),
            'rclpy.node': module('rclpy.node', Node=object),
            'rclpy.qos': module('rclpy.qos', qos_profile_sensor_data=object()),
            'ament_index_python': module('ament_index_python'),
            'ament_index_python.packages': module(
                'ament_index_python.packages', get_package_share_directory=lambda _: ''),
            'cg_interfaces': module('cg_interfaces'),
            'cg_interfaces.srv': module('cg_interfaces.srv', **{
                name: object for name in ('MoveCmd', 'GetMap', 'Reset', 'Observe')}),
            'cg_interfaces.msg': module('cg_interfaces.msg', RobotSensors=SimpleNamespace),
            'cg.Utils.Screen': module('cg.Utils.Screen', generate_screen=None,
                                      display_image=None, load_images_from_directory=None),
        }
        cls.import_patch = patch.dict(sys.modules, stubs)
        cls.import_patch.start()
        cls.Game = importlib.import_module('cg.Game').Game
        cls.Maze = importlib.import_module('cg.Maze').Maze
        cls.Robot = importlib.import_module('cg.Robot').Robot

    @classmethod
    def tearDownClass(cls):
        cls.import_patch.stop()

    def maze(self, matrix):
        result = self.Maze.__new__(self.Maze)
        result.occupancy_grid = [row.copy() for row in matrix]
        result.draw = lambda: None
        return result

    def game(self, matrix):
        game = self.Game.__new__(self.Game)
        game.state_lock = threading.Lock()
        game.maze = self.maze(matrix)
        game.robot = self.Robot(game.maze)
        game.win = game.win_handled = game.reset_requested = False
        game.map_path = 'fixture.csv'
        game.resolution = 720
        game.handle_input = lambda: None
        game.get_logger = lambda: SimpleNamespace(info=lambda _: None)
        return game

    def test_real_bounds_and_invalid_command(self):
        game = self.game(CASES['open_boundary'])
        self.assertEqual(game.robot.check_surroundings()['up'], 'b')
        self.assertFalse(game.robot.move('left'))
        self.assertFalse(game.robot.move('invalid'))
        self.assertEqual(game.robot.pos, (0, 0))
        snapshot = game.maze.get_occupancy_grid()
        snapshot[0][0] = 'b'
        self.assertEqual(game.maze.get_cell((0, 0)), 'r')

    def test_sensor_snapshot_waits_for_applied_reset(self):
        game = self.game(CASES['corridor'])
        response = game.handle_reset_request(
            SimpleNamespace(is_random=False, map_name=''), SimpleNamespace())
        self.assertTrue(response.success)
        self.assertFalse(game.handle_observe(None, SimpleNamespace()).ready)
        result = game.handle_move_cmd(SimpleNamespace(direction='right'), SimpleNamespace())
        self.assertFalse(result.success)
        with patch('cg.Game.load_from_csv', return_value=CASES['corridor']), \
                patch('cg.Game.Maze', side_effect=lambda matrix, _: self.maze(matrix)):
            game.update()
        self.assertTrue(game.handle_observe(None, SimpleNamespace()).ready)
        self.assertEqual(game.robot.pos, (1, 1))

    def test_workflow_against_real_simulator_handlers(self):
        for name, matrix in CASES.items():
            with self.subTest(name=name), tempfile.TemporaryDirectory() as output:
                game = self.game(matrix)
                test = self

                class Port:
                    map_reads = 0

                    def full_map(self):
                        self.map_reads += 1
                        response = game.handle_map_request(None, SimpleNamespace())
                        rows, cols = response.occupancy_grid_shape
                        flat = response.occupancy_grid_flattened
                        return [flat[r * cols:(r + 1) * cols] for r in range(rows)]

                    def observe(self):
                        response = game.handle_observe(None, SimpleNamespace())
                        test.assertTrue(response.ready)
                        return {key: getattr(response.sensors, key) for key in SENSORS}

                    def move(self, direction):
                        return game.handle_move_cmd(SimpleNamespace(direction=direction),
                                                    SimpleNamespace()).success

                    def reset(self):
                        game.maze = test.maze(matrix)
                        game.robot = test.Robot(game.maze)
                        game.win = False

                port = Port()
                reference = part1(port)
                port.reset()
                result = part2(port, output, reference)
                self.assertTrue(result['comparison']['passed'])
                self.assertEqual(port.map_reads, 1)
                self.assertEqual(game.win, reference['status'] == 'reached')


if __name__ == '__main__':
    unittest.main()
