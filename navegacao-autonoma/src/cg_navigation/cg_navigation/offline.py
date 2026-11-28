"""Repeatable headless validation, explicitly separate from ROS/Pygame evidence."""

import argparse
import csv
from pathlib import Path

from .core import DIRECTIONS, FREE, SENSORS, add, grid_cells
from .workflow import part1, part2, write_json


class HeadlessMaze:
    """Small port with the same four moves, local sensors and terminal target."""

    def __init__(self, grid):
        self.grid = [list(row) for row in grid]
        self.cells = grid_cells(self.grid)
        self.map_reads = 0
        self.reset()

    def reset(self):
        self.position = next(p for p, value in self.cells.items() if value == 'r')
        self.target = next(p for p, value in self.cells.items() if value == 't')
        self.won = False

    def full_map(self):
        self.map_reads += 1
        return [row.copy() for row in self.grid]

    def observe(self):
        return {name: ('f' if self.cells.get(add(self.position, offset)) == 'r'
                       else self.cells.get(add(self.position, offset), 'b'))
                for name, offset in SENSORS.items()}

    def move(self, direction):
        if self.won or direction not in DIRECTIONS:
            return False
        destination = add(self.position, DIRECTIONS[direction])
        if self.cells.get(destination) not in FREE:
            return False
        self.position = destination
        self.won = self.position == self.target
        return True


def run_demo(grid, output, max_moves=100000):
    world = HeadlessMaze(grid)
    first = part1(world)
    first['execution_backend'] = 'headless'
    write_json(Path(output) / 'part1.json', first)
    world.reset()
    reads_before = world.map_reads
    second = part2(world, output, first, max_moves)
    second['execution_backend'] = 'headless'
    second['full_map_reads_during_part2'] = world.map_reads - reads_before
    write_json(Path(output) / 'part2.json', second)
    return first, second


def main(args=None):
    parser = argparse.ArgumentParser(description='Validação sem ROS nem janela gráfica')
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=Path('results/offline'))
    parser.add_argument('--max-moves', type=int, default=100000)
    options = parser.parse_args(args)
    if options.max_moves < 0:
        parser.error('max-moves deve ser não negativo.')
    try:
        with options.map.open(newline='', encoding='utf-8') as stream:
            grid = list(csv.reader(stream))
        first, second = run_demo(grid, options.output, options.max_moves)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f'Erro: {error}\n')
    print(f'Backend: headless (não executa ROS/Pygame)\n'
          f'Parte 1: {first["status"]}; distância={first["distance"]}\n'
          f'Parte 2: {second["status"]}; distância={second["distance"]}\n'
          f'Comparação: {second["comparison"]["passed"]}\n'
          f'Consultas ao mapa completo na parte 2: '
          f'{second["full_map_reads_during_part2"]}\n'
          f'Resultados: {options.output.resolve()}')


if __name__ == '__main__':
    main()
