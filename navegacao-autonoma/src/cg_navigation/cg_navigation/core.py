"""Unit-cost shortest paths and online exploration using local observations."""

from collections import deque
from dataclasses import dataclass


# This order is shared by both BFS runs so ties produce the same route.
DIRECTIONS = {'up': (-1, 0), 'down': (1, 0),
              'left': (0, -1), 'right': (0, 1)}
SENSORS = {**DIRECTIONS, 'up_left': (-1, -1), 'up_right': (-1, 1),
           'down_left': (1, -1), 'down_right': (1, 1)}
FREE = {'f', 'r', 't'}


def add(position, offset):
    return position[0] + offset[0], position[1] + offset[1]


def grid_cells(grid):
    """Validate a complete map before accepting it as a reference."""
    if not grid or not grid[0] or any(len(row) != len(grid[0]) for row in grid):
        raise ValueError('O mapa deve ser uma matriz retangular não vazia.')
    cells = {(r, c): value for r, row in enumerate(grid)
             for c, value in enumerate(row)}
    if any(value not in FREE | {'b'} for value in cells.values()):
        raise ValueError('Célula inválida: use somente r, t, f e b.')
    if sum(value == 'r' for value in cells.values()) != 1:
        raise ValueError('O mapa deve conter exatamente um robô (r).')
    if sum(value == 't' for value in cells.values()) != 1:
        raise ValueError('O mapa deve conter exatamente um alvo (t).')
    return cells


def bfs(cells, start, target):
    """Return a shortest path (including endpoints), or None if unreachable.

    Missing/unknown cells are never traversable. Time and memory: O(V + E).
    """
    if cells.get(start) not in FREE or cells.get(target) not in FREE:
        return None
    parents = {start: None}
    queue = deque([start])
    while queue:
        current = queue.popleft()
        if current == target:
            path = []
            while current is not None:
                path.append(current)
                current = parents[current]
            return path[::-1]
        for offset in DIRECTIONS.values():
            neighbor = add(current, offset)
            if cells.get(neighbor) in FREE and neighbor not in parents:
                parents[neighbor] = current
                queue.append(neighbor)
    return None


def direction_between(start, end):
    delta = end[0] - start[0], end[1] - start[1]
    for name, offset in DIRECTIONS.items():
        if delta == offset:
            return name
    raise ValueError(f'Movimento não cardinal: {start} -> {end}')


def valid_path(cells, path, start, target):
    if not path or path[0] != start or path[-1] != target:
        return False
    return (all(cells.get(p) in FREE for p in path)
            and all(abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1
                    for a, b in zip(path, path[1:])))


def follow(io, path):
    """Execute one command at a time and stop immediately on a failed move."""
    for start, end in zip(path, path[1:]):
        if not io.move(direction_between(start, end)):
            raise RuntimeError(f'Movimento recusado: {start} -> {end}')


@dataclass
class Discovery:
    cells: dict
    target: object
    visited: set
    trace: list


def explore(io, max_moves=100000):
    """DFS with physical backtracking, starting at relative coordinate (0, 0).

    The port exposes only observe() and move(). No complete map, goal coordinates
    or absolute robot coordinates are requested here. The target is sensed but
    never entered: reaching it would stop the actual simulator. Every reachable
    non-target vertex is visited, and the robot returns to its starting point.
    """
    cells = {(0, 0): 'f'}
    visited = {(0, 0)}
    stack = [(0, 0)]
    trace = [(0, 0)]
    target = None
    while stack:
        current = stack[-1]
        observation = io.observe()
        if set(observation) != set(SENSORS):
            raise ValueError('Observação incompleta dos oito sensores.')
        for name, offset in SENSORS.items():
            value = observation[name]
            if value not in FREE | {'b'}:
                raise ValueError(f'Valor inválido do sensor {name}: {value}')
            position = add(current, offset)
            normalized = 'f' if value == 'r' else value
            if position in cells and cells[position] != normalized:
                raise RuntimeError(f'O ambiente mudou na célula {position}.')
            cells[position] = normalized
            if value == 't':
                if target is not None and target != position:
                    raise RuntimeError('Mais de um alvo observado.')
                target = position

        destination = next((add(current, offset)
                            for offset in DIRECTIONS.values()
                            if cells.get(add(current, offset)) == 'f'
                            and add(current, offset) not in visited), None)
        if destination is None and len(stack) == 1:
            break
        if len(trace) - 1 >= max_moves:
            raise RuntimeError(f'Limite de {max_moves} movimentos de exploração atingido.')
        if destination is None:
            destination = stack[-2]
            if not io.move(direction_between(current, destination)):
                raise RuntimeError('Falha ao retornar pelo caminho conhecido.')
            stack.pop()
        else:
            if not io.move(direction_between(current, destination)):
                raise RuntimeError('Movimento recusado em célula observada como livre.')
            visited.add(destination)
            stack.append(destination)
        trace.append(destination)
    return Discovery(cells, target, visited, trace)
