"""ROS service adapter; planning and exploration remain in the pure core."""

import argparse
from pathlib import Path
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from cg_interfaces.srv import GetMap, MoveCmd, Observe, Reset

from .core import SENSORS
from .workflow import part1, part2, read_json, write_json


class RosMaze(Node):
    def __init__(self, timeout=15.0, move_delay=0.02, map_name=''):
        super().__init__('cg_navigation')
        self.timeout = timeout
        self.move_delay = move_delay
        self.map_name = map_name
        self.map_reads = 0
        self._maze_clients = {
            'map': self.create_client(GetMap, '/get_map'),
            'move': self.create_client(MoveCmd, '/move_command'),
            'observe': self.create_client(Observe, '/observe'),
            'reset': self.create_client(Reset, '/reset'),
        }

    def call(self, name, request):
        client = self._maze_clients[name]
        if not client.wait_for_service(timeout_sec=self.timeout):
            raise RuntimeError(f'Serviço {client.srv_name} indisponível. '
                               'Recompile e inicie o simulador atualizado.')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=self.timeout)
        if not future.done():
            future.cancel()
            raise TimeoutError(f'Tempo esgotado em {client.srv_name}; '
                               'o comando pode ter sido aplicado. Reinicie a execução.')
        result = future.result()
        if result is None:
            raise RuntimeError(f'Sem resposta de {client.srv_name}.')
        return result

    def observe(self):
        deadline = time.monotonic() + self.timeout
        while rclpy.ok() and time.monotonic() < deadline:
            response = self.call('observe', Observe.Request())
            if response.ready:
                return {name: getattr(response.sensors, name) for name in SENSORS}
            time.sleep(0.02)
        raise TimeoutError('O simulador não terminou o reinício.')

    def full_map(self):
        self.map_reads += 1
        response = self.call('map', GetMap.Request())
        shape = response.occupancy_grid_shape
        flat = response.occupancy_grid_flattened
        if len(shape) != 2 or not all(shape) or len(flat) != shape[0] * shape[1]:
            raise RuntimeError('Mapa ausente ou dimensões inválidas.')
        return [list(flat[i * shape[1]:(i + 1) * shape[1]])
                for i in range(shape[0])]

    def move(self, direction):
        request = MoveCmd.Request()
        request.direction = direction
        response = self.call('move', request)
        # Deliberately ignore robot_pos and target_pos: mapping uses local odometry.
        if self.move_delay:
            time.sleep(self.move_delay)
        return response.success

    def reset(self):
        request = Reset.Request()
        request.is_random = False
        request.map_name = self.map_name
        response = self.call('reset', request)
        if not response.success:
            raise RuntimeError(f'Não foi possível carregar {self.map_name!r}.')
        self.observe()  # Reset is acknowledged before Pygame actually applies it.


def parser():
    result = argparse.ArgumentParser(description='Navegação autônoma Culling Games')
    result.add_argument('--mode', choices=('part1', 'part2', 'demo'), default='demo')
    result.add_argument('--output', type=Path, default=Path('results/ros'))
    result.add_argument('--reference', type=Path,
                        help='part1.json para comparar a parte 2; não lido pelo explorador')
    result.add_argument('--map', default='', help='CSV instalado em cg/maps; vazio mantém o atual')
    result.add_argument('--timeout', type=float, default=15.0)
    result.add_argument('--move-delay', type=float, default=0.02)
    result.add_argument('--max-moves', type=int, default=100000)
    return result


def main(args=None):
    argv = sys.argv if args is None else ['navigate', *args]
    options = parser().parse_args(remove_ros_args(args=argv)[1:])
    if options.timeout <= 0 or options.move_delay < 0 or options.max_moves < 0:
        parser().error('timeout deve ser positivo; move-delay e max-moves não negativos.')
    rclpy.init(args=argv)
    node = RosMaze(options.timeout, options.move_delay, options.map)
    try:
        node.reset()
        reference = None
        if options.mode in ('part1', 'demo'):
            reference = part1(node)
            reference['execution_backend'] = 'ros'
            write_json(options.output / 'part1.json', reference)
            node.get_logger().info(f'Parte 1: {reference["status"]}, '
                                   f'distância={reference["distance"]}')
        if options.mode in ('part2', 'demo'):
            if options.mode == 'demo':
                node.reset()
            elif options.reference:
                reference = read_json(options.reference)
            reads_before = node.map_reads
            result = part2(node, options.output, reference, options.max_moves)
            result['execution_backend'] = 'ros'
            result['full_map_reads_during_part2'] = node.map_reads - reads_before
            write_json(options.output / 'part2.json', result)
            node.get_logger().info(f'Parte 2: {result["status"]}, '
                                   f'distância={result["distance"]}, '
                                   f'comparação={result["comparison"]}')
        node.get_logger().info(f'Resultados em {options.output.resolve()}')
    except (RuntimeError, ValueError, OSError, KeyError, TimeoutError) as error:
        node.get_logger().error(str(error))
        raise SystemExit(1) from error
    except KeyboardInterrupt:
        node.get_logger().info('Execução interrompida.')
        raise SystemExit(130)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
