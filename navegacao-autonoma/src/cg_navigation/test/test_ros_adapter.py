"""Guard the adapter against collisions with the ROS Node client registry."""

import importlib
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def module(name, **attributes):
    result = ModuleType(name)
    result.__dict__.update(attributes)
    return result


class NodeContract:
    """Model Node's read-only public clients property and owned client list."""

    def __init__(self, name):
        self._clients = []

    @property
    def clients(self):
        return iter(self._clients)

    def create_client(self, service_type, name):
        client = SimpleNamespace(srv_name=name)
        self._clients.append(client)
        return client


class RosAdapterTests(unittest.TestCase):
    def test_constructor_preserves_read_only_node_clients(self):
        services = {name: type(name, (), {'Request': SimpleNamespace})
                    for name in ('GetMap', 'MoveCmd', 'Observe', 'Reset')}
        stubs = {
            'rclpy': module('rclpy'),
            'rclpy.node': module('rclpy.node', Node=NodeContract),
            'rclpy.utilities': module('rclpy.utilities', remove_ros_args=lambda args: args),
            'cg_interfaces': module('cg_interfaces'),
            'cg_interfaces.srv': module('cg_interfaces.srv', **services),
        }
        with patch.dict(sys.modules, stubs):
            # Import afresh even if a ROS-enabled test runner loaded the adapter.
            sys.modules.pop('cg_navigation.ros_node', None)
            try:
                adapter = importlib.import_module('cg_navigation.ros_node')
                node = adapter.RosMaze()
                self.assertEqual([client.srv_name for client in node.clients],
                                 ['/get_map', '/move_command', '/observe', '/reset'])
                self.assertEqual(set(node._maze_clients), {'map', 'move', 'observe', 'reset'})
                response = SimpleNamespace(success=True)
                client = node._maze_clients['move']
                client.wait_for_service = lambda timeout_sec: True
                client.call_async = lambda request: SimpleNamespace(
                    done=lambda: True, result=lambda: response)
                with patch.object(adapter.rclpy, 'spin_until_future_complete',
                                  create=True):
                    self.assertIs(node.call('move', services['MoveCmd'].Request()), response)
            finally:
                sys.modules.pop('cg_navigation.ros_node', None)


if __name__ == '__main__':
    unittest.main()
