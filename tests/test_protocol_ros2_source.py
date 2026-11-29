import sys
import types
import unittest
from unittest.mock import Mock, patch

from ultron.protocol import sources


class RosSourceContextTest(unittest.TestCase):
    def test_source_reuses_initialized_context_and_owns_its_executor(self):
        rclpy = types.ModuleType("rclpy")
        rclpy.ok = Mock(return_value=True)
        rclpy.init = Mock()
        rclpy.spin = Mock()
        rclpy.spin_once = Mock()
        node = Mock()
        node.get_topic_names_and_types.return_value = [("/camera", ["sensor_msgs/msg/Image"])]
        rclpy.create_node = Mock(return_value=node)
        qos = types.ModuleType("rclpy.qos")
        qos.qos_profile_sensor_data = object()
        executors = types.ModuleType("rclpy.executors")
        executor = Mock()
        executors.SingleThreadedExecutor = Mock(return_value=executor)
        executors.ExternalShutdownException = type("ExternalShutdownException", (Exception,), {})
        utilities = types.ModuleType("rosidl_runtime_py.utilities")
        utilities.get_message = Mock(return_value=object)
        modules = {
            "rclpy": rclpy,
            "rclpy.qos": qos,
            "rclpy.executors": executors,
            "rosidl_runtime_py": types.ModuleType("rosidl_runtime_py"),
            "rosidl_runtime_py.utilities": utilities,
        }

        with patch.dict(sys.modules, modules), patch("ultron.protocol.sources.threading.Thread") as thread:
            mailbox = sources.ros2("/camera")

        self.assertIsInstance(mailbox, sources.Latest)
        rclpy.init.assert_not_called()
        executor.add_node.assert_called_once_with(node)
        executor.spin.side_effect = executors.ExternalShutdownException
        thread.call_args.kwargs["target"]()
        executor.spin.assert_called_once()
        thread.return_value.start.assert_called_once()
        mailbox.close()
        executor.shutdown.assert_called_once_with(timeout_sec=2.0)
        thread.return_value.join.assert_called_once_with(timeout=2.0)
        node.destroy_node.assert_called_once()


if __name__ == "__main__":
    unittest.main()
