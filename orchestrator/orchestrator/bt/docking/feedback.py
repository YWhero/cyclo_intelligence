"""Dedicated camera-transform transport for an active docking action."""
import threading

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from tf2_ros import TransformListener


class DockTransformListener(TransformListener):
    def __init__(self, buffer, context, updated):
        self.updated = updated
        self.stopping = threading.Event()
        node = rclpy.create_node(
            f'aruco_dock_tf_{id(self):x}', context=context, use_global_arguments=False,
            start_parameter_services=False, enable_rosout=False)
        try:
            super().__init__(buffer, node, spin_thread=False)
            self.transport = SingleThreadedExecutor(context=context)
            self.transport.add_node(node)
            self.worker = threading.Thread(target=self._spin, name='dock-tf', daemon=True)
            self.worker.start()
        except Exception:
            node.destroy_node()
            raise

    def callback(self, data):
        super().callback(data)
        self.updated.set()

    def static_callback(self, data):
        super().static_callback(data)
        self.updated.set()

    def _spin(self):
        try:
            while not self.stopping.is_set() and self.node.context.ok():
                self.transport.spin_once(timeout_sec=.1)
        except ExternalShutdownException:
            pass

    def close(self):
        self.stopping.set()
        self.transport.wake()
        self.worker.join(timeout=2.)
        if self.worker.is_alive():
            raise RuntimeError('Docking TF worker did not stop')
        self.transport.remove_node(self.node)
        self.transport.shutdown()
        self.unregister()
        self.node.destroy_node()
