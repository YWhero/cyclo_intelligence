"""BT ports for immutable taught goals. Load perception only for docking actions."""

from orchestrator.bt.actions.base_action import BaseAction
from orchestrator.bt.bt_core import NodeStatus


class DockMixin:
    def __init__(self, node, target: str = '', timeout: float = 60.0, topic_config=None):
        from shared.docking.targets import load

        super().__init__(node, type(self).__name__)
        self.record = load(target, type(self).__name__)
        self.timeout = float(timeout)
        if not 5 <= self.timeout <= 180:
            raise ValueError('Timeout must be 5–180 s')
        self.topics = topic_config or {}
        self.runtime = None

    @classmethod
    def from_xml_params(cls, context, name, params):
        if set(params) - {'target', 'timeout'}:
            raise ValueError('Unexpected docking parameter')
        action = cls(context.node, topic_config=context.topic_config, **params)
        action.name = name
        return action

    def tick(self):
        if self.runtime is None:
            try:
                from ._dock_runtime import DockRuntime

                self.runtime = DockRuntime(self)
            except ImportError as exc:
                self.log_error(str(exc))
                return NodeStatus.FAILURE
        return self.runtime.tick()

    def reset(self):
        if self.runtime:
            self.runtime.reset()
            self.runtime = None
        super().reset()


class VisionDock(DockMixin, BaseAction):
    """Register calibrated fixed visual landmarks."""


class LidarDock(DockMixin, BaseAction):
    """Align with two non-parallel stationary surfaces."""
