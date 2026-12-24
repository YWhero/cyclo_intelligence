"""Public GR00T backend factory. Model imports belong to the selected worker."""
from .router import CheckpointEngine


def create_engine():
    return CheckpointEngine()


def __getattr__(name):
    if name == "GR00TInference":
        from runtime.inference_engine import GR00TInference
        return GR00TInference
    raise AttributeError(name)
