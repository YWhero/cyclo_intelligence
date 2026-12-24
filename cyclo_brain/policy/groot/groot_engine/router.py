"""Serialize GR00T engine requests and keep one checkpoint family resident."""
from contextlib import ExitStack
from multiprocessing import get_context
from threading import Lock
import logging
from multiprocessing.util import Finalize
from copy import copy

from runtime.checkpoint_runtime import checkpoint_runtime, resolve_directory, select_source

logger = logging.getLogger("groot_inference")


def _serve(connection, family, path):
    with connection, ExitStack() as stack:
        try:
            if family == "guidedvla":
                from runtime.guidedvla import guided_source
                stack.enter_context(guided_source(path))
            select_source(family)
            from runtime.inference_engine import GR00TInference
            engine = GR00TInference(standard=(family == "standard"), guided=(family == "guidedvla"))
        except Exception as exc:
            # Reply to the first LOAD with the source validation/import error.
            logger.exception("GR00T worker initialization failed")
            try:
                connection.recv()
                connection.send({"success": False, "message": str(exc)})
            except (EOFError, OSError):
                pass
            return
        try:
            while True:
                try:
                    method, request = connection.recv()
                except EOFError:
                    break
                try:
                    if method == "load":
                        result = engine.load_policy(request)
                    elif method == "predict":
                        result = engine.get_action_chunk(request)
                    elif method == "cleanup":
                        engine.cleanup()
                        result = {"success": True}
                    else:
                        raise ValueError(f"Unknown engine request {method!r}")
                except Exception as exc:
                    logger.exception("GR00T %s failed", method)
                    result = {"success": False, "message": str(exc)}
                connection.send(result)
        finally:
            engine.cleanup()


class CheckpointEngine:
    def __init__(self):
        self._lock = Lock()
        self._connection = self._process = self._family = None
        self._loaded = False
        # Close the pipe before multiprocessing joins non-daemon children.
        Finalize(None, self._close, exitpriority=15)

    def _close(self):
        self._loaded = False
        if self._connection is not None:
            self._connection.close()
        if self._process is not None:
            self._process.join(10)
            if self._process.is_alive():
                self._process.kill()
                self._process.join()
            self._process.close()
        self._connection = self._process = self._family = None

    def _start(self, family, path):
        ctx = get_context("spawn")
        parent, child = ctx.Pipe()
        try:
            process = ctx.Process(target=_serve, args=(child, family, path), name=f"groot-{family}")
            process.start()
        except BaseException:
            parent.close()
            raise
        finally:
            child.close()
        self._process, self._connection, self._family = process, parent, family

    def _request(self, method, request=None):
        try:
            self._connection.send((method, request))
            return self._connection.recv()
        except (EOFError, OSError) as exc:
            self._close()
            return {"success": False, "message": f"GR00T worker disconnected: {exc}"}

    def load_policy(self, request):
        with self._lock:
            self._loaded = False
            try:
                request = copy(request)
                request.model_path = resolve_directory(request.model_path)
                family = checkpoint_runtime(request.model_path)
                if self._family != family or not self._process.is_alive():
                    self._close()
                    self._start(family, request.model_path)
                logger.info("Selected GR00T N1.7 %s for %s", family, request.model_path)
                result = self._request("load", request)
                self._loaded = result.get("success", False)
                if not self._loaded:
                    self._close()
                result["message"] = f"[GR00T N1.7 {family}] " + result.get("message", "")
                return result
            except Exception as exc:
                self._close()
                return {"success": False, "message": str(exc)}

    def get_action_chunk(self, request):
        with self._lock:
            if not self._loaded:
                return {"success": False, "message": "No GR00T checkpoint loaded"}
            return self._request("predict", request)

    def cleanup(self):
        with self._lock:
            self._loaded = False
            if self._connection is not None:
                self._request("cleanup")
