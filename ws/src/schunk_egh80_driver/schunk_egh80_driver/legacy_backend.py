from __future__ import annotations

import threading

from .gripper import Gripper
from typing import Optional

class LegacyBackendError(RuntimeError):
    """Raised when the legacy gripper backend fails."""

class GripperNotConstructedError(LegacyBackendError):
    """Raised when no instance controlling the gripper is constructed"""

from functools import wraps

def translate_errors(message):
    def decorator(method):
        @wraps(method)
        def wrapper(self, *args, **kwargs):
            try:
                return method(self, *args, **kwargs)
            except LegacyBackendError:
                raise
            except Exception as exc:
                raise LegacyBackendError(f"{message}: {exc}") from exc
        return wrapper
    return decorator


def raise_no_gripper_error(method):
    @wraps(method)
    def wrapper(self, *args, **kwargs):
        with self._lock:
            if self._gripper is None:
                raise GripperNotConstructedError("Gripper has not been constructed")
            return method(self, *args, **kwargs)
    return wrapper


class LegacyBackend:

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._gripper: Optional[Gripper] = None

    def is_connected(self) -> bool:
        with self._lock:
            if self._gripper is None:
                return False
            return not self._gripper.client.socket is None

    @translate_errors("Failed to initialize gripper")
    def connect_ack_ref_gripper(self, gateway_ip: str) -> bool:
        """
        Constructing 'Gripper' will connect, acknowledge and reference the physical gripper.
        """
        with self._lock:
            self.disconnect_and_clear()

            self._gripper = Gripper(gateway_ip)
            return True

    @translate_errors("Failed to disconnect gripper")
    def disconnect_and_clear(self) -> bool:
        with self._lock:
            if self._gripper is None:
                return True

            if self.is_connected():
                self._gripper.disconnect()

            self._gripper = None
            return True

    def get_state(self) -> Optional[tuple[float, int]]:
        if not self._lock.acquire(blocking=False):
            return None
        try:
            position_percent = self.get_position_percent()
            status = self.get_status()
            return position_percent, status
        finally:
            self._lock.release()

    @translate_errors("Failed to read gripper status")
    def get_status(self) -> int:
        with self._lock:
            if not self.is_connected():
                raise Exception("Gripper object not connected")
            return self._gripper.get_status()

    @translate_errors("Failed to read gripper position")
    @raise_no_gripper_error
    def get_position_percent(self) -> float:
        with self._lock:
            if not self.is_connected():
                raise Exception("Gripper object not connected")
            return float(self._gripper.get_position())

    @translate_errors("Failed to read command result")
    @raise_no_gripper_error
    def command_succeeded(self) -> bool:
        with self._lock:
            return bool(self._gripper.success())

    @translate_errors("Acknowledge failed")
    @raise_no_gripper_error
    def acknowledge(self) -> bool:
        with self._lock:
            self._gripper.acknowledge()
            return True

    @translate_errors("Reference failed")
    @raise_no_gripper_error
    def reference(self) -> bool:
        with self._lock:
            self._gripper.reference()
            return True
    
    @translate_errors("Position command failed")
    @raise_no_gripper_error
    def set_position_percent(self, position_percent: int) -> bool:
        with self._lock:
            self._gripper.set_position(position_percent)
            return True

    @translate_errors("Grip command failed")
    @raise_no_gripper_error
    def grip(self, force_level: int = 4) -> bool:
        with self._lock:
            self._gripper.grip(force=force_level)
            return True

    @translate_errors("Release command failed")
    @raise_no_gripper_error
    def release(self) -> bool:
        with self._lock:
            self._gripper.release()
            return True

    @translate_errors("Controlled stop failed")
    @raise_no_gripper_error
    def stop(self) -> bool:
        with self._lock:
            self._gripper.stop()
            return True

    @translate_errors("Fast stop failed")
    @raise_no_gripper_error
    def fast_stop(self) -> bool:
        with self._lock:
            self._gripper.fast_stop()
            return True

