from __future__ import annotations

import math
import threading
from typing import Callable, Optional

import rclpy
from control_msgs.action import GripperCommand
from diagnostic_msgs.msg import (
    DiagnosticArray,
    DiagnosticStatus,
    KeyValue,
)
from rclpy.action import (
    ActionServer,
    GoalResponse
)
from rclpy.action.server import ServerGoalHandle
from rclpy.callback_groups import (
    MutuallyExclusiveCallbackGroup,
    ReentrantCallbackGroup,
)
from rclpy.timer import Timer
from rclpy.executors import MultiThreadedExecutor
from lifecycle_msgs.msg import State as State_MSG
from rclpy.lifecycle import (
    LifecycleNode,
    LifecycleState,
    TransitionCallbackReturn,
)
from rclpy.qos import qos_profile_sensor_data, qos_profile_system_default
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from rclpy.lifecycle.publisher import LifecyclePublisher

from .legacy_backend import LegacyBackend
from .cfg import GripperConfig

import gc

class ValueOutOfRangeError(ValueError):
    """Raised when a value is not in valid range (min, max)"""

class BackendStoppedError(RuntimeError):
    """Raised when gripper backend is stopped and not able to recover to activate state"""
    def __init__(self, msg='My default message', *args, **kwargs):
        super().__init__(msg, *args, **kwargs)

class Egh80LifecycleDriver(LifecycleNode):

    def __init__(self) -> None:
        super().__init__("egh80_driver")
        self._lock = threading.Lock()
        self._mutually_exclusive_cg = MutuallyExclusiveCallbackGroup()
        self._reentrant_cg = ReentrantCallbackGroup()

        self._backend: Optional[LegacyBackend] = None
        
        self._action_server: Optional[ActionServer] = None
        self._poll_timer: Optional[Timer] = None
        self._command_services = []

        self._joint_state_publisher: Optional[LifecyclePublisher] = None
        self._diagnostic_publisher: Optional[LifecyclePublisher] = None

        self.config: Optional[GripperConfig] = None
        GripperConfig.declare_node_parameters(self)

    def _is_active(self) -> bool:
        return (
            self._state_machine.current_state[0]
            == State_MSG.PRIMARY_STATE_ACTIVE
        )

    def on_configure(self, state: LifecycleState) -> TransitionCallbackReturn:
        self.get_logger().info(f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'configure'")

        self.config = GripperConfig.from_node(self)
        self.config.validate()

        self._backend = LegacyBackend()

        self._joint_state_publisher = (
            self.create_lifecycle_publisher(
                JointState,
                "joint_states",
                qos_profile_sensor_data,
            )
        )

        self._diagnostic_publisher = (
            self.create_lifecycle_publisher(
                DiagnosticArray,
                "diagnostics",
                qos_profile_system_default,
            )
        )

        self._poll_timer = self.create_timer(
            1.0 / self.config.poll_rate_hz,
            self._poll_hardware,
            callback_group=self._mutually_exclusive_cg,
        )
        self._poll_timer.cancel()

        self._command_services = [
            self.create_service(
                Trigger,
                "egh80/acknowledge",
                self._acknowledge_callback,
                callback_group=self._reentrant_cg,
            ),
            self.create_service(
                Trigger,
                "/egh80/reference",
                self._reference_callback,
                callback_group=self._reentrant_cg,
            ),
            self.create_service(
                Trigger,
                "/egh80/stop",
                self._stop_callback,
                callback_group=self._reentrant_cg,
            ),
            self.create_service(
                Trigger,
                "/egh80/fast_stop",
                self._fast_stop_callback,
                callback_group=self._reentrant_cg,
            ),
            self.create_service(
                Trigger,
                "/egh80/grip",
                self._grip_callback,
                callback_group=self._reentrant_cg,
            )
        ]

        self._action_server = ActionServer(
            self,
            GripperCommand,
            "/egh80_gripper_controller/gripper_cmd",
            execute_callback=(
                self._execute_gripper_command
            ),
            goal_callback=self._goal_callback,
            callback_group=self._reentrant_cg
        )

        return TransitionCallbackReturn.SUCCESS

    def on_activate(
        self,
        state: LifecycleState,
    ) -> TransitionCallbackReturn:
        self.get_logger().info(f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'activate'")
        self._backend.connect_ack_ref_gripper(self.config.gateway_ip)

        result = super().on_activate(state)
        if result != TransitionCallbackReturn.SUCCESS:
            self._backend.disconnect_and_clear()
            return result
        
        self._poll_timer.reset()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(
        self,
        state: LifecycleState,
    ) -> TransitionCallbackReturn:
        self.get_logger().info(f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'shut down'")

        if self._poll_timer is not None:
            self._poll_timer.cancel()
        
        if not self._lock.acquire(blocking=False):
            self.get_logger().error(
                "Shutdown failed: a legacy command is running")
            if state.label == "active":
                self._poll_timer.reset()
            return TransitionCallbackReturn.FAILURE

        try:
            if self._backend is not None and self._backend.is_connected():
                self._backend.stop()
                self._backend.disconnect_and_clear()
                
            result = super().on_shutdown(state)
            if result != TransitionCallbackReturn.SUCCESS:
                if state.label == "active":
                    raise BackendStoppedError()
                    # self._poll_timer.reset()                  
                return result
        finally:
            self._lock.release()

        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(
        self,
        state: LifecycleState,
    ) -> TransitionCallbackReturn:
        self.get_logger().info(f"Node '{self.get_name()}' is in state '{state.label}'. Transitioning to 'deactivate'")
        
        self._poll_timer.cancel()

        if not self._lock.acquire(blocking=False):
            self.get_logger().error("Deactivation failed: an another command is running")
            self._poll_timer.reset()
            return TransitionCallbackReturn.FAILURE

        try:
            if self._backend is not None:
                self._backend.stop()
                self._backend.disconnect_and_clear()

            result = super().on_deactivate(state)
            if result != TransitionCallbackReturn.SUCCESS:
                raise BackendStoppedError()
                # self._poll_timer.reset()
                return result
        finally:
            self._lock.release()

        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(
        self,
        state: LifecycleState,
    ) -> TransitionCallbackReturn:
        if self._backend is not None:
            self._backend.disconnect_and_clear()
            self._backend = None

        if self._poll_timer is not None:
            self._poll_timer.cancel()
            self.destroy_timer(self._poll_timer)
            self._poll_timer = None

        if self._action_server is not None:
            self._action_server.destroy()
            self._action_server = None

        for service in self._command_services:
            self.destroy_service(service)
        self._command_services.clear()

        if self._joint_state_publisher is not None:
            self.destroy_lifecycle_publisher(
                self._joint_state_publisher
            )
            self._joint_state_publisher = None

        if self._diagnostic_publisher is not None:
            self.destroy_lifecycle_publisher(
                self._diagnostic_publisher
            )
            self._diagnostic_publisher = None

        self.config = None

        gc.collect()

        return TransitionCallbackReturn.SUCCESS

    def on_error(
        self,
        state: LifecycleState,
    ) -> TransitionCallbackReturn:
        self.get_logger().error(
            f"Handling lifecycle error from '{state.label}'"
        )

        if self._poll_timer is not None:
            self._poll_timer.cancel()
            self.destroy_timer(self._poll_timer)
            self._poll_timer = None

        if self._backend is not None:
            self._backend.disconnect_and_clear()
            self._backend = None

        if self._action_server is not None:
            self._action_server.destroy()
            self._action_server = None

        for service in self._command_services:
            self.destroy_service(service)
        self._command_services.clear()

        if self._joint_state_publisher is not None:
            self.destroy_lifecycle_publisher(
                self._joint_state_publisher
            )
            self._joint_state_publisher = None

        if self._diagnostic_publisher is not None:
            self.destroy_lifecycle_publisher(
                self._diagnostic_publisher
            )
            self._diagnostic_publisher = None
        
        self.config = None
        
        result = super().on_error(state)

        return result

    def _poll_hardware(self):
        state = self._backend.get_state()
        if state is None:
            return
        position_percent, status = state

        status_description: str = {
            0: "0: Error",
            1: "1: Out of specification",
            2: "2: Maintenance required",
            3: "3: Ready for operation"
            }.get(status, f"Unknown gripper status: {status}")
        
        self._publish_joint_state(position_percent=position_percent)
        self._publish_diagnostics(status_description=status_description)

    def _publish_joint_state(
        self,
        position_percent: int,
    ) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [self.config.joint_name]
        message.position = [position_percent]

        self._joint_state_publisher.publish(message)

    def _publish_diagnostics(
        self,
        status_description: str,
        error: Optional[str] = None,
    ) -> None:
        message = DiagnosticArray()
        message.header.stamp = self.get_clock().now().to_msg()

        diagnostic = DiagnosticStatus()
        diagnostic.name = self.config.joint_name
        diagnostic.hardware_id = (
            f"egh80-turck-iolink@{self.config.gateway_ip}"
        )

        diagnostic.level = DiagnosticStatus.OK
        diagnostic.message = "Communication OK"
        if error is not None:
            diagnostic.level = DiagnosticStatus.ERROR
            diagnostic.message = error

        diagnostic.values = [
            KeyValue(key="gateway_ip", value=self.config.gateway_ip),
            KeyValue(key="status_description", value=status_description),
        ]

        message.status = [diagnostic]
        self._diagnostic_publisher.publish(message)

    def _percent_to_metres(
        self,
        position_percent: float,
    ) -> float:
        self.validate_range(name="position_percent", value=position_percent, min=0.0, max=100.0)
        
        return (position_percent / 100.0) * self.config.max_travel_m

    def _metres_to_percent(
        self,
        position_m: float,
    ) -> float:
        self.validate_range(name="position_m", value=position_m, min=0.0, max=self.config.max_travel_m)

        return (position_m / self.config.max_travel_m) * 100.0

    def validate_range(self, name: str, value: float, min: float, max: float, raise_error: bool = True) -> bool:
        is_valid = math.isfinite(value) and min <= value <= max
        if raise_error and not is_valid:
            raise ValueOutOfRangeError(f"{name} is out of valid range: [{min}, {max}]")
        return is_valid

    def _acknowledge_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if not self._is_active():
            response.success = False
            response.message = "Gripper driver is not active"
            return response

        return self._execute_trigger(
            response,
            "acknowledge",
            self._backend.acknowledge,
        )

    def _reference_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if not self._is_active():
            response.success = False
            response.message = "Gripper driver is not active"
            return response

        return self._execute_trigger(
            response,
            "reference",
            self._backend.reference,
        )

    def _stop_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if not self._is_active():
            response.success = False
            response.message = "Gripper driver is not active"
            return response

        return self._execute_trigger(
            response,
            "stop",
            self._backend.stop,
        )

    def _fast_stop_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if not self._is_active():
            response.success = False
            response.message = "Gripper driver is not active"
            return response

        return self._execute_trigger(
            response,
            "fast stop",
            self._backend.fast_stop,
        )

    def _grip_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        if not self._is_active():
            response.success = False
            response.message = "Gripper driver is not active"
            return response

        return self._execute_trigger(
            response,
            "grip",
            self._backend.grip,
        )

    def _execute_trigger(
        self,
        response: Trigger.Response,
        command_name: str,
        operation: Callable[[], bool],
    ) -> Trigger.Response:
        if not self._lock.acquire(blocking=False):
            response.success = False
            response.message = "Another gripper command is running"
            return response
        
        try:
            response.success = operation()
            response.message = (f"{command_name} completed")
        finally:
            self._lock.release()

        return response

    def _goal_callback(
        self,
        goal_request: GripperCommand.Goal,
    ) -> GoalResponse:

        if not self._is_active():
            self.get_logger().warning("Rejecting goal: is not active")
            return GoalResponse.REJECT
        
        if self._lock.locked():
            self.get_logger().warning("Rejecting goal: another command is running")
            return GoalResponse.REJECT

        target_m = float(
            goal_request.command.position
        )

        if not self.validate_range(
            name=None, value=target_m, min=0.0, max=self.config.max_travel_m, raise_error=False
            ):
            self.get_logger().warning(
                f"Rejecting goal: target position is not in valid range: [0, {self.config.max_travel_m}]"
            )
            return GoalResponse.REJECT

        return GoalResponse.ACCEPT

    def _execute_gripper_command(
        self,
        goal_handle: ServerGoalHandle,
    ) -> GripperCommand.Result:
        result = GripperCommand.Result()

        if not self._lock.acquire(blocking=False):
            goal_handle.abort()
            return result

        try:
            request: GripperCommand.Goal = goal_handle.request
            target_percent = request.command.position

            # before action
            feedback = GripperCommand.Feedback()
            feedback.position = self._percent_to_metres(self._backend.get_position_percent())
            feedback.effort = 0.0
            feedback.stalled = False
            feedback.reached_goal = False
            goal_handle.publish_feedback(feedback)

            self.get_logger().info(
                f"Commanding {target_percent:.2f}% "
            )

            # execute action
            self._backend.set_position_percent(target_percent)

            result.reached_goal = self._backend.command_succeeded()

            # after action
            result.position = self._backend.get_position_percent()
            feedback.position = result.position
            feedback.effort = result.effort
            feedback.stalled = result.stalled
            feedback.reached_goal = result.reached_goal
            goal_handle.publish_feedback(feedback)

            if result.reached_goal:
                goal_handle.succeed()
            else:
                goal_handle.abort()

        finally:
            self._lock.release()

        return result


def main(args=None) -> None:
    rclpy.init(args=args)

    node = Egh80LifecycleDriver()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()