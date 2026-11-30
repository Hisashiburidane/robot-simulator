"""Native ROS 2 parameter and Action adapters for simulator-owned devices."""

from action_msgs.msg import GoalStatus
from diagnostic_msgs.msg import DiagnosticArray
from puppypi_lab_interfaces.action import Fold
from rcl_interfaces.msg import IntegerRange, ParameterDescriptor, SetParametersResult
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.parameter import Parameter
from rclpy.task import Future
from rosidl_runtime_py.utilities import get_service
from sensor_msgs.msg import JointState, Temperature
from std_msgs.msg import Float64, String, UInt8, UInt16

from sim.mech import CANCEL_FOLD, FOLD_ACTION, MECH_SERVICES, MECH_TELEMETRY, SET_SUPER, START_FOLD, SUPER_POWER

MESSAGE_TYPES = {
    "DiagnosticArray": DiagnosticArray, "Float64": Float64, "JointState": JointState,
    "String": String, "Temperature": Temperature,
    "UInt8": UInt8, "UInt16": UInt16,
}
OUTPUTS = {topic: (MESSAGE_TYPES[kind.rsplit("/", 1)[1]], 10) for topic, (kind, _) in MECH_TELEMETRY.items()}
SERVICES = {name: get_service(kind) for name, kind in MECH_SERVICES.items()
            if kind.startswith(("std_srvs/", "puppypi_lab_interfaces/"))}


class MechRos:
    def __init__(self, node):
        self.node = node
        self.snapshot = None
        self.syncing_parameter = False
        self.goal = None
        self.completion = None
        self.feedback_stage = None
        node.declare_parameter(SUPER_POWER, 0, ParameterDescriptor(
            description="Super Pack commanded power in percent",
            integer_range=[IntegerRange(from_value=0, to_value=100, step=1)],
        ), ignore_override=True)
        node.add_on_set_parameters_callback(self.set_parameters)
        self.action = ActionServer(
            node, Fold, node.topic_name(FOLD_ACTION), self.execute,
            goal_callback=self.accept, handle_accepted_callback=self.start, cancel_callback=self.cancel,
        )

    def set_parameters(self, parameters):
        setting = next((value for value in parameters if value.name == SUPER_POWER), None)
        if self.syncing_parameter or setting is None:
            return SetParametersResult(successful=True)
        if len(parameters) != 1 or setting.type_ != Parameter.Type.INTEGER:
            return SetParametersResult(successful=False, reason="set super_power separately as an integer from 0 to 100")
        ok, message = self.call(SET_SUPER, {"power": setting.value})
        return SetParametersResult(successful=ok, reason=message)

    def call(self, service, args):
        try:
            ok, values = self.node.remote_call(service, args)
        except TimeoutError:
            return False, "simulator request timed out"
        return ok, values.get("message", "")

    def accept(self, request):
        if self.goal or not 2 <= request.charge_seconds <= 12 or not self.snapshot:
            return GoalResponse.REJECT
        fold = self.snapshot["fold"]
        return GoalResponse.ACCEPT if fold["mounted"] and fold["outcome"] != "running" else GoalResponse.REJECT

    def start(self, handle):
        self.goal = handle
        self.feedback_stage = None
        handle.execute()

    @staticmethod
    def goal_id(handle):
        return bytes(handle.goal_id.uuid).hex()

    def cancel(self, handle):
        if self.goal is None or handle != self.goal:
            return CancelResponse.REJECT
        if self.completion is None:
            return CancelResponse.ACCEPT
        ok, _ = self.call(CANCEL_FOLD, {"goal": self.goal_id(handle)})
        return CancelResponse.ACCEPT if ok else CancelResponse.REJECT

    async def execute(self, handle):
        try:
            if handle.is_cancel_requested:
                handle.canceled()
                return Fold.Result(message="Fold canceled before self-check")
            ok, message = self.call(START_FOLD, {
                "goal": self.goal_id(handle), "charge_seconds": handle.request.charge_seconds,
            })
            if not ok:
                handle.abort()
                return Fold.Result(message=message)
            # The adapter keeps running its socket timer on the single-threaded executor.
            self.completion = Future(executor=self.node.executor)
            return await self.completion
        finally:
            self.goal = None
            self.completion = None

    def update(self):
        if self.snapshot is None:
            return
        power = self.snapshot["super"]["power"]
        if self.node.get_parameter(SUPER_POWER).value != power:
            self.syncing_parameter = True
            try:
                self.node.set_parameters([Parameter(SUPER_POWER, value=power)])
            finally:
                self.syncing_parameter = False
        if self.completion is None or self.completion.done():
            return
        fold = self.snapshot["fold"]
        handle = self.goal
        progress = float(fold["progress"])
        if handle.is_cancel_requested:
            handle.canceled()
            self.completion.set_result(Fold.Result(message="Fold canceled; booster is standing by"))
        elif fold["goal"] != self.goal_id(handle) or fold["outcome"] == "canceled":
            handle.abort()
            self.completion.set_result(Fold.Result(message="simulator reset or ended the goal"))
        elif fold["outcome"] == "succeeded":
            handle.succeed()
            self.completion.set_result(Fold.Result(completed=True, message="Fold simulation complete"))
        elif (stage := (fold["phase"], int(progress * 20))) != self.feedback_stage:
            self.feedback_stage = stage
            handle.publish_feedback(Fold.Feedback(phase=fold["phase"], progress=progress))

    def destroy(self):
        if self.goal and self.goal.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING):
            self.call(CANCEL_FOLD, {"goal": self.goal_id(self.goal)})
        self.action.destroy()
