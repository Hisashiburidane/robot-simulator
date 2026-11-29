"""Design interfaces for the ROS learning workbench. Wire field names are shared with TypeScript.

The simulator owns device state. The catalog describes how a learner can observe or
change it. ROS topic and service discovery remains the authority on availability.
"""

from typing import Literal, Protocol, TypedDict


class Endpoint(TypedDict):
    # Absolute graph name, or a parameter key relative to the owning node.
    name: str
    kind: Literal["topic", "service", "action", "parameter"]
    # Fully qualified ROS interface type, or the ROS parameter type such as "double".
    ros_type: str
    # Operation available to the learner. A control and its feedback are separate entries.
    operation: Literal["subscribe", "publish", "call", "send_goal", "get", "set"]
    # Parameters belong to a node. Null for other endpoint kinds.
    node: str | None
    # Unit of the observed or controlled value. Null for composite/non-numeric interfaces.
    unit: str | None


class DeviceDescription(TypedDict):
    id: str
    label: str
    endpoints: list[Endpoint]


class LessonOperation(TypedDict):
    label: str
    # Exact argv including "ros2". One item per argument, without shell quoting.
    argv: list[str]


class FeedbackBinding(TypedDict):
    # Use the matching source on the same simulator instance. Only "ros2" names receive
    # a native robot namespace. "virtual" names follow the current rosbridge contract.
    source: Literal["ros2", "virtual"]
    topic: str
    # Path into the received message, e.g. ["temperature"]. Empty means the whole message.
    field_path: list[str]
    view: Literal["number", "color", "image", "trajectory", "scan", "objects"]
    label: str
    unit: str | None


class LessonScene(TypedDict):
    id: str
    label: str
    device_ids: list[str]
    # These names must resolve in the active profile. Populate from profile bindings.
    operations: list[LessonOperation]
    feedback: list[FeedbackBinding]


class LearningCatalog(TypedDict):
    version: Literal[1]
    profile: str
    devices: list[DeviceDescription]
    scenes: list[LessonScene]


class CatalogProvider(Protocol):
    # TODO(L6-02): Describe installed virtual devices and bind scene commands to their ROS names.
    def catalog(self, profile: str, namespace: str) -> LearningCatalog: ...


class LearningSession(Protocol):
    """One learning terminal connection. All requests below concern this session only."""

    # TODO(L6-04): Validate supported ros2 command forms and stream actual CLI output.
    async def execute(self, request_id: str, command: str) -> None:
        """Parse once, emit started with resolved argv, then stdout/stderr and one exit."""
        ...

    async def interrupt(self, request_id: str) -> None:
        """Interrupt the named foreground command. Repeated interrupts are idempotent."""
        ...

    async def close(self) -> None:
        """Release CLI processes and subscriptions when the browser disconnects."""
        ...
