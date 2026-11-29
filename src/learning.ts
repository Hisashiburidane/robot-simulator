// Design contract for the planned ROS learning view. No connection is opened by this module.
export interface DeviceEndpoint {
  name: string
  kind: 'topic' | 'service' | 'action' | 'parameter'
  ros_type: string
  operation: 'subscribe' | 'publish' | 'call' | 'send_goal' | 'get' | 'set'
  node: string | null
  unit: string | null
}

export interface FeedbackBinding {
  source: 'ros2' | 'virtual'
  topic: string
  field_path: string[]
  view: 'number' | 'color' | 'image' | 'trajectory' | 'scan' | 'objects'
  label: string
  unit: string | null
}

export interface LessonScene {
  id: string
  label: string
  device_ids: string[]
  operations: { label: string; argv: string[] }[]
  feedback: FeedbackBinding[]
}

// JSON representation of sim.learning.LearningCatalog. The server resolves namespaces.
export interface LearningCatalog {
  version: 1
  profile: string
  devices: { id: string; label: string; endpoints: DeviceEndpoint[] }[]
  scenes: LessonScene[]
}

// A scene button formats its argv as editable text and uses the same execute request as Enter.
export type TerminalRequest =
  | { op: 'catalog'; id: string }
  | { op: 'execute'; id: string; command: string }
  | { op: 'interrupt'; id: string }

// Events retain their command ID even when a previous command finishes late.
export type TerminalEvent =
  | { op: 'catalog'; id: string; catalog: LearningCatalog }
  | { op: 'started'; id: string; argv: string[] }
  | { op: 'output'; id: string; stream: 'stdout' | 'stderr'; text: string }
  | { op: 'exit'; id: string; code: number; reason: 'completed' | 'interrupted' | 'failed' }
  | { op: 'error'; id: string; message: string }

// TODO(L6-05): Render the catalog, live device feedback and one editable command history.
// TODO(L6-06): Add patrol, lidar and recognition scenes over the same device/command interfaces.
export interface LearningWorkbench {
  execute(command: string): void
  interrupt(id: string): void
}
