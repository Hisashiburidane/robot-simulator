// Learning catalog, terminal protocol and shared command formatting.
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
  view: 'number' | 'switch' | 'color' | 'matrix' | 'image' | 'trajectory' | 'scan' | 'objects' | 'detections' | 'text'
  label: string
  unit: string | null
  scale?: number
}

export interface LessonSection {
  id: string
  label: string
  device_ids: string[]
  operations: { label: string; argv: string[] }[]
  feedback: FeedbackBinding[]
}

export interface LessonScene extends LessonSection {
  sections?: LessonSection[]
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
  | { op: 'error'; id: string | null; message: string }

export function commandText(argv: string[]) {
  return argv.map((arg) => /^[A-Za-z0-9_./-]+$/.test(arg)
    ? arg : "'" + arg.replaceAll("'", "'\\''") + "'").join(' ')
}
