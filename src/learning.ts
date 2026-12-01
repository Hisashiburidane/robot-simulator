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

// Scene buttons and the multiline editor submit the same execute request.
export type CommandRequest = { op: 'execute' | 'validate'; id: string; command: string }

export type TerminalRequest =
  | { op: 'catalog'; id: string }
  | CommandRequest
  | { op: 'interrupt'; id: string }

// Events retain their command ID even when a previous command finishes late.
export type TerminalEvent =
  | { op: 'catalog'; id: string; catalog: LearningCatalog }
  | { op: 'validated'; id: string }
  | { op: 'started'; id: string; argv: string[] }
  | { op: 'output'; id: string; stream: 'stdout' | 'stderr'; text: string }
  | { op: 'exit'; id: string; code: number; reason: 'completed' | 'interrupted' | 'failed' }
  | { op: 'error'; id: string | null; message: string }

export const maxCommandLength = 8192
const maxTerminalPacket = 16 * 1024
const encoder = new TextEncoder()

export function commandPacketError(request: CommandRequest) {
  if (!request.command.trim() || request.command.length > maxCommandLength) return '请输入 8192 字符以内的命令'
  if (encoder.encode(JSON.stringify(request)).length > maxTerminalPacket) return '编码后的命令超过 16 KiB，请缩短内容'
  return ''
}

export function commandText(argv: string[]) {
  return argv.map((arg) => /^[A-Za-z0-9_./-]+$/.test(arg)
    ? arg : "'" + arg.replaceAll("'", "'\\''") + "'").join(' ')
}
