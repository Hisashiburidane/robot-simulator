export type SequenceStep =
  | { id: string; kind: 'command'; text: string }
  | { id: string; kind: 'wait'; seconds: number | null }

export type SavedSequence = { id: string; name: string; steps: SequenceStep[] }

export const maxSequenceSteps = 32
export const maxSequenceName = 80
export const maxCommandLength = 8192
export const sequenceStorageKey = 'puppypi-lab.ros-sequences.v1'

export function sequenceId() {
  return crypto.getRandomValues(new Uint32Array(3)).join('-')
}

function validStep(step: SequenceStep) {
  return step.kind === 'command'
    ? typeof step.text === 'string' && Boolean(step.text.trim()) && step.text.length <= maxCommandLength
    : step.kind === 'wait' && typeof step.seconds === 'number' && step.seconds >= 0.1 && step.seconds <= 60
}

export function sequenceError(steps: SequenceStep[]) {
  if (!steps.length || steps.length > maxSequenceSteps) return `请添加 1–${maxSequenceSteps} 个步骤`
  const index = steps.findIndex((step) => !validStep(step))
  if (index < 0) return ''
  return `第 ${index + 1} 步` + (steps[index].kind === 'command' ? '需要一条 ROS 2 命令' : '的等待时间需在 0.1–60 秒之间')
}

export function readSequences(raw: string | null): SavedSequence[] {
  if (!raw) return []
  const value: unknown = JSON.parse(raw)
  if (!Array.isArray(value)) return []
  return value.filter((item): item is SavedSequence => item && typeof item.id === 'string'
    && typeof item.name === 'string' && item.name.trim() && item.name.length <= maxSequenceName
    && Array.isArray(item.steps) && item.steps.every((step: SequenceStep) => step && typeof step.id === 'string')
    && !sequenceError(item.steps))
}

// Humble CLI can exit with code 0 even when the device rejected the operation.
export function rosRejection(argv: string[], output: string) {
  const operation = argv.slice(1, 3).join(' ')
  if (operation === 'param set' && /^Setting parameter failed\b/m.test(output)) return '参数设置被拒绝'
  if (operation === 'service call' && /^response:\s*\n[\w.]+\(\s*success=False\b/m.test(output)) return '服务返回失败'
  if (operation === 'action send_goal' &&
    /^Goal (?:was rejected\b|finished with status: (?:STATUS_)?(?:ABORTED|CANCELED|UNKNOWN)\b)/m.test(output)) {
    return 'Action 未完成'
  }
  return ''
}
