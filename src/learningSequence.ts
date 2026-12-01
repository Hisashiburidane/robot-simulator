import { commandPacketError, maxCommandLength } from './learning'

export type ConditionStep = {
  id: string
  kind: 'condition'
  topic: string
  field: string
  operator: 'eq' | 'gte' | 'lte'
  expected: string
  seconds: number | null
}

export type SequenceStep =
  | { id: string; kind: 'command'; text: string }
  | { id: string; kind: 'wait'; seconds: number | null }
  | ConditionStep

export type SavedSequence = { id: string; name: string; steps: SequenceStep[] }

export const maxSequenceSteps = 32
export const maxSequenceName = 80
export const sequenceStorageKey = 'puppypi-lab.ros-sequences.v1'

export function sequenceId() {
  return crypto.getRandomValues(new Uint32Array(3)).join('-')
}

function parseExpected(value: string) {
  const text = value.trim()
  if (text.startsWith('"')) {
    try {
      return JSON.parse(text) as string
    } catch {
      return undefined
    }
  }
  if (text === 'true') return true
  if (text === 'false') return false
  if (text === 'null') return null
  if (/^-?(?:0|[1-9]\d*)(?:\.\d+)?(?:[eE][+-]?\d+)?$/.test(text)) {
    const number = Number(text)
    return Number.isFinite(number) ? number : undefined
  }
  return text || undefined
}

export function conditionReading(step: ConditionStep, message: unknown) {
  let actual = message
  for (const field of step.field.trim().split('.')) {
    if (actual === null || typeof actual !== 'object' || !Object.hasOwn(actual, field)) {
      actual = undefined
      break
    }
    actual = (actual as Record<string, unknown>)[field]
  }
  const expected = parseExpected(step.expected)
  if (actual === undefined || expected === undefined) return { actual, matched: false }
  if (step.operator === 'eq') return { actual, matched: actual === expected }
  const matched = typeof actual === 'number' && typeof expected === 'number' &&
    (step.operator === 'gte' ? actual >= expected : actual <= expected)
  return { actual, matched }
}

function stepError(step: SequenceStep) {
  if (step.kind === 'command') {
    if (typeof step.text !== 'string') return '需要一条 ROS 2 命令'
    // Reserve enough space for the longest validation or execution ID.
    return commandPacketError({ op: 'validate', id: 'x'.repeat(80), command: step.text })
  }
  if (step.kind !== 'wait' && step.kind !== 'condition') return '未知步骤类型'
  if (typeof step.seconds !== 'number' || !(step.seconds >= 0.1 && step.seconds <= 60)) return '时间需在 0.1–60 秒之间'
  if (step.kind === 'wait') return ''
  if (typeof step.topic !== 'string' || step.topic.trim().length > 180 ||
    !/^\/(?:[A-Za-z_]\w*\/)*[A-Za-z_]\w*$/.test(step.topic.trim())) return '需要有效的绝对话题名称'
  if (typeof step.field !== 'string' || !/^\w+(?:\.\w+)*$/.test(step.field.trim())) return '需要有效的字段路径，例如 tornado.state'
  if (typeof step.expected !== 'string' || step.expected.length > 256) return '需要有效的期望值'
  const expected = parseExpected(step.expected)
  if (step.operator === 'eq') return expected === undefined ? '需要有效的期望值' : ''
  if (step.operator !== 'gte' && step.operator !== 'lte') return '需要有效的比较条件'
  return typeof expected === 'number' ? '' : '范围比较需要数值'
}

export function sequenceError(steps: SequenceStep[]) {
  if (!steps.length || steps.length > maxSequenceSteps) return `请添加 1–${maxSequenceSteps} 个步骤`
  for (const [index, step] of steps.entries()) {
    const error = stepError(step)
    if (error) return `第 ${index + 1} 步 · ${error}`
  }
  return ''
}

export function readSequences(raw: string | null): SavedSequence[] {
  if (!raw) return []
  const value: unknown = JSON.parse(raw)
  if (!Array.isArray(value)) return []
  return value.filter((item): item is SavedSequence => item && typeof item.id === 'string'
    && typeof item.name === 'string' && item.name.trim() && item.name.length <= maxSequenceName
    && Array.isArray(item.steps) && item.steps.length > 0 && item.steps.length <= maxSequenceSteps
    && item.steps.every((step: SequenceStep) => {
      if (!step || typeof step.id !== 'string') return false
      // Keep older saved commands editable even if their encoding exceeds the packet limit.
      if (step.kind === 'command') return typeof step.text === 'string' && step.text.trim() && step.text.length <= maxCommandLength
      return !stepError(step)
    }))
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
