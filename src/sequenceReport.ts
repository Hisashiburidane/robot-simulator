import type { SequenceStep } from './learningSequence'

type StepState = 'pending' | 'validating' | 'running' | 'waiting' | 'succeeded' | 'failed' | 'stopped'
export type RunOutcome = 'succeeded' | 'failed' | 'stopped'
type OutputStream = 'stdout' | 'stderr'
type StepRecord = {
  step: SequenceStep
  state: StepState
  detail?: string
  stdout: string
  stderr: string
}
export type SequenceReport = {
  id: string
  name: string
  startedAt: number
  outcome?: RunOutcome
  detail?: string
  steps: StepRecord[]
}

export const maxSequenceReports = 5

export function appendOutput(previous: string, text: string) {
  const next = previous + text
  return next.length > 12000 ? '… 较早的输出已截断\n' + next.slice(-11970) : next
}

export function createSequenceReport(id: string, name: string, steps: SequenceStep[], startedAt = Date.now()): SequenceReport {
  return { id, name, startedAt, steps: steps.map((step) => ({ step: { ...step }, state: 'pending', stdout: '', stderr: '' })) }
}

export type HistoryEvent =
  | { type: 'step'; index: number; state: StepState; detail?: string }
  | { type: 'output'; index: number; stream: OutputStream; text: string }
  | { type: 'finish'; index: number; outcome: RunOutcome; detail: string }

export function updateSequenceReport(report: SequenceReport, event: HistoryEvent): SequenceReport {
  if (report.outcome) return report
  const steps = report.steps.map((entry, index) => {
    if (event.index !== index) return entry
    switch (event.type) {
      case 'step':
        return { ...entry, state: event.state, detail: event.detail }
      case 'output':
        return { ...entry, [event.stream]: appendOutput(entry[event.stream], event.text) }
      case 'finish':
        if (event.outcome === 'succeeded' || !['validating', 'running', 'waiting'].includes(entry.state)) return entry
        return { ...entry, state: event.outcome, detail: event.detail }
    }
  })
  return event.type === 'finish'
    ? { ...report, steps, outcome: event.outcome, detail: event.detail }
    : { ...report, steps }
}
