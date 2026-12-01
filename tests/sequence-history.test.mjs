import assert from 'node:assert/strict'
import test from 'node:test'
import { createSequenceReport, updateSequenceReport } from '../src/sequenceReport.ts'

test('a 32 step run records output for every step and keeps its original commands', () => {
  const steps = Array.from({ length: 32 }, (_, index) => ({ id: String(index), kind: 'command', text: 'ros2 topic list' }))
  let report = createSequenceReport('run', '检查', steps)
  steps[0].text = 'ros2 node list'
  for (let index = 0; index < steps.length; index++) {
    report = updateSequenceReport(report, { type: 'step', index, state: 'running' })
    report = updateSequenceReport(report, { type: 'output', index, stream: 'stdout', text: `sample ${index}\n` })
    report = updateSequenceReport(report, { type: 'step', index, state: 'succeeded', detail: '退出码 0' })
  }
  report = updateSequenceReport(report, { type: 'finish', index: steps.length, outcome: 'succeeded', detail: '全部完成' })
  assert.equal(report.steps[0].step.text, 'ros2 topic list')
  assert.equal(report.steps.length, 32)
  assert.deepEqual(report.steps.map(({ stdout }) => stdout), steps.map((_, index) => `sample ${index}\n`))
  assert.ok(report.steps.every(({ state }) => state === 'succeeded'))
  assert.equal(report.outcome, 'succeeded')
})

test('validation failure identifies its step and leaves every other step unexecuted', () => {
  const steps = [
    { id: 'first', kind: 'command', text: 'ros2 node list' },
    { id: 'bad', kind: 'command', text: 'ros2 topci list' },
    { id: 'wait', kind: 'wait', seconds: 1 },
  ]
  let report = createSequenceReport('validation', '检查', steps)
  report = updateSequenceReport(report, { type: 'step', index: 0, state: 'validating' })
  report = updateSequenceReport(report, { type: 'step', index: 0, state: 'pending' })
  report = updateSequenceReport(report, { type: 'step', index: 1, state: 'validating' })
  report = updateSequenceReport(report, { type: 'finish', index: 1, outcome: 'failed', detail: '第 2 步校验失败' })
  assert.deepEqual(report.steps.map(({ state }) => state), ['pending', 'failed', 'pending'])
  assert.equal(report.steps[1].detail, '第 2 步校验失败')
})

test('a stopped run retains prior output and ignores late events', () => {
  let report = createSequenceReport('stop', '检查', [
    { id: 'command', kind: 'command', text: 'ros2 topic list' },
    { id: 'wait', kind: 'wait', seconds: 10 },
    { id: 'next', kind: 'command', text: 'ros2 node list' },
  ])
  report = updateSequenceReport(report, { type: 'output', index: 0, stream: 'stdout', text: 'sample' })
  report = updateSequenceReport(report, { type: 'output', index: 0, stream: 'stderr', text: 'x'.repeat(13000) })
  report = updateSequenceReport(report, { type: 'step', index: 0, state: 'succeeded' })
  report = updateSequenceReport(report, { type: 'step', index: 1, state: 'waiting' })
  report = updateSequenceReport(report, { type: 'finish', index: 1, outcome: 'stopped', detail: '实验已重置' })
  assert.deepEqual(report.steps.map(({ state }) => state), ['succeeded', 'stopped', 'pending'])
  assert.equal(report.steps[0].stdout, 'sample')
  assert.match(report.steps[0].stderr, /^… 较早的输出已截断/)
  assert.equal(report.steps[1].detail, '实验已重置')
  assert.equal(updateSequenceReport(report, { type: 'step', index: 2, state: 'running' }), report)
})
