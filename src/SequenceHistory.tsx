import { useState } from 'react'
import Button from 'antd/es/button'
import Select from 'antd/es/select'
import type { SequenceReport } from './sequenceReport'

const labels = {
  pending: '未执行', validating: '校验中', running: '执行中', waiting: '等待中',
  succeeded: '成功', failed: '失败', stopped: '已停止',
}

export function SequenceHistory({ reports, onStop, onClose }: {
  reports: SequenceReport[]
  onStop: () => void
  onClose: () => void
}) {
  const [selection, setSelection] = useState<{ id: string; latestId: string }>()
  const latest = reports[0]
  if (!latest) return null
  const report = (selection?.latestId === latest.id && reports.find(({ id }) => id === selection.id)) || latest
  const activeIndex = report.steps.findIndex(({ state }) => state === 'running' || state === 'validating' || state === 'waiting')
  const active = report.steps[activeIndex]
  return <section className="learning-sequence" id="sequence-history" aria-labelledby="sequence-history-title">
    <div className="sequence-actions">
      <strong id="sequence-history-title">组合执行记录</strong>
      {!latest.outcome && <Button size="small" onClick={onStop}>停止当前组合</Button>}
      <Button size="small" onClick={onClose}>收起</Button>
    </div>
    <Select aria-label="选择执行记录" value={report.id}
      options={reports.map(({ id, name, startedAt, outcome }) => ({
        value: id, label: `${name} · ${new Date(startedAt).toLocaleString('zh-CN')} · ${outcome ? labels[outcome] : '进行中'}`,
      }))} onChange={(id: string) => setSelection({ id, latestId: latest.id })} />
    <output className="learning-sequence-status" role="status">
      {report.outcome ? report.detail : active
        ? `第 ${activeIndex + 1}/${report.steps.length} 步 · ${labels[active.state]}` : '正在处理组合'}
    </output>
    <ol className="sequence-steps sequence-run-steps" key={report.id}>
      {report.steps.map(({ step, state, detail, stdout, stderr }, index) => <li key={step.id}>
        <details>
          <summary>
            <span className="sequence-step-name">第 {index + 1} 步 · {step.kind === 'command'
              ? step.text.trim().split('\n', 1)[0]
              : step.kind === 'condition' ? `等待 ${step.field}` : `等待 ${step.seconds} 秒`}</span>
            <span className="sequence-step-state" data-state={state}>{labels[state]}</span>
          </summary>
          <div className="sequence-step-log">
            {step.kind === 'command' && <pre aria-label="命令"><code>{step.text}</code></pre>}
            {step.kind === 'condition' && <p><code>{step.topic} {step.field} {({ eq: '=', gte: '≥', lte: '≤' })[step.operator]} {step.expected}</code></p>}
            {step.kind === 'wait' && <p>等待 {step.seconds} 秒</p>}
            {detail && <p>{detail}</p>}
            {stdout && <pre aria-label="标准输出">{stdout}</pre>}
            {stderr && <pre className="sequence-step-error" aria-label="标准错误">{stderr}</pre>}
          </div>
        </details>
      </li>)}
    </ol>
  </section>
}
