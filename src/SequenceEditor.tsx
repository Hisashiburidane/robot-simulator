import { useState } from 'react'
import Button from 'antd/es/button'
import Input from 'antd/es/input'
import InputNumber from 'antd/es/input-number'
import Select from 'antd/es/select'
import { maxCommandLength } from './learning'
import {
  maxSequenceName, maxSequenceSteps, readSequences, sequenceError,
  sequenceId, sequenceStorageKey, type SavedSequence, type SequenceStep,
} from './learningSequence'

export function newSequence(): SavedSequence {
  return { id: sequenceId(), name: '', steps: [] }
}

export function SequenceEditor({ draft, onChange, onRun, onClose, canRun }: {
  draft: SavedSequence
  onChange: (draft: SavedSequence) => void
  onRun: (draft: SavedSequence) => void
  onClose: () => void
  canRun: boolean
}) {
  const [library, setLibrary] = useState(() => {
    try {
      return { saved: readSequences(window.localStorage.getItem(sequenceStorageKey)), message: '' }
    } catch {
      return { saved: [], message: '无法读取此浏览器保存的指令' }
    }
  })
  const savedDraft = library.saved.find((item) => item.id === draft.id)
  const dirty = savedDraft
    ? draft.name !== savedDraft.name || draft.steps !== savedDraft.steps
    : Boolean(draft.name || draft.steps.length)
  const error = sequenceError(draft.steps)
  const full = draft.steps.length >= maxSequenceSteps

  function store(saved: SavedSequence[], message: string) {
    try {
      window.localStorage.setItem(sequenceStorageKey, JSON.stringify(saved))
      setLibrary({ saved, message })
      return true
    } catch {
      setLibrary({ ...library, message: '无法写入此浏览器的存储，草稿仍可编辑和运行' })
      return false
    }
  }

  function load(next: SavedSequence) {
    if (next.id === draft.id) return
    if (dirty && !window.confirm('放弃当前未保存的改动？')) return
    onChange(next)
    setLibrary({ ...library, message: '' })
  }

  function save() {
    if (!draft.name.trim() || error) return
    const next = { ...draft, name: draft.name.trim() }
    const saved = savedDraft
      ? library.saved.map((item) => item.id === next.id ? next : item)
      : [...library.saved, next]
    if (store(saved, '已保存到此浏览器')) onChange(next)
  }

  function removeSaved() {
    if (!savedDraft || !window.confirm(`删除「${savedDraft.name}」？`)) return
    if (store(library.saved.filter((item) => item.id !== savedDraft.id), '已删除')) onChange(newSequence())
  }

  function update(index: number, step: SequenceStep) {
    onChange({ ...draft, steps: draft.steps.map((item, position) => position === index ? step : item) })
  }

  function move(index: number, direction: -1 | 1) {
    const steps = [...draft.steps]
    const destination = index + direction
    const current = steps[index]
    steps[index] = steps[destination]
    steps[destination] = current
    onChange({ ...draft, steps })
  }

  function add(kind: SequenceStep['kind']) {
    const id = sequenceId()
    const step: SequenceStep = kind === 'command' ? { id, kind, text: '' }
      : kind === 'wait' ? { id, kind, seconds: 1 }
      : { id, kind, topic: '', field: '', operator: 'eq', expected: '', seconds: 10 }
    onChange({ ...draft, steps: [...draft.steps, step] })
  }

  return <section className="learning-sequence" id="learning-sequence" aria-labelledby="sequence-title">
    <div className="sequence-actions">
      <strong id="sequence-title">自定义指令</strong>
      <Button size="small" onClick={() => load(newSequence())}>新建</Button>
      {savedDraft && <Button size="small" danger onClick={removeSaved}>删除已保存指令</Button>}
      <Button size="small" onClick={onClose}>收起</Button>
    </div>
    <Select aria-label="已保存的自定义指令" placeholder="载入已保存的指令" value={savedDraft?.id}
      options={library.saved.map(({ id, name }) => ({ value: id, label: name }))}
      notFoundContent="暂无已保存的指令"
      onChange={(id: string) => {
        const item = library.saved.find((entry) => entry.id === id)
        if (item) load(item)
      }} />
    <Input aria-label="自定义指令名称" placeholder="名称，例如 Tornado 装配检查"
      value={draft.name} maxLength={maxSequenceName} onChange={(event) => onChange({ ...draft, name: event.target.value })} />
    {draft.steps.length > 0 && <ol className="sequence-steps">
      {draft.steps.map((step, index) => <li key={step.id}>
        <div className="sequence-actions">
          <strong>第 {index + 1} 步 · {step.kind === 'command' ? 'ROS 2 命令' : step.kind === 'wait' ? '等待' : '等待话题条件'}</strong>
          <Button size="small" disabled={index === 0} aria-label={`上移第 ${index + 1} 步`} onClick={() => move(index, -1)}>上移</Button>
          <Button size="small" disabled={index === draft.steps.length - 1} aria-label={`下移第 ${index + 1} 步`} onClick={() => move(index, 1)}>下移</Button>
          <Button size="small" danger aria-label={`删除第 ${index + 1} 步`}
            onClick={() => onChange({ ...draft, steps: draft.steps.filter((item) => item.id !== step.id) })}>删除</Button>
        </div>
        {step.kind === 'command'
          ? <Input.TextArea aria-label={`第 ${index + 1} 步命令`} value={step.text} maxLength={maxCommandLength}
            autoSize={{ minRows: 2, maxRows: 8 }} spellCheck={false} placeholder="ros2 topic list -t"
            onChange={(event) => update(index, { ...step, text: event.target.value })} />
          : step.kind === 'wait' ? <InputNumber aria-label={`第 ${index + 1} 步等待秒数`} value={step.seconds} min={0.1} max={60} step={0.1}
            addonAfter="秒" onChange={(seconds) => update(index, { ...step, seconds })} />
          : <>
            <Input addonBefore="话题" aria-label={`第 ${index + 1} 步话题`} placeholder="/sim/mech/state"
              maxLength={180} value={step.topic} onChange={(event) => update(index, { ...step, topic: event.target.value })} />
            <Input addonBefore="字段" aria-label={`第 ${index + 1} 步字段`} placeholder="tornado.state"
              maxLength={180} value={step.field} onChange={(event) => update(index, { ...step, field: event.target.value })} />
            <div className="sequence-condition">
              <Select aria-label={`第 ${index + 1} 步比较方式`} value={step.operator}
                options={[{ value: 'eq', label: '等于' }, { value: 'gte', label: '大于等于' }, { value: 'lte', label: '小于等于' }]}
                onChange={(operator) => update(index, { ...step, operator })} />
              <Input aria-label={`第 ${index + 1} 步期望值`} placeholder="at_target" maxLength={256}
                value={step.expected} onChange={(event) => update(index, { ...step, expected: event.target.value })} />
              <InputNumber aria-label={`第 ${index + 1} 步超时秒数`} value={step.seconds} min={0.1} max={60} step={0.1}
                addonAfter="秒超时" onChange={(seconds) => update(index, { ...step, seconds })} />
            </div>
          </>}
      </li>)}
    </ol>}
    <div className="sequence-actions">
      <Button size="small" disabled={full} onClick={() => add('command')}>添加命令</Button>
      <Button size="small" disabled={full} onClick={() => add('wait')}>添加等待</Button>
      <Button size="small" disabled={full} onClick={() => add('condition')}>添加状态等待</Button>
      <Button size="small" disabled={Boolean(error) || !draft.name.trim() || !dirty} onClick={save}>保存</Button>
      <Button size="small" type="primary" disabled={!canRun || Boolean(error)} onClick={() => onRun(draft)}>运行组合</Button>
    </div>
    {error && draft.steps.length > 0 && <small>{error}</small>}
    {full && <small>已达到 {maxSequenceSteps} 步上限</small>}
    <small role="status">{library.message}</small>
  </section>
}
