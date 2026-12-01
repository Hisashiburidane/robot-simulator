import { useEffect, useImperativeHandle, useRef, useState, type Ref } from 'react'
import Button from 'antd/es/button'
import Input from 'antd/es/input'
import Segmented from 'antd/es/segmented'
import { commandPacketError, commandText, maxCommandLength, type CommandRequest, type FeedbackBinding,
  type LearningCatalog, type TerminalEvent, type TerminalRequest } from './learning'
import { bridgeUrl, learningSocket, type MechEffects, type Scan } from './protocol'
import { SpeakerMonitor } from './SpeakerMonitor'
import { MechPreview } from './MechPreview'
import { newSequence, SequenceEditor } from './SequenceEditor'
import { SequenceHistory } from './SequenceHistory'
import { conditionReading, maxSequenceSteps, rosRejection, sequenceError, sequenceId,
  type ConditionStep, type SavedSequence } from './learningSequence'
import { appendOutput, createSequenceReport, maxSequenceReports, updateSequenceReport,
  type HistoryEvent, type RunOutcome, type SequenceReport } from './sequenceReport'

type Entry = { id: string; command: string; stdout: string; stderr: string; status: string }
type Foreground = { id: string; argv: string[]; output: string; rejection: string }
type SequenceRun = {
  id: string
  name: string
  steps: SavedSequence['steps']
  run?: number
  index: number
  timer?: number
  validationId?: string
  conditionSocket?: WebSocket
  stopping?: string
}
type Point = { x: number; y: number }

const compact = new Intl.NumberFormat('zh-CN', { maximumFractionDigits: 2 })

function useDeviceFeedback(topics: string[], run: number | undefined) {
  const [samples, setSamples] = useState<Record<string, unknown>>({})
  const key = topics.join(',')
  useEffect(() => {
    setSamples({})
    if (!key) return
    let socket: WebSocket
    let retry: number | undefined
    function connect() {
      socket = new WebSocket(bridgeUrl)
      socket.onopen = () => key.split(',').forEach((topic) => socket.send(JSON.stringify({ op: 'subscribe', topic })))
      socket.onmessage = ({ data }) => {
        const packet = JSON.parse(data)
        if (packet.op === 'publish') setSamples((before) => ({ ...before, [packet.topic]: packet.msg }))
      }
      socket.onclose = () => {
        setSamples({})
        retry = window.setTimeout(connect, 1200)
      }
    }
    connect()
    return () => {
      window.clearTimeout(retry)
      socket.onopen = socket.onmessage = socket.onclose = null
      socket.close()
    }
  }, [key, run])
  return samples
}

function Telemetry({ points, scan }: { points?: Point[]; scan?: Scan }) {
  const canvas = useRef<HTMLCanvasElement>(null)
  useEffect(() => {
    const ctx = canvas.current?.getContext('2d')
    if (!ctx) return
    const { width, height } = ctx.canvas
    const x0 = width / 2, y0 = height / 2
    ctx.clearRect(0, 0, width, height)
    ctx.strokeStyle = '#39434b'
    ctx.beginPath()
    ctx.moveTo(x0, 0); ctx.lineTo(x0, height)
    ctx.moveTo(0, y0); ctx.lineTo(width, y0)
    ctx.stroke()
    ctx.fillStyle = ctx.strokeStyle = '#83dbcf'
    if (scan) {
      const scale = Math.min(x0, y0) / scan.range_max * 0.92
      for (const [index, value] of scan.ranges.entries()) {
        if (value === null || value >= scan.range_max) continue
        const angle = scan.angle_min + index * scan.angle_increment
        ctx.fillRect(x0 - value * scale * Math.sin(angle), y0 - value * scale * Math.cos(angle), 2, 2)
      }
      ctx.fillRect(x0 - 2, y0 - 2, 4, 4)
    } else if (points?.length) {
      const origin = points[0]
      const span = Math.max(0.5, ...points.map(({ x, y }) => Math.hypot(x - origin.x, y - origin.y)))
      const scale = Math.min(x0, y0) / span * 0.92
      ctx.beginPath()
      points.forEach(({ x, y }, i) => {
        const px = x0 + (x - origin.x) * scale, py = y0 - (y - origin.y) * scale
        if (!i) ctx.moveTo(px, py)
        else ctx.lineTo(px, py)
      })
      ctx.stroke()
      const last = points[points.length - 1]
      ctx.fillRect(x0 + (last.x - origin.x) * scale - 2, y0 - (last.y - origin.y) * scale - 2, 4, 4)
    }
  }, [points, scan])
  return <canvas className="learning-plot" ref={canvas} width={320} height={194}
    aria-label={scan ? '雷达扫描俯视图，前方朝上' : '里程计轨迹'} />
}

function Feedback({ binding, sample }: { binding: FeedbackBinding; sample: unknown }) {
  let raw = sample
  for (const key of binding.field_path) raw = (raw as Record<string, unknown> | undefined)?.[key]
  const stamp = (sample as { header?: { stamp?: { sec: number; nanosec: number } } } | undefined)?.header?.stamp
  const point = binding.view === 'trajectory' ? raw as Point | undefined : undefined
  const [track, setTrack] = useState<Point[]>([])
  useEffect(() => {
    if (!point) setTrack([])
    else setTrack((before) => [...before.slice(-199), point])
  }, [point])
  let value = raw === undefined ? <output>等待数据</output> : <output>{String(raw)}</output>
  if (raw !== undefined) {
    switch (binding.view) {
      case 'number':
        value = <output>{compact.format(Number(raw) * (binding.scale ?? (binding.unit === '%' ? 100 : 1)))} {binding.unit}</output>
        break
      case 'switch':
        value = <output>{raw === true ? '亮起' : '熄灭'}</output>
        break
      case 'color': {
        const { r, g, b } = raw as { r: number; g: number; b: number }
        const rgb = [r, g, b].map((channel) => Math.round(channel * 255))
        value = <output className="learning-color"><i style={{ backgroundColor: `rgb(${rgb.join(',')})` }} />RGB {rgb.join(', ')}</output>
        break
      }
      case 'matrix': {
        const columns = raw as number[]
        const cells = Array.from({ length: 128 }, (_, i) =>
          (columns[i % 16] & (1 << Math.floor(i / 16))) !== 0)
        value = <div className="learning-dot-matrix" role="img"
          aria-label={`16×8 点阵，点亮 ${cells.filter(Boolean).length} 格`}>
          {cells.map((lit, i) => <span key={i} data-lit={lit} />)}
        </div>
        break
      }
      case 'image':
        value = <img className="learning-image" src={'data:image/png;base64,' + (raw as { data: string }).data} alt="虚拟 PuppyPi 相机" />
        break
      case 'trajectory':
        value = <Telemetry points={track} />
        break
      case 'scan':
        value = <Telemetry scan={raw as Scan} />
        break
      case 'objects': {
        const objects = raw as { id: string; kind: string; color: string }[]
        value = objects.length ? <ul className="learning-objects">{objects.map((object) =>
          <li key={object.id}><code>{object.id}</code> · {object.kind} · {object.color}</li>)}</ul> : <output>当前没有可见目标</output>
        break
      }
      case 'detections': {
        if (typeof raw !== 'string' || !raw) {
          value = <output>等待模型结果</output>
          break
        }
        try {
          const report = JSON.parse(raw) as {
            model: string; stamp: { sec: number; nanosec: number }
            detections: { label: string; score: number }[]
          }
          value = <div>
            <output>{report.model} · 帧 {report.stamp.sec}.{String(report.stamp.nanosec).padStart(9, '0').slice(0, 3)} s</output>
            {report.detections.length ? <ul className="learning-objects">{report.detections.map((detection, i) =>
              <li key={i}>{detection.label} · 分数 {compact.format(detection.score)}</li>)}</ul>
              : <p>该帧没有检测结果</p>}
          </div>
        } catch {
          value = <output>模型结果格式有误</output>
        }
        break
      }
    }
  }
  return <section className="learning-feedback" data-view={binding.view}><div>{binding.label} <code>{binding.topic}</code></div>{value}
    {binding.view === 'objects' && binding.source === 'virtual' && <small>虚拟接口 · 合成场景</small>}
    {stamp && <small>仿真时间 {stamp.sec}.{String(stamp.nanosec).padStart(9, '0').slice(0, 3)} s</small>}
  </section>
}

export function LearningLab({ run, paused, simulatorReady, visible, mechEffects, stopSequenceRef }: {
  run?: number; paused?: boolean; simulatorReady: boolean; visible: boolean; mechEffects?: MechEffects
  stopSequenceRef: Ref<(reason: string) => void>
}) {
  const socketRef = useRef<WebSocket | null>(null)
  const idSequence = useRef(0)
  const foreground = useRef<Foreground | null>(null)
  const sequence = useRef<SequenceRun | null>(null)
  const [status, setStatus] = useState('正在连接 ROS 2 命令服务')
  const [connected, setConnected] = useState(false)
  const [catalog, setCatalog] = useState<LearningCatalog>()
  const [sceneId, setSceneId] = useState('discover')
  const [sectionId, setSectionId] = useState('super')
  const [command, setCommand] = useState('')
  const [entries, setEntries] = useState<Entry[]>([])
  const [activeId, setActiveId] = useState<string | null>(null)
  const [sequenceRunning, setSequenceRunning] = useState(false)
  const [sequenceStatus, setSequenceStatus] = useState('')
  const [sequenceOpen, setSequenceOpen] = useState(false)
  const [sequenceDraft, setSequenceDraft] = useState(newSequence)
  const [sequenceReports, setSequenceReports] = useState<SequenceReport[]>([])
  const [historyOpen, setHistoryOpen] = useState(false)
  const busy = Boolean(activeId || sequenceRunning)
  const canAppend = sequenceDraft.steps.length < maxSequenceSteps
  const input = useRef<React.ComponentRef<typeof Input.TextArea>>(null)
  const terminal = useRef<HTMLDivElement>(null)
  const activeScene = catalog?.scenes.find((scene) => scene.id === sceneId) ?? catalog?.scenes[0]
  const activeSection = activeScene?.sections?.find((section) => section.id === sectionId) ?? activeScene?.sections?.[0]
  const bindings = [...(activeScene?.feedback ?? []), ...(activeSection?.feedback ?? [])]
  const operations = [...(activeSection?.operations ?? []), ...(activeScene?.operations ?? [])]
  const deviceIds = [...(activeScene?.device_ids ?? []), ...(activeSection?.device_ids ?? [])]
  const topics = visible && simulatorReady ? [...new Set(bindings
    .filter((binding) => binding.source === 'virtual').map((binding) => binding.topic))] : []
  const samples = useDeviceFeedback(topics, run)
  const actionPending = entries.some((entry) => entry.id === activeId && entry.command.trim().split(/\s+/).slice(0, 3).join(' ') === 'ros2 action send_goal')
  const feedbackCards = bindings.map((binding) => <Feedback key={activeScene?.id + binding.topic + binding.label}
    binding={binding} sample={samples[binding.topic]} />)

  useImperativeHandle(stopSequenceRef, () => stopSequence)

  useEffect(() => {
    let disposed = false
    let retry: number | undefined
    function connect() {
      const socket = new WebSocket(learningSocket('/learn'))
      socketRef.current = socket
      socket.onopen = () => {
        if (disposed) return
        setConnected(true)
        setStatus('Humble 命令服务已连接')
        socket.send(JSON.stringify({ op: 'catalog', id: 'catalog' } satisfies TerminalRequest))
      }
      socket.onmessage = ({ data }) => {
        if (disposed) return
        const event = JSON.parse(data) as TerminalEvent
        if (event.op === 'catalog') {
          setCatalog(event.catalog)
          return
        }
        if (event.op === 'error' && event.id === 'catalog') {
          setStatus(event.message)
          return
        }
        const batch = sequence.current
        if (batch?.validationId && event.id === batch.validationId) {
          if (event.op === 'validated') {
            window.clearTimeout(batch.timer)
            batch.validationId = undefined
            recordSequence(batch, { type: 'step', index: batch.index, state: 'pending' })
            batch.index++
            validateNext()
          } else if (event.op === 'error') {
            finishSequence(`第 ${batch.index + 1} 步校验失败 · ${event.message}`)
          }
          return
        }
        if (event.op === 'validated') return
        setEntries((before) => before.map((entry) => {
          if (event.id !== entry.id) return entry
          switch (event.op) {
            case 'started':
              return { ...entry, status: '执行中' }
            case 'output':
              return { ...entry, [event.stream]: appendOutput(entry[event.stream], event.text) }
            case 'error':
              return { ...entry, stderr: appendOutput(entry.stderr, event.message), status: '提交失败' }
            case 'exit':
              return { ...entry, status: event.reason === 'interrupted' ? '已中断' : `退出码 ${event.code}` }
          }
        }))
        const current = foreground.current
        if (!current || event.id !== current.id) return
        if (event.op === 'started') current.argv = event.argv
        if (batch && event.op === 'output') {
          recordSequence(batch, { type: 'output', index: batch.index, stream: event.stream, text: event.text })
          if (!current.rejection) {
            current.output = appendOutput(current.output, event.text)
            current.rejection = rosRejection(current.argv, current.output)
          }
        }
        if (event.op !== 'exit' && event.op !== 'error') return
        foreground.current = null
        setActiveId(null)
        if (!batch) return
        if (batch.stopping || (event.op === 'exit' && event.reason === 'interrupted')) {
          finishSequence(batch.stopping ?? '已中断', 'stopped')
        } else if (event.op === 'error') {
          recordSequence(batch, { type: 'output', index: batch.index, stream: 'stderr', text: event.message })
          finishSequence(`第 ${batch.index + 1} 步提交失败`)
        } else if (event.code !== 0 || current.rejection) {
          finishSequence(`第 ${batch.index + 1} 步失败 · ${current.rejection || `退出码 ${event.code}`}`)
        } else {
          recordSequence(batch, { type: 'step', index: batch.index, state: 'succeeded', detail: '退出码 0' })
          batch.index++
          advanceSequence()
        }
      }
      socket.onclose = () => {
        if (disposed) return
        setConnected(false)
        setStatus('ROS 2 命令服务已断开，正在重连')
        const id = foreground.current?.id
        if (id) setEntries((before) => before.map((entry) => entry.id === id ? { ...entry, status: '连接中断' } : entry))
        foreground.current = null
        setActiveId(null)
        if (sequence.current) finishSequence(sequence.current.stopping ?? '命令服务连接中断', 'stopped')
        retry = window.setTimeout(connect, 1200)
      }
    }
    connect()
    return () => {
      disposed = true
      window.clearTimeout(retry)
      const batch = sequence.current
      sequence.current = null
      window.clearTimeout(batch?.timer)
      batch?.conditionSocket?.close()
      socketRef.current?.close()
    }
  }, [])

  useEffect(() => {
    if (terminal.current) terminal.current.scrollTop = terminal.current.scrollHeight
  }, [entries])

  function submitCommand(text: string) {
    const socket = socketRef.current
    if (!text.trim() || foreground.current || socket?.readyState !== WebSocket.OPEN) return false
    const id = 'cmd-' + ++idSequence.current
    const request: CommandRequest = { op: 'execute', id, command: text }
    const error = commandPacketError(request)
    if (error) {
      setEntries((before) => [...before.slice(-19), { id, command: text, stdout: '', stderr: error, status: '提交失败' }])
      return false
    }
    foreground.current = { id, argv: [], output: '', rejection: '' }
    setActiveId(id)
    setEntries((before) => [...before.slice(-19), { id, command: text, stdout: '', stderr: '', status: '等待执行' }])
    socket.send(JSON.stringify(request))
    return true
  }

  function execute(text: string) {
    if (!sequence.current) submitCommand(text)
  }

  function recordSequence(batch: SequenceRun, event: HistoryEvent) {
    setSequenceReports((reports) => reports.map((report) => report.id === batch.id ? updateSequenceReport(report, event) : report))
  }

  function finishSequence(result: string, outcome: RunOutcome = 'failed') {
    const batch = sequence.current
    if (!batch) return
    sequence.current = null
    window.clearTimeout(batch.timer)
    batch.conditionSocket?.close()
    recordSequence(batch, { type: 'finish', index: batch.index, outcome, detail: result })
    setSequenceRunning(false)
    setSequenceStatus(`${batch.name} · ${result}`)
  }

  function validateNext() {
    const batch = sequence.current
    const socket = socketRef.current
    if (!batch || socket?.readyState !== WebSocket.OPEN) {
      finishSequence('命令服务连接中断')
      return
    }
    const next = batch.steps.findIndex((step, index) => index >= batch.index && step.kind === 'command')
    if (next < 0) {
      batch.index = 0
      advanceSequence()
      return
    }
    const step = batch.steps[next]
    if (step.kind !== 'command') return
    batch.index = next
    const id = 'validate-' + ++idSequence.current
    batch.validationId = id
    recordSequence(batch, { type: 'step', index: next, state: 'validating' })
    setSequenceStatus(`${batch.name} · 正在检查第 ${next + 1}/${batch.steps.length} 步`)
    batch.timer = window.setTimeout(() => finishSequence(`第 ${next + 1} 步校验超时`), 5000)
    socket.send(JSON.stringify({ op: 'validate', id, command: step.text } satisfies TerminalRequest))
  }

  function waitForCondition(batch: SequenceRun, step: ConditionStep, progress: string) {
    const socket = new WebSocket(bridgeUrl)
    const topic = step.topic.trim()
    const target = `${step.field.trim()} ${{ eq: '=', gte: '≥', lte: '≤' }[step.operator]} ${step.expected.trim()}`
    const waiting = `${progress} · 等待 ${topic} 的 ${target}`
    const isCurrent = () => sequence.current === batch && batch.conditionSocket === socket
    let runVerified = false
    let lastReading = '未收到话题消息'
    batch.conditionSocket = socket
    recordSequence(batch, { type: 'step', index: batch.index, state: 'waiting', detail: lastReading })
    setSequenceStatus(waiting)
    batch.timer = window.setTimeout(() => {
      if (isCurrent()) finishSequence(`第 ${batch.index + 1} 步等待超时 · ${lastReading}`)
    }, (step.seconds ?? 0) * 1000)
    socket.onopen = () => {
      if (!isCurrent()) return
      socket.send(JSON.stringify({ op: 'subscribe', topic: '/sim/state' }))
      if (topic !== '/sim/state') socket.send(JSON.stringify({ op: 'subscribe', topic }))
    }
    socket.onmessage = ({ data }) => {
      if (!isCurrent()) return
      const packet = JSON.parse(data)
      if (packet.level === 'error') {
        finishSequence(`第 ${batch.index + 1} 步订阅失败 · ${packet.msg}`)
        return
      }
      if (packet.op !== 'publish') return
      if (packet.topic === '/sim/state') {
        if (batch.run !== undefined && packet.msg.run !== batch.run) {
          stopSequence('实验已重置')
          return
        }
        runVerified = true
      }
      if (!runVerified || packet.topic !== topic) return
      const { actual, matched } = conditionReading(step, packet.msg)
      const reading = actual === undefined ? '消息中没有该字段' : `当前值 ${JSON.stringify(actual).slice(0, 100)}`
      if (matched) {
        window.clearTimeout(batch.timer)
        batch.conditionSocket = undefined
        socket.close()
        recordSequence(batch, { type: 'step', index: batch.index, state: 'succeeded', detail: reading })
        batch.index++
        advanceSequence()
        return
      }
      if (reading !== lastReading) {
        setSequenceStatus(`${waiting} · ${reading}`)
        recordSequence(batch, { type: 'step', index: batch.index, state: 'waiting', detail: reading })
      }
      lastReading = reading
    }
    socket.onclose = () => {
      if (isCurrent()) finishSequence(`第 ${batch.index + 1} 步话题连接中断`, 'stopped')
    }
  }

  function advanceSequence() {
    const batch = sequence.current
    if (!batch) return
    const step = batch.steps[batch.index]
    if (!step) {
      finishSequence('全部完成', 'succeeded')
      return
    }
    const progress = `${batch.name} · 第 ${batch.index + 1}/${batch.steps.length} 步`
    if (step.kind === 'wait') {
      setSequenceStatus(`${progress} · 等待 ${step.seconds} 秒`)
      recordSequence(batch, { type: 'step', index: batch.index, state: 'waiting' })
      batch.timer = window.setTimeout(() => {
        if (sequence.current !== batch) return
        recordSequence(batch, { type: 'step', index: batch.index, state: 'succeeded' })
        batch.index++
        advanceSequence()
      }, (step.seconds ?? 0) * 1000)
    } else if (step.kind === 'condition') {
      waitForCondition(batch, step, progress)
    } else {
      setSequenceStatus(`${progress} · 执行命令`)
      recordSequence(batch, { type: 'step', index: batch.index, state: 'running' })
      if (!submitCommand(step.text)) finishSequence(`第 ${batch.index + 1} 步无法提交`)
    }
  }

  function runSequence(draft: SavedSequence) {
    if (sequence.current || foreground.current || socketRef.current?.readyState !== WebSocket.OPEN || sequenceError(draft.steps)) return
    if (!simulatorReady && draft.steps.some((step) => step.kind === 'condition')) {
      setSequenceStatus('状态等待需要连接仿真器')
      return
    }
    const id = sequenceId()
    const name = draft.name.trim() || '未命名组合'
    const report = createSequenceReport(id, name, draft.steps)
    sequence.current = { id, name, steps: draft.steps, run, index: 0 }
    setSequenceRunning(true)
    setSequenceReports((reports) => [report, ...reports.slice(0, maxSequenceReports - 1)])
    openHistory()
    validateNext()
  }

  function stopSequence(reason: string) {
    const batch = sequence.current
    if (!batch || batch.stopping) return
    if (!foreground.current) {
      finishSequence(reason, 'stopped')
      return
    }
    batch.stopping = reason
    setSequenceStatus(`${batch.name} · ${reason}，正在停止当前命令`)
    interruptCommand()
  }

  function interruptCommand() {
    const id = foreground.current?.id
    if (id && socketRef.current?.readyState === WebSocket.OPEN) {
      socketRef.current.send(JSON.stringify({ op: 'interrupt', id } satisfies TerminalRequest))
    }
  }

  function interrupt() {
    if (sequence.current) stopSequence('已中断')
    else interruptCommand()
  }

  function edit(text: string) {
    setCommand(text)
    input.current?.focus()
  }

  function appendToSequence(text: string) {
    if (!text.trim()) return
    const step = { id: sequenceId(), kind: 'command' as const, text }
    setSequenceDraft((draft) => draft.steps.length < maxSequenceSteps
      ? { ...draft, steps: [...draft.steps, step] } : draft)
    setSequenceOpen(true)
  }

  function openSequence() {
    setSequenceOpen(true)
    window.requestAnimationFrame(() => document.getElementById('learning-sequence')?.scrollIntoView({ block: 'nearest' }))
  }

  function openHistory() {
    setHistoryOpen(true)
    window.requestAnimationFrame(() => document.getElementById('sequence-history')?.scrollIntoView({ block: 'nearest' }))
  }

  return <div className="learning-lab">
    <div className="learning-scenes">
      {catalog && <Segmented aria-label="学习场景" value={activeScene?.id} onChange={setSceneId}
        options={catalog.scenes.map(({ id, label }) => ({ label, value: id }))} />}
      <span role="status">{status}</span>
    </div>
    <div className="learning-grid">
      <div className="learning-devices">
        {activeScene?.sections && <Segmented aria-label="机甲附件类型" value={activeSection?.id} onChange={setSectionId}
          options={activeScene.sections.map(({ id, label }) => ({ value: id, label }))} />}
        {visible && activeScene?.id === 'mech' && <MechPreview section={activeSection?.id} effects={mechEffects}
          canCommand={connected && simulatorReady && !busy && Boolean(mechEffects?.form) && deviceIds.includes('mech_form')}
          changeForm={form => {
            const operation = activeScene.operations.find(item => item.label === '切换到 ' + form)
            if (!operation) return
            const text = commandText(operation.argv)
            setCommand(text)
            execute(text)
          }}
          commandId={entries.at(-1)?.id ?? ''} />}
        {activeSection && <div className="learning-mech-feedback">{feedbackCards}</div>}
        {activeSection?.id === 'super' && <p className="learning-hint">过热后将功率设为 0%，等温度降到 45 °C 或以下，再清除保护并重试。</p>}
        {activeSection?.id === 'fold' && <div className="ros-inline">
          <p className="learning-hint">充能时可取消目标，返回待机后再次发起。</p>
          {actionPending && <Button size="small" onClick={interrupt}>取消目标</Button>}
        </div>}
        {activeSection?.id === 'tornado' && <p className="learning-hint">
          先分别设置左右角度，再切到同步模式观察两侧是否到位。拆下前让两侧回到 0 rad。换装前先拆下占用主挂架的配件。
        </p>}
        {activeSection?.id === 'armored' && <p className="learning-hint">左舱盖卡住时试着关闭，读诊断确认故障，再解除卡滞并重新发送关闭命令。</p>}
        {visible && activeSection?.id === 'speakers' &&
          <SpeakerMonitor speakers={(samples['/sim/mech/state'] as MechEffects | undefined)?.speakers} paused={paused} />}
        {activeSection?.id === 'rvf' && <p className="learning-hint">等雷达罩展开后启动扫描。在 1× 速度下，200 ms 周期应读到约 5 Hz。</p>}
        {operations.map(({ label, argv }) => {
          const text = commandText(argv)
          return <section className="learning-operation" key={label}>
            <strong>{label}</strong>
            <code>{text}</code>
            <div className="ros-inline">
              <Button size="small" disabled={!connected || busy} onClick={() => { setCommand(text); execute(text) }}>执行</Button>
              <Button size="small" onClick={() => edit(text)}>编辑命令</Button>
              <Button size="small" disabled={!canAppend} onClick={() => appendToSequence(text)}>加入组合</Button>
            </div>
          </section>
        })}
        {catalog?.devices.filter(({ id }) => deviceIds.includes(id)).map(({ id, label, endpoints }) =>
          <details className="learning-operation" key={id}><summary>{label}接口</summary>
            {endpoints.map((item) => <div className="learning-endpoint" key={item.name}>
              <code>{item.node && item.node + ' '}{item.name}</code><small>{item.ros_type} · {item.operation}{item.unit ? ' · ' + item.unit : ''}</small>
            </div>)}
          </details>)}
        {!simulatorReady && bindings.length ? <small>等待仿真器连接</small> : null}
        {simulatorReady && paused && bindings.length ? <small>仿真已暂停</small> : null}
        {!activeSection && feedbackCards}
      </div>
      <div className="learning-command-tools">
        <section className="learning-terminal" aria-label="ROS 2 命令行">
          <div className="learning-terminal-title">
            <strong>ROS 2 命令行</strong>
            <div className="sequence-actions">
              <Button size="small" aria-expanded={sequenceOpen} aria-controls="learning-sequence"
                onClick={openSequence}>自定义指令{sequenceDraft.steps.length ? `（${sequenceDraft.steps.length}）` : ''}</Button>
              <Button size="small" disabled={!sequenceReports.length} aria-expanded={historyOpen} aria-controls="sequence-history"
                onClick={openHistory}>执行记录</Button>
              <Button size="small" disabled={!connected || busy} onClick={() => execute('help')}>查看命令</Button>
            </div>
          </div>
          <div className="learning-history" ref={terminal} tabIndex={0} aria-label="命令执行记录">
            {!entries.length && <p>执行一个示例，或输入 <code>ros2 topic list -t</code>。</p>}
            {entries.map((entry) => <div className="learning-entry" key={entry.id}>
              <div><code>$ {entry.command}</code><Button size="small" type="text" onClick={() => edit(entry.command)}>再次编辑</Button></div>
              {entry.stdout && <pre aria-label="标准输出">{entry.stdout}</pre>}
              {entry.stderr && <pre className="learning-stderr" aria-label="标准错误">{entry.stderr}</pre>}
              <small>{entry.status}</small>
            </div>)}
          </div>
          <form className="learning-prompt" onSubmit={(event) => { event.preventDefault(); execute(command) }}>
            <Input.TextArea ref={input} aria-label="ROS 2 命令" aria-describedby="command-shortcuts" value={command}
              rows={4} autoSize={{ minRows: 4, maxRows: 12 }} onChange={(event) => setCommand(event.target.value)}
              onKeyDown={(event) => {
                if (event.nativeEvent.isComposing || event.nativeEvent.keyCode === 229) return
                if (event.key === 'Enter' && (event.metaKey || event.ctrlKey)) {
                  event.preventDefault()
                  if (!event.repeat) execute(command)
                } else if (event.ctrlKey && event.key.toLowerCase() === 'c' && busy
                  && event.currentTarget.selectionStart === event.currentTarget.selectionEnd) {
                  event.preventDefault()
                  interrupt()
                }
              }} placeholder="ros2 topic list -t" maxLength={maxCommandLength} spellCheck={false} />
            {sequenceStatus && <output className="learning-sequence-status" role="status">{sequenceStatus}</output>}
            <div className="learning-prompt-actions">
              <small id="command-shortcuts">Enter 换行 · ⌘ Enter 或 Ctrl Enter 执行</small>
              <div className="sequence-actions">
                <Button size="small" disabled={!canAppend || !command.trim()} onClick={() => appendToSequence(command)}>加入组合</Button>
                {busy ? <Button onClick={interrupt}>{sequenceRunning ? '停止组合' : actionPending ? '取消目标' : '中断'}</Button> :
                  <Button type="primary" htmlType="submit" disabled={!connected || !command.trim()}>执行</Button>}
              </div>
            </div>
          </form>
        </section>
        <div hidden={!historyOpen}>
          <SequenceHistory reports={sequenceReports} onStop={() => stopSequence('已中断')} onClose={() => setHistoryOpen(false)} />
        </div>
        <div hidden={!sequenceOpen}>
          <SequenceEditor draft={sequenceDraft} onChange={setSequenceDraft} onRun={runSequence}
            onClose={() => setSequenceOpen(false)} canRun={connected && !busy} />
        </div>
      </div>
    </div>
  </div>
}
