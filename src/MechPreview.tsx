import { useEffect, useState } from 'react'
import Button from 'antd/es/button'
import { Arena } from './Arena'
import type { MechEffects } from './protocol'

const base = { bay_opening: 0, light_active: false }
const previewPacks = {
  super: { ...base, super: { mounted: true, state: 'running', power: 55, rpm: 6600 } },
  fold: { ...base, fold: { mounted: true, phase: 'charging', progress: 0.75 } },
  tornado: { ...base, tornado: { mounted: true, position: [0.4, -0.35] } },
  armored: { ...base, armored: { mounted: true, left: { opening: 0.92, state: 'moving' }, right: { opening: 0.25, state: 'held' } } },
  speakers: { ...base, speakers: { left: { mounted: true, level: 0.6, frequency: 440 }, right: { mounted: true, level: 0, frequency: 0 } } },
  rvf: { ...base, rvf: { mounted: true, extension: 1, yaw: 0.45, state: 'scanning' } },
} satisfies Record<string, MechEffects>
const demos = {
  super: { clip: 'super_salvo', label: '试玩齐射', pose: previewPacks.super },
  armored: { clip: 'armored_salvo', label: '试玩重装齐射', pose: { ...base, armored: { mounted: true,
    left: { opening: 0, state: 'closed' }, right: { opening: 0, state: 'closed' } } } },
  effects: { clip: 'gunpod_burst', label: '试玩机炮', pose: base },
} as const
type Pack = keyof typeof previewPacks

function packStatus(effects: MechEffects | undefined, pack: Pack) {
  if (!effects) return '等待设备状态'
  if (pack === 'speakers') {
    const { left, right } = effects.speakers ?? {}
    if (left?.mounted && right?.mounted) return '双侧已装'
    if (left?.mounted || right?.mounted) return left?.mounted ? '左侧已装' : '右侧已装'
    return '未装'
  }
  return effects[pack]?.mounted ? '已装' : '未装'
}

export function MechPreview({ section, effects, commandId }: { section?: string; effects?: MechEffects; commandId: string }) {
  // Submitting a command from either entry point returns the bench to live telemetry.
  const [previewAt, setPreviewAt] = useState<string>()
  const [demo, setDemo] = useState<{ section: string; commandId: string; started: number; beam: boolean }>()
  const [progress, setProgress] = useState(0)
  const [cameraReset, setCameraReset] = useState(0)
  const pack = section && Object.hasOwn(previewPacks, section) ? section as Pack : undefined
  const sample = section && Object.hasOwn(demos, section) ? demos[section as keyof typeof demos] : undefined
  const playing = Boolean(demo && demo.section === section && demo.commandId === commandId)
  useEffect(() => {
    if (!demo) return
    if (!playing) { setDemo(undefined); return }
    const timer = window.setInterval(() => {
      const value = (performance.now() - demo.started) / (demo.beam ? 1200 : 3000)
      if (value >= 1) setDemo(undefined)
      else setProgress(value)
    }, 32)
    return () => window.clearInterval(timer)
  }, [demo, playing])
  const previewing = playing || Boolean(previewAt === commandId && pack)
  let displayed: MechEffects | undefined = previewing && pack ? previewPacks[pack] : effects
  if (playing && sample) {
    displayed = demo?.beam ? { ...base, light_active: true, light_progress: progress }
      : { ...sample.pose, display: { clip: sample.clip, progress } }
  }
  function startDemo(beam: boolean) {
    if (!section) return
    setProgress(0)
    setDemo({ section, commandId, started: performance.now(), beam })
  }
  return <section className="learning-mech" aria-label="机甲装配视图">
    <div className="learning-mech-toolbar">
      <span role="status">{playing ? '本地试玩' : previewing ? '造型预览' : pack ? `ROS 实况 · ${packStatus(effects, pack)}` : 'ROS 实况'}</span>
      <div>
        {sample && <Button size="small" onClick={() => startDemo(false)}>{sample.label}</Button>}
        {section === 'effects' && <Button size="small" onClick={() => startDemo(true)}>试玩头部重光束</Button>}
        {(pack || playing) && <Button size="small" aria-pressed={previewing} onClick={() => {
          setDemo(undefined)
          setPreviewAt(previewing ? undefined : commandId)
        }}>
          {previewing ? '返回 ROS 实况' : '预览装配'}
        </Button>}
        <Button size="small" onClick={() => setCameraReset((value) => value + 1)}>重置视角</Button>
      </div>
    </div>
    <div className="viewport learning-mech-preview">
      <Arena showScan={false} cameraReset={cameraReset} focusModel={0} closeUp model="variable"
        mechForm="fighter" localYaw={0} mechEffects={displayed} mechPreview={previewing} />
      <span className="viewport-hint">拖拽旋转 · 滚轮缩放</span>
    </div>
  </section>
}
