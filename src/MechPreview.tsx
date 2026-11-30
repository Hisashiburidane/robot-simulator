import { useState } from 'react'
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
  const [cameraReset, setCameraReset] = useState(0)
  const pack = section && Object.hasOwn(previewPacks, section) ? section as Pack : undefined
  const previewing = Boolean(previewAt === commandId && pack)
  const displayed = previewing && pack ? previewPacks[pack] : effects
  return <section className="learning-mech" aria-label="机甲装配视图">
    <div className="learning-mech-toolbar">
      <span role="status">{previewing ? '造型预览' : pack ? `ROS 实况 · ${packStatus(effects, pack)}` : 'ROS 实况'}</span>
      <div>
        {pack && <Button size="small" aria-pressed={previewing} onClick={() => setPreviewAt(previewing ? undefined : commandId)}>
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
