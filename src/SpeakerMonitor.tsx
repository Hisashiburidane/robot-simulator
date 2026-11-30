import { useEffect, useRef, useState } from 'react'
import Button from 'antd/es/button'
import type { MechEffects } from './protocol'

const sides = ['left', 'right'] as const
type Channel = { oscillator: OscillatorNode; gain: GainNode }
type Monitor = { context: AudioContext; channels: Channel[] }

export function SpeakerMonitor({ speakers, paused }: { speakers: MechEffects['speakers']; paused?: boolean }) {
  const monitor = useRef<Monitor | null>(null)
  const [enabled, setEnabled] = useState(false)
  const [error, setError] = useState(false)

  useEffect(() => () => {
    if (monitor.current) void monitor.current.context.close()
    monitor.current = null
  }, [])

  useEffect(() => {
    const current = monitor.current
    if (!enabled || !current) return
    for (const [index, side] of sides.entries()) {
      const reading = speakers?.[side]
      const { oscillator, gain } = current.channels[index]
      const now = current.context.currentTime
      if (reading?.frequency) oscillator.frequency.setValueAtTime(reading.frequency, now)
      gain.gain.setTargetAtTime(paused ? 0 : (reading?.level ?? 0) * 0.1, now, 0.025)
    }
  }, [enabled, paused, speakers])

  async function toggle() {
    if (monitor.current) {
      const { context } = monitor.current
      monitor.current = null
      setEnabled(false)
      await context.close()
      return
    }
    setError(false)
    let context: AudioContext | undefined
    try {
      const output = new AudioContext()
      context = output
      const channels = sides.map((_, index) => {
        const oscillator = output.createOscillator()
        const gain = output.createGain()
        const panner = output.createStereoPanner()
        gain.gain.value = 0
        panner.pan.value = index === 0 ? -1 : 1
        oscillator.connect(gain).connect(panner).connect(output.destination)
        oscillator.start()
        return { oscillator, gain }
      })
      monitor.current = { context: output, channels }
      await output.resume()
      if (monitor.current?.context === output) setEnabled(true)
    } catch {
      if (monitor.current?.context === context) monitor.current = null
      if (context && context.state !== 'closed') void context.close()
      setError(true)
    }
  }

  return <div className="ros-inline">
    <Button size="small" aria-pressed={enabled} onClick={() => void toggle()}>{enabled ? '关闭试听' : '启用试听'}</Button>
    <p className="learning-hint" role={error ? 'status' : undefined}>
      {error ? '浏览器无法播放试听音，声道电平仍可查看。' : '试听已启用时，ROS 2 测试命令会在相应声道播放测试音。'}
    </p>
  </div>
}
