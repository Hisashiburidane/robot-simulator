import { useCallback, useEffect, useRef, useState } from 'react'
import Button from 'antd/es/button'
import Slider from 'antd/es/slider'
import { type Planar } from './protocol'

const directions = [
  { key: 'q', name: '左移', glyph: '↖' },
  { key: 'w', name: '前进', glyph: '↑' },
  { key: 'e', name: '右移', glyph: '↗' },
  { key: 'a', name: '左转', glyph: '↶' },
  { key: 's', name: '后退', glyph: '↓' },
  { key: 'd', name: '右转', glyph: '↷' },
]

type Props = { enabled: boolean; drive: (speed: Planar) => void; stop: () => void }

export function Drive({ enabled, drive, stop }: Props) {
  const commands = useRef(new Set<string>())
  const timer = useRef<number | undefined>(undefined)
  const [keys, setKeys] = useState<string[]>([])
  const [gain, setGain] = useState(55)
  const speed = useRef(gain)
  speed.current = gain

  const send = useCallback(() => {
    const axes = commands.current
    const has = (key: string) => Number(axes.has(key))
    const ratio = speed.current / 100
    drive({ x: (has('w') - has('s')) * ratio * 0.95, y: (has('q') - has('e')) * ratio * 0.65, yaw: (has('a') - has('d')) * ratio * 1.75 })
  }, [drive])

  const release = useCallback((force = false) => {
    const active = commands.current.size > 0
    commands.current.clear()
    window.clearInterval(timer.current)
    timer.current = undefined
    setKeys([])
    if (active || force) stop()
  }, [stop])

  const press = useCallback((key: string) => {
    if (!enabled || commands.current.has(key)) return
    commands.current.add(key)
    setKeys([...commands.current])
    send()
    timer.current ??= window.setInterval(send, 100)
  }, [enabled, send])

  const lift = useCallback((key: string) => {
    if (!commands.current.has(key)) return
    if (commands.current.size === 1) {
      release()
      return
    }
    commands.current.delete(key)
    setKeys([...commands.current])
    send()
  }, [release, send])

  useEffect(() => {
    const valid = new Set(directions.map(({ key }) => key))
    function keydown(event: KeyboardEvent) {
      if ((event.target as HTMLElement)?.closest('input, textarea, select, button, [contenteditable], [role="combobox"], [role="slider"]') ||
          event.ctrlKey || event.metaKey || event.altKey || !enabled) return
      const key = event.key.toLowerCase()
      if (valid.has(key)) {
        event.preventDefault()
        press(key)
      } else if (event.code === 'Space') {
        event.preventDefault()
        release(true)
      }
    }
    function keyup(event: KeyboardEvent) { lift(event.key.toLowerCase()) }
    function blur() { release() }
    function onVisibility() { if (document.hidden) release() }
    window.addEventListener('keydown', keydown)
    window.addEventListener('keyup', keyup)
    window.addEventListener('blur', blur)
    document.addEventListener('visibilitychange', onVisibility)
    return () => {
      window.removeEventListener('keydown', keydown)
      window.removeEventListener('keyup', keyup)
      window.removeEventListener('blur', blur)
      document.removeEventListener('visibilitychange', onVisibility)
      release()
    }
  }, [enabled, lift, press, release])

  return <div className="drive-body">
    <div className="keypad">
      {directions.map(({ key, name, glyph }) => <button
        type="button" key={key} disabled={!enabled} aria-label={name} aria-pressed={keys.includes(key)}
        onPointerDown={(event) => {
          if (event.button !== 0) return
          event.preventDefault()
          event.currentTarget.setPointerCapture(event.pointerId)
          press(key)
        }}
        onPointerUp={() => lift(key)} onLostPointerCapture={() => lift(key)}
        onClick={(event) => {
          if (event.detail !== 0) return
          press(key)
          window.setTimeout(() => lift(key), 150)
        }}
      ><kbd>{key.toUpperCase()}</kbd><span>{glyph} {name}</span></button>)}
    </div>
    <div className="drive-options">
      <label className="slider-label" htmlFor="drive-gain">速度上限 <output>{gain}%</output></label>
      <Slider id="drive-gain" ariaLabelForHandle="速度上限" min={10} max={100} value={gain} onChange={setGain} tooltip={{ open: false }} />
      <Button danger block disabled={!enabled} onClick={() => release(true)}>停止 <kbd>SPACE</kbd></Button>
    </div>
  </div>
}
