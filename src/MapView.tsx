import { useEffect, useRef } from 'react'
import type { Grid, NavPath, Planar, Pose, SimState } from './protocol'

type Point = [number, number]
type Props = { grid?: Grid; state?: SimState; localization?: Pose; mode: 'odom' | 'slam'; path?: NavPath; onGoal?: (position: Point) => void }

function yaw({ orientation: { x, y, z, w } }: Pose['pose']) {
  return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
}

function append(path: Point[], { x, y }: Planar) {
  const previous = path.at(-1)
  if (previous && Math.hypot(x - previous[0], y - previous[1]) < 0.035) return
  if (path.length === 1600) path.shift()
  path.push([x, y])
}

export function MapView({ grid, state, localization, mode, path, onGoal }: Props) {
  const canvas = useRef<HTMLCanvasElement>(null)
  const cachedGrid = useRef<Grid | undefined>(undefined)
  const history = useRef<{ run: number | undefined; truth: Point[]; odom: Point[]; slam: Point[] }>({
    run: undefined, truth: [], odom: [], slam: [],
  })
  const current = useRef({ grid, state, localization, mode, path })
  current.current = { grid, state, localization, mode, path }
  const paint = useRef<() => void>(() => {})
  const fromScreen = useRef<((x: number, y: number) => Point | undefined) | undefined>(undefined)

  useEffect(() => {
    const node = canvas.current!
    const buffer = document.createElement('canvas')
    const ctx = node.getContext('2d')
    const pixel = buffer.getContext('2d')
    if (!ctx || !pixel) return

    paint.current = () => {
      const { grid, state, localization, mode, path } = current.current
      fromScreen.current = undefined
      const cssWidth = node.clientWidth
      const cssHeight = node.clientHeight
      if (!cssWidth || !cssHeight) return
      const ratio = Math.min(devicePixelRatio, 2)
      const width = Math.round(cssWidth * ratio)
      const height = Math.round(cssHeight * ratio)
      if (node.width !== width || node.height !== height) {
        node.width = width
        node.height = height
      }
      ctx.setTransform(ratio, 0, 0, ratio, 0, 0)
      ctx.fillStyle = '#15191e'
      ctx.fillRect(0, 0, cssWidth, cssHeight)
      ctx.strokeStyle = '#21282f'
      ctx.lineWidth = 1
      ctx.beginPath()
      for (let x = 12; x < cssWidth; x += 16) { ctx.moveTo(x, 0); ctx.lineTo(x, cssHeight) }
      for (let y = 12; y < cssHeight; y += 16) { ctx.moveTo(0, y); ctx.lineTo(cssWidth, y) }
      ctx.stroke()

      if (!grid?.info || !Array.isArray(grid.data)) return
      const info = grid.info
      if (!Number.isInteger(info.width) || !Number.isInteger(info.height) || info.width <= 0 || info.height <= 0 ||
          info.width * info.height !== grid.data.length || !Number.isFinite(info.resolution) ||
          info.resolution <= 0 || !info.origin?.position || !info.origin?.orientation) return
      const { width: cols, height: rows, resolution, origin } = info
      const scale = Math.min((cssWidth - 24) / cols, (cssHeight - 24) / rows)
      if (scale <= 0) return
      const left = (cssWidth - cols * scale) / 2
      const top = (cssHeight - rows * scale) / 2
      if (cachedGrid.current !== grid) {
        buffer.width = cols
        buffer.height = rows
        const image = pixel.createImageData(cols, rows)
        for (let y = 0; y < rows; y++) {
          for (let x = 0; x < cols; x++) {
            const value = grid.data[y * cols + x]
            if (value < 0) continue
            const i = ((rows - y - 1) * cols + x) * 4
            const hit = Math.max(0, (value - 39) / 61)
            image.data.set([48 + 120 * hit, 70 + 126 * hit, 74 + 120 * hit, 255], i)
          }
        }
        pixel.putImageData(image, 0, 0)
        cachedGrid.current = grid
      }
      ctx.imageSmoothingEnabled = false
      ctx.drawImage(buffer, left, top, cols * scale, rows * scale)
      const angle = yaw(origin)
      const cosine = Math.cos(angle)
      const sine = Math.sin(angle)
      function project(x: number, y: number): Point {
        const dx = x - origin.position.x
        const dy = y - origin.position.y
        return [left + ((dx * cosine + dy * sine) / resolution) * scale, top + (rows - (dy * cosine - dx * sine) / resolution) * scale]
      }
      fromScreen.current = (x, y) => {
        const c = (x - left) / scale
        const r = rows - (y - top) / scale
        if (c < 0 || c >= cols || r < 0 || r >= rows) return undefined
        return [
          origin.position.x + resolution * (c * cosine - r * sine),
          origin.position.y + resolution * (c * sine + r * cosine),
        ]
      }
      function trail(points: Point[], color: string) {
        if (!points.length || !ctx) return
        ctx.beginPath()
        ctx.moveTo(...project(...points[0]))
        for (const point of points.slice(1)) ctx.lineTo(...project(...point))
        ctx.lineWidth = 1.8
        ctx.strokeStyle = color
        ctx.stroke()
      }
      function marker(position: Planar, color: string) {
        if (!ctx) return
        const [x, y] = project(position.x, position.y)
        ctx.save()
        ctx.translate(x, y)
        ctx.rotate(angle - position.yaw)
        ctx.beginPath()
        ctx.moveTo(8, 0)
        ctx.lineTo(-5, 4)
        ctx.lineTo(-4, 0)
        ctx.lineTo(-5, -4)
        ctx.closePath()
        ctx.fillStyle = color
        ctx.strokeStyle = '#15191e'
        ctx.lineWidth = 1
        ctx.fill()
        ctx.stroke()
        ctx.restore()
      }

      if (mode === 'slam' && path?.header.frame_id === grid.header.frame_id) {
        ctx.setLineDash([3, 3])
        trail(path.poses.map(({ pose }) => [pose.position.x, pose.position.y]), '#f5b367')
        ctx.setLineDash([])
      }
      if (mode === 'odom' && state) {
        trail(history.current.truth, '#83dbcf')
        trail(history.current.odom, '#ffbc6c')
        marker(state.truth, '#83dbcf')
        marker(state.odom, '#ffbc6c')
      } else if (mode === 'slam' && localization?.pose) {
        trail(history.current.slam, '#83dbcf')
        marker({ ...localization.pose.position, yaw: yaw(localization.pose) }, '#83dbcf')
      }

      const meter = scale / resolution
      if (meter > 6) {
        const x = cssWidth - 14 - meter
        const y = cssHeight - 16
        ctx.strokeStyle = '#9eb1b7'
        ctx.lineWidth = 1
        ctx.beginPath()
        ctx.moveTo(x, y - 3); ctx.lineTo(x, y); ctx.lineTo(x + meter, y); ctx.lineTo(x + meter, y - 3)
        ctx.stroke()
        ctx.font = '10px monospace'
        ctx.fillStyle = '#9eb1b7'
        ctx.fillText('1 m', x, y - 5)
      }
    }
    const observer = new ResizeObserver(() => paint.current())
    observer.observe(node)
    return () => {
      observer.disconnect()
      paint.current = () => {}
      cachedGrid.current = undefined
    }
  }, [])

  useEffect(() => {
    if (history.current.run !== state?.run) history.current = { run: state?.run, truth: [], odom: [], slam: [] }
    if (state) {
      append(history.current.truth, state.truth)
      append(history.current.odom, state.odom)
    }
    if (localization?.pose?.position) append(history.current.slam, { ...localization.pose.position, yaw: 0 })
    paint.current()
  }, [state, grid, localization, mode, path])

  return <div className={onGoal ? 'map-surface map-goal' : 'map-surface'}>
    <canvas ref={canvas} aria-label={onGoal ? '点击地图设置导航目标' : mode === 'slam' ? 'SLAM 输出地图' : '里程计参考地图'}
      onClick={onGoal ? (event) => {
        const bounds = event.currentTarget.getBoundingClientRect()
        const point = fromScreen.current?.(event.clientX - bounds.left, event.clientY - bounds.top)
        if (point) onGoal(point)
      } : undefined} />
    {!grid && <p>{mode === 'slam' ? '等待 /map 地图' : '等待仿真地图'}</p>}
  </div>
}
