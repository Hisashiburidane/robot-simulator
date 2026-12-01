import { useCallback, useEffect, useRef, useState, type RefObject } from 'react'
import { bridgeUrl, learningMode, stationary, type Controls, type Grid, type MechEffects, type NavPath, type Planar, type Pose, type PuppyState, type ReplayFrame, type Scan, type SimState } from './protocol'

const subscriptions = ['/sim/state', '/scan', '/sim/map', '/map', '/sim/localization', '/sim/puppy', '/plan']
if (learningMode) subscriptions.push('/sim/mech/state')
const replayFrames = (window as Window & { puppypiReplay?: ReplayFrame[] }).puppypiReplay

export function useSimulation(stopSequence?: RefObject<((reason: string) => void) | null>) {
  const socketRef = useRef<WebSocket | null>(null)
  const run = useRef<number | null>(null)
  const [connected, setConnected] = useState(false)
  const [state, setState] = useState<SimState>()
  const [scan, setScan] = useState<Scan>()
  const [grid, setGrid] = useState<Grid>()
  const [slam, setSlam] = useState<Grid>()
  const [localization, setLocalization] = useState<Pose>()
  const [puppy, setPuppy] = useState<PuppyState>()
  const [mech, setMech] = useState<MechEffects>()
  const [path, setPath] = useState<NavPath>()
  const [camera, setCamera] = useState<string>()
  const cameraEnabled = useRef(false)
  const [error, setError] = useState<string>()
  const [paused, setPaused] = useState(false)
  const pause = useRef(false)
  const restartReplay = useRef<() => void>(() => {})

  useEffect(() => {
    if (replayFrames?.length) {
      const frames = replayFrames
      let index = 0
      let run = 1
      function playNext() {
        const frame = frames[index]
        setState({ ...frame.state, run })
        setScan(frame.scan)
        if (frame.grid) setGrid(frame.grid)
        if (++index === frames.length) {
          index = 0
          run++
        }
      }
      restartReplay.current = () => {
        index = 0
        run++
        playNext()
      }
      playNext()
      const timer = window.setInterval(() => {
        if (!pause.current) playNext()
      }, 100)
      return () => window.clearInterval(timer)
    }

    let disposed = false
    let retry: ReturnType<typeof setTimeout>
    function connect() {
      const socket = new WebSocket(bridgeUrl)
      socketRef.current = socket
      socket.onopen = () => {
        if (disposed) return
        setConnected(true)
        setError(undefined)
        for (const topic of subscriptions) socket.send(JSON.stringify({ op: 'subscribe', topic }))
        if (cameraEnabled.current) socket.send(JSON.stringify({ op: 'subscribe', topic: '/image_raw/compressed' }))
      }
      socket.onmessage = ({ data }) => {
        if (disposed) return
        const packet = JSON.parse(data)
        if (packet.level === 'error' || packet.result === false) {
          setError(packet.msg ?? packet.values?.message ?? '请求失败')
        }
        if (packet.op !== 'publish') return
        switch (packet.topic) {
          case '/sim/state': {
            const current = packet.msg as SimState
            if (current.protocol !== 1) {
              setError('仿真协议版本不兼容')
              break
            }
            if (run.current !== null && run.current !== current.run) {
              stopSequence?.current?.('实验已重置')
              setGrid(undefined)
              setSlam(undefined)
              setLocalization(undefined)
              setPath(undefined)
            }
            run.current = current.run
            setState(current)
            break
          }
          case '/scan': setScan(packet.msg); break
          case '/sim/map': setGrid(packet.msg); break
          case '/map': setSlam(packet.msg); break
          case '/sim/localization': setLocalization(packet.msg); break
          case '/sim/puppy': setPuppy(packet.msg); break
          case '/sim/mech/state': setMech(packet.msg); break
          case '/plan': setPath(packet.msg); break
          case '/image_raw/compressed':
            if (cameraEnabled.current && typeof packet.msg?.data === 'string') {
              setCamera('data:image/png;base64,' + packet.msg.data)
            }
            break
        }
      }
      socket.onclose = () => {
        if (disposed) return
        stopSequence?.current?.('仿真连接中断')
        run.current = null
        setConnected(false)
        setState(undefined)
        setScan(undefined)
        setGrid(undefined)
        setSlam(undefined)
        setLocalization(undefined)
        setPuppy(undefined)
        setMech(undefined)
        setPath(undefined)
        setCamera(undefined)
        retry = setTimeout(connect, 1200)
      }
    }
    connect()
    return () => {
      disposed = true
      clearTimeout(retry)
      socketRef.current?.close()
    }
  }, [stopSequence])

  const send = useCallback((message: object) => {
    if (socketRef.current?.readyState === WebSocket.OPEN) socketRef.current.send(JSON.stringify(message))
  }, [])
  const drive = useCallback((speed: Planar) => send({
    op: 'publish', topic: '/cmd_vel',
    msg: { linear: { x: speed.x, y: speed.y }, angular: { z: speed.yaw } },
  }), [send])
  const stop = useCallback(() => drive(stationary), [drive])
  const configure = (args: Controls) => send({ op: 'call_service', service: '/sim/configure', args })
  const setCameraStream = useCallback((enabled: boolean) => {
    cameraEnabled.current = enabled
    if (!enabled) setCamera(undefined)
    send({ op: enabled ? 'subscribe' : 'unsubscribe', topic: '/image_raw/compressed' })
  }, [send])
  const reset = () => {
    if (replayFrames) {
      restartReplay.current()
      return
    }
    stopSequence?.current?.('已请求重置实验')
    send({ op: 'call_service', service: '/sim/reset' })
  }
  const togglePause = () => {
    pause.current = !pause.current
    setPaused(pause.current)
  }

  return { connected, state, scan, grid, slam, localization, puppy, mech, path, camera, setCameraStream, error, send, drive, stop, configure, reset, replay: Boolean(replayFrames), paused, togglePause }
}
