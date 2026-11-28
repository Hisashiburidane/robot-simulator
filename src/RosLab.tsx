import { useEffect, useRef, useState } from 'react'
import Button from 'antd/es/button'
import Input from 'antd/es/input'
import Segmented from 'antd/es/segmented'
import Select from 'antd/es/select'
import Switch from 'antd/es/switch'
import { bridgeUrl, type PuppyState } from './protocol'

const skills = [
  ['idle', '停止'], ['lidar_avoid', '雷达避障'], ['lidar_follow', '雷达跟随'], ['lidar_guard', '雷达警戒'],
  ['ultrasonic_avoid', '超声波避障'], ['line_follow', '巡线'], ['color_detect', '颜色识别'], ['color_track', '颜色跟踪'],
  ['tag_detect', '标签识别'], ['tag_track', '标签跟踪'], ['ar', 'AR 标签定位'], ['stairs', '识别台阶'],
  ['ball_track', '找球和踢球'], ['face_track', '人脸靶标跟随'], ['gesture', '手势互动'], ['segment', '分割练习'],
  ['color_grab', '颜色抓取'], ['line_grab', '巡线抓取'], ['gesture_grab', '手势抓取'],
].map(([value, label]) => ({ value, label }))

const actions = [
  ['stand', '站立'], ['sit', '坐下'], ['lie_down', '趴下'], ['look_down', '低头'], ['look_up', '抬头'],
  ['shake_head', '摇头'], ['wave', '挥手'], ['dance', '跳舞'], ['grab', '抓取'], ['place', '放下'],
].map(([value, label]) => ({ value, label }))

const gait = [
  { value: 'trot', label: 'Trot' }, { value: 'walk', label: 'Walk' },
  { value: 'amble', label: 'Amble' }, { value: 'march', label: '原地踏步' },
]

type Packet = {
  op: string
  topic?: string
  service?: string
  action?: string
  id?: string
  result?: boolean
  values?: Record<string, unknown>
  msg?: unknown
}
type Graph = { topics: string[]; services: string[]; actions: string[] }

function RosConsole() {
  const connection = useRef<WebSocket | null>(null)
  const sequence = useRef(0)
  const subscribed = useRef<{ topic: string; id: string } | null>(null)
  const lastGoal = useRef<{ action: string; id: string } | null>(null)
  const [ready, setReady] = useState(false)
  const [method, setMethod] = useState<'subscribe' | 'publish' | 'call_service' | 'send_action_goal'>('subscribe')
  const [target, setTarget] = useState('/scan')
  const [body, setBody] = useState('{}')
  const [output, setOutput] = useState('等待虚拟 ROS 连接')
  const [graph, setGraph] = useState<Graph>({ topics: [], services: [], actions: [] })

  function send(packet: Packet & Record<string, unknown>) {
    connection.current?.send(JSON.stringify(packet))
  }

  useEffect(() => {
    const socket = new WebSocket(bridgeUrl)
    connection.current = socket
    let active = true
    socket.onopen = () => {
      if (!active) return
      setReady(true)
      setOutput('选择话题、服务或动作')
      for (const service of ['topics', 'services', 'action_servers']) {
        socket.send(JSON.stringify({ op: 'call_service', service: '/rosapi/' + service, id: 'graph-' + service }))
      }
    }
    socket.onmessage = ({ data }) => {
      if (!active) return
      const packet = JSON.parse(data) as Packet
      const values = packet.values
      if (packet.id?.startsWith('graph-') && values) {
        setGraph((before) => ({
          topics: Array.isArray(values.topics) ? values.topics : before.topics,
          services: Array.isArray(values.services) ? values.services : before.services,
          actions: Array.isArray(values.action_servers) ? values.action_servers : before.actions,
        }))
        return
      }
      if (packet.op === 'publish' && packet.topic !== subscribed.current?.topic) return
      if (packet.op === 'action_result' && packet.id === lastGoal.current?.id) lastGoal.current = null
      setOutput(JSON.stringify(packet, (_, value) =>
        typeof value === 'string' && value.length > 360 ? value.slice(0, 360) + '…' :
          Array.isArray(value) && value.length > 28 ? [...value.slice(0, 28), `… ${value.length} 项`] : value, 2))
    }
    socket.onclose = () => {
      if (!active) return
      setReady(false)
      setOutput('虚拟 ROS 连接已断开')
    }
    return () => {
      active = false
      connection.current = null
      socket.close()
    }
  }, [])

  function invoke() {
    if (connection.current?.readyState !== WebSocket.OPEN) return
    if (subscribed.current) {
      send({ op: 'unsubscribe', ...subscribed.current })
      subscribed.current = null
    }
    const id = 'lab-' + ++sequence.current
    if (method === 'subscribe') {
      subscribed.current = { topic: target, id }
      send({ op: method, topic: target, id, throttle_rate: 250 })
      setOutput(`等待 ${target} 消息`)
      return
    }
    let data: unknown
    try {
      data = JSON.parse(body)
      if (!data || typeof data !== 'object' || Array.isArray(data)) throw new Error('需要 JSON 对象')
    } catch (error) {
      setOutput(error instanceof Error ? error.message : 'JSON 无效')
      return
    }
    if (method === 'publish') {
      send({ op: method, topic: target, msg: data, id })
      setOutput(`已发送到 ${target}`)
    } else if (method === 'call_service') {
      setOutput(`等待 ${target} 返回`)
      send({ op: method, service: target, args: data, id })
    } else {
      lastGoal.current = { action: target, id }
      send({ op: method, action: target, args: data, id, feedback: true })
      setOutput(`已发送 ${target} 的目标`)
    }
  }

  function changeMethod(next: typeof method) {
    setMethod(next)
    if (next === 'call_service') {
      setTarget('/rosapi/topics')
      setBody('{}')
    } else if (next === 'send_action_goal') {
      setTarget('/navigate_to_pose')
      setBody(JSON.stringify({ pose: { header: { frame_id: 'map' }, pose: { position: { x: 2.9, y: -2 }, orientation: { w: 1 } } } }, null, 2))
    } else if (next === 'publish') {
      setTarget('/sim/voice')
      setBody('{"data":"坐下"}')
    } else {
      setTarget('/scan')
    }
  }

  const endpoints = method === 'call_service' ? graph.services : method === 'send_action_goal' ? graph.actions : graph.topics
  return <div className="ros-console">
    <div className="ros-form">
      <Segmented value={method} onChange={changeMethod} options={[
        { value: 'subscribe', label: '订阅' }, { value: 'publish', label: '发布' },
        { value: 'call_service', label: '服务' }, { value: 'send_action_goal', label: '动作' },
      ]} />
      <Select aria-label="ROS 接口名" showSearch value={target} onChange={setTarget}
        options={endpoints.map((value) => ({ value, label: value }))} />
      {method !== 'subscribe' && <Input.TextArea aria-label="消息 JSON" value={body} onChange={(event) => setBody(event.target.value)} rows={6} />}
      <div className="ros-inline">
        <Button type="primary" disabled={!ready} onClick={invoke}>{method === 'subscribe' ? '订阅' : '发送'}</Button>
        <Button disabled={!ready || !lastGoal.current} onClick={() => {
          if (lastGoal.current) send({ op: 'cancel_action_goal', ...lastGoal.current })
        }}>取消目标</Button>
      </div>
    </div>
    <pre className="ros-output" aria-label="ROS 消息输出">{output}</pre>
  </div>
}

type Props = {
  ready: boolean
  puppy?: PuppyState
  camera?: string
  setCamera: (enabled: boolean) => void
  openTraining: () => void
  send: (packet: object) => void
  stop: () => void
}

export function RosLab({ ready, puppy, camera, setCamera, openTraining, send, stop }: Props) {
  const [tab, setTab] = useState<'device' | 'ros'>('device')
  const [color, setColor] = useState('red')
  const [voice, setVoice] = useState('')
  const [cameraOn, setCameraOn] = useState(false)
  const call = (service: string, args: object) => send({ op: 'call_service', service, args })
  const publish = (topic: string, msg: object) => send({ op: 'publish', topic, msg })
  return <section className="panel ros-lab">
    <div className="panel-heading"><h2>虚拟 PuppyPi</h2>
      <Segmented size="small" value={tab} onChange={setTab}
        options={[{ label: '设备与课程', value: 'device' }, { label: 'ROS 消息台', value: 'ros' }]} />
    </div>
    {tab === 'ros' ? <RosConsole /> : <div className="ros-device">
      <div className="ros-form">
        <div className="ros-inline">
          <Button onClick={openTraining} disabled={!ready}>打开训练场</Button>
          <Button onClick={() => call('/puppy_control/go_home', {})} disabled={!ready}>恢复站姿</Button>
          <Button onClick={stop} danger disabled={!ready}>停止</Button>
        </div>
        <div className="ros-fields">
          <label>站姿
            <Select placeholder="选择站姿" disabled={!ready} onChange={(name) => call('/sim/pose', { name })}
              options={[{ value: 'high', label: '高' }, { value: 'stand', label: '标准' }, { value: 'low', label: '低' }]} />
          </label>
          <label>步态
            <Select disabled={!ready} value={puppy?.gait ?? 'trot'} options={gait}
              onChange={(mode) => publish('/puppy_control/gait', { mode })} />
          </label>
          <label>动作组
            <Select placeholder={puppy?.action ?? '选择一个动作'} disabled={!ready} options={actions}
              value={puppy?.action || undefined} onChange={(name) => call('/puppy_control/runActionGroup', { name, wait: false })} />
          </label>
          <label>课程技能
            <Select showSearch optionFilterProp="label" disabled={!ready} value={puppy?.skill ?? 'idle'}
              options={skills} onChange={(mode) => call('/sim/skills', { mode, color })} />
          </label>
          <label>目标颜色
            <Select value={color} onChange={(next) => {
              setColor(next)
              if (ready) call('/color_tracking/set_color', { color: next })
            }} options={[
              { value: 'red', label: '红色' }, { value: 'green', label: '绿色' }, { value: 'blue', label: '蓝色' },
            ]} />
          </label>
          <label>触摸开关
            <Switch disabled={!ready} onChange={(touch) => call('/sim/fixtures', { touch })} aria-label="模拟触摸" />
          </label>
        </div>
        <label className="ros-fields">模拟语音
          <div className="ros-inline">
            <Input value={voice} onChange={(event) => setVoice(event.target.value)} maxLength={240} placeholder="例如：坐下、跳舞" />
            <Button disabled={!ready || !voice.trim()} onClick={() => publish('/sim/voice', { data: voice })}>注入</Button>
          </div>
        </label>
        <div className="ros-inline">
          <Button disabled={!ready} onClick={() => publish('/goal_pose', {
            header: { frame_id: 'map' }, pose: { position: { x: 2.9, y: -2 }, orientation: { w: 1 } },
          })}>{puppy?.navigating ? '导航中' : '导航到示例目标'}</Button>
          <Button disabled={!ready} onClick={() => call('/sim/arm', { x: 0.34, y: 0, z: 0.06, grip: !puppy?.holding })}>
            {puppy?.holding ? '张开夹爪' : '合拢夹爪'}
          </Button>
        </div>
      </div>
      <div className="ros-form">
        <div className="ros-inline ros-camera-title">
          <span>机器人相机</span>
          <Switch checked={cameraOn} disabled={!ready} onChange={(enabled) => { setCameraOn(enabled); setCamera(enabled) }} aria-label="打开相机" />
        </div>
        <div className="ros-camera">
          {cameraOn && camera ? <img src={camera} alt="虚拟 PuppyPi 的第一人称相机" /> :
            <span>{cameraOn ? '等待相机图像' : '/image_raw/compressed'}</span>}
        </div>
        <dl className="ros-status">
          <div><dt>超声波</dt><dd>{puppy ? puppy.range.toFixed(2) + ' m' : '—'}</dd></div>
          <div><dt>触摸</dt><dd>{puppy ? puppy.touch ? '已触发' : '未触发' : '—'}</dd></div>
          <div><dt>地图来源</dt><dd>{puppy ? { scan_match: '扫描匹配', known_map: '已知地图', external: '外部', off: '关闭' }[puppy.mapping] : '—'}</dd></div>
        </dl>
        {puppy?.display && <output className="ros-message">{puppy.display}</output>}
        {puppy?.speech && <output className="ros-message">{puppy.speech}</output>}
      </div>
    </div>}
  </section>
}
