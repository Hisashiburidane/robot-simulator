import { useRef, useState, type ReactNode } from 'react'
import { createRoot } from 'react-dom/client'
import Alert from 'antd/es/alert'
import Button from 'antd/es/button'
import ConfigProvider from 'antd/es/config-provider'
import Segmented from 'antd/es/segmented'
import Select from 'antd/es/select'
import Slider from 'antd/es/slider'
import Switch from 'antd/es/switch'
import theme from 'antd/es/theme'
import { Arena } from './Arena'
import { Drive } from './Drive'
import { MapView } from './MapView'
import { LearningLab } from './LearningLab'
import { PuppyDevices, RosConsole } from './RosLab'
import { mechForms, type MechForm } from './mechModels'
import { bridgeUrl, learningMode, type Settings } from './protocol'
import { modelOptions, type RobotModelId } from './robotModels'
import { useSimulation } from './useSimulation'
import 'antd/dist/reset.css'
import './style.css'

const layouts = [{ label: '仓库', value: 'warehouse' }, { label: '长走廊', value: 'corridor' },
  { label: '训练场', value: 'training' }] as const
const sliders = [
  { key: 'noise', label: '测距噪声 σ', multiplier: 100, maximum: 25, unit: 'cm' },
  { key: 'dropout', label: '扫描点丢失', multiplier: 100, maximum: 50, unit: '%' },
  { key: 'drift', label: '里程计漂移', multiplier: 100, maximum: 25, unit: '%' },
] as const
const workspaces = [
  { label: 'ROS 学习', value: 'learning', description: '发现接口、执行 ROS 2 命令，并观察设备反馈。' },
  { label: 'ROS 工作台', value: 'ros', description: '浏览虚拟 ROS 图，向 PuppyPi 发送命令并查看返回消息。' },
  { label: '机器人与设备', value: 'robot', description: '驾驶 PuppyPi，练习姿态、步态、相机和机械臂控制。' },
  { label: '雷达与 SLAM', value: 'mapping', description: '观察激光、里程计和建图结果，比较传感器干扰。' },
] as const
type Workspace = typeof workspaces[number]['value']
const rates = [0.1, 0.25, 0.5, 1, 2, 4]

function Icon({ name }: { name: 'lab' | 'view' | 'map' | 'drive' | 'sliders' }) {
  const paths = {
    lab: <><path d="m12 2 9 5v10l-9 5-9-5V7z"/><path d="m3 7 9 5 9-5M12 12v10M7.5 4.5l9 5v4"/></>,
    view: <><path d="M3 9V4h5m8 0h5v5m0 6v5h-5m-8 0H3v-5"/><circle cx="12" cy="12" r="3"/></>,
    map: <><path d="m3 6 6-3 6 3 6-3v15l-6 3-6-3-6 3zM9 3v15m6-12v15"/></>,
    drive: <><rect x="3" y="6" width="18" height="12" rx="2"/><path d="M8 9v6m-3-3h6m4 0h1m2 0h1"/></>,
    sliders: <><path d="M4 6h16M4 12h16M4 18h16"/><path d="M8 3v6m8 0v6m-5 0v6" strokeWidth="2.5"/></>,
  }
  return <svg viewBox="0 0 24 24" fill="none" stroke="currentColor" strokeWidth="1.55" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true">{paths[name]}</svg>
}

function Panel({ icon, title, action, children, className = '' }: {
  icon: Parameters<typeof Icon>[0]['name']; title: string; action?: ReactNode; children: ReactNode; className?: string
}) {
  return <section className={'panel ' + className}>
    <div className="panel-heading"><h2><Icon name={icon} />{title}</h2>{action}</div>
    {children}
  </section>
}

function App() {
  const sim = useSimulation()
  const { state } = sim
  const [workspace, setWorkspace] = useState<Workspace>(learningMode ? 'learning' : 'ros')
  const [showScan, setShowScan] = useState(true)
  const [cameraReset, setCameraReset] = useState(0)
  const [focusModel, setFocusModel] = useState(0)
  const [model, setModel] = useState<RobotModelId>('puppypi')
  const [showCrossfire, setShowCrossfire] = useState(false)
  const [localForm, setLocalForm] = useState<MechForm>('FIGHTER')
  const sharedForm = (sim.mech ?? sim.puppy?.mech)?.form
  const mechForm = sharedForm ?? localForm
  const filePicker = useRef<HTMLInputElement>(null)
  const [localFile, setLocalFile] = useState<File>()
  const [localYaw, setLocalYaw] = useState(0)
  const [mapMode, setMapMode] = useState<'odom' | 'slam'>('odom')
  const [pickGoal, setPickGoal] = useState(false)
  const [copied, setCopied] = useState(false)
  const [draft, setDraft] = useState<Partial<Settings>>({})
  const ready = sim.connected && Boolean(state)
  const page = workspaces.find(({ value }) => value === workspace)!
  const mapping = sim.replay || workspace === 'mapping'
  const liveRate = state?.rate ?? 1
  const rateOptions = rates.includes(liveRate) ? rates : [...rates, liveRate].sort((a, b) => a - b)
  const call = (service: string, args: object = {}) => sim.send({ op: 'call_service', service, args })
  function copyAddress() {
    navigator.clipboard.writeText(bridgeUrl).then(() => {
      setCopied(true)
      window.setTimeout(() => setCopied(false), 1700)
    }).catch(() => setCopied(false))
  }

  return <>
    <header className="site-header">
      <div className="frame header-inner">
        <div className="brand"><span className="brand-icon"><Icon name="lab" /></span><strong>PuppyPi Lab</strong></div>
        <div className="header-status"><span className={ready || sim.replay ? 'connection online' : 'connection'}><i />{sim.replay ? '离线回放' : ready ? '仿真已连接' : '等待仿真后端'}</span>
          {!sim.replay && <Button className="copy-address" size="small" onClick={copyAddress} title="复制 WebSocket 地址">{copied ? '已复制' : bridgeUrl}</Button>}
        </div>
      </div>
    </header>
    <main className="frame workspace">
      {!sim.replay && <nav className="workspace-nav" aria-label="实验台视图">
        <Segmented<Workspace> value={workspace} options={workspaces.filter(({ value }) => value !== 'learning' || learningMode).map(({ label, value }) => ({ label, value }))}
          onChange={(next) => { setWorkspace(next); setPickGoal(false) }} />
      </nav>}
      <div className="intro">
        <div><h1>{sim.replay ? '仿真回放' : page.label}</h1>
          <p>{sim.replay ? '回放 Python 仿真记录，观察激光扫描、参考地图和里程计偏差。' : page.description}</p></div>
        <div className="view-actions runtime-controls">
          {sim.replay && <Button onClick={sim.togglePause}>{sim.paused ? '继续' : '暂停'}</Button>}
          {!sim.replay && <>
            <Button disabled={!ready} onClick={() => call(state?.paused ? '/sim/resume' : '/sim/pause')}>
              {state?.paused ? '继续仿真' : '暂停仿真'}
            </Button>
            <Button disabled={!ready} onClick={() => call('/sim/step')}>单步</Button>
            <Select aria-label="仿真速度" value={liveRate} disabled={!ready}
              options={rateOptions.map((rate) => ({ value: rate, label: `${rate}×` }))}
              onChange={(rate) => call('/sim/set_rate', { rate })} />
          </>}
          <Button disabled={!ready && !sim.replay} onClick={() => { setDraft({}); sim.reset() }}>{sim.replay ? '重播' : '重置实验'}</Button>
        </div>
      </div>
      {!sim.connected && !sim.replay && <Alert type="info" className="offline" showIcon message={<span>仿真器尚未连接。使用 <code>pnpm dev</code> 启动完整实验台。</span>} />}
      {sim.error && <Alert type="error" showIcon message={sim.error} />}
      {!sim.replay && learningMode && <div hidden={workspace !== 'learning'}>
        <Panel icon="lab" title="设备与命令"><LearningLab run={state?.run} paused={state?.paused} simulatorReady={ready}
          visible={workspace === 'learning'} mechEffects={sim.mech ?? sim.puppy?.mech} /></Panel>
      </div>}
      {!sim.replay && <div hidden={workspace !== 'ros'} className="ros-workspace">
        <Panel icon="lab" title="ROS 接口与消息"><RosConsole /></Panel>
      </div>}
      {workspace !== 'learning' && <div className={mapping ? 'workspace-grid' : 'stack'}>
        <div className="stack">
          <Panel icon="view" title="仿真视图" className="arena-panel" action={
            <div className="view-actions">
              {mapping && <label>激光束 <Switch size="small" checked={showScan} onChange={setShowScan} aria-label="显示激光束" /></label>}
              <Button size="small" onClick={() => setCameraReset((n) => n + 1)}>重置视角</Button>
            </div>
          }>
            <div className="viewport">
              <Arena state={state} scan={sim.scan} showScan={mapping && showScan} cameraReset={cameraReset}
                focusModel={focusModel} model={model} mechForm={mechForm} localFile={localFile} localYaw={localYaw}
                puppy={sim.puppy} showCrossfire={showCrossfire} />
              <div className="scene-select">
                <Select aria-label="实验场景" size="small" value={state?.layout ?? 'warehouse'} disabled={!ready}
                  options={[...layouts]} onChange={(layout) => sim.configure({ layout })} />
                <Select aria-label="机器人模型" size="small" value={model} className="model-select"
                  options={localFile ? [...modelOptions, { label: localFile.name, value: 'custom' }] : modelOptions} onChange={setModel} />
                <Button size="small" onClick={() => filePicker.current?.click()}>导入 GLB</Button>
                <input ref={filePicker} type="file" accept=".glb,model/gltf-binary" hidden onChange={(event) => {
                  const file = event.currentTarget.files?.[0]
                  if (!file) return
                  setLocalFile(file)
                  setLocalYaw(0)
                  setModel('custom')
                  event.currentTarget.value = ''
                }} />
                <Button size="small" onClick={() => setFocusModel((focus) => focus + 1)}>模型特写</Button>
                {model === 'variable' && <Segmented aria-label="变形形态" size="small" options={mechForms} value={mechForm} onChange={(form: MechForm) => sharedForm ? call('/sim/mech/form/set_' + form.toLowerCase()) : setLocalForm(form)} />}
                {model === 'variable' && <label className="scene-effect-toggle">背景交火 <Switch size="small" checked={showCrossfire}
                  onChange={setShowCrossfire} aria-label="枪林弹雨特效" /></label>}
                {model === 'custom' && <Button size="small" onClick={() => setLocalYaw((yaw) => (yaw + Math.PI / 2) % (2 * Math.PI))}>转向 90°</Button>}
              </div>
              <span className="viewport-hint">拖拽旋转 · 滚轮缩放</span>
              {state?.collision && <span className="collision">接触障碍物</span>}
            </div>
            <dl className={mapping ? 'telemetry telemetry-mapping' : 'telemetry'}>
              <div><dt>线速度</dt><dd>{state ? Math.hypot(state.velocity.x, state.velocity.y).toFixed(2) : '—'} <small>m/s</small></dd></div>
              <div><dt>航向</dt><dd>{state ? (state.truth.yaw * 180 / Math.PI).toFixed(1) : '—'} <small>°</small></dd></div>
              {mapping && <div><dt>里程计位置偏差</dt><dd>{state ? state.error.toFixed(2) : '—'} <small>m</small></dd></div>}
            </dl>
          </Panel>
          {(mapping || workspace === 'robot') && <Panel icon="drive" title="手动控制"><Drive enabled={ready} drive={sim.drive} stop={sim.stop} /></Panel>}
          {!sim.replay && workspace === 'robot' && <Panel icon="lab" title="PuppyPi 设备与课程">
            <PuppyDevices ready={ready} puppy={sim.puppy} camera={sim.camera} setCamera={sim.setCameraStream}
              openTraining={() => sim.configure({ layout: 'training' })} send={sim.send} stop={sim.stop} />
          </Panel>}
        </div>
        {mapping && <div className="stack">
          <Panel icon="map" title="占据栅格" action={
            <div className="view-actions">
              {ready && sim.slam && sim.puppy?.mapping !== 'external' && <Button size="small"
                onClick={() => { setMapMode('slam'); setPickGoal(!pickGoal) }}>{pickGoal ? '取消选点' : '地图选点'}</Button>}
              <Segmented<'odom' | 'slam'> size="small" aria-label="地图来源" value={mapMode} onChange={(mode) => { setMapMode(mode); setPickGoal(false) }}
                disabled={sim.replay} options={[{ label: '参考', value: 'odom' }, { label: 'SLAM', value: 'slam' }]} />
            </div>
          }>
            <MapView grid={mapMode === 'odom' ? sim.grid : sim.slam} state={state} localization={sim.localization} mode={mapMode}
              path={sim.puppy?.navigating ? sim.path : undefined}
              onGoal={ready && pickGoal && mapMode === 'slam' && sim.puppy?.mapping !== 'external' ? ([x, y]) => {
                setPickGoal(false)
                sim.send({ op: 'publish', topic: '/goal_pose', msg: {
                  header: { frame_id: 'map' }, pose: { position: { x, y }, orientation: { w: 1 } },
                } })
              } : undefined} />
            <div className="map-legend">
              {mapMode === 'odom' ? <><span><i />仿真真值</span><span><i />里程计</span><code>/sim/map</code></> : <><span><i />SLAM 位姿</span><code>/map</code></>}
            </div>
          </Panel>
          <Panel icon="sliders" title="传感器实验" action={
            <div className="presets">
              <Button size="small" disabled={!ready} onClick={() => { setDraft({}); sim.configure({ preset: 'ideal' }) }}>理想</Button>
              <Button size="small" disabled={!ready} onClick={() => { setDraft({}); sim.configure({ preset: 'noisy' }) }}>有干扰</Button>
            </div>
          }>
            <div className="settings">
              {sliders.map(({ key, label, multiplier, maximum, unit }) => {
                const value = draft[key] ?? state?.settings[key] ?? 0
                return <div key={key}>
                  <label className="slider-label" htmlFor={key}>{label}<output>{Math.round(value * multiplier)} {unit}</output></label>
                  <Slider id={key} ariaLabelForHandle={label} min={0} max={maximum} value={Math.round(value * multiplier)}
                    tooltip={{ open: false }} disabled={!ready}
                    onChange={(next) => setDraft((current) => ({ ...current, [key]: next / multiplier }))}
                    onChangeComplete={(next) => {
                      sim.configure({ [key]: next / multiplier })
                      setDraft((current) => ({ ...current, [key]: undefined }))
                    }} />
                </div>
              })}
            </div>
          </Panel>
        </div>}
      </div>}
    </main>
  </>
}

createRoot(document.getElementById('root')!).render(
  <ConfigProvider theme={{
    algorithm: theme.darkAlgorithm,
    token: { colorPrimary: '#f0ad61', colorBgContainer: '#20252b', colorBorder: '#363d47', borderRadius: 6, fontFamily: 'inherit' },
  }}><App /></ConfigProvider>,
)
