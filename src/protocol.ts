export type Planar = { x: number; y: number; yaw: number }
export type Settings = { noise: number; dropout: number; drift: number }
export type SimState = {
  protocol: number
  run: number
  layout: 'warehouse' | 'corridor' | 'training'
  settings: Settings
  truth: Planar
  odom: Planar
  velocity: Planar
  collision: boolean
  active: boolean
  error: number
  paused?: boolean
  rate?: number
}
export type Scan = {
  angle_min: number
  angle_increment: number
  range_max: number
  ranges: (number | null)[]
}
export type Grid = {
  header: { frame_id: string }
  info: {
    width: number
    height: number
    resolution: number
    origin: Pose['pose']
  }
  data: number[]
}
export type Pose = {
  pose: {
    position: { x: number; y: number; z: number }
    orientation: { x: number; y: number; z: number; w: number }
  }
}
export type NavPath = { header: { frame_id: string }; poses: Pose[] }
export type Controls = Partial<Settings> & { layout?: SimState['layout']; preset?: 'ideal' | 'noisy' }
export type ReplayFrame = { state: SimState; scan: Scan; grid?: Grid }
export type SpeakerReading = { mounted: boolean; level: number; frequency: number }
export type MechForm = 'FIGHTER' | 'GERWALK' | 'BATTROID'
export type MechEffects = {
  form?: MechForm
  bay_opening: number
  light_active: boolean
  light_progress?: number
  display?: { clip: 'idle' | 'super_salvo' | 'armored_salvo' | 'gunpod_burst' | 'pulse_burst'; progress: number }
  super?: { mounted: boolean; state: 'unmounted' | 'standby' | 'running' | 'overheated'; power?: number; rpm: number }
  fold?: { mounted: boolean; phase: 'unmounted' | 'standby' | 'checking' | 'charging' | 'complete'; progress: number }
  tornado?: { mounted: boolean; position: [number, number] }
  armored?: { mounted: boolean; left: { opening: number; state: string }; right: { opening: number; state: string } }
  speakers?: Record<'left' | 'right', SpeakerReading>
  rvf?: { mounted: boolean; extension: number; yaw: number; state: string }
}
export type PuppyState = {
  pose: { stance_x: number; stance_y: number; x_shift: number; height: number; roll: number; pitch: number; yaw: number }
  gait: string
  skill: string
  action: string | null
  joints: number[]
  arm: number[]
  arm_point: { x: number; y: number; z: number }
  arm_visible: boolean
  led: [number, number, number]
  holding: string | null
  display: string
  speech: string
  mech?: MechEffects
  touch: boolean
  range: number
  base_z: number
  objects: { id: string; kind: string; color: string; x: number; y: number; z: number; size: number }[]
  navigating: boolean
  mapping: 'scan_match' | 'known_map' | 'external' | 'off'
}
export const stationary: Planar = { x: 0, y: 0, yaw: 0 }
export const learningMode = import.meta.env.VITE_LEARNING_MODE === 'true'
export function learningSocket(path: string) {
  return new URL(path, window.location.origin.replace(/^http/, 'ws')).href
}
export const bridgeUrl = learningMode ? learningSocket('/rosbridge')
  : import.meta.env.VITE_BRIDGE_URL ?? 'ws://127.0.0.1:9090'
