import { useEffect, useRef, useState } from 'react'
import * as THREE from 'three'
import { OrbitControls } from 'three/addons/controls/OrbitControls.js'
import world from '../sim/world.json'
import { createMech, type MechForm } from './mechModels'
import type { PuppyState, Scan, SimState } from './protocol'
import { loadLocalRobot, loadRobotModel, remoteModels, type RemoteModelId, type RobotModelId } from './robotModels'

type Block = (typeof world.layouts.warehouse)[number] & { cutaway?: boolean }
const up = new THREE.Vector3(0, 1, 0)
const materials = {
  floor: new THREE.MeshStandardMaterial({ color: 0x363e42, roughness: 0.87 }),
  under: new THREE.MeshStandardMaterial({ color: 0x12161b, roughness: 0.85 }),
  wall: new THREE.MeshStandardMaterial({ color: 0x50585c, roughness: 0.8 }),
  rack: new THREE.MeshStandardMaterial({ color: 0x27343b, metalness: 0.36 }),
  crate: new THREE.MeshStandardMaterial({ color: 0x655748, roughness: 0.87 }),
  cap: new THREE.MeshStandardMaterial({ color: 0x8b8d81, metalness: 0.27 }),
  stripe: new THREE.MeshStandardMaterial({ color: 0xbd873e, roughness: 0.7 }),
  shell: new THREE.MeshStandardMaterial({ color: 0xf5a43d, roughness: 0.33, metalness: 0.38 }),
  alloy: new THREE.MeshStandardMaterial({ color: 0xabb7bd, roughness: 0.31, metalness: 0.64 }),
  black: new THREE.MeshStandardMaterial({ color: 0x1c2228, metalness: 0.34 }),
  eye: new THREE.MeshStandardMaterial({ color: 0x8df8df, emissive: 0x38bba9, emissiveIntensity: 0.8 }),
}

function part(parent: THREE.Group | THREE.Scene, material: THREE.Material, w: number, h: number, d: number, x: number, y: number, z: number) {
  const mesh = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), material)
  mesh.position.set(x, y, z)
  mesh.castShadow = true
  mesh.receiveShadow = true
  parent.add(mesh)
  return mesh
}

function cylinder(parent: THREE.Group, material: THREE.Material, radius: number, length: number, x: number, y: number, z: number) {
  const mesh = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length, 16), material)
  mesh.position.set(x, y, z)
  mesh.castShadow = true
  parent.add(mesh)
  return mesh
}

function makeRobot() {
  const group = new THREE.Group()
  const chassis = new THREE.Group()
  const led = materials.eye.clone()
  group.add(chassis)
  part(chassis, materials.black, 0.98, 0.17, 0.52, -0.03, 0.41, 0)
  part(chassis, materials.shell, 0.97, 0.115, 0.49, -0.04, 0.53, 0)
  part(chassis, materials.alloy, 0.49, 0.02, 0.39, -0.11, 0.595, 0)
  for (const z of [-0.23, 0.23]) {
    part(chassis, materials.black, 0.64, 0.04, 0.02, -0.065, 0.55, z)
    for (let index = 0; index < 7; index++) {
      part(chassis, materials.alloy, 0.017, 0.027, 0.016, -0.25 + index * 0.045, 0.55, z * 1.03)
    }
  }
  part(chassis, materials.black, 0.13, 0.17, 0.38, 0.48, 0.46, 0)
  for (const z of [-0.105, 0.105]) {
    part(chassis, led, 0.012, 0.036, 0.091, 0.551, 0.48, z)
  }
  cylinder(chassis, materials.black, 0.17, 0.075, 0, 0.624, 0)
  cylinder(chassis, materials.eye, 0.154, 0.013, 0, 0.664, 0)
  cylinder(chassis, materials.alloy, 0.139, 0.034, 0, 0.683, 0)
  const legs: THREE.Group[] = []
  const knees: THREE.Group[] = []
  for (const x of [-0.36, 0.36]) {
    for (const z of [-0.29, 0.29]) {
      const leg = new THREE.Group()
      leg.position.set(x, 0.43, z)
      group.add(leg)
      legs.push(leg)
      cylinder(leg, materials.alloy, 0.099, 0.15, 0, 0, 0).rotation.x = Math.PI / 2
      part(leg, materials.shell, 0.105, 0.23, 0.094, -0.025, -0.104, 0).rotation.z = -0.23
      cylinder(leg, materials.black, 0.064, 0.106, -0.05, -0.20, 0).rotation.x = Math.PI / 2
      const knee = new THREE.Group()
      knee.position.set(-0.05, -0.2, 0)
      leg.add(knee)
      knees.push(knee)
      part(knee, materials.alloy, 0.066, 0.22, 0.077, 0.054, -0.092, 0).rotation.z = 0.48
      part(knee, materials.black, 0.15, 0.055, 0.11, 0.102, -0.198, 0)
    }
  }
  const arm = new THREE.Group()
  arm.position.set(0.26, 0.41, 0)
  arm.visible = false
  chassis.add(arm)
  const shoulder = new THREE.Group()
  const elbow = new THREE.Group()
  elbow.position.x = 0.245
  arm.add(shoulder)
  shoulder.add(elbow)
  cylinder(arm, materials.black, 0.061, 0.072, 0, 0, 0)
  part(shoulder, materials.alloy, 0.245, 0.05, 0.052, 0.12, 0, 0)
  part(elbow, materials.alloy, 0.245, 0.04, 0.047, 0.12, 0, 0)
  const jaws = [-1, 1].map((side) => part(elbow, materials.shell, 0.105, 0.029, 0.028, 0.258, 0, side * 0.062))
  return { group, chassis, legs, knees, led, arm, shoulder, elbow, jaws }
}

function makeFixture(item: PuppyState['objects'][number]) {
  const group = new THREE.Group()
  const size = item.size
  const [r, g, b] = world.training.colors[item.color as keyof typeof world.training.colors] ?? [120, 140, 155]
  const material = new THREE.MeshStandardMaterial({
    color: new THREE.Color().setRGB(r / 255, g / 255, b / 255, THREE.SRGBColorSpace), roughness: 0.65,
  })
  if (item.kind === 'ball') {
    const ball = new THREE.Mesh(new THREE.SphereGeometry(size / 2, 20, 16), material)
    ball.position.y = size / 2
    ball.castShadow = true
    group.add(ball)
  } else if (item.kind === 'stairs') {
    for (let i = 0; i < 3; i++) {
      const height = 0.08 * (i + 1)
      part(group, material, size / 3, height, size, (i - 1) * size / 3, height / 2, 0)
    }
  } else if (item.kind === 'tag') {
    const pixels = new Uint8Array(world.training.tag.flatMap((row) => row.flatMap((n) => [n, n, n, 255])))
    const texture = new THREE.DataTexture(pixels, 10, 10)
    texture.flipY = true
    texture.colorSpace = THREE.SRGBColorSpace
    texture.magFilter = THREE.NearestFilter
    texture.needsUpdate = true
    material.map = texture
    material.color.set(0xffffff)
    material.side = THREE.DoubleSide
    const tag = new THREE.Mesh(new THREE.PlaneGeometry(size, size), material)
    tag.rotation.y = -Math.PI / 2
    tag.position.y = size * 0.85
    group.add(tag)
    cylinder(group, materials.black, 0.02, size * 0.8, 0, size * 0.4, 0)
  } else if (item.kind === 'block' || item.kind === 'obstacle') {
    part(group, material, size, size, size, 0, size / 2, 0)
  } else {
    part(group, material, size * 0.65, size, size * 0.58, 0, size / 2, 0)
    const face = new THREE.Mesh(new THREE.SphereGeometry(size * 0.27, 12, 10), material)
    face.position.y = size * 1.2
    group.add(face)
  }
  return {
    group,
    dispose() {
      group.removeFromParent()
      releaseGeometry(group)
      material.map?.dispose()
      material.dispose()
    },
  }
}

function markFloor(stage: THREE.Group) {
  const points: number[] = []
  for (let x = -7; x <= 7; x += 0.5) points.push(x, 0.006, -5, x, 0.006, 5)
  for (let z = -5; z <= 5; z += 0.5) points.push(-7, 0.006, z, 7, 0.006, z)
  const grid = new THREE.BufferGeometry()
  grid.setAttribute('position', new THREE.Float32BufferAttribute(points, 3))
  const material = new THREE.LineBasicMaterial({ color: 0x657276, transparent: true, opacity: 0.33 })
  stage.add(new THREE.LineSegments(grid, material))
  for (const side of [-1, 1]) {
    part(stage, materials.stripe, 0.034, 0.009, 9.45, side * 6.74, 0.011, 0)
    part(stage, materials.stripe, 13.48, 0.009, 0.034, 0, 0.011, side * 4.74)
  }
  return material
}

function addBlock(parent: THREE.Group, { x, y, w, h, kind, cutaway }: Block) {
  const z = -y
  const height = kind === 'wall' ? (cutaway ? 0.22 : 1.2) : kind === 'crate' ? 0.72 : 1.0
  const surface = kind === 'rack' ? materials.rack : kind === 'crate' ? materials.crate : materials.wall
  part(parent, surface, w, height, h, x, height / 2, z)
  part(parent, kind === 'crate' ? materials.crate : materials.cap, w, 0.04, h, x, height + 0.02, z)
  if (kind === 'wall') {
    if (h > w) part(parent, materials.black, w + 0.03, 0.06, h, x, 0.05, z)
    else part(parent, materials.black, w, 0.06, h + 0.03, x, 0.05, z)
  } else if (kind === 'rack' || kind === 'crate') {
    for (const a of [-1, 1]) {
      part(parent, materials.cap, 0.046, height, 0.024, x + a * (w / 2 - 0.11), height / 2, z + h / 2)
      part(parent, materials.cap, 0.046, 0.012, h, x + a * (w / 2 - 0.11), height + 0.048, z)
    }
    part(parent, materials.stripe, w * 0.45, 0.06, 0.015, x, height * 0.72, z + h / 2)
  }
}

function releaseGeometry(group: THREE.Object3D) {
  group.traverse((object) => {
    if ('geometry' in object) (object.geometry as THREE.BufferGeometry).dispose()
  })
}

type Props = {
  state?: SimState
  scan?: Scan
  showScan: boolean
  cameraReset: number
  focusModel: number
  closeUp?: boolean
  model: RobotModelId
  mechForm: MechForm
  localFile?: File
  localYaw: number
  puppy?: PuppyState
  mechEffects?: PuppyState['mech']
  mechPreview?: boolean
  showCrossfire?: boolean
}
type ModelStatus = { id: RemoteModelId | 'custom' } & (
  { state: 'loading' | 'loaded' } | { state: 'error'; message: string }
)

export function Arena(props: Props) {
  const target = useRef<HTMLDivElement>(null)
  const live = useRef(props)
  live.current = props
  const [unavailable, setUnavailable] = useState(false)
  const [modelStatus, setModelStatus] = useState<ModelStatus>()

  useEffect(() => {
    const node = target.current!
    const closeUp = Boolean(live.current.closeUp)
    const benchPose = { x: 0, y: 0, yaw: 0 }
    let renderer: THREE.WebGLRenderer
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false })
    } catch {
      setUnavailable(true)
      return
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2))
    renderer.shadowMap.enabled = true
    renderer.shadowMap.type = THREE.PCFSoftShadowMap
    renderer.toneMapping = THREE.ACESFilmicToneMapping
    renderer.toneMappingExposure = 1.22
    node.appendChild(renderer.domElement)
    const scene = new THREE.Scene()
    scene.background = new THREE.Color(closeUp ? 0x101921 : 0x171b20)
    const camera = new THREE.PerspectiveCamera(42, 1, 0.1, 70)
    const orbit = new OrbitControls(camera, renderer.domElement)
    orbit.enableDamping = true
    orbit.minDistance = closeUp ? 1.2 : 2.4
    orbit.maxDistance = closeUp ? 7 : 35
    orbit.maxPolarAngle = Math.PI * 0.48
    let framingHeight = 0.36
    function resetCamera() {
      if (closeUp) {
        orbit.target.set(-0.08, framingHeight, 0)
        const framing = Math.max(1, 1.04 / camera.aspect)
        camera.position.copy(orbit.target).add(new THREE.Vector3(-1.45, 1.42, 1.55).multiplyScalar(framing))
        orbit.update()
        return
      }
      const distance = camera.aspect < 1.15 ? 1.42 : 1
      camera.position.set(8.1 * distance, 13.9 * distance, 15.2 * distance)
      orbit.target.set(0, 0.13, 0)
      orbit.update()
    }
    let firstResize = true
    const resize = new ResizeObserver(() => {
      const { clientWidth: width, clientHeight: height } = node
      if (!width || !height) return
      camera.aspect = width / height
      camera.updateProjectionMatrix()
      renderer.setSize(width, height)
      if (firstResize) {
        firstResize = false
        resetCamera()
      }
    })
    resize.observe(node)
    resetCamera()

    scene.add(new THREE.HemisphereLight(0xdceaff, 0x43372b, 2.0))
    const sun = new THREE.DirectionalLight(0xffe1b5, 3)
    sun.position.set(-4, 10, 6)
    sun.castShadow = true
    const shadowBounds = closeUp ? 2.5 : 11
    Object.assign(sun.shadow.camera, { left: -shadowBounds, right: shadowBounds, top: shadowBounds, bottom: -shadowBounds, near: 0.2, far: 30 })
    sun.shadow.mapSize.set(2048, 2048)
    sun.shadow.normalBias = 0.025
    scene.add(sun)

    const stage = new THREE.Group()
    const blocks = new THREE.Group()
    const trainingLine = new THREE.Group()
    scene.add(stage, blocks, trainingLine)
    let gridMaterial: ReturnType<typeof markFloor> | undefined
    if (closeUp) {
      const stand = new THREE.Mesh(new THREE.CylinderGeometry(1.09, 1.13, 0.09, 64), materials.under)
      stand.position.set(-0.08, 0.075, 0)
      const deck = new THREE.Mesh(new THREE.CylinderGeometry(1.035, 1.09, 0.028, 64), materials.floor)
      deck.position.set(-0.08, 0.134, 0)
      deck.receiveShadow = true
      stage.add(stand, deck)
      const rim = new THREE.DirectionalLight(0xb6d7ff, 2.35)
      rim.position.set(4.5, 3.5, -5.5)
      scene.add(rim)
    } else {
      part(stage, materials.under, 14.32, 0.27, 10.32, 0, -0.19, 0)
      part(stage, materials.floor, 14.04, 0.06, 10.04, 0, -0.031, 0)
      gridMaterial = markFloor(stage)
      for (let i = 1; i < world.training.line.length; i++) {
        const [x1, y1] = world.training.line[i - 1]
        const [x2, y2] = world.training.line[i]
        part(trainingLine, materials.black, Math.hypot(x2 - x1, y2 - y1) + 0.06, 0.008, 0.14,
          (x1 + x2) / 2, 0.014, -(y1 + y2) / 2).rotation.y = Math.atan2(y2 - y1, x2 - x1)
      }
      world.walls.forEach((box) => addBlock(stage, box))
    }
    const fixtures = new Map<string, { key: string; model: ReturnType<typeof makeFixture> }>()
    let previousPuppy: PuppyState | undefined
    const robot = makeRobot()
    const body = new THREE.Group()
    if (!closeUp) {
      body.position.set(world.start.x, 0, -world.start.y)
      body.rotation.y = world.start.yaw
    }
    body.add(robot.group)
    scene.add(body)

    const crossfireCount = 44
    const crossfire = new THREE.Group()
    crossfire.name = 'ambient-crossfire'
    crossfire.visible = false
    scene.add(camera)
    camera.add(crossfire)
    const streakGeometry = new THREE.PlaneGeometry(1, 1)
    const coreMaterial = new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.94,
      blending: THREE.AdditiveBlending, depthWrite: false, toneMapped: false })
    const glowMaterial = new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: 0.20,
      blending: THREE.AdditiveBlending, depthWrite: false, toneMapped: false })
    const coreStreaks = new THREE.InstancedMesh(streakGeometry, coreMaterial, crossfireCount)
    const glowStreaks = new THREE.InstancedMesh(streakGeometry, glowMaterial, crossfireCount)
    coreStreaks.instanceMatrix.setUsage(THREE.DynamicDrawUsage)
    glowStreaks.instanceMatrix.setUsage(THREE.DynamicDrawUsage)
    coreStreaks.frustumCulled = false
    glowStreaks.frustumCulled = false
    coreStreaks.renderOrder = 6
    glowStreaks.renderOrder = 5
    crossfire.add(glowStreaks, coreStreaks)
    const rounds = Array.from({ length: crossfireCount }, (_, index) => {
      const direction = index % 2 ? -1 : 1
      const team = index % 4 === 0 ? 0xff9c58 : index % 4 === 1 ? 0x55dfff : 0xb7eaff
      const color = new THREE.Color(team)
      coreStreaks.setColorAt(index, color)
      glowStreaks.setColorAt(index, color)
      return { direction, offset: (index * 0.61803398875) % 1,
        lane: ((index * 37) % 43) / 42, height: ((index * 19) % 31) / 30,
        speed: 0.17 + (index % 7) * 0.037, length: 0.075 + (index % 5) * 0.018,
        angle: direction * (0.08 + (index % 4) * 0.045), burst: index >= 36,
        burstAngle: ((index - 36) % 4) * Math.PI / 2, burstOffset: ((index - 36) % 4) * 0.23 }
    })
    coreStreaks.instanceColor!.needsUpdate = true
    glowStreaks.instanceColor!.needsUpdate = true

    const starData = new Float32Array(144 * 3)
    const starColors = new Float32Array(144 * 3)
    for (let index = 0; index < 144; index++) {
      const seed = index + 1
      starData.set([((seed * 73) % 199) / 99.5 - 1, ((seed * 137) % 197) / 98.5 - 1, 0], index * 3)
      const shade = index % 7 === 0 ? 1 : 0.42 + (index % 4) * 0.1
      starColors.set([shade * 0.62, shade * 0.82, shade], index * 3)
    }
    const starGeometry = new THREE.BufferGeometry()
    starGeometry.setAttribute('position', new THREE.Float32BufferAttribute(starData, 3))
    starGeometry.setAttribute('color', new THREE.Float32BufferAttribute(starColors, 3))
    const starMaterial = new THREE.PointsMaterial({ size: 1.8, sizeAttenuation: false, vertexColors: true,
      transparent: true, opacity: 0.55, depthWrite: false, toneMapped: false })
    const stars = new THREE.Points(starGeometry, starMaterial)
    stars.renderOrder = 2
    crossfire.add(stars)

    const burstGeometry = new THREE.CircleGeometry(1, 20)
    const burstMaterial = new THREE.MeshBasicMaterial({ color: 0xffbd77, transparent: true, opacity: 0.66,
      blending: THREE.AdditiveBlending, depthWrite: false, toneMapped: false })
    const ringGeometry = new THREE.RingGeometry(0.82, 1, 32)
    const ringMaterial = new THREE.MeshBasicMaterial({ color: 0x61dfff, transparent: true, opacity: 0.78,
      blending: THREE.AdditiveBlending, depthWrite: false, side: THREE.DoubleSide, toneMapped: false })
    const burstCount = 4
    const flashes = new THREE.InstancedMesh(burstGeometry, burstMaterial, burstCount)
    const shockwaves = new THREE.InstancedMesh(ringGeometry, ringMaterial, burstCount)
    flashes.frustumCulled = false
    shockwaves.frustumCulled = false
    flashes.renderOrder = 4
    shockwaves.renderOrder = 3
    crossfire.add(shockwaves, flashes)
    const flareCenters = Array.from({ length: burstCount }, (_, index) => ({
      x: (index % 2 ? 0.45 : -0.45), y: index < 2 ? 0.28 : -0.32, offset: index * 0.81,
    }))
    const burstColors = flareCenters.map((_, index) => new THREE.Color(index % 2 ? 0x65dfff : 0xff9a56))
    flareCenters.forEach((_, index) => {
      flashes.setColorAt(index, burstColors[index])
      shockwaves.setColorAt(index, burstColors[index])
    })
    const dummy = new THREE.Object3D()
    const reusableColor = new THREE.Color()
    let crossfireTime = 0

    let selectedModel: RobotModelId = 'puppypi'
    let selectedFile: File | undefined
    let request: AbortController | undefined
    let imported: Awaited<ReturnType<typeof loadRobotModel>> | undefined
    let mech: ReturnType<typeof createMech> | undefined

    function selectModel(id: RobotModelId, form: MechForm, localFile?: File) {
      selectedModel = id
      selectedFile = localFile
      request?.abort()
      request = undefined
      imported?.dispose()
      imported = undefined
      mech?.dispose()
      mech = undefined
      robot.group.visible = true
      setModelStatus(undefined)
      if (id === 'puppypi' || id === 'custom' && !localFile) return
      if (id === 'variable' || id === 'heavy') {
        mech = createMech(id, form)
        robot.group.visible = false
        body.add(mech.model)
        return
      }
      request = new AbortController()
      const { signal } = request
      setModelStatus({ id, state: 'loading' })
      const load = id === 'custom' ? loadLocalRobot(localFile!, signal) : loadRobotModel(id, signal)
      const isCurrent = () => !signal.aborted && live.current.model === id &&
        (id !== 'custom' || live.current.localFile === localFile)
      load.then((asset) => {
        if (!isCurrent()) {
          asset.dispose()
          return
        }
        imported = asset
        robot.group.visible = false
        body.add(asset.model)
        setModelStatus({ id, state: 'loaded' })
      }).catch((reason) => {
        if (isCurrent()) {
          setModelStatus({ id, state: 'error', message: reason instanceof Error ? reason.message : String(reason) })
        }
      })
    }

    const data = new Float32Array(world.lidar.count * 6)
    const rays = new THREE.BufferGeometry()
    const rayAttribute = new THREE.BufferAttribute(data, 3)
    rayAttribute.setUsage(THREE.DynamicDrawUsage)
    rays.setAttribute('position', rayAttribute)
    const rayMaterial = new THREE.LineBasicMaterial({ color: 0x74f3d0, transparent: true, opacity: 0.27, depthWrite: false })
    const laser = new THREE.LineSegments(rays, rayMaterial)
    laser.frustumCulled = false
    scene.add(laser)
    const heading = new THREE.ArrowHelper(up, new THREE.Vector3(), 0.72, 0xffb85d, 0.18, 0.105)
    heading.visible = !closeUp
    scene.add(heading)
    const clock = new THREE.Clock()
    let phase = 0
    let layout: SimState['layout'] | undefined
    let run: number | undefined
    let reset = live.current.cameraReset
    let focus = 0
    let previousState: SimState | undefined
    let previousScan: Scan | undefined
    let wasPreview = false
    const reducedMotion = window.matchMedia('(prefers-reduced-motion: reduce)')

    renderer.setAnimationLoop(() => {
      const { state, scan, showScan, showCrossfire, cameraReset, focusModel, model, mechForm, localFile, localYaw, puppy, mechEffects } = live.current
      if (model !== selectedModel || model === 'custom' && selectedFile !== localFile) selectModel(model, mechForm, localFile)
      const currentLayout = state?.layout ?? 'warehouse'
      if (!closeUp && layout !== currentLayout) {
        releaseGeometry(blocks)
        blocks.clear()
        world.layouts[currentLayout].forEach((box) => addBlock(blocks, box))
        trainingLine.visible = currentLayout === 'training'
        layout = currentLayout
      }
      if (puppy !== previousPuppy) {
        const seen = new Set<string>()
        for (const item of puppy?.objects ?? []) {
          seen.add(item.id)
          const key = `${item.kind}:${item.color}:${item.size}`
          let fixture = fixtures.get(item.id)
          if (fixture?.key !== key) {
            fixture?.model.dispose()
            fixture = { key, model: makeFixture(item) }
            fixtures.set(item.id, fixture)
            scene.add(fixture.model.group)
          }
          fixture.model.group.position.set(item.x, item.z, -item.y)
        }
        for (const [id, entry] of fixtures) {
          if (!seen.has(id)) {
            entry.model.dispose()
            fixtures.delete(id)
          }
        }
        if (puppy) {
          const [r, g, b] = puppy.led
          robot.led.color.setRGB(r / 255, g / 255, b / 255, THREE.SRGBColorSpace)
          robot.led.emissive.copy(robot.led.color)
          robot.arm.visible = puppy.arm_visible
          robot.arm.rotation.y = puppy.arm[0]
          robot.shoulder.rotation.z = puppy.arm[1]
          robot.elbow.rotation.z = puppy.arm[2]
          robot.jaws.forEach((jaw, i) => { jaw.position.z = (i ? 1 : -1) * (0.06 - 0.039 * puppy.arm[3]) })
        }
        previousPuppy = puppy
      }
      if (reset !== cameraReset) {
        reset = cameraReset
        focus = focusModel
        resetCamera()
      }
      const truth = closeUp ? benchPose : state?.truth ?? world.start
      const dt = Math.min(clock.getDelta(), 0.05)
      crossfire.visible = model === 'variable' && Boolean(showCrossfire)
      if (crossfire.visible) {
        crossfireTime += dt
        const distance = camera.position.distanceTo(orbit.target) + 4.5
        const height = 2 * distance * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2)) / camera.zoom
        const width = height * camera.aspect
        crossfire.position.set(0, 0, -distance)
        rounds.forEach((round, index) => {
          const progress = (crossfireTime * round.speed + round.offset) % 1
          let x: number
          let y: number
          let length: number
          let angle = round.angle
          let thickness = distance * 0.0055
          if (round.burst) {
            const center = flareCenters[Math.floor((index - 36) / 4)]
            const age = (progress + round.burstOffset) % 1
            const active = age < 0.24
            const radius = distance * age * 0.28
            angle = round.burstAngle
            x = center.x * width + Math.cos(angle) * radius
            y = center.y * height + Math.sin(angle) * radius
            length = active ? distance * 0.065 * (1 - age / 0.24) : 0
            thickness *= active ? 1 : 0
          } else {
            x = -round.direction * width * 0.60 + round.direction * progress * width * 1.2
            y = (round.height - 0.5) * height * 1.12
            length = round.length * distance
          }
          dummy.position.set(x, y, 0.02)
          dummy.rotation.set(0, 0, angle)
          dummy.scale.set(length, round.burst ? thickness * 1.9 : thickness, 1)
          dummy.updateMatrix()
          coreStreaks.setMatrixAt(index, dummy.matrix)
          dummy.scale.y = round.burst ? thickness * 6 : thickness * 4
          dummy.updateMatrix()
          glowStreaks.setMatrixAt(index, dummy.matrix)
        })
        coreStreaks.instanceMatrix.needsUpdate = true
        glowStreaks.instanceMatrix.needsUpdate = true
        stars.scale.set(width / 2, height / 2, 1)
        stars.position.set(0, 0, 0.1)
        flareCenters.forEach((center, index) => {
          const age = (crossfireTime * 0.31 + center.offset * 0.14) % 1
          const pulse = Math.max(0, 1 - age / 0.20)
          const x = center.x * width
          const y = center.y * height
          dummy.position.set(x, y, 0.035)
          dummy.rotation.set(0, 0, 0)
          dummy.scale.setScalar(distance * (0.005 + age * 0.055))
          dummy.updateMatrix()
          shockwaves.setMatrixAt(index, dummy.matrix)
          shockwaves.setColorAt(index, reusableColor.copy(burstColors[index]).multiplyScalar(pulse))
          dummy.scale.setScalar(distance * 0.012 * pulse)
          dummy.updateMatrix()
          flashes.setMatrixAt(index, dummy.matrix)
          flashes.setColorAt(index, reusableColor.copy(burstColors[index]).multiplyScalar(pulse))
        })
        shockwaves.instanceMatrix.needsUpdate = true
        shockwaves.instanceColor!.needsUpdate = true
        flashes.instanceMatrix.needsUpdate = true
        flashes.instanceColor!.needsUpdate = true
      }
      if (closeUp) {
        const height = { FIGHTER: 0.36, GERWALK: 0.62, BATTROID: 0.82 }[mechForm]
        const next = THREE.MathUtils.damp(framingHeight, height, 6, dt)
        orbit.target.y += next - framingHeight
        camera.position.y += next - framingHeight
        framingHeight = next
        const clip = mechEffects?.display
        const salvo = (clip?.clip === 'super_salvo' || clip?.clip === 'armored_salvo') && clip.progress < 1
        const zoom = salvo ? Math.min(0.84, 0.51 * Math.max(1, camera.aspect)) : 1
        if (camera.zoom !== zoom) {
          camera.zoom = reducedMotion.matches || Math.abs(camera.zoom - zoom) < 0.001
            ? zoom : THREE.MathUtils.damp(camera.zoom, zoom, 9, dt)
          camera.updateProjectionMatrix()
        }
      }
      const blend = run !== state?.run ? 1 : 1 - Math.exp(-19 * dt)
      run = state?.run
      body.position.x = THREE.MathUtils.lerp(body.position.x, truth.x, blend)
      body.position.z = THREE.MathUtils.lerp(body.position.z, -truth.y, blend)
      body.position.y = puppy?.base_z ?? 0
      const diff = truth.yaw - body.rotation.y
      body.rotation.y += blend * Math.atan2(Math.sin(diff), Math.cos(diff))
      if (focus !== focusModel) {
        focus = focusModel
        orbit.target.set(body.position.x, 0.38, body.position.z)
        camera.position.set(body.position.x + 2.35, 1.85, body.position.z + 2.7)
      }
      const speed = state ? Math.hypot(state.velocity.x, state.velocity.y) + 0.16 * Math.abs(state.velocity.yaw) : 0
      phase += speed * dt * 17
      if (mech) {
        const preview = Boolean(live.current.mechPreview)
        mech.update(dt, speed, mechForm, mechEffects ?? puppy?.mech, reducedMotion.matches || (wasPreview && !preview))
        wasPreview = preview
      } else if (imported) {
        if (model === 'custom') imported.model.rotation.y = localYaw
        imported.update(dt, speed)
      } else {
        const posture = puppy?.pose
        const height = posture ? (-posture.height - 10) * 0.018 : 0
        robot.chassis.position.y = height
        robot.chassis.position.x = (posture?.x_shift ?? 0) * 0.012
        robot.chassis.rotation.set(posture?.roll ?? 0, posture?.yaw ?? 0, posture?.pitch ?? 0)
        robot.legs.forEach((leg, i) => {
          const index = [4, 6, 0, 2][i]
          leg.position.y = 0.43 + height
          leg.scale.y = leg.position.y / 0.43
          leg.position.x = (i < 2 ? -1 : 1) * (0.36 + (posture?.stance_x ?? 0) * 0.011)
          leg.position.z = (i % 2 ? 1 : -1) * (0.29 + (posture?.stance_y ?? 0) * 0.011)
          leg.rotation.z = puppy?.joints[index] ?? Math.min(speed, 0.95) * Math.sin(phase + (i === 1 || i === 2 ? Math.PI : 0)) * 0.41
          robot.knees[i].rotation.z = -(puppy?.joints[index + 1] ?? 0)
        })
      }
      heading.position.set(body.position.x + Math.cos(body.rotation.y) * 0.55, 0.022, body.position.z - Math.sin(body.rotation.y) * 0.55)
      heading.setDirection(new THREE.Vector3(Math.cos(body.rotation.y), 0, -Math.sin(body.rotation.y)))
      laser.visible = Boolean(state && scan && showScan)
      if (state && scan && (state !== previousState || scan !== previousScan)) {
        let count = 0
        for (const [index, distance] of scan.ranges.entries()) {
          if (distance === null) continue
          const angle = truth.yaw + scan.angle_min + index * scan.angle_increment
          const offset = count * 6
          data.set([truth.x, world.lidar.height, -truth.y, truth.x + distance * Math.cos(angle), world.lidar.height, -truth.y - distance * Math.sin(angle)], offset)
          count++
        }
        rays.setDrawRange(0, count * 2)
        rayAttribute.needsUpdate = true
        previousState = state
        previousScan = scan
      }
      orbit.update()
      renderer.render(scene, camera)
    })

    return () => {
      request?.abort()
      imported?.dispose()
      mech?.dispose()
      fixtures.forEach((entry) => entry.model.dispose())
      robot.led.dispose()
      resize.disconnect()
      renderer.setAnimationLoop(null)
      orbit.dispose()
      releaseGeometry(scene)
      heading.dispose()
      gridMaterial?.dispose()
      rayMaterial.dispose()
      coreMaterial.dispose()
      glowMaterial.dispose()
      starMaterial.dispose()
      burstMaterial.dispose()
      ringMaterial.dispose()
      sun.dispose()
      renderer.dispose()
      renderer.domElement.remove()
    }
  }, [])

  const status = modelStatus?.id === props.model ? modelStatus : undefined
  return <div className="arena-render" ref={target}>
    {unavailable && <p role="status">当前浏览器无法启动 WebGL。地图和 ROS 连接仍可使用。</p>}
    {status?.state === 'loading' && <span className="model-status" role="status">正在加载模型…</span>}
    {status?.state === 'error' && <span className="model-status" role="status">{status.message}。当前显示 PuppyPi。</span>}
    {status?.state === 'loaded' && status.id !== 'custom' && <a className="model-status" href={remoteModels[status.id].source} target="_blank" rel="noreferrer">
      {remoteModels[status.id].credit}
    </a>}
  </div>
}
