import * as THREE from 'three'
import type { MechEffects, MechForm } from './protocol'

export type LocalMechId = 'variable' | 'heavy'
export type { MechForm } from './protocol'

export const mechForms = [
  { label: 'FIGHTER', value: 'FIGHTER' },
  { label: 'GERWALK', value: 'GERWALK' },
  { label: 'BATTROID', value: 'BATTROID' },
] satisfies { label: string; value: MechForm }[]

const halfTurn = Math.PI / 2
const lerp = THREE.MathUtils.lerp
type ProfilePoint = [number, number]
type Skin = Record<'armor' | 'trim' | 'frame' | 'mechanism' | 'glass' | 'light', THREE.MeshStandardMaterial>

function panelTexture(accent: number, grille = false) {
  const width = 64
  const height = 32
  const data = new Uint8Array(width * height * 4)
  const rgb = [(accent >> 16) & 255, (accent >> 8) & 255, accent & 255]
  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      if (x < 2 || x > 61 || y < 2 || y > 29) continue
      const seam = x === 3 || x === 60 || y === 3 || y === 28
      const stripe = x >= 48 && x < 56 && y >= 7 && y < 25
      const vent = grille && x >= 11 && x < 42 && y >= 8 && y < 24 && x % 6 < 3
      const shade = seam ? 78 : vent ? 43 : 120
      data.set(stripe ? [...rgb, 255] : [shade, shade + 8, shade + 10, 255], (y * width + x) * 4)
    }
  }
  const map = new THREE.DataTexture(data, width, height)
  map.colorSpace = THREE.SRGBColorSpace
  map.generateMipmaps = true
  map.minFilter = THREE.LinearMipmapLinearFilter
  map.magFilter = THREE.LinearFilter
  map.needsUpdate = true
  return new THREE.MeshStandardMaterial({ map, alphaTest: 0.5, roughness: 0.75 })
}

function attachmentMaterials() {
  const coat = (color: number, metalness = 0.24) => new THREE.MeshStandardMaterial({ color, metalness, roughness: 0.48 })
  return {
    ceramic: coat(0xdce2df),
    titanium: coat(0x80929b, 0.6),
    bronze: coat(0xd17436),
    cyan: coat(0x278f9b),
    violet: coat(0x6c62ab),
    yellow: coat(0xe2b756),
    superPanel: panelTexture(0xe39652, true),
    foldPanel: panelTexture(0xb59ae4),
    tornadoPanel: panelTexture(0x83dbe0, true),
    armoredPanel: panelTexture(0xe8be7c),
    speakerPanel: panelTexture(0xe8be7c, true),
    radarPanel: panelTexture(0x83dbe0),
    charge: new THREE.MeshStandardMaterial({ color: 0xd6b9ff, emissive: 0xb383ff, emissiveIntensity: 1.1 }),
    warning: new THREE.MeshStandardMaterial({ color: 0xff9b4f, emissive: 0xe75a27, emissiveIntensity: 1.25 }),
    beamCore: new THREE.MeshBasicMaterial({ color: 0xf2ffff, toneMapped: false }),
    beamHalo: new THREE.MeshBasicMaterial({ color: 0x50d9ff, transparent: true, opacity: 0.32, depthWrite: false, toneMapped: false }),
    vapor: new THREE.MeshBasicMaterial({ vertexColors: true, transparent: true, depthWrite: false, toneMapped: false }),
    plume: new THREE.MeshBasicMaterial({ transparent: true, opacity: 0.78, depthWrite: false, vertexColors: true, toneMapped: false }),
    core: new THREE.MeshBasicMaterial({ color: 0xfff3d9, transparent: true, depthWrite: false, vertexColors: true, toneMapped: false }),
  }
}

function skin(armor: number, trim: number, glass: number, light: number): Skin {
  return {
    armor: new THREE.MeshStandardMaterial({ color: armor, roughness: 0.54, metalness: 0.27 }),
    trim: new THREE.MeshStandardMaterial({ color: trim, roughness: 0.62, metalness: 0.31 }),
    frame: new THREE.MeshStandardMaterial({ color: 0x242b34, roughness: 0.6, metalness: 0.34 }),
    mechanism: new THREE.MeshStandardMaterial({ color: 0x858b92, roughness: 0.47, metalness: 0.52 }),
    glass: new THREE.MeshStandardMaterial({ color: glass, roughness: 0.25, metalness: 0.22 }),
    light: new THREE.MeshStandardMaterial({ color: light, emissive: light, emissiveIntensity: 0.63, roughness: 0.4 }),
  }
}

function mount(parent: THREE.Group, x = 0, y = 0, z = 0) {
  const group = new THREE.Group()
  group.position.set(x, y, z)
  parent.add(group)
  return group
}

function surface(parent: THREE.Group, geometry: THREE.BufferGeometry, material: THREE.Material, x: number, y: number, z: number) {
  const mesh = new THREE.Mesh(geometry, material)
  mesh.position.set(x, y, z)
  mesh.castShadow = true
  mesh.receiveShadow = true
  parent.add(mesh)
  return mesh
}

function block(parent: THREE.Group, material: THREE.Material, w: number, h: number, d: number, x: number, y: number, z: number) {
  return surface(parent, new THREE.BoxGeometry(w, h, d), material, x, y, z)
}

function panelDecal(parent: THREE.Group, material: THREE.Material, width: number, depth: number, x: number, y: number, z: number) {
  const decal = surface(parent, new THREE.PlaneGeometry(width, depth), material, x, y, z)
  decal.rotation.x = -halfTurn
  decal.castShadow = false
}
function shell(parent: THREE.Group, material: THREE.Material, outline: ProfilePoint[], depth: number, x: number, y: number, z: number) {
  const shape = new THREE.Shape()
  outline.forEach(([u, v], index) => index ? shape.lineTo(u, -v) : shape.moveTo(u, -v))
  shape.closePath()
  const bevel = Math.min(depth / 6, 0.014)
  const geometry = new THREE.ExtrudeGeometry(shape, {
    depth, steps: 1, bevelEnabled: true, bevelSize: bevel, bevelThickness: bevel, bevelSegments: 1,
  })
  geometry.rotateX(-halfTurn)
  return surface(parent, geometry, material, x, y, z)
}

function ellipse(parent: THREE.Group, material: THREE.Material, radius: number, length: number, x: number, y: number, z: number, radiusEnd = radius) {
  const geometry = new THREE.CylinderGeometry(radius, radiusEnd, length, 8)
  geometry.rotateZ(halfTurn)
  return surface(parent, geometry, material, x, y, z)
}

function head(parent: THREE.Group, color: Skin, size = 1) {
  const unit = mount(parent)
  unit.scale.setScalar(size)
  shell(unit, color.armor, [[-0.08, -0.063], [0.054, -0.075], [0.084, -0.045], [0.081, 0.045], [0.044, 0.073], [-0.09, 0.063]], 0.12, 0, 0, 0)
  block(unit, color.frame, 0.024, 0.053, 0.117, 0.082, 0.053, 0)
  block(unit, color.light, 0.01, 0.016, 0.087, 0.096, 0.057, 0)
  block(unit, color.trim, 0.051, 0.018, 0.098, 0.043, 0.005, 0)
  return unit
}

function arm(parent: THREE.Group, color: Skin, size: number) {
  const group = mount(parent)
  group.scale.setScalar(size)
  ellipse(group, color.mechanism, 0.057, 0.116, 0, 0, 0).rotation.y = halfTurn
  shell(group, color.armor, [[-0.072, -0.044], [0.026, -0.060], [0.073, -0.041], [0.074, 0.049], [-0.048, 0.057]], 0.14, 0, -0.117, 0)
  block(group, color.mechanism, 0.064, 0.06, 0.072, 0.012, -0.16, 0)
  shell(group, color.armor, [[-0.06, -0.047], [0.066, -0.038], [0.076, 0.04], [-0.064, 0.053]], 0.093, 0.016, -0.263, 0)
  block(group, color.frame, 0.09, 0.059, 0.103, 0.015, -0.301, 0)
  block(group, color.trim, 0.018, 0.066, 0.059, 0.102, -0.208, 0)
  return group
}

function exhaust(parent: THREE.Group, color: Skin, x: number, y: number, z: number, radius: number) {
  ellipse(parent, color.mechanism, radius, 0.075, x, y, z, radius * 0.86)
  ellipse(parent, color.frame, radius * 0.72, 0.01, x - 0.039, y, z)
  ellipse(parent, color.light, radius * 0.49, 0.006, x - 0.046, y, z)
}

// Each pack travels in fuselage-local space, so an interrupted swap can reverse
// from its current position even while the airframe is changing form.
function dockingTrack(group: THREE.Group, dx: number, dy: number, dz = 0) {
  const seated = group.position.clone()
  let progress = 0
  return {
    group,
    update(installed: boolean, dt: number, snap: boolean) {
      const target = Number(installed)
      progress = snap ? target : THREE.MathUtils.clamp(target, progress - dt / 0.72, progress + dt / 0.72)
      const travel = 1 - THREE.MathUtils.smootherstep(progress, 0, 1)
      group.visible = progress > 0
      group.position.set(seated.x + dx * travel, seated.y + dy * travel, seated.z + dz * travel)
      group.scale.setScalar(THREE.MathUtils.smoothstep(progress, 0, 0.45))
    },
  }
}

function plumeLayer(parent: THREE.Group, material: THREE.MeshBasicMaterial, radius: number, length: number) {
  const profile = [[1, 0], [0.87, 0.24], [0.5, 0.62], [0, 1]]
  const geometry = new THREE.LatheGeometry(profile.map(([r, t]) => new THREE.Vector2(r * radius, t * length)), 20)
  const colors: number[] = []
  const vertices = geometry.getAttribute('position')
  for (let i = 0; i < vertices.count; i++) {
    colors.push(1, 1, 1, 1 - vertices.getY(i) / length)
  }
  geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 4))
  geometry.rotateZ(halfTurn)
  const mesh = new THREE.Mesh(geometry, material)
  parent.add(mesh)
  return mesh
}

function buildVariable(model: THREE.Group, color: Skin, pack: ReturnType<typeof attachmentMaterials>) {
  const fuselage = mount(model)
  const back = mount(model)
  back.name = 'dorsal-pack-carrier'
  const saddle = mount(back, -0.11, 0.105)
  block(saddle, color.frame, 0.31, 0.049, 0.15, 0, 0, 0)
  const braces = [-1, 1].map(side => {
    const brace = block(model, color.frame, 1, 0.055, 0.045, 0, 0, 0)
    return { brace, chest: mount(fuselage, -0.15, 0.09, side * 0.074),
      carrier: mount(saddle, 0.09, -0.016, side * 0.065) }
  })
  const carrierEnd = new THREE.Vector3()
  const chestEnd = new THREE.Vector3()
  shell(fuselage, color.frame, [[-0.39, -0.16], [0.26, -0.14], [0.57, -0.051], [0.57, 0.051], [0.26, 0.14], [-0.39, 0.16]], 0.09, 0, -0.059, 0)
  shell(fuselage, color.armor, [[-0.31, -0.135], [0.075, -0.166], [0.37, -0.09], [0.63, 0], [0.37, 0.09], [0.075, 0.166], [-0.31, 0.135]], 0.093, 0, 0.018, 0)
  shell(fuselage, color.glass, [[-0.095, -0.08], [0.125, -0.073], [0.3, 0], [0.125, 0.073], [-0.095, 0.08]], 0.052, 0, 0.115, 0)
  shell(fuselage, color.trim, [[0.35, -0.061], [0.59, -0.006], [0.64, 0], [0.59, 0.006], [0.35, 0.061]], 0.019, 0, 0.106, 0)
  const deck = head(model, color, 0.91)
  const bay = mount(fuselage, -0.24, 0.134)
  block(bay, color.frame, 0.26, 0.024, 0.20, 0, -0.006, 0)
  block(bay, color.mechanism, 0.088, 0.04, 0.080, -0.04, 0.009, 0)
  block(bay, color.light, 0.052, 0.022, 0.045, 0.065, 0.017, 0)
  const doors = [-1, 1].map((side) => {
    const hinge = mount(bay, 0, 0.033, side * 0.10)
    hinge.name = side < 0 ? 'accessory-bay-left' : 'accessory-bay-right'
    block(hinge, color.armor, 0.26, 0.032, 0.096, 0, 0.012, -side * 0.05)
    block(hinge, color.trim, 0.22, 0.008, 0.016, 0, 0.031, -side * 0.067)
    return { hinge, side }
  })
  // A chin-side bracket stays outside the canopy's centerline throughout conversion.
  const bracket = mount(fuselage, 0.19, -0.048, 0.176)
  block(bracket, pack.titanium, 0.105, 0.055, 0.13, 0, 0, -0.018)
  const projector = mount(bracket, 0.026, -0.018, 0.049)
  projector.name = 'side-beam-projector'
  block(projector, pack.titanium, 0.15, 0.055, 0.096, 0, 0, 0)
  for (const side of [-1, 1]) {
    block(projector, color.frame, 0.19, 0.047, 0.024, 0.032, 0, side * 0.055)
  }
  const lens = ellipse(projector, color.glass, 0.035, 0.025, 0.09, 0, 0)
  const charge = surface(projector, new THREE.SphereGeometry(0.065, 12, 8), pack.beamHalo, 0.114, 0, 0)
  charge.name = 'side-beam-charge'
  const pulse = mount(projector, 0.114)
  pulse.name = 'accessory-light-pulse'
  ellipse(pulse, pack.beamCore, 0.032, 0.92, 0.46, 0, 0, 0.019).castShadow = false
  ellipse(pulse, pack.beamHalo, 0.066, 0.95, 0.475, 0, 0, 0.031).castShadow = false
  charge.castShadow = false

  function gunDisplay(parent: THREE.Group, name: string, stagger: number) {
    block(parent, pack.titanium, 0.31, 0.085, 0.097, 0, 0, 0)
    ellipse(parent, color.frame, 0.043, 0.32, 0.22, 0, 0)
    ellipse(parent, pack.bronze, 0.045, 0.055, 0.35, 0, 0)
    const tracers = Array.from({ length: 6 }, (_, index) => {
      const tracer = ellipse(parent, pack.warning, 0.013, 0.105, 0, 0, 0, 0.008)
      tracer.name = `display-${name}-tracer-${index}`
      tracer.castShadow = false
      return tracer
    })
    return (progress: number) => tracers.forEach((tracer, i) => {
      const frame = (progress - stagger - 0.123 * i) / 0.28
      tracer.visible = frame >= 0 && frame < 1
      if (tracer.visible) tracer.position.x = 0.42 + frame * 0.72
    })
  }
  const gunCradle = mount(model)
  gunCradle.name = 'gunpod-cradle'
  const guns = [gunDisplay(gunCradle, 'gunpod', 0)]

  const forward = new THREE.Vector3(1, 0, 0)
  function displayMiniature(parent: THREE.Group, name: string, origin: THREE.Vector3, spread: number, rise: number, size: number) {
    const item = mount(parent)
    item.name = name
    ellipse(item, pack.ceramic, 0.021, 0.12, 0, 0, 0)
    ellipse(item, pack.bronze, 0.023, 0.048, 0.084, 0, 0, 0)
    const tail = ellipse(item, pack.warning, 0.004, 0.14, -0.125, 0, 0, 0.016)
    tail.castShadow = false

    // Bake one local animation curve per miniature. Both the mesh and its fading
    // trail sample the same curve, including when ROS pauses or seeks backwards.
    const curve = new THREE.CubicBezierCurve3(origin,
      origin.clone().add(new THREE.Vector3(0.06, rise, spread * 0.35)),
      origin.clone().add(new THREE.Vector3(0.42, rise * 1.35, spread * 1.6)),
      origin.clone().add(new THREE.Vector3(0.97, rise * 0.72, spread)))
    const steps = 40
    const sides = 5
    const geometry = new THREE.TubeGeometry(curve, steps, 0.014 * size, sides, false)
    const colors = new THREE.Float32BufferAttribute(new Float32Array((steps + 1) * (sides + 1) * 4), 4)
    geometry.setAttribute('color', colors)
    const trail = new THREE.Mesh(geometry, pack.vapor)
    trail.name = name + '-trail'
    parent.add(trail)
    const tangent = new THREE.Vector3()
    let previousFrame = NaN
    return (frame: number, opening: number) => {
      item.visible = opening > 0 && frame < 1
      trail.visible = frame > 0 && frame < 1.33 && opening > 0
      if ((!item.visible && !trail.visible) || previousFrame === frame) return
      previousFrame = frame
      const u = THREE.MathUtils.clamp(frame, 0, 1)
      curve.getPointAt(u, item.position)
      if (frame > 0) item.quaternion.setFromUnitVectors(forward, curve.getTangentAt(u, tangent))
      else item.quaternion.identity()
      item.scale.setScalar(size * (1 - THREE.MathUtils.smoothstep(u, 0.9, 1)))
      tail.visible = frame > 0
      if (!trail.visible) return
      const first = Math.floor(Math.max(0, frame - 0.33) * steps)
      const last = Math.ceil(u * steps)
      geometry.setDrawRange(first * sides * 6, (last - first) * sides * 6)
      for (let j = first; j <= last; j++) {
        const age = THREE.MathUtils.clamp((frame - j / steps) / 0.33, 0, 1)
        for (let k = 0; k <= sides; k++) {
          colors.setXYZW(j * (sides + 1) + k, 1, 0.65 + 0.25 * age, 0.38 + 0.55 * age, 0.72 * (1 - age))
        }
      }
      colors.needsUpdate = true
    }
  }

  const superPack = mount(back)
  superPack.name = 'super-pack'
  const shoulder = new THREE.Vector3()
  const pods = [-1, 1].map(side => {
    const name = side < 0 ? 'left' : 'right'
    const pod = mount(superPack)
    pod.name = `super-${name}-pod`
    block(pod, pack.titanium, 0.15, 0.056, 0.077, 0.069, -0.041, 0)
    const casing = shell(pod, pack.ceramic,
      [[-0.17, -0.078], [0.135, -0.078], [0.19, -0.052], [0.19, 0.052], [0.135, 0.078], [-0.17, 0.078]],
      0.091, 0, -0.047, 0)
    casing.name = `super-${name}-casing`
    const lid = mount(pod, 0.032, 0.053, side * 0.069)
    lid.name = `display-${name}-hatch`
    block(lid, pack.ceramic, 0.195, 0.014, 0.142, 0, 0, -side * 0.069)
    panelDecal(lid, pack.superPanel, 0.164, 0.109, 0, 0.008, -side * 0.069)
    // Eight miniature rounds fit in each compact shoulder pod (16 total).
    const miniatures = Array.from({ length: 8 }, (_, index) =>
      displayMiniature(pod, `display-missile-${name}-${index}`,
        new THREE.Vector3(-0.055 + (index % 4) * 0.029, 0.052,
          side * (0.014 + Math.floor(index / 4) * 0.035)),
        side * (0.20 + index * 0.045), 0.28 + (index % 4) * 0.045, 0.56))
    ellipse(pod, pack.titanium, 0.064, 0.056, -0.188, 0.003, 0, 0.07)
    ellipse(pod, color.frame, 0.052, 0.012, -0.216, 0.003, 0)
    const jet = mount(pod, -0.222, 0.003)
    jet.name = `super-${name}-exhaust`
    plumeLayer(jet, pack.plume, 0.048, 1).renderOrder = 2
    plumeLayer(jet, pack.core, 0.031, 0.68).renderOrder = 1
    const marker = block(pod, color.frame, 0.032, 0.007, 0.027, -0.123, 0.055, side * 0.033)
    return { pod, jet, marker, lid, miniatures, side }
  })

  const fold = mount(back, -0.27, 0.148)
  fold.name = 'fold-booster'
  shell(fold, pack.violet, [[-0.22, -0.095], [0.13, -0.095], [0.18, -0.061], [0.18, 0.061],
    [0.13, 0.095], [-0.22, 0.095]], 0.077, 0, -0.033, 0)
  ellipse(fold, color.glass, 0.045, 0.018, -0.226, 0.01, 0)
  panelDecal(fold, pack.foldPanel, 0.27, 0.14, -0.009, 0.045, 0)
  const gauge = [-0.115, -0.055, 0.005, 0.065].map(x =>
    block(fold, pack.violet, 0.039, 0.009, 0.034, x, 0.049, 0))

  const tornado = mount(back)
  tornado.name = 'tornado-pack'
  const nacelles = [-1, 1].map((side) => {
    const seat = mount(tornado)
    const pivot = mount(seat, -0.08, -0.02, side * 0.263)
    pivot.name = side < 0 ? 'tornado-left-nacelle' : 'tornado-right-nacelle'
    block(seat, pack.titanium, 0.11, 0.031, 0.165, -0.08, -0.02, side * 0.204)
    block(pivot, pack.cyan, 0.23, 0.086, 0.162, 0, 0, 0)
    for (const offset of [-0.039, 0.039]) {
      ellipse(pivot, pack.titanium, 0.034, 0.035, -0.122, 0, offset)
      ellipse(pivot, color.frame, 0.025, 0.008, -0.141, 0, offset)
    }
    panelDecal(pivot, pack.tornadoPanel, 0.194, 0.114, 0, 0.044, 0)
    return { seat, pivot }
  })

  const armored = mount(back, 0.04, 0.05)
  armored.name = 'armored-pack'
  const panels = [-1, 1].map((side) => {
    const hinge = mount(armored, 0, 0.06, side * 0.285)
    hinge.name = side < 0 ? 'armored-left-panel' : 'armored-right-panel'
    block(armored, pack.titanium, 0.36, 0.066, 0.167, 0, 0.02, side * 0.215)
    block(hinge, pack.ceramic, 0.36, 0.019, 0.145, 0, 0, -side * 0.074)
    panelDecal(hinge, pack.armoredPanel, 0.30, 0.104, 0, 0.01, -side * 0.074)
    const light = block(hinge, color.frame, 0.026, 0.008, 0.02, 0.135, 0.016, -side * 0.04)
    return { hinge, light, side, name: side < 0 ? 'left' : 'right' } as const
  })

  // Separate show-model pods keep the maintenance hinges faithful to their ROS joint readings.
  const armorBays = [-1, 1].flatMap(side => [0, 1].map(row => {
    const rack = mount(armored, -0.14 + row * 0.18, 0.062, side * 0.346)
    block(rack, pack.titanium, 0.167, 0.05, 0.113, 0, -0.013, 0)
    block(rack, color.frame, 0.144, 0.008, 0.092, 0, 0.015, 0)
    const cover = mount(rack, 0, 0.022, side * 0.056)
    block(cover, pack.ceramic, 0.165, 0.012, 0.111, 0, 0, -side * 0.056)
    panelDecal(cover, pack.armoredPanel, 0.14, 0.083, 0, 0.007, -side * 0.056)
    // Four bays, sixteen rounds each: 64 rounds across the Armored Pack.
    const miniatures = Array.from({ length: 16 }, (_, i) =>
      displayMiniature(rack, `display-armored-${side < 0 ? 'left' : 'right'}-${row}-${i}`,
        new THREE.Vector3((i % 4 - 1.5) * 0.033, 0.022,
          side * ((Math.floor(i / 4) % 2 - 0.5) * 0.044)),
        side * (0.16 + i * 0.032), 0.20 + row * 0.12 + (i % 4) * 0.035, 0.36))
    return { side, row, cover, miniatures }
  }))

  const speakerPods = [-1, 1].map((side) => {
    const name = side < 0 ? 'left' : 'right'
    const pod = mount(fuselage, -0.155, 0.13, side * 0.685)
    pod.name = `fold-speaker-${name}`
    block(pod, pack.yellow, 0.173, 0.053, 0.119, 0, 0, 0)
    panelDecal(pod, pack.speakerPanel, 0.151, 0.098, 0, 0.027, 0)
    const grille = block(pod, color.mechanism, 0.038, 0.008, 0.035, -0.012, 0.032, 0)
    return { pod, grille, name } as const
  })

  const radar = mount(back, -0.2, 0.15)
  radar.name = 'rvf-radar'
  const mast = block(radar, pack.titanium, 0.046, 0.10, 0.061, 0, 0.07, 0)
  const turntable = mount(radar, 0, 0.04)
  turntable.name = 'rvf-radar-turntable'
  surface(turntable, new THREE.CylinderGeometry(0.119, 0.136, 0.035, 24), pack.ceramic, 0, 0, 0)
  panelDecal(turntable, pack.radarPanel, 0.15, 0.128, 0, 0.018, 0)
  const direction = block(turntable, color.trim, 0.044, 0.008, 0.018, 0.087, 0.018, 0)

  const sweep = surface(turntable, new THREE.CircleGeometry(0.37, 22, -0.22, 0.44), pack.beamHalo, 0, 0.028, 0)
  sweep.rotation.x = -halfTurn
  sweep.castShadow = false
  sweep.name = 'rvf-scan-sector'

  const limbs = [-1, 1].map((side) => {
    const wing = mount(model)
    const underwing = mount(wing, -0.11, -0.042, side * 0.30)
    underwing.scale.setScalar(0.74)
    guns.push(gunDisplay(underwing, side < 0 ? 'left-wing' : 'right-wing', side < 0 ? 0.04 : 0.085))
    shell(wing, color.armor, [[0.28, 0], [-0.12, side * 0.45], [-0.27, side * 0.48], [-0.23, side * 0.24], [-0.39, 0]], 0.036, 0, 0, 0)
    shell(wing, color.trim, [[-0.12, side * 0.41], [-0.27, side * 0.45], [-0.27, side * 0.48], [-0.12, side * 0.45]], 0.009, 0, 0.042, 0)
    block(wing, color.light, 0.056, 0.021, 0.012, -0.185, 0.032, side * 0.46)
    const fin = shell(wing, color.frame, [[-0.28, 0], [-0.23, side * 0.11], [-0.38, side * 0.14], [-0.45, 0]], 0.028, 0.02, 0.036, side * 0.12)
    fin.rotation.x = -side * 0.9

    const leg = mount(model)
    shell(leg, color.armor, [[0.12, -0.063], [-0.03, -0.091], [-0.4, -0.085], [-0.47, -0.06], [-0.47, 0.06], [-0.4, 0.085], [-0.03, 0.091], [0.12, 0.063]], 0.14, 0, -0.073, 0)
    block(leg, color.frame, 0.167, 0.062, 0.134, 0.035, 0.08, 0)
    block(leg, color.trim, 0.181, 0.026, 0.032, -0.24, 0.083, side * 0.055)
    exhaust(leg, color, -0.46, 0, 0, 0.072)
    const foot = mount(leg, -0.445)
    block(foot, color.frame, 0.147, 0.07, 0.121, 0.051, -0.016, 0)
    block(foot, color.mechanism, 0.073, 0.022, 0.102, 0.1, 0.029, 0)

    return { side, wing, leg, foot, forearm: arm(model, color, 0.88) }
  })

  speakerPods.forEach(({ pod }, i) => {
    limbs[i].wing.add(pod)
    pod.position.set(-0.173, 0.061, limbs[i].side * 0.354)
  })
  const bellySocket = new THREE.Vector3(0.17, -0.105, 0)
  const handSocket = new THREE.Vector3(0.09, -0.25, 0)
  const inverseBack = new THREE.Quaternion()
  const belly = new THREE.Vector3()
  const hand = new THREE.Vector3()
  const mainTracks = {
    super: dockingTrack(superPack, -0.24, 0.48),
    tornado: dockingTrack(tornado, 0.04, 0.54),
    armored: dockingTrack(armored, 0.16, 0.47),
  }
  const mainSlots = ['super', 'tornado', 'armored'] as const
  const foldTrack = dockingTrack(fold, -0.48, 0.28)
  const radarTrack = dockingTrack(radar, 0, 0.55)
  const speakerTracks = speakerPods.map(({ pod, name }) => dockingTrack(pod, 0, 0.22, name === 'left' ? -0.36 : 0.36))
  const lowFlame = new THREE.Color(0xff802c)
  const midFlame = new THREE.Color(0x32cfff)
  const highFlame = new THREE.Color(0x9d75ff)
  let receivedState = false
  return (speed: number, gait: number, flight: number, effects?: MechEffects, dt = 0, snap = false) => {
    const upright = 1 - flight
    const walker = 1 - Math.abs(flight * 2 - 1)
    const swinging = Math.min(speed, 0.95) * upright
    const grounded = upright - walker * 0.5
    fuselage.position.set(lerp(0, 0.025, flight), lerp(0.89, 0.31, flight) + walker * 0.075, 0)
    fuselage.rotation.z = lerp(-1.12, 0, Math.min(1, flight * 1.75))
    // The nose folds down to form the chest; the dorsal carrier folds the other way onto the back.
    back.position.set(lerp(-0.27, 0.025, flight), lerp(0.98, 0.31, flight) + walker * 0.10, 0)
    back.rotation.z = 0.53 * grounded
    inverseBack.copy(back.quaternion).invert()
    for (const { brace, chest, carrier } of braces) {
      chestEnd.copy(chest.position).applyQuaternion(fuselage.quaternion).add(fuselage.position)
      carrierEnd.copy(carrier.position).add(saddle.position).applyQuaternion(back.quaternion).add(back.position)
      brace.position.lerpVectors(chestEnd, carrierEnd, 0.5)
      carrierEnd.sub(chestEnd)
      brace.scale.x = carrierEnd.length()
      if (brace.scale.x > 0.001) brace.quaternion.setFromUnitVectors(forward, carrierEnd.normalize())
    }
    projector.rotation.z = -fuselage.rotation.z
    for (const { hinge, side } of doors) hinge.rotation.x = side * (effects?.bay_opening ?? 0) * 1.37
    const phase = effects?.light_active ? effects.light_progress ?? 0.55 : 0
    const glow = THREE.MathUtils.smoothstep(phase, 0, 0.3) * (1 - THREE.MathUtils.smoothstep(phase, 0.76, 1))
    const beam = THREE.MathUtils.smoothstep(phase, 0.28, 0.40) * (1 - THREE.MathUtils.smoothstep(phase, 0.72, 0.98))
    charge.visible = glow > 0
    charge.scale.setScalar(glow * 1.4)
    lens.material = glow > 0 ? pack.beamCore : color.glass
    pulse.visible = beam > 0
    pulse.scale.set(beam, Math.sqrt(beam), Math.sqrt(beam))
    const clip = effects?.display
    const burst = clip?.clip === 'gunpod_burst' || clip?.clip === 'pulse_burst' ? clip.progress : -1
    for (const updateGun of guns) updateGun(burst)
    const armorFrame = clip?.clip === 'armored_salvo' && effects?.armored?.mounted ? clip.progress : 0
    const lift = THREE.MathUtils.smoothstep(armorFrame, 0, 0.18) * (1 - THREE.MathUtils.smoothstep(armorFrame, 0.89, 1))
    for (const { side, row, cover, miniatures } of armorBays) {
      cover.rotation.x = side * lift * 1.45
      miniatures.forEach((pose, i) => {
        const frame = (armorFrame - 0.12 - row * 0.08 - i * 0.035 - (side > 0 ? 0.08 : 0)) / 0.25
        pose(frame, lift)
      })
    }
    const instant = snap || !receivedState || !effects
    receivedState = Boolean(effects)
    // On a shared mount, finish withdrawing the old pack before seating its replacement.
    for (const slot of mainSlots) {
      if (!effects?.[slot]?.mounted) mainTracks[slot].update(false, dt, instant)
    }
    for (const slot of mainSlots) {
      if (effects?.[slot]?.mounted && mainSlots.every(other => other === slot || !mainTracks[other].group.visible)) {
        mainTracks[slot].update(true, dt, instant)
      }
    }
    foldTrack.update(Boolean(effects?.fold?.mounted), dt, instant)
    radarTrack.update(Boolean(effects?.rvf?.mounted), dt, instant)
    speakerPods.forEach(({ name }, i) => speakerTracks[i].update(Boolean(effects?.speakers?.[name]?.mounted), dt, instant))
    const rpm = effects?.super?.rpm ?? 0
    const spool = THREE.MathUtils.clamp(rpm / 12_000, 0, 1)
    const power = THREE.MathUtils.clamp((effects?.super?.power ?? spool * 100) / 100, 0, 1)
    if (power <= 0.5) pack.plume.color.lerpColors(lowFlame, midFlame, power * 2)
    else pack.plume.color.lerpColors(midFlame, highFlame, power * 2 - 1)
    const salvo = clip?.clip === 'super_salvo' && effects?.super?.mounted ? clip.progress : 0
    const opening = THREE.MathUtils.smoothstep(salvo, 0, 0.21) * (1 - THREE.MathUtils.smoothstep(salvo, 0.96, 1.14))
    for (const { pod, jet, marker, lid, miniatures, side } of pods) {
      // Move with the shoulder line during conversion, retaining the docking offset.
      shoulder.set(lerp(-0.14, -0.29, flight), lerp(1.17, 0.46, flight), side * lerp(0.302, 0.23, flight))
      pod.position.copy(shoulder).sub(back.position).applyQuaternion(inverseBack)
      pod.rotation.z = lerp(-0.32, 0, flight) - back.rotation.z
      lid.rotation.x = side * opening * 1.4
      miniatures.forEach((pose, i) => {
        const frame = (salvo - 0.12 - i * 0.075 - (side > 0 ? 0.05 : 0)) / 0.36
        pose(frame, opening)
      })
      jet.visible = effects?.super?.mounted === true && effects.super.state === 'running' && power > 0 && rpm > 0
      jet.scale.set(0.04 + 0.35 * spool, 0.55 + 0.45 * spool, 0.55 + 0.45 * spool)
      marker.material = effects?.super?.state === 'overheated' ? pack.warning : rpm > 100 ? color.light : color.frame
    }
    const charged = Math.ceil((effects?.fold?.progress ?? 0) * gauge.length)
    gauge.forEach((light, index) => { light.material = index < charged ? pack.charge
      : index === 0 && effects?.fold?.phase === 'checking' ? color.trim : pack.violet })
    nacelles.forEach(({ pivot }, index) => {
      // Three.js local +Z points right, opposite to the ROS pitch axis.
      pivot.rotation.z = -(effects?.tornado?.position[index] ?? 0)
    })
    for (const { hinge, light, side, name } of panels) {
      const panel = effects?.armored?.[name]
      hinge.rotation.x = side * (panel?.opening ?? 0) * 1.45
      light.material = panel?.state === 'jammed' ? pack.warning : color.frame
    }
    for (const { grille, name } of speakerPods) {
      const reading = effects?.speakers?.[name]
      grille.scale.set(1 + (reading?.level ?? 0) * 0.8, 1 + (reading?.level ?? 0) * 4, 1 + (reading?.level ?? 0) * 0.6)
      grille.material = reading?.level ? color.light : color.mechanism
    }
    const extension = effects?.rvf?.extension ?? 0
    mast.scale.y = 0.3 + extension * 0.95
    mast.position.y = (0.032 + extension * 0.105) / 2
    turntable.position.y = 0.032 + extension * 0.105
    radar.rotation.z = -back.rotation.z
    turntable.rotation.y = effects?.rvf?.yaw ?? 0
    sweep.visible = effects?.rvf?.state === 'scanning'
    direction.material = effects?.rvf?.state === 'scanning' ? color.light : color.trim
    deck.position.set(lerp(0.067, -0.11, flight), lerp(1.16, 0.3, flight) - walker * 0.28, 0)
    deck.scale.setScalar(0.91 * Math.max(0.001, 1 - flight * 1.9))
    for (const { side, wing, leg, foot, forearm } of limbs) {
      const stride = Math.sin(gait + (side === 1 ? 0 : Math.PI)) * swinging
      wing.position.set(lerp(-0.24, -0.015, flight), lerp(0.9, 0.39, flight), side * lerp(0.225, 0.167, flight))
      wing.rotation.x = -side * 0.95 * grounded
      wing.rotation.y = side * 0.46 * grounded
      leg.position.set(lerp(-0.016, -0.172, flight), lerp(0.54, 0.32, flight) + 0.115 * walker, side * lerp(0.152, 0.24, flight))
      leg.rotation.z = lerp(halfTurn, 0, flight) + walker * 0.27 + stride * 0.5
      foot.rotation.z = -leg.rotation.z
      foot.position.y = 0.08 * flight
      foot.scale.setScalar(lerp(1, 0.38, flight))
      forearm.position.set(lerp(0.017, -0.04, flight), lerp(1.007, 0.26, flight) + 0.04 * walker, side * lerp(0.275, 0.243, flight))
      forearm.rotation.z = -stride * 0.32 - halfTurn * flight + 0.99 * walker
    }
    nacelles.forEach(({ seat }, i) => {
      const wing = limbs[i].wing
      seat.position.copy(wing.position).sub(back.position).applyQuaternion(inverseBack)
      seat.quaternion.multiplyQuaternions(inverseBack, wing.quaternion)
    })
    const rightArm = limbs[1].forearm
    hand.copy(handSocket).multiply(rightArm.scale).applyQuaternion(rightArm.quaternion).add(rightArm.position)
    belly.copy(bellySocket).applyQuaternion(fuselage.quaternion).add(fuselage.position)
    gunCradle.position.lerpVectors(hand, belly, THREE.MathUtils.smoothstep(flight, 0.32, 0.9))
    gunCradle.rotation.z = lerp(rightArm.rotation.z, 0, flight)
  }
}

function buildHeavy(model: THREE.Group, color: Skin) {
  const torso = mount(model, 0, 0.796)
  shell(torso, color.frame, [[-0.166, -0.168], [0.08, -0.2], [0.204, -0.113], [0.204, 0.113], [0.073, 0.2], [-0.166, 0.168]], 0.23, 0, 0, 0)
  shell(torso, color.armor, [[-0.18, -0.185], [0.14, -0.204], [0.245, -0.095], [0.245, 0.095], [0.14, 0.204], [-0.18, 0.185]], 0.079, 0, 0.174, 0)
  shell(torso, color.armor, [[-0.156, -0.055], [0.201, -0.089], [0.228, -0.042], [0.228, 0.042], [0.201, 0.089], [-0.156, 0.055]], 0.106, 0, 0.062, 0)
  block(torso, color.mechanism, 0.245, 0.081, 0.267, 0.015, -0.059, 0)
  shell(model, color.armor, [[-0.116, -0.168], [0.118, -0.201], [0.167, -0.116], [0.167, 0.116], [0.118, 0.201], [-0.116, 0.168]], 0.096, 0, 0.629, 0)
  const helmet = head(torso, color, 1.08)
  helmet.position.set(0.03, 0.264, 0)
  block(helmet, color.frame, 0.053, 0.085, 0.016, -0.03, 0.138, -0.047)

  const limbs = [-1, 1].map((side) => {
    for (let index = 0; index < 3; index++) {
      block(torso, color.light, 0.016, 0.015, 0.052, 0.21, 0.078 + index * 0.024, side * 0.111)
    }
    const pod = mount(torso, -0.165, 0.074, side * 0.22)
    shell(pod, color.trim, [[0.215, side * 0.018], [-0.05, side * 0.18], [-0.37, side * 0.23], [-0.28, 0]], 0.088, 0, 0.08, 0)
    shell(pod, color.armor, [[0.21, side * 0.015], [-0.025, side * 0.218], [-0.35, side * 0.18], [-0.17, side * 0.032]], 0.047, 0, 0.159, 0)
    pod.rotation.x = -side * 0.54
    block(pod, color.frame, 0.19, 0.057, 0.111, -0.18, 0.034, side * 0.043)
    exhaust(pod, color, -0.278, 0.032, side * 0.044, 0.051)

    const upper = arm(torso, color, 1.17)
    upper.position.set(0.026, 0.143, side * 0.25)
    shell(upper, color.armor, [[-0.15, -0.07], [0.02, -0.115], [0.138, -0.05], [0.146, 0.043], [0.041, 0.109], [-0.134, 0.089]], 0.093, 0, -0.008, side * 0.037)
    block(upper, color.trim, 0.112, 0.028, 0.036, 0.02, 0.09, side * 0.086)

    const leg = mount(model, -0.018, 0.647, side * 0.143)
    block(leg, color.frame, 0.101, 0.22, 0.107, 0, -0.115, 0)
    shell(leg, color.armor, [[-0.059, -0.072], [0.084, -0.073], [0.113, -0.024], [0.101, 0.057], [-0.064, 0.072]], 0.178, 0.025, -0.198, 0)
    const shin = mount(leg, 0.013, -0.275)
    ellipse(shin, color.mechanism, 0.065, 0.164, 0.037, 0.038, 0).rotation.y = halfTurn
    shell(shin, color.armor, [[-0.101, -0.091], [0.076, -0.085], [0.126, -0.035], [0.119, 0.053], [0.04, 0.1], [-0.096, 0.091]], 0.22, 0.024, -0.241, 0)
    block(shin, color.trim, 0.02, 0.081, 0.057, 0.159, -0.092, 0)
    shell(shin, color.frame, [[-0.103, -0.103], [0.16, -0.096], [0.228, -0.052], [0.228, 0.052], [0.16, 0.103], [-0.103, 0.103]], 0.068, 0.02, -0.359, 0)
    return { side, upper, leg, shin }
  })

  return (speed: number, gait: number) => {
    const amplitude = Math.min(speed, 0.95)
    torso.position.y = 0.796 + amplitude * Math.sin(gait * 2) * 0.022
    torso.rotation.x = Math.sin(gait) * amplitude * 0.045
    for (const { side, upper, leg, shin } of limbs) {
      const stride = Math.sin(gait + (side === 1 ? 0 : Math.PI)) * amplitude
      upper.rotation.z = -stride * 0.46
      upper.rotation.x = -side * 0.11
      leg.rotation.z = stride * 0.56
      shin.rotation.z = -Math.max(0, stride) * 0.71
    }
  }
}

export function createMech(id: LocalMechId, form: MechForm) {
  const model = new THREE.Group()
  const variable = id === 'variable'
  const color = variable ? skin(0x396e7a, 0xf0b266, 0x153c51, 0x72eed5) : skin(0xb7b8a7, 0x4b5f53, 0x112426, 0xffbd66)
  const attachments = variable ? attachmentMaterials() : undefined
  const animate = attachments ? buildVariable(model, color, attachments) : buildHeavy(model, color)
  const flightTarget = { BATTROID: 0, GERWALK: 0.5, FIGHTER: 1 }
  let flight = flightTarget[form]
  let gait = 0
  animate(0, 0, flight)
  return {
    model,
    update(dt: number, speed: number, newForm: MechForm, effects?: MechEffects, snapAttachments = false) {
      gait += speed * dt * 12
      flight = THREE.MathUtils.damp(flight, flightTarget[newForm], 5.6, dt)
      animate(speed, gait, flight, effects, dt, snapAttachments)
    },
    dispose() {
      model.removeFromParent()
      model.traverse((object) => {
        if (object instanceof THREE.Mesh) object.geometry.dispose()
      })
      Object.values(color).forEach((material) => material.dispose())
      if (attachments) {
        Object.values(attachments).forEach((material) => {
          material.map?.dispose()
          material.dispose()
        })
      }
    },
  }
}
