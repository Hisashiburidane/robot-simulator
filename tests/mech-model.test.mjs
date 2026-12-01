import assert from 'node:assert/strict'
import test from 'node:test'
import { Vector3 } from 'three'
import { createMech } from '../src/mechModels.ts'

function bench(t) {
  const mech = createMech('variable', 'FIGHTER')
  t.after(() => mech.dispose())
  return {
    part: name => mech.model.getObjectByName(name),
    draw(effects, frames = 1, snap = false) {
      for (let i = 0; i < frames; i++) mech.update(1 / 60, 0, 'FIGHTER', effects, snap)
    },
  }
}

test('the shared mount completes removal before the replacement arrives', t => {
  const { part, draw } = bench(t)
  const superPack = part('super-pack')
  const tornado = part('tornado-pack')
  draw({ tornado: { mounted: true, position: [0, 0] } })
  const seat = tornado.position.clone()
  assert.equal(tornado.visible, true)
  draw({ tornado: { mounted: true, position: [0, 0] } }, 12)
  assert.deepEqual(tornado.position, seat)
  const replacement = { super: { mounted: true, state: 'standby', power: 0, rpm: 0 } }
  draw(replacement, 20)
  assert.ok(tornado.visible && tornado.position.y > seat.y)
  assert.equal(superPack.visible, false)
  draw(replacement, 27)
  assert.ok(!tornado.visible && superPack.visible && superPack.scale.x < 1)
  draw(replacement, 60)
  assert.equal(superPack.scale.x, 1)
})

test('auxiliary mounts reverse from their current pose and speakers move independently', t => {
  const { part, draw } = bench(t)
  const accessories = [part('fold-booster'), part('rvf-radar'), part('fold-speaker-left')]
  draw({})
  const mounted = { fold: { mounted: true }, rvf: { mounted: true }, speakers: { left: { mounted: true } } }
  draw(mounted, 15)
  const heights = accessories.map(pack => pack.position.y)
  draw({})
  accessories.forEach((pack, i) => assert.ok(pack.visible && pack.position.y > heights[i]))
  assert.equal(part('fold-speaker-right').visible, false)
  draw(mounted, 1, true)
  for (const pack of accessories) assert.ok(pack.visible && pack.scale.x === 1)
  draw({}, 1, true)
  for (const pack of accessories) assert.equal(pack.visible, false)
})

test('both exhausts follow power, measured RPM, shutdown and the thermal trip', t => {
  const { part, draw } = bench(t)
  const jets = [part('super-left-exhaust'), part('super-right-exhaust')]
  function report(power, rpm, state = 'running') {
    draw({ super: { mounted: true, power, rpm, state } })
  }
  report(10, 1200)
  const length = jets[0].scale.x
  const colors = new Set([jets[0].children[0].material.color.getHex()])
  for (const power of [50, 100]) {
    report(power, 1200)
    for (const jet of jets) {
      assert.equal(jet.visible, true)
      assert.equal(jet.scale.x, length)
      colors.add(jet.children[0].material.color.getHex())
    }
  }
  assert.equal(colors.size, 3)
  report(100, 11000)
  for (const jet of jets) assert.ok(jet.scale.x > length * 2)
  for (const [power, state] of [[0, 'standby'], [100, 'overheated']]) {
    report(power, 6000, state)
    for (const jet of jets) assert.equal(jet.visible, false)
  }
})

test('the same display sample poses the hatch, miniatures and gunpod tracers without a local clock', t => {
  const { draw, part } = bench(t)
  const mounted = { mounted: true, power: 0, rpm: 0, state: 'standby' }
  const drawClip = (clip, progress, frames = 1) => draw({ super: mounted, display: { clip, progress } }, frames)
  const hatch = part('display-left-hatch')
  const miniature = part('display-missile-left-0')
  const tracer = part('display-gunpod-tracer-2')
  drawClip('super_salvo', 0.41)
  assert.ok(Math.abs(hatch.rotation.x) > 1 && miniature.visible && miniature.position.y > 0.2)
  const trail = part('display-missile-left-0-trail')
  const range = { ...trail.geometry.drawRange }
  assert.ok(trail.visible && range.start > 0 && range.count > 0)
  const position = miniature.position.clone()
  drawClip('super_salvo', 0.41, 30)
  assert.deepEqual(miniature.position, position)
  drawClip('gunpod_burst', 0.41)
  assert.ok(tracer.visible && tracer.position.x > 0.42)
  for (const side of ['left', 'right']) assert.ok(part(`display-${side}-wing-tracer-2`).visible)
  assert.equal(trail.visible, false)
  assert.equal(miniature.visible, false)
  assert.equal(Math.abs(hatch.rotation.x), 0)
  drawClip('gunpod_burst', 1)
  assert.equal(tracer.visible, false)
  drawClip('super_salvo', 0.41)
  assert.deepEqual(trail.geometry.drawRange, range)
  const last = part('display-missile-right-7')
  const lastTrail = part('display-missile-right-7-trail')
  drawClip('super_salvo', 0.82)
  assert.ok(last.visible && lastTrail.visible)
  drawClip('super_salvo', 0.95)
  assert.ok(!last.visible && lastTrail.visible)
  drawClip('super_salvo', 1)
  assert.equal(Math.abs(hatch.rotation.x), 0)
  assert.ok(!last.visible && !lastTrail.visible)
})

test('side light charges before the beam and switches off even mid-clip', t => {
  const { draw, part } = bench(t)
  const beam = part('accessory-light-pulse')
  const charge = part('side-beam-charge')
  draw({ light_active: true, light_progress: 0.19 })
  assert.ok(charge.visible && !beam.visible)
  draw({ light_active: true, light_progress: 0.55 })
  assert.ok(beam.visible && beam.scale.x === 1 && beam.parent.name === 'side-beam-projector')
  draw({ light_active: true, light_progress: 0.90 })
  assert.ok(beam.visible && beam.scale.x < 1)
  draw({ light_active: false, light_progress: 0.90 })
  assert.ok(!beam.visible && !charge.visible)
})

test('Armored plays four banks independently of the maintenance panels', t => {
  const { draw, part } = bench(t)
  const armored = { mounted: true, left: { opening: 0.4, state: 'jammed' }, right: { opening: 0, state: 'closed' } }
  const display = progress => draw({ armored, display: { clip: 'armored_salvo', progress } })
  const models = ['left', 'right'].flatMap(side => [0, 1].flatMap(row =>
    Array.from({ length: 16 }, (_, i) => part(`display-armored-${side}-${row}-${i}`))))
  display(0.19)
  assert.ok(models.every(model => model.visible))
  const hinge = part('armored-left-panel').rotation.x
  const first = models[0].position.clone()
  display(0.32)
  assert.ok(models[0].position.x > first.x && models[0].position.y > first.y)
  assert.equal(part('armored-left-panel').rotation.x, hinge)
  const last = models.at(-1)
  const lastTrail = part(last.name + '-trail')
  display(0.83)
  assert.ok(last.visible && lastTrail.visible)
  display(0.96)
  assert.ok(!last.visible && lastTrail.visible)
  display(1)
  assert.ok(models.every(model => !model.visible))
  assert.equal(lastTrail.visible, false)
})

test('Super Pack brings its compact, textured pods to the BATTROID shoulder line', t => {
  const mech = createMech('variable', 'FIGHTER')
  t.after(() => mech.dispose())
  const effects = { super: { mounted: true, state: 'standby', rpm: 0 } }
  const left = mech.model.getObjectByName('super-left-pod')
  const right = mech.model.getObjectByName('super-right-pod')
  const casing = mech.model.getObjectByName('super-left-casing')
  const hatch = mech.model.getObjectByName('display-left-hatch')
  casing.geometry.computeBoundingBox()
  assert.ok(casing.geometry.boundingBox.getSize(new Vector3()).x < 0.41)
  assert.ok(hatch.children.some(child => child.material.map?.isDataTexture))

  mech.update(1 / 60, 0, 'FIGHTER', effects)
  const fighter = left.getWorldPosition(new Vector3())
  for (let frame = 0; frame < 120; frame++) mech.update(1 / 60, 0, 'BATTROID', effects)
  const battroid = left.getWorldPosition(new Vector3())
  const opposite = right.getWorldPosition(new Vector3())
  assert.ok(battroid.y > fighter.y + 0.5)
  assert.ok(battroid.x > -0.25 && battroid.x < 0)
  assert.ok(Math.abs(battroid.z) > 0.27 && Math.abs(battroid.z) < 0.32)
  assert.equal(battroid.z, -opposite.z)
})

test('beam clearance, wing sockets and live pack effects survive all three forms', t => {
  const mech = createMech('variable', 'FIGHTER')
  t.after(() => mech.dispose())
  const position = name => mech.model.getObjectByName(name).getWorldPosition(new Vector3())
  const anchors = []
  const effects = { tornado: { mounted: true, position: [0.32, -0.22] },
    rvf: { mounted: true, yaw: 1.4, extension: 1, state: 'scanning' },
    speakers: { left: { mounted: true, level: 0.7 }, right: { mounted: false, level: 0 } },
    fold: { mounted: true, progress: 0.6, phase: 'charging' }, light_active: true, light_progress: 0.55 }
  for (const form of ['FIGHTER', 'GERWALK', 'BATTROID']) {
    for (let frame = 0; frame < 120; frame++) mech.update(1 / 60, 0, form, effects)
    assert.ok(position('side-beam-projector').z > 0.21)
    assert.ok(position('accessory-light-pulse').z > 0.21)
    assert.equal(mech.model.getObjectByName('tornado-left-nacelle').rotation.z, -0.32)
    assert.equal(mech.model.getObjectByName('rvf-scan-sector').visible, true)
    assert.equal(mech.model.getObjectByName('fold-speaker-left').visible, true)
    assert.equal(mech.model.getObjectByName('fold-booster').visible, true)
    anchors.push(position('gunpod-cradle'))
  }
  assert.ok(anchors[1].distanceTo(anchors[0]) > 0.15)
  assert.ok(anchors[2].z > anchors[0].z + 0.2)
})
