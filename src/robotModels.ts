import * as THREE from 'three'
import { DRACOLoader } from 'three/addons/loaders/DRACOLoader.js'
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js'
import { MeshoptDecoder } from 'three/addons/libs/meshopt_decoder.module.js'
import dracoWasm from 'three/addons/libs/draco/gltf/draco_decoder.wasm?url'
import dracoWrapper from 'three/addons/libs/draco/gltf/draco_wasm_wrapper.js?url'
import type { LocalMechId } from './mechModels'

export const remoteModels = {
  expressive: {
    label: 'RobotExpressive',
    credit: 'Tomás Laulhé · Don McCurdy · CC0',
    source: 'https://github.com/mrdoob/three.js/tree/dev/examples/models/gltf/RobotExpressive',
    urls: ['https://raw.githubusercontent.com/mrdoob/three.js/r178/examples/models/gltf/RobotExpressive/RobotExpressive.glb'],
    footprint: 0.86,
    height: 1.12,
  },
  perseverance: {
    label: '毅力号火星车',
    credit: 'NASA/JPL-Caltech',
    source: 'https://science.nasa.gov/3d-resources/mars-2020-perseverance-rover/',
    urls: [
      'https://assets.science.nasa.gov/content/dam/science/cds/3d/resources/model/mars-2020-perseverance-rover/Mars%202020%20Perseverance%20Rover.glb',
      'https://raw.githubusercontent.com/nasa/NASA-3D-Resources/master/3D%20Models/Mars%202020%20Perseverance%20Rover/Mars%202020%20Perseverance%20Rover.glb',
    ],
    footprint: 1.16,
    height: 1.1,
  },
} as const

export type RemoteModelId = keyof typeof remoteModels
export type RobotModelId = 'puppypi' | LocalMechId | RemoteModelId | 'custom'

export const modelOptions = [
  { label: 'PuppyPi 四足', value: 'puppypi' },
  { label: '可变战机', value: 'variable' },
  { label: '重装飞行机甲', value: 'heavy' },
  { label: remoteModels.expressive.label, value: 'expressive' },
  { label: remoteModels.perseverance.label, value: 'perseverance' },
] satisfies { label: string; value: RobotModelId }[]

function disposeScene(scene: THREE.Object3D) {
  const materials = new Set<THREE.Material>()
  const geometries = new Set<THREE.BufferGeometry>()
  const skeletons = new Set<THREE.Skeleton>()
  const textures = new Set<THREE.Texture>()
  const bitmaps = new Set<ImageBitmap>()
  scene.traverse((object) => {
    if (!(object instanceof THREE.Mesh)) return
    geometries.add(object.geometry)
    if (object instanceof THREE.SkinnedMesh) skeletons.add(object.skeleton)
    for (const material of Array.isArray(object.material) ? object.material : [object.material]) materials.add(material)
  })
  for (const material of materials) {
    for (const value of Object.values(material)) {
      if (value instanceof THREE.Texture) textures.add(value)
    }
    material.dispose()
  }
  for (const texture of textures) {
    if (typeof ImageBitmap !== 'undefined' && texture.image instanceof ImageBitmap) bitmaps.add(texture.image)
    texture.dispose()
  }
  for (const bitmap of bitmaps) bitmap.close()
  for (const geometry of geometries) geometry.dispose()
  for (const skeleton of skeletons) skeleton.dispose()
}

async function fetchGltf(url: string, signal: AbortSignal) {
  const host = new URL(url).hostname
  let response: Response
  let bytes: ArrayBuffer
  const deadline = AbortSignal.timeout(15_000)
  try {
    response = await fetch(url, { signal: AbortSignal.any([signal, deadline]) })
    if (!response.ok) throw new Error(`HTTP ${response.status}`)
    bytes = await response.arrayBuffer()
  } catch (reason) {
    signal.throwIfAborted()
    const detail = deadline.aborted ? '请求超时' : reason instanceof TypeError ? '网络或跨域访问失败' : String(reason).replace(/^Error: /, '')
    throw new Error(`${host} 下载失败（${detail}）`)
  }
  signal.throwIfAborted()
  try {
    return await parseGltf(bytes, new URL('.', response.url || url).href)
  } catch (reason) {
    const detail = reason instanceof Error ? reason.message : String(reason)
    throw new Error(`${host} 模型解析失败（${detail.slice(0, 130)}）`)
  }
}

async function parseGltf(bytes: ArrayBuffer, basePath: string, embeddedOnly = false) {
  const header = new DataView(bytes)
  if (bytes.byteLength < 20 || header.getUint32(0, true) !== 0x46546c67 || header.getUint32(4, true) !== 2) {
    throw new Error('请选择包含网格与纹理的单文件 GLB')
  }
  const externalResources = '这个 GLB 引用了独立文件。请在 Blender 导出为嵌入纹理的单文件 GLB。'
  if (embeddedOnly) {
    const length = header.getUint32(12, true)
    if (header.getUint32(16, true) !== 0x4e4f534a || length > bytes.byteLength - 20) {
      throw new Error('GLB 模型头部损坏')
    }
    type Resource = { uri?: string }
    const metadata: { buffers?: Resource[]; images?: Resource[] } = JSON.parse(
      new TextDecoder().decode(new Uint8Array(bytes, 20, length)),
    )
    if ([...(metadata.buffers ?? []), ...(metadata.images ?? [])].some(({ uri }) => uri && !/^data:/i.test(uri))) {
      throw new Error(externalResources)
    }
  }
  const decoderAssets = new THREE.LoadingManager()
  decoderAssets.setURLModifier((path) => {
    if (path === 'draco_decoder.wasm') return dracoWasm
    if (path === 'draco_wasm_wrapper.js') return dracoWrapper
    return path
  })
  const modelAssets = new THREE.LoadingManager()
  if (embeddedOnly) {
    modelAssets.setURLModifier((url) => {
      if (/^(blob|data):/i.test(url)) return url
      throw new Error(externalResources)
    })
  }
  const decoder = new DRACOLoader(decoderAssets).setDecoderConfig({ type: 'wasm' })
  try {
    return await new GLTFLoader(modelAssets).setMeshoptDecoder(MeshoptDecoder).setDRACOLoader(decoder).parseAsync(bytes, basePath)
  } finally {
    decoder.dispose()
  }
}

async function loadGltf(urls: readonly string[], signal: AbortSignal) {
  const errors: string[] = []
  for (const url of urls) {
    try {
      return await fetchGltf(url, signal)
    } catch (reason) {
      signal.throwIfAborted()
      errors.push(reason instanceof Error ? reason.message : String(reason))
    }
  }
  throw new Error(errors.join(' · '))
}

export async function loadRobotModel(id: RemoteModelId, signal: AbortSignal) {
  const { urls, footprint, height } = remoteModels[id]
  const gltf = await loadGltf(urls, signal)
  return fitModel(gltf, signal, footprint, height)
}

export async function loadLocalRobot(file: File, signal: AbortSignal) {
  const bytes = await file.arrayBuffer()
  signal.throwIfAborted()
  const gltf = await parseGltf(bytes, '', true)
  return fitModel(gltf, signal, 1.3, 1.46)
}

function fitModel(gltf: Awaited<ReturnType<typeof parseGltf>>, signal: AbortSignal, footprint: number, height: number) {
  const scene = gltf.scene
  if (signal.aborted) {
    disposeScene(scene)
    signal.throwIfAborted()
  }

  const model = new THREE.Group()
  const axis = new THREE.Group()
  axis.rotation.y = Math.PI / 2
  axis.add(scene)
  model.add(axis)
  const bounds = new THREE.Box3().setFromObject(axis)
  if (bounds.isEmpty()) {
    disposeScene(scene)
    throw new Error('文件中没有可显示的网格')
  }
  const center = bounds.getCenter(new THREE.Vector3())
  const size = bounds.getSize(new THREE.Vector3())
  const scale = Math.min(footprint / Math.max(size.x, size.z), height / size.y)
  if (!Number.isFinite(scale) || scale <= 0) {
    disposeScene(scene)
    throw new Error('模型尺寸无效')
  }
  model.scale.setScalar(scale)
  axis.position.set(-center.x, -bounds.min.y, -center.z)
  scene.traverse((object) => {
    if (object instanceof THREE.Mesh) {
      object.castShadow = true
      object.receiveShadow = true
    }
  })

  const idleClip = gltf.animations.find(({ name }) => /(^|[^a-z])idle([^a-z]|$)/i.test(name))
  const walkClip = gltf.animations.find(({ name }) => /(^|[^a-z])walk(ing)?([^a-z]|$)/i.test(name))
  const mixer = idleClip || walkClip ? new THREE.AnimationMixer(scene) : undefined
  const idle = idleClip && mixer?.clipAction(idleClip)
  const walk = walkClip && mixer?.clipAction(walkClip)
  let action: THREE.AnimationAction | undefined
  return {
    model,
    update(dt: number, speed: number) {
      const next = speed > 0.035 ? walk ?? idle : idle
      if (action !== next) {
        action?.fadeOut(0.12)
        next?.reset().fadeIn(0.12).play()
        action = next
      }
      walk?.setEffectiveTimeScale(THREE.MathUtils.clamp(speed / 0.55, 0.55, 1.65))
      mixer?.update(dt)
    },
    dispose() {
      model.removeFromParent()
      mixer?.stopAllAction()
      mixer?.uncacheRoot(scene)
      disposeScene(scene)
    },
  }
}
