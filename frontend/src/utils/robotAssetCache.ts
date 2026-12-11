import * as THREE from 'three'
import { STLLoader } from 'three/examples/jsm/loaders/STLLoader.js'

const SHARED_CACHE_FLAG = '__so101SharedGeometry'
const IDB_NAME = 'so101-robot-assets-v1'
const IDB_STORE = 'blobs'
const BUNDLE_URL = '/robot/so101-meshes.bin'
const URDF_URL = '/robot/so101.urdf'
const URDF_CACHE_VERSION = 'v2-j5zero'
// 降级逐个拉取 STL 时限制并发数，避免占满浏览器 HTTP/1.1 的 6 路连接
const MAX_CONCURRENT_FETCHES = 3

const geometryCache = new Map<string, THREE.BufferGeometry>()
const geometryInflight = new Map<string, Promise<THREE.BufferGeometry>>()
const stlParser = new STLLoader()
const textDecoder = new TextDecoder('utf-8')

let urdfTextCache: string | null = null
let urdfInflight: Promise<string> | null = null
let bundleLoaded = false
let bundleInflight: Promise<boolean> | null = null

let activeFetches = 0
const fetchQueue: Array<() => void> = []

function withFetchSlot<T>(task: () => Promise<T>): Promise<T> {
  return new Promise<T>((resolve, reject) => {
    const run = () => {
      activeFetches += 1
      task()
        .then(resolve, reject)
        .finally(() => {
          activeFetches = Math.max(0, activeFetches - 1)
          const next = fetchQueue.shift()
          if (next) next()
        })
    }
    if (activeFetches < MAX_CONCURRENT_FETCHES) {
      run()
    } else {
      fetchQueue.push(run)
    }
  })
}

// IndexedDB 持久化缓存：在普通 HTTP 远程 IP（如 123.x.x.x）、HTTPS 与手机端均可长期缓存，二次访问 0 网络流量
let idbPromise: Promise<IDBDatabase | null> | null = null

function openIdb(): Promise<IDBDatabase | null> {
  if (typeof window === 'undefined' || !('indexedDB' in window)) return Promise.resolve(null)
  if (idbPromise) return idbPromise
  idbPromise = new Promise<IDBDatabase | null>((resolve) => {
    try {
      const req = window.indexedDB.open(IDB_NAME, 1)
      req.onupgradeneeded = () => {
        const db = req.result
        if (!db.objectStoreNames.contains(IDB_STORE)) {
          db.createObjectStore(IDB_STORE)
        }
      }
      req.onsuccess = () => resolve(req.result)
      req.onerror = () => resolve(null)
    } catch {
      resolve(null)
    }
  })
  return idbPromise
}

async function idbGet(key: string): Promise<ArrayBuffer | string | null> {
  const db = await openIdb()
  if (!db) return null
  return new Promise((resolve) => {
    try {
      const tx = db.transaction(IDB_STORE, 'readonly')
      const req = tx.objectStore(IDB_STORE).get(key)
      req.onsuccess = () => resolve((req.result as ArrayBuffer | string | undefined) ?? null)
      req.onerror = () => resolve(null)
    } catch {
      resolve(null)
    }
  })
}

async function idbSet(key: string, value: ArrayBuffer | string): Promise<void> {
  const db = await openIdb()
  if (!db) return
  return new Promise((resolve) => {
    try {
      const tx = db.transaction(IDB_STORE, 'readwrite')
      tx.objectStore(IDB_STORE).put(value, key)
      tx.oncomplete = () => resolve()
      tx.onerror = () => resolve()
    } catch {
      resolve()
    }
  })
}

function align4(offset: number): number {
  const rem = offset % 4
  return rem === 0 ? offset : offset + (4 - rem)
}

function parseSo1mBundle(buf: ArrayBuffer): number {
  const dv = new DataView(buf)
  if (buf.byteLength < 8) return 0
  const magic = String.fromCharCode(dv.getUint8(0), dv.getUint8(1), dv.getUint8(2), dv.getUint8(3))
  if (magic !== 'SO1M') return 0
  const version = dv.getUint16(4, true)
  const count = dv.getUint16(6, true)
  if (version !== 1 || count <= 0) return 0

  let off = 8
  let parsedCount = 0
  for (let m = 0; m < count; m += 1) {
    const nameLen = dv.getUint16(off, true)
    off += 2
    const name = textDecoder.decode(new Uint8Array(buf, off, nameLen))
    off = align4(off + nameLen)

    const minX = dv.getFloat32(off, true)
    const minY = dv.getFloat32(off + 4, true)
    const minZ = dv.getFloat32(off + 8, true)
    const spanX = dv.getFloat32(off + 12, true)
    const spanY = dv.getFloat32(off + 16, true)
    const spanZ = dv.getFloat32(off + 20, true)
    const vertCount = dv.getUint32(off + 24, true)
    const triCount = dv.getUint32(off + 28, true)
    const idxBytes = dv.getUint16(off + 32, true)
    off += 36

    const q16 = new Uint16Array(buf, off, vertCount * 3)
    off = align4(off + vertCount * 6)

    const indices = idxBytes === 2
      ? new Uint16Array(buf, off, triCount * 3)
      : new Uint32Array(buf, off, triCount * 3)
    off = align4(off + triCount * 3 * idxBytes)

    // 直接展开为非索引几何体并计算面法线，与原始 STL 呈现完全一致的锐利机械倒角质感
    const scaleX = spanX / 65535
    const scaleY = spanY / 65535
    const scaleZ = spanZ / 65535
    const flatPos = new Float32Array(triCount * 9)
    for (let i = 0; i < triCount * 3; i += 1) {
      const vi = indices[i] * 3
      const dst = i * 3
      flatPos[dst] = minX + q16[vi] * scaleX
      flatPos[dst + 1] = minY + q16[vi + 1] * scaleY
      flatPos[dst + 2] = minZ + q16[vi + 2] * scaleZ
    }
    const geo = new THREE.BufferGeometry()
    geo.setAttribute('position', new THREE.BufferAttribute(flatPos, 3))
    geo.computeVertexNormals()
    geo.computeBoundingBox()
    geo.computeBoundingSphere()
    geo.userData[SHARED_CACHE_FLAG] = true
    geometryCache.set(`/robot/assets/${name}`, geo)
    parsedCount += 1
  }
  return parsedCount
}

export function isSharedCachedGeometry(geo: THREE.BufferGeometry | null | undefined): boolean {
  return Boolean(geo && geo.userData && geo.userData[SHARED_CACHE_FLAG])
}

export function hasAllCachedGeometries(): boolean {
  return bundleLoaded || geometryCache.size >= 10
}

export async function preloadRobotMeshBundle(
  onProgress?: (loadedBytes: number, totalBytes: number) => void,
): Promise<boolean> {
  if (bundleLoaded) return true
  if (bundleInflight) return bundleInflight

  bundleInflight = (async () => {
    try {
      const cached = await idbGet(BUNDLE_URL)
      if (cached instanceof ArrayBuffer && cached.byteLength > 1024) {
        if (parseSo1mBundle(cached) > 0) {
          bundleLoaded = true
          return true
        }
      }

      const resp = await fetch(BUNDLE_URL, { cache: 'force-cache' })
      if (!resp.ok) return false
      const total = Number(resp.headers.get('content-length') || 0)
      let buf: ArrayBuffer
      if (resp.body && onProgress && total > 0) {
        const reader = resp.body.getReader()
        const chunks: Uint8Array[] = []
        let received = 0
        while (true) {
          const { done, value } = await reader.read()
          if (done) break
          if (value) {
            chunks.push(value)
            received += value.byteLength
            onProgress(received, total)
          }
        }
        const merged = new Uint8Array(received)
        let pos = 0
        for (const chunk of chunks) {
          merged.set(chunk, pos)
          pos += chunk.byteLength
        }
        buf = merged.buffer
      } else {
        buf = await resp.arrayBuffer()
      }

      if (parseSo1mBundle(buf) > 0) {
        bundleLoaded = true
        void idbSet(BUNDLE_URL, buf)
        return true
      }
      return false
    } catch {
      return false
    } finally {
      bundleInflight = null
    }
  })()

  return bundleInflight
}

export async function loadCachedUrdfText(url = URDF_URL): Promise<string> {
  if (urdfTextCache !== null) return urdfTextCache
  if (urdfInflight) return urdfInflight
  const versionedUrl = url.includes('?') ? `${url}&v=${URDF_CACHE_VERSION}` : `${url}?v=${URDF_CACHE_VERSION}`
  urdfInflight = (async () => {
    const cached = await idbGet(versionedUrl)
    if (typeof cached === 'string' && cached.length > 100) {
      urdfTextCache = cached
      return cached
    }
    const resp = await fetch(versionedUrl, { cache: 'no-cache' })
    if (!resp.ok) throw new Error(`HTTP ${resp.status}`)
    const text = await resp.text()
    urdfTextCache = text
    void idbSet(versionedUrl, text)
    return text
  })().finally(() => {
    urdfInflight = null
  })
  return urdfInflight
}

export function getCachedStlGeometry(url: string): THREE.BufferGeometry | undefined {
  return geometryCache.get(url)
}

export async function loadCachedStlGeometry(url: string): Promise<THREE.BufferGeometry> {
  const hit = geometryCache.get(url)
  if (hit) return hit

  const pending = geometryInflight.get(url)
  if (pending) return pending

  const promise = (async () => {
    const cached = await idbGet(url)
    let buf: ArrayBuffer
    if (cached instanceof ArrayBuffer && cached.byteLength > 84) {
      buf = cached
    } else {
      buf = await withFetchSlot(async () => {
        const resp = await fetch(url, { cache: 'force-cache' })
        if (!resp.ok) throw new Error(`HTTP ${resp.status} (${url})`)
        const ab = await resp.arrayBuffer()
        void idbSet(url, ab)
        return ab
      })
    }
    const geo = stlParser.parse(buf)
    geo.computeVertexNormals()
    geo.computeBoundingBox()
    geo.computeBoundingSphere()
    geo.userData[SHARED_CACHE_FLAG] = true
    geometryCache.set(url, geo)
    return geo
  })().finally(() => {
    geometryInflight.delete(url)
  })

  geometryInflight.set(url, promise)
  return promise
}
