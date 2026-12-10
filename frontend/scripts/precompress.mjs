import fs from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import zlib from 'node:zlib'

const SCRIPT_DIR = path.dirname(fileURLToPath(import.meta.url))
const DIST_DIR = path.resolve(SCRIPT_DIR, '..', 'dist')
const PRECOMPRESS_EXTS = new Set(['.js', '.css', '.svg', '.json', '.urdf', '.bin', '.html'])
const MIN_BYTES = 1024
const MAX_BYTES = 4 * 1024 * 1024

let files = 0
let totalRaw = 0
let totalGz = 0
let totalBr = 0

function walk(dir) {
  if (!fs.existsSync(dir)) return
  for (const entry of fs.readdirSync(dir, { withFileTypes: true })) {
    const full = path.join(dir, entry.name)
    if (entry.isDirectory()) {
      walk(full)
      continue
    }
    if (!entry.isFile()) continue
    const ext = path.extname(entry.name).toLowerCase()
    if (!PRECOMPRESS_EXTS.has(ext)) continue
    const stat = fs.statSync(full)
    if (stat.size < MIN_BYTES || stat.size > MAX_BYTES) continue

    const raw = fs.readFileSync(full)
    const br = zlib.brotliCompressSync(raw, {
      params: { [zlib.constants.BROTLI_PARAM_QUALITY]: 11 },
    })
    if (br.length < raw.length) {
      fs.writeFileSync(`${full}.br`, br)
    }
    const gz = zlib.gzipSync(raw, { level: 9 })
    if (gz.length < raw.length) {
      fs.writeFileSync(`${full}.gz`, gz)
    }

    files += 1
    totalRaw += raw.length
    totalGz += Math.min(gz.length, raw.length)
    totalBr += Math.min(br.length, raw.length)
  }
}

walk(path.join(DIST_DIR, 'assets'))
walk(path.join(DIST_DIR, 'robot'))

const kb = (n) => `${(n / 1024).toFixed(1)} KB`
console.log(
  `[precompress] ${files} files | raw ${kb(totalRaw)} -> gzip ${kb(totalGz)} -> br ${kb(totalBr)}`
)
