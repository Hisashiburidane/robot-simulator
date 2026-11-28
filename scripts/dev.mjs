import { spawn } from 'node:child_process'

const python = process.env.PUPPYPI_PYTHON
const simulator = spawn(python || 'uv', python ? ['-m', 'sim'] : ['run', 'python', '-m', 'sim'], { stdio: 'inherit' })
const webHost = process.env.PUPPYPI_WEB_HOST || '127.0.0.1'
const frontend = spawn(process.execPath, [
  'node_modules/vite/bin/vite.js', '--host', webHost, '--port', '5173', '--strictPort',
], { stdio: 'inherit' })

let stopping = false
function stop(code) {
  if (stopping) return
  stopping = true
  process.exitCode = code
  simulator.kill()
  frontend.kill()
}

for (const child of [simulator, frontend]) {
  child.once('error', (error) => {
    console.error(error.message)
    stop(1)
  })
  child.once('exit', (code) => stop(code ?? 0))
}
process.once('SIGINT', () => stop(0))
process.once('SIGTERM', () => stop(0))
