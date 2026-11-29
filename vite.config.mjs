import { defineConfig } from 'vite'

export default defineConfig({
  server: process.env.LEARNING_TERMINAL_PROXY ? {
    allowedHosts: ['learning-web'],
    proxy: {
      '/learn': { target: process.env.LEARNING_TERMINAL_PROXY, ws: true },
      '/rosbridge': { target: process.env.LEARNING_ROSBRIDGE_PROXY, ws: true },
    },
  } : undefined,
  build: {
    rollupOptions: {
      output: {
        manualChunks(id) {
          if (id.endsWith('/three/build/three.core.js')) return 'three-core'
          if (id.endsWith('/three/build/three.module.js')) return 'three-renderer'
          if (id.endsWith('/three/examples/jsm/libs/meshopt_decoder.module.js')) return 'meshopt'
          if (/\/node_modules\/(?:react|react-dom|scheduler)\//.test(id)) return 'react'
          if (/\/node_modules\/(?:antd|@ant-design\/[^/]+|rc-[^/]+)\//.test(id)) return 'ui'
        },
      },
      onwarn(warning, warn) {
        if (warning.code === 'MODULE_LEVEL_DIRECTIVE' && warning.message.includes('"use client"') &&
            warning.id?.match(/\/node_modules\/(?:antd|@ant-design\/icons)\//)) return
        warn(warning)
      },
    },
  },
})
