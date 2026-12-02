import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'

export default defineConfig({
  plugins: [vue()],
  build: {
    chunkSizeWarningLimit: 600,
    rolldownOptions: {
      output: {
        codeSplitting: {
          groups: [
            { name: 'vendor-three', test: /[\\/]node_modules[\\/](three|urdf-loader)[\\/]/ },
            { name: 'vendor-antd', test: /[\\/]node_modules[\\/](ant-design-vue|@ant-design)[\\/]/ },
          ],
        },
      },
    },
  },
  server: {
    host: '0.0.0.0',
    port: 5173,
    proxy: {
      '/api': {
        target: 'http://127.0.0.1:8000',
        timeout: 0,
        proxyTimeout: 0,
      },
      '/ws': { target: 'ws://127.0.0.1:8000', ws: true },
    },
  },
})
