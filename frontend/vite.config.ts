import { defineConfig } from 'vite'
import vue from '@vitejs/plugin-vue'

export default defineConfig({
  plugins: [vue()],
  build: {
    target: 'es2022',
    cssMinify: true,
    chunkSizeWarningLimit: 650,
    rolldownOptions: {
      output: {
        codeSplitting: {
          groups: [
            { name: 'vendor-vue', test: /[\\/]node_modules[\\/](vue|vue-router|@vue)[\\/]/ },
            { name: 'vendor-three', test: /[\\/]node_modules[\\/](three|urdf-loader)[\\/]/ },
            { name: 'vendor-motion', test: /[\\/]node_modules[\\/](motion|motion-dom|motion-utils|@number-flow|number-flow)[\\/]/ },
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
        xfwd: true,
      },
      '/ws': { target: 'ws://127.0.0.1:8000', ws: true, xfwd: true },
    },
  },
})
