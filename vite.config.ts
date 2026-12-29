import {defineConfig} from 'vite'

export default defineConfig({
  server:{watch:{ignored:['**/.artifacts/**']}},
  build:{
    rollupOptions:{input:{render:'examples/index.html',motion:'examples/locomotion/index.html',motionV2:'examples/locomotion-v2/index.html'}}
  }
})
