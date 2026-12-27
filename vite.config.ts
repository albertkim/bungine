import {defineConfig} from 'vite'

export default defineConfig({
  server:{watch:{ignored:['**/.artifacts/**']}},
  build:{
    rollupOptions:{input:{render:'examples/index.html',locomotion:'examples/locomotion/index.html'}}
  }
})
