import {gallery} from './gallery.ts'

export default {
  instances:gallery(false).staticGeometry,
  lights:[],
  options:{texelsPerMeter:10,occlusion:{radius:1,samples:64}}
}
