import {gallery} from './gallery.ts'

const {staticGeometry,strips,rings,shuttle}=gallery(true)
const movable=[...rings.map(r=>r.draw),shuttle(0)]

export default {
  instances:[...staticGeometry,...movable.map(draw=>({...draw,mobility:'movable',receiveBaked:'probe'}))],
  lights:strips,
  probes:{origin:[-4,.5,-2],counts:[9,6,7],step:[1,1,1]},
  options:{direct:true,texelsPerMeter:5,bounceSamples:12,lightSamples:8}
}
