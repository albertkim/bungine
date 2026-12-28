// node examples/locomotion/tools/verify-warp.mjs
import assert from 'node:assert/strict'
import {readFileSync} from 'node:fs'
import {createMotionWarp} from '@bungine/renderer/animation/warping'
import {unpack} from '../library.ts'

function near(actual,expected){
  for(const key of ['x','y','z','yaw'])
    assert.ok(Math.abs(actual[key]-expected[key])<1e-10,`${key}: ${actual[key]} expected ${expected[key]}`)
}

const halfPi=Math.PI/2
const end={x:3,y:1,z:-4,yaw:halfPi}
const target={x:-2,y:3,z:5,yaw:Math.PI}
const turn=createMotionWarp(1,3,end,target)
const mid=Object.freeze({x:2,y:1.5,z:-5,yaw:halfPi/2})
const after={x:5,y:2,z:-3,yaw:halfPi+.2}
near(turn(4,after),{x:-1,y:4,z:3,yaw:Math.PI+.2})
near(turn(2,mid),{x:.5-Math.SQRT2,y:2.5,z:.5,yaw:halfPi})
near(turn(3,end),target)
near(turn(0,mid),mid)
near(turn(1,mid),mid)
near(turn(4,after),{x:-1,y:4,z:3,yaw:Math.PI+.2})

// A stationary source can still move and turn across the yaw seam in either direction.
for(const sign of [-1,1]){
  const still={x:0,y:0,z:0,yaw:sign*(Math.PI-.1)}
  const goal={x:4,y:2,z:-1,yaw:-still.yaw}
  const warp=createMotionWarp(0,1,still,goal)
  near(warp(.25,still),{x:.625,y:.3125,z:-.15625,yaw:sign*(Math.PI-.06875)})
  near(warp(1,still),{...goal,yaw:sign*(Math.PI+.1)})
}

assert.throws(()=>createMotionWarp(1,1,end,target))
assert.throws(()=>createMotionWarp(2,1,end,target))
assert.throws(()=>createMotionWarp(0,Infinity,end,target))
assert.throws(()=>createMotionWarp(0,1,end,{...target,yaw:NaN}))
assert.throws(()=>turn(NaN,end))
assert.throws(()=>turn(0,{...end,z:Infinity}))

// The cooked Walk plays in place. Its stride velocity supplies world travel.
const library=unpack(readFileSync(new URL('../../../public/locomotion/strides.bin',import.meta.url)))
const {clip,x,z}=library.find(s=>s.clip.name==='Walk')
const walk=t=>({x:x*t,y:0,z:z*t,yaw:0})
const goal={x:0,y:0,z:2.2,yaw:0}
const warp=createMotionWarp(0,clip.duration,walk(clip.duration),goal)
let previous=-Infinity
for(const t of clip.tracks[0].times){
  const root=warp(t,walk(t))
  assert.ok(root.z>previous)
  previous=root.z
}
near(warp(clip.duration,walk(clip.duration)),goal)
near(warp(clip.duration+1,walk(clip.duration+1)),{...goal,x,z:goal.z+z})
console.log(`Motion warp passed. Walk at ${z} m/s reached ${previous} m in ${clip.duration.toFixed(3)} s.`)
