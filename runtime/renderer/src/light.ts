import type {Lighting,V,Draw} from './api'

export const daylight:Lighting={direction:233,elevation:53,intensity:1,fill:1}

export type SkyHorizonGround={
  /** Base linear ground color below the optical horizon (y < 0). */
  nearColor:V
  /** Secondary linear color blended across distant terrain noise. */
  farColor?:V
  /** Optional subtle engineering datum grid on the horizon plane. */
  grid?:boolean
}

export type SkyStyle={
  /** Upper sky zenith color (linear RGB). */
  zenith?:V
  /** Lower sky / horizon color (linear RGB). */
  horizon?:V
  /** Forward-scattered sun halo tint (linear RGB). */
  sunHalo?:V
  /** Cloud lit top tint (linear RGB). */
  cloudLit?:V
  /** Cloud shaded underside tint (linear RGB). */
  cloudShade?:V
  /** Angular cloud UV scale (x, z). */
  cloudScale?:readonly [number,number]
  /** Cloud UV drift velocity per second (x, z). */
  cloudWind?:readonly [number,number]
  /** Solar disc intensity multiplier. */
  sunDisc?:number
  /** Horizon blend height (0..0.5). */
  horizonHeight?:number
  /** Distant ground backdrop drawn below y = 0 behind scene geometry. */
  ground?:SkyHorizonGround
}

export type Atmosphere={
  falloff:number
  extinction:number
  sky:V
  nearScatter:number
  cloudEdge:number
  cloudOpacity:number
  beam:number
  crossing:number
  /** Optional sky & horizon appearance parameters. */
  skyStyle?:SkyStyle
  /** Optional distance-haze tuning for open landscapes. */
  fogStart?:number
  fogDensity?:number
  fogQuadratic?:number
  fogHorizonTint?:V
}

export const daylightAir:Atmosphere={
  falloff:.102,
  extinction:.0024,
  sky:[.175,.257,.368],
  nearScatter:1,
  cloudEdge:.5,
  cloudOpacity:.88,
  beam:1,
  crossing:0,
}

export function lightBasis(light:Lighting){
  const yaw=light.direction*Math.PI/180,pitch=light.elevation*Math.PI/180
  const x=Math.sin(yaw),z=Math.cos(yaw),y=Math.sin(pitch),r=Math.cos(pitch)
  const sun:V=[r*x,y,r*z],across:V=[z,0,-x],up:V=[-x*y,r,-z*y]
  return {sun,across,up}
}

// Fit a fixed orthographic footprint to a bounded environment. Align the
// long axis to the subject, keeping shadow texels stable across cameras.
export function fitSun(light:Lighting,geometry:Draw[]){
  const {sun,across:fallback}=lightBasis(light)
  const lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity]
  for(const d of geometry){
    const c=Math.abs(Math.cos(d.yaw??0)),s=Math.abs(Math.sin(d.yaw??0))
    const span=d.rotation?Array(3).fill(Math.hypot(...d.s)):[c*d.s[0]+s*d.s[2],d.s[1],s*d.s[0]+c*d.s[2]]
    for(let i=0;i<3;i++){
      lo[i]=Math.min(lo[i],d.p[i]-span[i]/2)
      hi[i]=Math.max(hi[i],d.p[i]+span[i]/2)
    }
  }
  if(!Number.isFinite(lo[0]))return
  const extent=hi.map((v,i)=>(v-lo[i])/2),center=lo.map((v,i)=>v+extent[i])
  const [x,y,z]=sun
  const axis:V=extent[2]>=extent[0]?[y,-x,0]:[0,z,-y]
  const length=Math.hypot(...axis)
  const across=length<1e-6?fallback:axis.map(v=>v/length) as V
  const [a,b,c]=across
  const up:V=[y*c-z*b,z*a-x*c,x*b-y*a]
  const half=(v:V)=>v.reduce((s,k,i)=>s+Math.abs(k)*extent[i],0)*1.12+1
  return {sun,across,up,center,width:half(across),height:half(up),depth:half(sun)}
}
