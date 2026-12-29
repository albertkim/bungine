export function normalizeRotation(q:Float32Array,i:number){
  const length=Math.hypot(q[i],q[i+1],q[i+2],q[i+3])
  if(!Number.isFinite(length)||length<1e-10)throw Error('Expected a nonzero finite quaternion')
  for(let k=0;k<4;k++)q[i+k]/=length
}

// Read all components before writing so either input can alias the output.
export function multiply(out:Float32Array, i:number, a:Float32Array, j:number, b:Float32Array, k:number, inverseA=false){
  const sign = inverseA ? -1 : 1
  const x = a[j]*sign, y = a[j+1]*sign, z = a[j+2]*sign, w = a[j+3]
  const X = b[k], Y = b[k+1], Z = b[k+2], W = b[k+3]
  const rx = w*X+x*W+y*Z-z*Y, ry = w*Y+y*W+z*X-x*Z
  const rz = w*Z+z*W+x*Y-y*X, rw = w*W-x*X-y*Y-z*Z
  out[i] = rx
  out[i+1] = ry
  out[i+2] = rz
  out[i+3] = rw
  normalizeRotation(out,i)
}

export function rotate(out:Float32Array, i:number, q:Float32Array, j:number, vector:Float32Array, k:number, inverse=false){
  const x = vector[k], y = vector[k+1], z = vector[k+2]
  const a = q[j], b = q[j+1], c = q[j+2], w = inverse ? -q[j+3] : q[j+3]
  const u = 2*(b*z-c*y), v = 2*(c*x-a*z), h = 2*(a*y-b*x)
  out[i] = x+w*u+b*h-c*v
  out[i+1] = y+w*v+c*u-a*h
  out[i+2] = z+w*h+a*v-b*u
}
