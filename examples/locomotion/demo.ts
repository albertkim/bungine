import type {Gait,MoveInput} from './controller.ts'

export const duration=24*60
const radians=Math.PI/180
function move(gait:Gait,degrees:number):MoveInput{
  return {x:Math.sin(degrees*radians),z:Math.cos(degrees*radians),gait}
}

export function demo(tick:number):MoveInput{
  const t=tick/60
  const still:MoveInput={x:0,z:0,gait:'walk'}
  if(t<1)return still
  if(t<2.58)return move('walk',Math.max(0,t-2.05)*46)
  if(t<3.08)return move('walk',115)
  if(t<4)return move('walk',-65)
  if(t<5.8)return still
  if(t<8.2)return {...still,facingYaw:115*radians}
  if(t<10.95)return move('run',115-Math.max(0,t-10)*52)
  if(t<12.05)return move('run',-24)
  if(t<13.5)return move('run',156)
  if(t<16.1)return move('sprint',156+Math.max(0,t-15)*44)
  if(t<17.18)return move('sprint',294)
  if(t<19)return move('sprint',114)
  return still
}
