// One in-place cycle on the runner rig. Paths are relative to this file.
// Velocity is [left, forward] in metres per second. Set animation for multi-clip files.
type Gait={name:string,source:string,animation?:string,velocity:[number,number]}
export const gaits:Gait[]=[
  // {name:'Diagonal jog',source:'motions/diagonal.glb',velocity:[2.2,2.2]},
]

// Original SOMA captures are only needed to regenerate the included base pack.
type Capture={name:string,take:string,seconds:[number,number],speed:number,angle?:number,mirror?:boolean,clean?:boolean}
export const captures:Capture[]=[
  {name:'Walk',take:'mb-walk',seconds:[.85,1.32],speed:1.6},
  {name:'Jog',take:'mb-jog',seconds:[.58,.94],speed:3.15,clean:true},
  {name:'Sprint',take:'mb-sprint/252',seconds:[.4,.85],speed:5.55,clean:true},
  {name:'Step left',take:'shuffle',seconds:[.5,1.2],speed:1.75,angle:Math.PI/2},
  {name:'Step right',take:'shuffle',seconds:[.5,1.2],speed:1.75,angle:Math.PI/2,mirror:true},
  {name:'Backpedal',take:'back',seconds:[.55,1.16],speed:3.1,angle:Math.PI}
]
