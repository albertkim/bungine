import {checkOutput,copyPose,createPose,layer,type BoneMask,type Pose,type Skeleton} from './core.ts'

export type PoseStage<C>={
  /** Human-readable name for diagnostics and stage snapshots. */
  name:string
  /** Optional bone mask enforcing which bones this stage owns. Omit for full-skeleton access. */
  mask?:BoneMask
  /** Preserve pose curves when masked (defaults to false so masked upper-body stages cannot alter contact curves). */
  curves?:boolean
  /** Optional per-frame predicate; stage is skipped when returning false. */
  enabled?(frame:C):boolean
  /** Apply stage mutations to `pose` given immutable frame context `frame`. */
  apply(pose:Pose,frame:C):void
  /** Optional reset callback for stateful stages. */
  reset?():void
}

export type PosePipeline<C>={
  readonly stages:readonly PoseStage<C>[]
  run(basePose:Pose,frame:C,out?:Pose,snapshots?:Map<string,Pose>):Pose
  reset():void
}

/** Composable, zero-allocation-per-tick pose pipeline with explicit stage ownership.
 * `basePose` is never mutated, preserving pre-procedural pose history for motion matching.
 * Stages with a `mask` run into an isolated scratch pose and merge strictly through their mask. */
export function createPosePipeline<C>(skeleton:Skeleton,stages:readonly PoseStage<C>[]):PosePipeline<C>{
  const list=[...stages]
  const scratch=createPose(skeleton)
  const fallback=createPose(skeleton)

  function run(basePose:Pose,frame:C,out=fallback,snapshots?:Map<string,Pose>):Pose{
    checkOutput(skeleton,basePose)
    checkOutput(skeleton,out)
    if(out!==basePose)copyPose(basePose,out)
    for(let i=0;i<list.length;i++){
      const stage=list[i]
      if(stage.enabled&&!stage.enabled(frame))continue
      if(stage.mask){
        copyPose(out,scratch)
        stage.apply(scratch,frame)
        layer(out,scratch,{mask:stage.mask,weight:1,curves:stage.curves??false},out)
      }else{
        stage.apply(out,frame)
      }
      if(snapshots){
        let snap=snapshots.get(stage.name)
        if(!snap){
          snap=createPose(skeleton)
          snapshots.set(stage.name,snap)
        }
        copyPose(out,snap)
      }
    }
    return out
  }

  function reset(){
    for(let i=0;i<list.length;i++)list[i].reset?.()
  }

  return {stages:list,run,reset}
}
