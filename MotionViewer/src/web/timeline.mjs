// Exact recorded frames. Catch up ordinary states but display each boundary separately.
export function nextFrame(frames,index){return Math.min(index+1,frames.length-1);}
export function boundary(frames,index){return frames[index].phase==='terminal'||frames[index].phase==='reset';}
export function delayToNext(frames,index){
  if(index>=frames.length-1)return Infinity;
  return Math.max(0,frames[index+1].sim_time_s-frames[index].sim_time_s);
}
export function advance(frames,index,elapsed){
 while(index<frames.length-1){
  const delay=delayToNext(frames,index);
  if(elapsed+1e-10<delay)break;
  elapsed=Math.max(0,elapsed-delay);index=nextFrame(frames,index);
  if(boundary(frames,index))break;
 }
 return {index,elapsed};
}
