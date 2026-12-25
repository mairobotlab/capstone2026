const fs=require('fs'),path=require('path'),vm=require('vm'),assert=require('assert');
const src=fs.readFileSync(path.join(__dirname,'..','static','app.js'),'utf8');
const start=src.indexOf('// MOTION_REUSE_V11_START'),end=src.indexOf('// MOTION_REUSE_V11_END');
assert(start>=0 && end>start);
async function check(fail=false,alreadyBusy=false){
  const nodes=new Map(),calls=[];
  function node(){return {value:'C3_key10_motion_sequence_v11',style:{},classList:{add(){}},prepend(x){nodes.set(x.id,x);}};}
  const ctx={busy:alreadyBusy,URLSearchParams,encodeURIComponent,
    document:{getElementById:id=>nodes.get(id),createElement:node},
    $:id=>{if(!nodes.has(id))nodes.set(id,node());return nodes.get(id);},
    updateRun(){},hideError(){},showError(e){calls.push(['error',e]);},refreshHistory(){calls.push(['refresh']);},
    fetch:async(url,opt)=>{calls.push(['fetch',url,opt.method]);return {ok:!fail,json:async()=>fail?{error:'cache mismatch'}:{id:'new_job'}};},
    past:()=>true,waitFor:async(id,predicate)=>{assert.equal(id,'new_job');return {state:'done'};},
    play:async(id,s,animate)=>{calls.push(['play',id,animate]);}
  };
  vm.createContext(ctx);vm.runInContext(src.slice(start,end),ctx);
  vm.runInContext("attachReuseButton('old_job', {});",ctx);
  const button=nodes.get('reuseObservationsBtn');assert.equal(button.textContent,'관절 재사용 분석');
  await button.onclick();
  if(alreadyBusy){assert.equal(calls.length,0);return;}
  assert.equal(ctx.busy,false);assert.equal(button.disabled,false);
  assert(calls[0][1].includes('/api/jobs/old_job/reanalyze?model=C3_key10_motion_sequence_v11'));
  assert.equal(calls[0][2],'POST');
  if(fail){assert(calls.some(x=>x[0]==='error'&&x[1]==='cache mismatch'));assert(!calls.some(x=>x[0]==='play'));}
  else assert(calls.some(x=>x[0]==='play'&&x[1]==='new_job'));
}
(async()=>{await check();await check(true);await check(false,true);console.log('Reuse UI: 3 scenarios passed');})().catch(e=>{console.error(e);process.exitCode=1;});
