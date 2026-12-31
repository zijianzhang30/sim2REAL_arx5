'use strict';
const $ = id => document.getElementById(id);
let latest=null, selection=null, sent=null, last=0;
const names={left:'左臂',right:'右臂'};
const warnings={left_self:'左臂自身干涉',right_self:'右臂自身干涉',arms_close:'双臂过近',left_gripper_not_near_closed:'左夹爪开度异常',right_gripper_not_near_closed:'右夹爪开度异常'};
const phaseNames={inspect_only:'手动面板 · 仅查看实测姿态',idle:'未进入手动模式',checking:'终端正在检查',ready:'手动模式 · 等待提议',review:'请在现场终端复核',submitting:'正在核对工作站回执',settled:'已到位，正在复测',expired:'提议窗口已过期',blocked:'当前条件不满足'};
function clearChoice(){ selection=null; document.querySelectorAll('.chosen').forEach(el=>el.classList.remove('chosen')); $('selected').textContent='请选择调整方向'; update(); }
function update(){
 const s=latest?.session;
 $('send').disabled=!(selection&&s?.phase==='ready'&&s.nonce&&s.nonce!==sent&&s.nonce===selection.nonce&&Date.now()-last<2200&&!document.hidden);
}
for(const axis of ['X','Y','Z','RX','RY','RZ']) for(const sign of [-1,1]){
 const b=document.createElement('button'); b.textContent=axis+(sign<0?' −':' +'); $('axes').appendChild(b);
 b.onclick=()=>{clearChoice(); b.classList.add('chosen'); const arm=$('arm').value, linear=axis.length===1;
 const delta=sign*parseInt($(linear?'mm':'deg').value,10);
 selection={nonce:latest?.session.nonce,proposal:{arm,axis,delta}};
 $('selected').textContent=names[arm]+'　'+axis+'　'+(delta>0?'+':'')+delta+(linear?' mm':'°'); update();};
}
for(const id of ['arm','mm','deg']) $(id).onchange=clearChoice;
function card(a,r){
 const deviation=Number.isFinite(r.reference_error)?'<p>与准备位最大单关节偏差　'+r.reference_error.toFixed(1)+'°</p>':'';
 const link=r.links?' · 连杆 '+r.links.join(' / '):'';
 return '<article class="'+(r.gap<0?'warn':'')+'"><div class="row"><h2>'+names[a]+'　<small>'+(a==='left'?'can1 · 画面右侧':'can0 · 画面左侧')+'</small></h2><b>'+(r.mode==='holding'?'静止保持':'未使能')+'</b></div><div class="metric">'+(r.gap>=50?'≥50':r.gap.toFixed(2))+' mm</div><small>自身最小净空'+link+'</small><p>TCP XYZ　'+r.xyz.join('　')+' mm</p>'+deviation+'<div class="joints">'+r.joints.map((v,i)=>'<div><small>J'+(i+1)+'</small><br>'+v+'°</div>').join('')+'</div></article>';
}
async function poll(){
 try{
  const res=await fetch('/status',{signal:AbortSignal.timeout(1600)});if(!res.ok)throw Error();
  const data=await res.json();if(latest?.session.nonce!==data.session.nonce){clearChoice(); if(data.session.phase==='ready'||data.session.phase==='idle')$('response').textContent='';}
  latest=data; last=Date.now(); $('stamp').textContent='实测更新　'+data.stamp;
  $('cards').innerHTML=card('left',data.arms.left)+card('right',data.arms.right);
  $('notice').className=data.warnings.length?'warn':'';
  $('phase').textContent=phaseNames[data.session.phase]||'不可用';
  $('detail').textContent=data.warnings.length?'手动运动已锁定。'+data.warnings.map(w=>warnings[w]||w).join(' · '):data.session.phase==='inspect_only'?'未进入静止保持，网页只读。不会自动使能或切换到实验。':'网页不能使能或直接执行动作。仅在现场手动会话内接收提议。';
 }catch{latest=null;clearChoice();$('phase').textContent='反馈不可用或双臂未停稳';$('cards').replaceChildren();$('stamp').textContent='已暂停';$('detail').textContent='请查看现场工作站。不可依据过期读数操作。';$('notice').className='warn';}
 update(); setTimeout(poll,800);
}
$('send').onclick=async()=>{
 update(); if($('send').disabled)return;
 const request=selection; sent=request.nonce;clearChoice();$('response').textContent='正在提交单步提议…';
 try{
  const r=await fetch('/proposal',{method:'POST',headers:{'Content-Type':'application/json','X-Panel-Key':document.querySelector('meta[name=panel-key]').content},body:JSON.stringify(request),signal:AbortSignal.timeout(2500)});
  $('response').textContent=r.ok?'已提交到现场终端，尚未批准。请核对终端记录。':'提议未接收，检查手动会话。';
 }catch{$('response').textContent='提交状态未知，请查看终端，勿重复提交。';}
};
document.addEventListener('visibilitychange',clearChoice); setInterval(update,500);poll();
