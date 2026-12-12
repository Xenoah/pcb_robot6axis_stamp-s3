import {Simulator,parse,normalizeProject,validReferences,type Project,type State} from './sim.ts';
import {makeDefaultConfig,configFrom,type Angles} from './motion.ts';
import {createView} from './view.ts';
import {Device,isPrivateDevice,targetURL} from './device.ts';
const $=<E extends HTMLElement=HTMLElement>(id:string)=>document.getElementById(id)! as E;
const b=(id:string)=>$<HTMLButtonElement>(id);
const input=(id:string)=>$<HTMLInputElement>(id);
const sel=(id:string)=>$<HTMLSelectElement>(id);
const area=(id:string)=>$<HTMLTextAreaElement>(id);
const dlg=(id:string)=>$<HTMLDialogElement>(id);
const on=(id:string,fn:()=>unknown)=>b(id).addEventListener('click',()=>{Promise.resolve().then(fn).catch(e=>report(explain(e),true));});
const txt=(id:string,s:string)=>{$(id).textContent=s;};
const show=(id:string,visible:boolean)=>{$(id).hidden=!visible;};
const esc=(s:unknown)=>String(s).replace(/[&<>"']/g,x=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[x]!));
const explain=(e:unknown)=>e instanceof Error?e.message:String(e);
const f=(v:unknown,d=1)=>typeof v==='number'&&Number.isFinite(v)?v.toFixed(d):'—';
const ownPage=location.protocol==='http:'&&isPrivateDevice(location.hostname);
const STORAGE='microrobot6:v1:project';
const LIVE_LIMIT=6144;
const METRICS=['X','Y','Z','ROLL','PITCH','YAW'];
let deviceGeometry=makeDefaultConfig();
let hw=false,online=false,remote:State|null=null,link='本体未接続',jog='joint',tab='jog',movingRequest=false,armPending=false;
const sim=new Simulator();
try{
  const str=localStorage.getItem(STORAGE);if(str)sim.import(JSON.parse(str));
}catch{/* local file policy or corrupt record: start clean */}
const get=()=>hw?(remote??{...sim.state,mode:'TEACH' as const,armed:false,stop_ok:false,power_good:false,position_known:false,status:'IDLE' as const,points:{},program:'',alarm:null,di:[],do:[]}):sim.state;
let deviceConfigSignature='';
const device=new Device(s=>{remote=s;
  const text=JSON.stringify(s.config??null);
  if(text!==deviceConfigSignature){
    if(s.config){try{
      const conf=s.config as {axes:unknown;profile:string};
      const q=(conf.axes as {min:number;max:number}[]).map(x=>(x.min+x.max)/2);
      deviceGeometry=configFrom({joints:conf.axes,start:q,tcp:[0,0,0],profile:conf.profile==='SCurve'?'s-curve':'trapezoid'});
    }catch{deviceGeometry=makeDefaultConfig();}}
    else deviceGeometry=makeDefaultConfig();
    deviceConfigSignature=text;
    area('fw-config').value=s.config?JSON.stringify(s.config,null,2):'';
  }armPending=s.pending_arm===true;refresh();}, (on,status)=>{
  online=on;link=status;if(!on){remote=null;armPending=false;movingRequest=false;}
  report(status,!on&&hw,false);refresh(true);
});
let timer=0;
type Entry={at:string;text:string;warn:boolean};
const history:Entry[]=[];
let lastAlarm:string|null=null;
const seenFirmwareAlarms=new Set<string>();
function report(s:string,warn=false,toast=true){
  const text=s.slice(0,260);
  if(history[0]?.text!==text){
    history.unshift({at:new Date().toLocaleTimeString('ja-JP',{hour12:false}),text,warn});
    if(history.length>32)history.pop();
    renderLog();
  }
  if(toast){
    txt('toast',text);show('toast',true);$('toast').classList.toggle('warn',warn);window.clearTimeout(timer);
    timer=window.setTimeout(()=>show('toast',false),3500);
  }
}
function renderLog(){
  $('logs').innerHTML=history.length?history.map(x=>`<div class="event ${x.warn?'warn':''}"><time>${esc(x.at)}</time><span>${esc(x.text)}</span></div>`).join(''):'<p class="hint">まだアラームはありません。</p>';
}
function pressed(id:string,v:boolean){const e=b(id);e.classList.toggle('selected',v);e.setAttribute('aria-pressed',String(v));}
let lastJog='',lastPoints='',lastIO='',lastViewing='';
let dirty=false,scriptBase='';
function refresh(force=false){
  const s=get(),known=!hw||!!remote?.position_known;
  const hasDevice=!hw||(online&&remote!==null);
  const idle=s.status==='IDLE', teach=s.mode==='TEACH', canEdit=hasDevice&&idle;
  const canPersist=canEdit&&(!hw||(!s.armed&&!s.power_good&&!armPending));
  const canMove=canEdit&&!movingRequest&&(!hw||(s.armed&&s.power_good&&s.stop_ok&&known));
  const canJog=canMove&&teach;
  const modeStatus=hw?(online?'実機接続':'実機未接続'):'オフライン SIM';
  txt('source-label',modeStatus);$('source').classList.toggle('disconnected',hw&&!online);
  txt('power',hw?(!remote?'サーボ電源：未確認':'サーボ電源：'+(s.power_good?'ON':'OFF')+(s.stop_ok?' / 外部停止：正常':' / 外部停止：開')):'サーボ電源：なし（シミュレーション）');
  txt('sensor',hw?'電源計測：'+(s.millivolts==null?'—':f(s.millivolts/1000,2)+' V')+' / '+(s.milliamps==null?'—':f(s.milliamps/1000,2)+' A'):'5 V系計測：実機接続時のみ');
  txt('run-status',s.status);$('run-status').classList.toggle('moving',s.status==='RUN');
  pressed('sim-view',!hw);pressed('device-view',hw);pressed('teach-mode',teach);pressed('auto-mode',!teach);
  b('teach-mode').disabled=b('auto-mode').disabled=!hasDevice;
  txt('position-note',hw?(known?'本体からの指令・実測なし':'本体の姿勢未確認'):'DH仮形状・エンコーダなし');
  show('sim-home',!hw);b('sim-home').disabled=!canJog;
  show('sim-settings',!hw);show('device-settings',hw);
  const auxReady=hw&&online&&s.servo_ports===12&&Array.isArray(s.aux);
  txt('aux-hold',hw?(s.power_hold??'補助ポート非対応のファームです。'):'補助6ポートは実機用。オフライン3D・運動学はJ1–J6です。');
  txt('aux-state',auxReady?s.aux!.map(a=>`PORT ${a.port}: ${a.enabled?'ON':'OFF'} / 指令 ${f(a.command_deg)}° / 実測 —`).join('\n'):'全補助出力 OFF / 実機未接続');
  b('aux-copy').disabled=!auxReady;b('aux-apply').disabled=!auxReady||!canPersist;
  const auxCanMove=auxReady&&canJog&&s.power_profile_ready===true;
  b('aux-enable').disabled=b('aux-move').disabled=!auxCanMove;b('aux-off').disabled=!auxReady;

   input('override').disabled=!hasDevice;
  if(document.activeElement!==$('override'))input('override').value=String(s.percent);
  txt('override-out',input('override').value+'%');
  if(force||s.axes.join(',')+s.pose.join(',')+known!==lastViewing){
    lastViewing=s.axes.join(',')+s.pose.join(',')+known;
    $('pose').innerHTML=METRICS.map((n,i)=>`<div class="metric"><span class="metric-name">${n}</span><strong data-pose="${i}">${known?f(s.pose[i]):'—'} <small>${i<3?'mm':'°'}</small></strong></div>`).join('');
    $('joints').innerHTML=s.axes.map((v,i)=>{
      const joint=sim.cfg.joints[i], pos=Math.min(100,Math.max(0,100*(v-joint.min)/(joint.max-joint.min)));
      const w=hw?50:pos;
      return `<div class="joint-card"><small>J${i+1} / CMD</small><strong data-joint="${i}">${known?f(v):'—'}°</strong><div class="joint-track"><i style="width:${known?w:0}%"></i></div><p>実測 ${s.actual_angles?esc(f(s.actual_angles[i]))+'°':'—'}</p></div>`;
    }).join('');
  }
  const jkey=jog+'/'+known+'/'+canJog+'/'+(jog==='joint'?s.axes:s.pose).map(x=>f(x)).join(',');
  if(force||lastJog!==jkey){
    const names=jog==='joint'?['J1','J2','J3','J4','J5','J6']:METRICS;
    const focused=(document.activeElement as HTMLElement)?.dataset?.focusJog;
    $('joglist').innerHTML=names.map((n,i)=>{
      const units=jog==='joint'||i>2?'°':' mm', value=known?f(jog==='joint'?s.axes[i]:s.pose[i])+' '+units:'—';
      const jogId=jog==='joint'?i+1:i;
      return `<div class="jog-row"><button aria-label="${n} マイナス" data-focus-jog="${i}-" data-jog="${jogId}" data-sign="-1" ${canJog?'':'disabled'}>−</button><div class="jog-val"><strong>${n}</strong><span>${esc(value)}</span></div><button aria-label="${n} プラス" data-focus-jog="${i}+" data-jog="${jogId}" data-sign="1" ${canJog?'':'disabled'}>+</button></div>`;
    }).join('');
    if(focused&&canJog)$('joglist').querySelector<HTMLElement>('[data-focus-jog="'+focused+'"]')?.focus({preventScroll:true});
    lastJog=jkey;
  }
  pressed('joint-frame',jog==='joint');pressed('cart-frame',jog==='cart');
  show('frame-wrap',jog==='cart'); txt('step-unit',jog==='joint'?'° / クリック':'mm または ° / クリック');
  const pts=Object.entries(s.points??{}).sort(([a],[b])=>Number(a)-Number(b));
  txt('point-count',pts.length+' / 64');
  b('capture').disabled=!canJog;
  const pkey=JSON.stringify(pts)+'/'+canJog+'/'+canEdit+'/'+teach+'/'+canPersist;
  if(force||lastPoints!==pkey){
    const editable=canEdit; const pointEdit=editable&&(hw?canPersist:teach);
    $('points').innerHTML=pts.length?pts.map(([i,q])=>`<div class="point"><div class="row"><strong class="mono">P[${esc(i)}]</strong><div class="button-row"><button aria-label="P[${esc(i)}] 呼び出し" data-point="goto" data-id="${esc(i)}" ${canJog?'':'disabled'}>呼び出し</button><button aria-label="P[${esc(i)}] 編集" data-point="edit" data-id="${esc(i)}" ${pointEdit?'':'disabled'}>編集</button><button aria-label="P[${esc(i)}] 削除" data-point="remove_point" data-id="${esc(i)}" ${editable?'':'disabled'}>削除</button></div></div><p>${q.map(v=>esc(f(v,2))+'°').join(' · ')}</p></div>`).join(''):'<p class="hint">教示点を登録するとここに表示されます。</p>';
    lastPoints=pkey;
  }
  if(!dirty&&s.program!==scriptBase){area('script').value=s.program;scriptBase=s.program;}
  $( 'script').toggleAttribute('readonly',!canEdit);b('apply-program').disabled=!canEdit;
  b('run').disabled=!canMove||teach||dirty;
  b('step').disabled=teach||dirty||(!canMove&&!(hasDevice&&s.status==='PAUSED'&&(!hw||(s.armed&&s.power_good&&s.stop_ok&&known))));
  b('pause').disabled=s.status!=='RUN'||!hasDevice||(hw&&teach);
  b('resume').disabled=s.status!=='PAUSED'||!hasDevice||(hw&&teach);
  txt('line-number',s.line?'LINE '+s.line:'—');
  txt('script-status',dirty?'編集内容を適用してから運転してください。':'停止状態で適用。AUTOで連続実行、または1命令ずつ実行。');
  const ioKey=[...s.di,...s.do].join(',')+hasDevice+idle;
  if(force||lastIO!==ioKey){
    for(const k of ['di','do'] as const){
      $(k).innerHTML=Array.from({length:16},(_,i)=>`<button class="${s[k][i]?'active':''}" data-io="${k}" data-i="${i+1}" aria-pressed="${s[k][i]?'true':'false'}" ${hasDevice&&(k==='di'||idle)?'':'disabled'}>${k.toUpperCase()} ${String(i+1).padStart(2,'0')} / ${s[k][i]?'ON':'OFF'}</button>`).join('');
    }
    lastIO=ioKey;
  }
  for(const a of ['local-save','local-load','import'])b(a).disabled=!canPersist;
  b('export').disabled=!canEdit;
  area('fw-config').readOnly=!canPersist||!remote?.config;
  b('apply-fw-config').disabled=!canPersist||!remote?.config;
  b('copy-fw-config').disabled=!remote?.config;
  b('wifi').disabled=!hw||!canPersist;
  b('ota').disabled=!hw||!canEdit||s.power_good||s.armed||s.stop_ok||!input('ota-confirm').checked||!!b('ota').dataset.busy;
  if(hw&&s.alarm_history){
    for(const a of [...s.alarm_history].reverse()){
      if(typeof a!=='string'||seenFirmwareAlarms.has(a))continue;
      seenFirmwareAlarms.add(a);report('本体の履歴：'+a,true,false);
      if(seenFirmwareAlarms.size>128)seenFirmwareAlarms.delete(seenFirmwareAlarms.values().next().value!);
    }
  }
  if(s.alarm&&s.alarm!==lastAlarm)report(s.alarm,true,false);
  lastAlarm=s.alarm;
  const box=$('arm-note'), armAllowed=hasDevice&&canEdit&&!s.armed&&!s.power_good&&!armPending&&s.stop_ok;
  const stateMode=hw?(online?(s.power_good?'ON':armPending?'PENDING':'OFF'):'LINK'):'SIM';
  const arKey=stateMode+canEdit+armAllowed+s.stop_ok+!!s.armed;
  if(force||box.dataset.key!==arKey){
    if(!hw)box.innerHTML='<strong>シミュレーション中</strong><span>この画面の操作でサーボ電源は入りません。</span>';
    else if(!online)box.innerHTML='<strong>実機未接続</strong><span>'+esc(link)+'</span><button id="open-link">接続を開く</button>';
    else if(s.power_good)box.innerHTML='<strong>サーボ電源 ON</strong><span>動作範囲から離れて操作。非常時は筐体の外部停止を使用。</span><button id="disarm">DISARM</button>';
    else if(armPending||s.armed)box.innerHTML='<strong>物理 ARM 待ち</strong><span>実際の姿勢を確認し、筐体の ARM ボタンを押す。触れないでください。</span><button id="disarm">取消</button>';
    else box.innerHTML='<strong>サーボ電源 OFF</strong><span>'+(!s.stop_ok?'外部停止を確認してください。解除しても自動では動きません。':'起動姿勢を指定し、筐体の ARM で有効化します。モードを変えると再 ARM が必要です。')+'</span><button id="arm" '+(armAllowed?'':'disabled')+'>ARM 手順</button><button id="unlink">切断</button>';
    box.dataset.key=arKey;box.classList.toggle('alert',hw);
  }
}
let view:ReturnType<typeof createView>|null=null;
try{view=createView($('viewport'));}catch{show('no-3d',true);b('view-home').disabled=true;}
let lastFrame=0,lastRefresh=0;
function frame(now:number){
  if(lastFrame&&!hw){
    // Keep motion time predictable even if 3D runs on a slow software renderer.
    let dt=Math.min(0.25,(now-lastFrame)/1000);
    while(dt>0.0001){const step=Math.min(dt,0.05);sim.tick(step);dt-=step;}
  }
  lastFrame=now;
  if(now-lastRefresh>=50){lastRefresh=now;refresh();}
  if(view){
    const s=get();
    if(!hw||remote)view.sync(s.axes,hw?deviceGeometry:sim.cfg);
    if(!document.hidden)view.draw();
  }
  requestAnimationFrame(frame);
}

async function act(op:string,args:Record<string,unknown>={},moving=false){
  if(moving&&movingRequest)throw Error('前の指令が処理中です。');
  if(moving){movingRequest=true;refresh();}
  try{if(hw)await device.act(op,args);else sim.act(op,args);}
  finally{if(moving)movingRequest=false;}
  refresh(true);
}
async function uploadProgram(){
  const program=area('script').value;
  if(hw&&new TextEncoder().encode(program).length>LIVE_LIMIT)throw Error('本体のプログラムは6,144バイトまでです。');
  validReferences(parse(program),get().points);
  await act('program',{program});
  dirty=false;scriptBase=program;refresh();report('プログラムを適用しました。');
}
function currentProject():Project{
  const s=get();return {points:s.points,program:dirty?area('script').value:s.program};
}
function exportProject(value:unknown){
  const u=URL.createObjectURL(new Blob([JSON.stringify(value,null,2)+'\n'],{type:'application/json'}));
  const a=document.createElement('a');a.href=u;a.download='microrobot6-project.json';
  document.body.append(a);a.click();a.remove();window.setTimeout(()=>URL.revokeObjectURL(u),10000);
}
function argsFor(q:number[],prefix:string){
  return q.map((v,i)=>`<label class="stack">J${i+1} (°)<input id="${prefix}${i}" type="number" step="any" min="-180" max="180" required value="${esc(f(v,3))}"></label>`).join('');
}
const readAxes=(prefix:string)=>Array.from({length:6},(_,i)=>input(prefix+i).valueAsNumber) as Angles;
async function importProject(raw:unknown){
  const p=normalizeProject(raw);
  if(hw){
    if(p.program.trim()&&new TextEncoder().encode(p.program).length>LIVE_LIMIT)throw Error('本体のプログラムは6,144バイトまでです。');
    if(Object.keys(p.points).length>64)throw Error('本体に登録できる点は64個までです。');
    // Offline configurations must not silently alter real machine calibration.
    await act('import',{project:p});
  } else await act('import',{project:raw});
  dirty=false;scriptBase='';area('script').value=get().program;refresh(true);report('教示点とプログラムを読み込みました。');
}
function showLink(){
  show('token-field',ownPage);show('device-address-field',!ownPage);input('device-token').value='';
  txt('connection-go',ownPage?'制御接続する':'本体ページを開く');
  if(!dlg('connection').open)dlg('connection').showModal();
}
function useSim(){
  if(hw){device.close('シミュレーションに戻りました。');hw=false;remote=null;armPending=false;dirty=false;scriptBase='';refresh(true);}
}
on('sim-view',async()=>{
  if(hw&&device.ready)try{await device.act('disarm');}catch{/* heartbeat stops held motion */}
  useSim();
});
on('device-view',()=>{if(!hw||!online) showLink();});
on('connection-cancel',()=>dlg('connection').close());
$('connection-form').addEventListener('submit',e=>{
  e.preventDefault();
  (async()=>{
    if(!ownPage){const u=targetURL(input('device-address').value);window.location.assign(u.href);return;}
    const token=input('device-token').value; input('device-token').value='';
    dlg('connection').close();
    if(!hw)sim.act('stop');
    hw=true;dirty=false;scriptBase='';area('script').value='';refresh(true);
    await device.connect(token);
  })().catch(err=>report(explain(err),true));
});
on('stop',async()=>{
  if(hw&&!online){report('本体に停止を送れません。筐体の外部停止を使ってください。',true);return;}
  try{await act('stop');report(hw?'ソフト停止要求を受理。非常時には外部停止を使用。':'シミュレーションを停止しました。',true);}
  catch(e){if(hw){device.close('停止の応答なし。外部停止を使用してください。');report('停止の応答なし。筐体の外部停止を使ってください。',true);} else throw e;}
});
on('view-home',()=>view?.home());
on('teach-mode',()=>act('mode',{mode:'TEACH'}));on('auto-mode',()=>act('mode',{mode:'AUTO'}));
on('joint-frame',()=>{jog='joint';refresh(true);});on('cart-frame',()=>{jog='cart';refresh(true);});
on('sim-home',()=>act('start_pose'));
input('override').addEventListener('input',()=>txt('override-out',input('override').value+'%'));
input('override').addEventListener('change',()=>act('override',{percent:input('override').valueAsNumber}).catch(e=>report(explain(e),true)));
$('joglist').addEventListener('click',e=>{
  const x=(e.target as Element).closest<HTMLButtonElement>('[data-jog]');if(!x)return;
  const axis=Number(x.dataset.jog), delta=Number(x.dataset.sign)*Number(sel('step-size').value), frame=sel('frame').value;
  act(jog==='joint'?'joint_jog':'cart_jog',{axis,delta,...(jog==='cart'?{frame}:{})},true).catch(e=>report(explain(e),true));
});
on('capture',async()=>{
  const point=input('pid').valueAsNumber;
  if(!Number.isInteger(point)||point<1||point>999)throw Error('P番号は 1〜999 の整数です。');
  const exists=!!get().points[point];
  if(exists&&!confirm('P['+point+'] を現在の指令位置で上書きしますか？'))return;
  await act('teach',{point});report('P['+point+'] を登録しました。');
});
let editing=0;
$('points').addEventListener('click',e=>{
  const x=(e.target as Element).closest<HTMLButtonElement>('[data-point]');if(!x?.dataset.id)return;
  const point=Number(x.dataset.id),op=x.dataset.point!;
  if(op==='edit'){editing=point;txt('point-title','P['+point+'] を編集');$('point-axis').innerHTML=argsFor(get().points[point],'pt');dlg('point-dialog').showModal();return;}
  if(op==='remove_point'&&!confirm('P['+point+'] を削除しますか？'))return;
  act(op,{point},op==='goto').catch(e=>report(explain(e),true));
});
on('point-cancel',()=>dlg('point-dialog').close());
$('point-form').addEventListener('submit',e=>{
  e.preventDefault();
  const axes=readAxes('pt');if(!axes.every(v=>Number.isFinite(v)&&Math.abs(v)<=180)){report('角度を確認してください。',true);return;}
  const go=async()=>{
    if(!hw)sim.setPoint(editing,axes);
    else{
      const {points,program}=get();
      const p=normalizeProject({points:{...points,[editing]:axes},program});
      await act('import',{project:p});
    }
    dlg('point-dialog').close();refresh(true);report('P['+editing+'] を更新しました。');
  };
  go().catch(e=>report(explain(e),true));
});
area('script').addEventListener('input',()=>{dirty=area('script').value!==scriptBase;refresh();});
on('apply-program',uploadProgram);
on('run',()=>act('run',{},true));on('step',()=>act('step',{},true));on('pause',()=>act('pause'));on('resume',()=>act('resume'));
for(const k of ['di','do'] as const)$(k).addEventListener('click',e=>{
  const x=(e.target as Element).closest<HTMLButtonElement>('[data-i]');if(!x)return;
  const index=Number(x.dataset.i);
  act('set_'+k,{index,value:!get()[k][index-1]}).catch(e=>report(explain(e),true));
});
on('local-save',async()=>{
  if(dirty)await uploadProgram();
  if(hw)await act('save');else localStorage.setItem(STORAGE,JSON.stringify(sim.export()));
  report(hw?'本体Flashに保存しました。':'このブラウザーに保存しました。');
});
on('local-load',async()=>{
  if(hw){await act('load'); dirty=false;scriptBase='';refresh(true);report('本体Flashから読み込みました。');}
  else{
    const s=localStorage.getItem(STORAGE);if(!s)throw Error('このブラウザーの保存データはありません。');
    await importProject(JSON.parse(s));
  }
});
on('export',()=>{
  const project=currentProject();
  exportProject(hw?{format:'micro-robot-6',version:1,...project}:{...sim.export(),...project});
  report('JSONを出力しました。');
});
on('import',()=>{input('import-file').value='';input('import-file').click();});
input('import-file').addEventListener('change',async()=>{
  try{
    const file=input('import-file').files?.[0];if(!file)return;
    if(file.size>512*1024)throw Error('JSONは512 KiBまでです。');
    if(confirm('現在の教示点とプログラムを置き換えますか？'))await importProject(JSON.parse(await file.text()));
  }catch(e){report(explain(e),true);}
});
area('config').value=JSON.stringify(sim.cfg,null,2);
on('reset-config',()=>{area('config').value=JSON.stringify(makeDefaultConfig(),null,2);});
on('apply-config',()=>{if(hw)throw Error('シミュレーター専用設定です。');sim.setConfig(JSON.parse(area('config').value));refresh(true);report('仮形状を更新しました。');});
on('copy-fw-config',()=>{if(remote?.config)area('fw-config').value=JSON.stringify(remote.config,null,2);});
on('apply-fw-config',async()=>{
  if(!hw||!remote||remote.armed||remote.power_good||remote.pending_arm||remote.status!=='IDLE')throw Error('先にサーボ電源を切ってください。');
  const config=JSON.parse(area('fw-config').value) as {axes:unknown;profile:string};
  if(!Array.isArray(config.axes)||config.axes.length!==6||!['SCurve','Trapezoid'].includes(config.profile))throw Error('関節と加減速の設定を確認してください。');
  const q=config.axes.map(x=>(x.min+x.max)/2);
  configFrom({joints:config.axes,profile:config.profile==='SCurve'?'s-curve':'trapezoid',start:q,tcp:[0,0,0]});
  if(!confirm('本体のDH・PWM校正値を変更しますか？サーボの可動範囲に影響します。'))return;
  await act('import',{project:{points:remote.points,program:remote.program,config}});
  report('実機の設定をRAMに適用しました。保持する場合はサーボ電源OFFのまま保存してください。');
});
on('aux-copy',()=>{
 const a=remote?.aux?.find(a=>a.port===Number(sel('aux-port').value));if(!a)throw Error('補助ポートがありません。');
 const {configured,min,max,deg_s,low_us,high_us,pwm_direction}=a;
 area('aux-config').value=JSON.stringify({configured,min,max,deg_s,low_us,high_us,pwm_direction},null,2);
});
on('aux-apply',async()=>{
 if(!hw||!online)throw Error('本体接続が必要です。');
 await act('aux_config',{port:Number(sel('aux-port').value),config:JSON.parse(area('aux-config').value)});
 report('補助校正をRAMに適用しました。保存は電源OFFで別操作してください。');
});
for(const [id,op] of [['aux-enable','aux_enable'],['aux-move','aux_move'],['aux-off','aux_disable']])on(id,async()=>{
 if(!hw||!online)throw Error('本体接続が必要です。');
 await act(op,{port:Number(sel('aux-port').value),angle:Number(input('aux-angle').value),pose_confirmed:input('aux-confirm').checked});
 input('aux-confirm').checked=false;
});
on('wifi',async()=>{
  const ap_only=input('ap-only').checked, ssid=input('ssid').value, password=input('password').value;
  if(!ap_only&&(!ssid.trim()||new TextEncoder().encode(ssid).length>32))throw Error('SSIDは1〜32バイトです。');
  if(!ap_only&&(new TextEncoder().encode(password).length<8||new TextEncoder().encode(password).length>63))throw Error('パスワードは8〜63バイトです。');
  if(!confirm('本体へ Wi-Fi 設定を保存しますか？再起動で反映されます。'))return;
  await act('wifi',{ap_only,ssid,password});input('password').value='';report('保存しました。Wi-Fi設定は本体の通常再起動後に反映します。');
});
input('ota-confirm').addEventListener('change',()=>refresh(true));
on('ota',async()=>{
  if(!hw||!remote||remote.armed||remote.power_good||remote.stop_ok||remote.status!=='IDLE'||!input('ota-confirm').checked)throw Error('外部停止を開いてサーボ電源を切ってください。');
  const file=input('ota-file').files?.[0];if(!file)throw Error('アプリの .bin を指定してください。');
  if(!confirm(file.name+' を本体に書き込みますか？'))return;
  // Stop new writes while busy; power remains guarded by the separate physical stop.
  const k=b('ota');k.dataset.busy='true';input('ota-confirm').checked=false;k.disabled=true;
  try{await device.ota(file);report('書き込みを確認。外部停止を開いたまま本体を通常再起動してください。');}
  finally{delete k.dataset.busy;refresh(true);}
});
on('clear-log',()=>{history.length=0;renderLog();});
$('arm-note').addEventListener('click',e=>{
  const id=(e.target as Element).closest<HTMLButtonElement>('button')?.id;
  if(id==='open-link')showLink();
  if(id==='unlink')device.close();
  if(id==='disarm')act('disarm').then(()=>{armPending=false;refresh(true);}).catch(e=>report(explain(e),true));
  if(id==='arm'){
    input('arm-confirm').checked=false;
    // Do not prefill a measured posture: require an entry for all six axes.
    $('arm-axis').innerHTML=argsFor([0,0,0,0,0,0],'am').replace(/value="0\.000"/g,'placeholder="確認した角度"');
    dlg('arm-dialog').showModal();
  }
});
on('arm-cancel',()=>dlg('arm-dialog').close());
$('arm-form').addEventListener('submit',e=>{
  e.preventDefault();
  const axes=readAxes('am');
  if(!input('arm-confirm').checked||!axes.every(Number.isFinite)){report('実際の起動姿勢を確認し、6軸を入力してください。',true);return;}
  act('arm',{pose_confirmed:true,axes},true).then(()=>{
    armPending=!remote?.power_good;dlg('arm-dialog').close();refresh(true);report('ARM 要求を受理。筐体の ARM ボタンを別途押してください。');
  }).catch(e=>report(explain(e),true));
});
(document.querySelector('.tabs')!).addEventListener('click',e=>{
  const key=(e.target as Element).closest<HTMLElement>('[data-tab]')?.dataset.tab;if(!key)return;
  tab=key;
  for(const x of document.querySelectorAll<HTMLElement>('[data-tab]'))x.setAttribute('aria-selected',String(x.dataset.tab===tab));
  for(const x of document.querySelectorAll<HTMLElement>('[data-page]'))x.hidden=x.dataset.page!==tab;
  refresh(true);
});
document.addEventListener('visibilitychange',()=>{if(hw&&device.ready&&document.hidden)device.close('画面が非表示になり、制御接続を解除しました。');});
window.addEventListener('pagehide',()=>{if(hw&&device.ready)device.close();});
renderLog();refresh(true);
requestAnimationFrame(frame);
