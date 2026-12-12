import {type Angles,type Config,fk,rpy,ik,ikError,cartTarget,inLimits,planJoint,planLinear,profile,blendQ,makeDefaultConfig,configFrom} from './motion.ts';

export type Mode = 'TEACH'|'AUTO';
export type State = {
  type:'state'; mode:Mode; axes:Angles; pose:number[]; armed:boolean;stop_ok:boolean;power_good:boolean;
  position_known:boolean;status:'IDLE'|'RUN'|'PAUSED';alarm:string|null;millivolts:number|null;milliamps:number|null;
  points:Record<string,Angles>;program:string;di:boolean[];do:boolean[];percent:number;
  servo_ports?:number; power_profile_ready?:boolean; power_hold?:string;
  aux?:{port:number;configured:boolean;enabled:boolean;command_deg:number|null;target_deg:number|null;actual_deg:null;min:number;max:number;deg_s:number;low_us:number;high_us:number;pwm_direction:number}[];
  actual_angles?:Angles|null; line?:number|null; pending_arm?:boolean; config?:unknown; alarm_history?:string[];
};
export type Project = {points:Record<string,Angles>;program:string};
export type Exported = Project & {format:'micro-robot-6';version:1;config?:Config};
type Op =
  | {line:number;kind:'J'|'L';point:number;speed:number}
  | {line:number;kind:'WAIT';seconds:number}
  | {line:number;kind:'WAIT_DI'|'DO';index:number;value:boolean}
  | {line:number;kind:'JMP'|'LBL';label:number}
  | {line:number;kind:'END'};
export type Program = {ops:Op[];labels:Map<number,number>};
export const DEFAULT_PROGRAM='; プログラム例（座標は仮のモデル用）\nJ P[1] 30% FINE\nL P[2] 50mm/s FINE\nWAIT 1.0\nDO[1]=ON\nWAIT DI[1]=ON\nDO[1]=OFF\nEND';
const points = () => ({'1':[6,-1,3,0,0,0] as Angles,'2':[9,-2,5,0,0,0] as Angles});
const no = (x:unknown):number => (typeof x==='number'&&Number.isFinite(x))?x:NaN;
const num = (x:unknown,lo:number,hi:number,hint:string):number=>{const k=no(x);if(!(k>=lo&&k<=hi))throw Error(hint);return k;};
const idx=(x:unknown,hi:number)=>{const n=num(x,1,hi,'番号が範囲外です。');if(!Number.isInteger(n))throw Error('番号は整数で指定してください。');return n;};
const clone=<T,>(x:T):T=>structuredClone(x);
export function parse(source:unknown):Program {
  if(typeof source!=='string'||new TextEncoder().encode(source).length>6144) throw Error('プログラムは6,144バイトまでです。');
  const ops:Op[]=[], labels=new Map<number,number>();
  const lines=source.split(/\r?\n/);
  for(let i=0;i<lines.length;i++){
    const line=i+1,s=lines[i].replace(/[;#].*$/,'').trim().toUpperCase();
    if(!s)continue;
    if(new TextEncoder().encode(s).length>150||ops.length>=256)throw Error(line+'行目：長すぎます。上限は1行150バイト、256命令です。');
    let m:RegExpMatchArray|null, op:Op;
    try {
      if((m=s.match(/^([JL])\s+P\[(\d+)\]\s+(\d+(?:\.\d+)?)\s*(%|MM\/S)\s+FINE$/))){
        const kind=m[1] as 'J'|'L';
        if((kind==='J'&&m[4]!=='%')||(kind==='L'&&m[4]!=='MM/S'))throw Error('J は %、L は mm/s です。');
        op={line,kind,point:idx(Number(m[2]),999),speed:num(Number(m[3]),1,kind==='J'?100:150,'速度が範囲外です。')};
      } else if((m=s.match(/^WAIT\s+(\d+(?:\.\d+)?)$/)))op={line,kind:'WAIT',seconds:num(Number(m[1]),0,600,'WAIT は0～600秒です。')};
      else if((m=s.match(/^(WAIT\s+DI|DO)\[(\d+)\]\s*=\s*(ON|OFF)$/)))op={line,kind:m[1]==='DO'?'DO':'WAIT_DI',index:idx(Number(m[2]),16),value:m[3]==='ON'};
      else if((m=s.match(/^(JMP\s+)?LBL\[(\d+)\]$/))){
        const label=idx(Number(m[2]),999);
        if(!m[1]){
          if(labels.has(label))throw Error('ラベルが重複しています。');
          labels.set(label,ops.length);
        }
        op={line,kind:m[1]?'JMP':'LBL',label};
      } else if(s==='END')op={line,kind:'END'};
      else throw Error('認識できない命令です。');
    }catch(e){throw Error(line+'行目：'+(e as Error).message);}
    ops.push(op);
  }
  if(!ops.some(op=>op.kind==='END'))throw Error('プログラムに END がありません。');
  for(const op of ops)if(op.kind==='JMP'&&!labels.has(op.label))throw Error(op.line+'行目：ラベルが定義されていません。');
  return {ops,labels};
}

export function normalizeProject(input:unknown,c?:Config):Project{
  const x=input as Project;
  if(!x||typeof x!=='object'||!x.points||typeof x.points!=='object'||Array.isArray(x.points))throw Error('教示点の形式が正しくありません。');
  const out:Record<string,Angles>=Object.create(null);
  if(Object.keys(x.points).length>64)throw Error('教示点は64点までです。');
  for(const [id,q] of Object.entries(x.points)){
    if(!/^[1-9][0-9]{0,2}$/.test(id)||!Array.isArray(q)||q.length!==6||
      !q.every(v=>typeof v==='number'&&Number.isFinite(v)&&Math.abs(v)<=180)||(c&&!inLimits(q,c))) throw Error('P['+id+'] の角度が範囲外です。');
    out[id]=[...q];
  }
  validReferences(parse(x.program),out);
  return {points:out,program:x.program};
}
export function validReferences(p:Program, table:Record<string,Angles>){
  for(const op of p.ops)if((op.kind==='J'||op.kind==='L')&&!table[op.point])throw Error(op.line+'行目：P['+op.point+'] が登録されていません。');
}
type Work={q:Angles[];duration:number;elapsed:number};
export class Simulator {
  cfg=makeDefaultConfig();
  private axes=clone(this.cfg.start);
  private points:Record<string,Angles>=points();
  private program=DEFAULT_PROGRAM;
  private mode:Mode='TEACH';
  private percent=60;
  private di:boolean[]=Array(16).fill(false);
  private dio:boolean[]=Array(16).fill(false);
  private pause=false;
  private cursor=0;
  private engine:Program|null=null;
  private running=false;
  private once=false;
  private work:Work|null=null;
  private waitUntil=0;
  private waitingDI:{index:number;value:boolean;time:number}|null=null;
  private alarm:string|null=null;
  private executed=0;
  constructor(previous?:unknown){if(previous)this.import(previous);}
  get state():State{
    const {tcp}=fk(this.axes,this.cfg);
    return {type:'state',mode:this.mode,axes:clone(this.axes),pose:[...tcp.position,...rpy(tcp.rotation)],armed:false,stop_ok:true,power_good:false,
      position_known:true,status:this.pause?'PAUSED':this.running||this.work?'RUN':'IDLE',alarm:this.alarm,millivolts:null,milliamps:null,
      points:clone(this.points),program:this.program,di:[...this.di],do:[...this.dio],percent:this.percent,actual_angles:null,
      line:this.running&&this.engine?this.engine.ops[this.cursor]?.line??null:null};
  }
  export():Exported{return {format:'micro-robot-6',version:1,config:clone(this.cfg),points:clone(this.points),program:this.program};}
  import(input:unknown){
    const cfg=(input as Exported)?.config;
    const c=cfg?configFrom(cfg):this.cfg;
    const p=normalizeProject(input,c);
    this.abort(true);this.cfg=c;this.axes=clone(c.start);this.points=p.points;this.program=p.program;
  }
  setConfig(config:unknown){
    if(this.isBusy())throw Error('動作中は形状を変更できません。');
    const c=configFrom(config);
    normalizeProject({points:this.points,program:this.program},c);
    this.cfg=c;this.axes=clone(c.start);this.cursor=0;
  }
  setPoint(id:number,value:unknown){
    this.requireTeach();
    if(!inLimits(value,this.cfg))throw Error('角度が可動範囲外です。');
    const n=idx(id,999);if(!this.points[n]&&Object.keys(this.points).length>=64)throw Error('教示点は64点までです。');
    this.points[n]=clone(value);
  }
  private isBusy(){return this.running||this.pause||!!this.work;}
  private requireTeach(){if(this.mode!=='TEACH'||this.isBusy())throw Error('停止中の TEACH モードで操作してください。');}
  private abort(reset:boolean) {
    this.work=null;this.pause=false;this.running=false;this.once=false;this.waitUntil=0;this.waitingDI=null;this.executed=0;
    if(reset){this.cursor=0;this.engine=null;this.dio.fill(false);}
  }
  private move(plan:{q:Angles[];duration:number}){this.work={...plan,elapsed:0};}
  private start(single:boolean){
    if(this.mode!=='AUTO')throw Error('自動運転は AUTO に切り替えてください。');
    if(single&&this.pause&&this.running){this.pause=false;this.once=true;return;}
    if(this.isBusy())throw Error('プログラムまたは移動を実行中です。');
    const script=parse(this.program);
    validReferences(script,this.points);
    this.engine=script;this.cursor=0;this.dio.fill(false);
    this.once=single;this.running=true;this.alarm=null;this.executed=0;
  }
  act(op:string,args:Record<string,unknown>={}):void{
    switch(op){
      case 'teach':return this.setPoint(idx(args.point,999),this.axes);
      case 'goto':{
        this.requireTeach();const q=this.points[idx(args.point,999)]; if(!q)throw Error('その教示点はありません。');this.move(planJoint(this.axes,q,30,this.cfg));return;
      }
      case 'remove_point':this.requireTeach();delete this.points[idx(args.point,999)];return;
      case 'joint_jog':{
        this.requireTeach();const axis=idx(args.axis,6)-1, delta=num(args.delta,-5,5,'JOG は ±5° までです。'),q=clone(this.axes);
        q[axis]+=delta;this.move(planJoint(this.axes,q,30,this.cfg));return;
      }
      case 'cart_jog':{
        this.requireTeach();const axis=num(args.axis,0,5,'座標軸が範囲外です。'),delta=num(args.delta,-5,5,'JOG は ±5 mm / ° までです。');
        const t=cartTarget(fk(this.axes,this.cfg).tcp,axis,delta,args.frame as 'base'|'tool');
        const v=ik(t,this.axes,this.cfg);if(!v.ok)throw Error(ikError(v.reason));this.move(planLinear(this.axes,v.angles,10,this.cfg));return;
      }
      case 'mode':if(args.mode!=='TEACH'&&args.mode!=='AUTO')throw Error('モードが正しくありません。');this.abort(true);this.mode=args.mode;return;
      case 'override':this.percent=num(args.percent,1,100,'オーバーライドは1～100%です。');return;
      case 'start_pose':this.requireTeach();this.axes=clone(this.cfg.start);return;
      case 'stop':this.abort(true);this.alarm='シミュレーションを停止しました。';return;
      case 'clear_alarm':this.alarm=null;return;
      case 'program':{
        if(this.isBusy()) throw Error('停止してからプログラムを編集してください。');
        validReferences(parse(args.program),this.points);this.abort(true);this.program=args.program as string;this.alarm=null;return;
      }
      case 'run':this.start(false);return;
      case 'step':this.start(true);return;
      case 'pause':if(this.running||this.work)this.pause=true;return;
      case 'resume':if(!this.pause)throw Error('一時停止中ではありません。');this.pause=false;this.once=false;return;
      case 'set_di':case 'set_do':{
        if(typeof args.value!=='boolean')throw Error('ON/OFF が正しくありません。');
        if(op==='set_do'&&this.isBusy())throw Error('自動運転中は手動 DO を変更できません。');
        (op==='set_di'?this.di:this.dio)[idx(args.index,16)-1]=args.value;return;
      }
      case 'import':if(this.isBusy())throw Error('停止してから読み込んでください。');this.import(args.project);return;
      default:throw Error('シミュレーションでは使えない操作です。');
    }
  }
  tick(seconds:number){
    if(!Number.isFinite(seconds)||seconds<=0||this.pause)return;
    let dt=Math.min(seconds,0.05);
    const finishSingle=()=>{if(this.once){this.pause=true;this.once=false;return true;}return false;};
    try{
      for(let workBudget=0;workBudget<32;workBudget++){
        if(this.work){
          const work=this.work, scale=this.percent/100, real=Math.min(dt,(work.duration-work.elapsed)/scale);
          work.elapsed+=real*scale;dt-=real;
          const u=profile(this.cfg.profile,work.elapsed/work.duration)*(work.q.length-1), i=Math.min(work.q.length-2,Math.floor(u));
          this.axes=blendQ(work.q[i],work.q[i+1],u-i);
          if(work.elapsed<work.duration-1e-9)return;
          this.axes=clone(work.q.at(-1)!);this.work=null;
          if(finishSingle())return;
        }
        if(!this.running||!this.engine)return;
        if(this.waitUntil>0){
          const used=Math.min(dt,this.waitUntil);dt-=used;this.waitUntil-=used;
          if(this.waitUntil>0)return;
          if(finishSingle())return;
        }
        if(this.waitingDI){
          if(this.di[this.waitingDI.index-1]!==this.waitingDI.value){
            this.waitingDI.time+=dt;if(this.waitingDI.time>=300)throw Error('WAIT DI の待機が300秒を超えました。');
            return;
          }
          this.waitingDI=null;if(finishSingle())return;
        }
        if(++this.executed>4096)throw Error('実行数の上限に達しました。ラベルのループを確認してください。');
        const op=this.engine.ops[this.cursor++];
        if(!op||op.kind==='END'){this.abort(true);return;}
        switch(op.kind){
          case 'J':case 'L':{
            const q=this.points[op.point];
            const plan=op.kind==='J'?planJoint(this.axes,q,op.speed,this.cfg):planLinear(this.axes,q,op.speed,this.cfg);
            this.move(plan);break;
          }
          case 'WAIT':if(op.seconds){this.waitUntil=op.seconds;break;}if(finishSingle())return;break;
          case 'WAIT_DI':this.waitingDI={index:op.index,value:op.value,time:0};break;
          case 'DO':this.dio[op.index-1]=op.value;if(finishSingle())return;break;
          case 'JMP':this.cursor=this.engine.labels.get(op.label)!;if(finishSingle())return;break;
          case 'LBL':if(finishSingle())return;break;
        }
      }
    }catch(e){this.alarm=(e as Error).message;this.abort(true);}
  }
}
