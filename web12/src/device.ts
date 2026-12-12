import type {State} from './sim.ts';

export function isPrivateDevice(h:string):boolean{
  const n=h.split('.').map(x=>/^\d{1,3}$/.test(x)?Number(x):NaN);
  return (n.length===4&&n.every(x=>x>=0&&x<256)&&
    (n[0]===10||(n[0]===192&&n[1]===168)||(n[0]===172&&n[1]>=16&&n[1]<=31)||(n[0]===169&&n[1]===254)))||
    (/^[a-z\d][a-z\d-]{0,45}\.local$/i.test(h));
}
export function targetURL(raw:string){
  if(!raw.trim())throw Error('本体のIPアドレスを入力してください。');
  const url=new URL(raw.includes('://')?raw:'http://'+raw.trim());
  if(url.protocol!=='http:'||url.username||url.password||!isPrivateDevice(url.hostname)||url.port||url.search||url.hash||url.pathname!=='/')
    throw Error('本体のローカルIPを指定してください（例：192.168.4.1）。');
  return url;
}
export class Device {
  private socket:WebSocket|null=null;
  private counter=0;
  private heartbeat=0;
  private lease=false;
  private token='';
  private updating=false;
  private pending=new Map<number,{ok:(x:unknown)=>void;fail:(e:Error)=>void;timeout:number}>();
  constructor(private onState:(s:State)=>void,private onLink:(on:boolean,status:string)=>void){}
  get ready(){return this.lease&&this.socket?.readyState===WebSocket.OPEN;}
  async connect(token:string){
    if(this.socket)throw Error('接続処理中です。');
    if(location.protocol!=='http:'||!isPrivateDevice(location.hostname))throw Error('本体のWebページを開いてから接続してください。');
    if(!token.trim()||new TextEncoder().encode(token).length>128)throw Error('USBシリアルに表示されたトークンを入力してください。');
    const url=new URL('/ws',location.href);url.protocol='ws:';
    const s=this.socket=new WebSocket(url);
    this.onLink(false,'接続中…');
    s.onclose=()=>{if(this.socket===s)this.close('接続が切れました。自動で再接続しません。');};
    s.onerror=()=>{if(this.socket===s)this.close('本体に接続できません。');};
    s.onmessage=(event)=>{
      if(this.socket!==s||typeof event.data!=='string'||event.data.length>32768)return;
      let body;
      try{body=JSON.parse(event.data);}catch{return;}
      if(body?.type==='state'&&this.lease){
        if(body.axes?.length===6&&body.axes.every(Number.isFinite)&&body.pose?.length===6&&body.pose.every(Number.isFinite)) this.onState(body);
      }
      if(body?.type==='ack'){
        const p=this.pending.get(body.id);if(!p)return;
        window.clearTimeout(p.timeout);this.pending.delete(body.id);
        if(body.ok===true)p.ok(body);else p.fail(Error(String(body.error??'本体が操作を拒否しました。')));
      }
    };
    try{
      await new Promise<void>((ok,fail)=>{
        const timer=window.setTimeout(()=>fail(Error('本体の接続待ちがタイムアウトしました。')),3000);
        s.onopen=()=>{window.clearTimeout(timer);ok();};
        s.addEventListener('close',()=>{window.clearTimeout(timer);fail(Error('本体が接続を閉じました。'));},{once:true});
      });
      this.token=token.trim();
      await this.tx('auth',{token:this.token},2000);
      if(this.socket!==s)throw Error('接続が切れました。');
      this.lease=true;this.onLink(true,'制御接続');
      await this.tx('state',{},900);
      this.heartbeat=window.setInterval(()=>{
        if(this.updating)return;
        if(s.bufferedAmount>2000){this.close('通信が遅いため制御接続を解除しました。');return;}
        this.tx('ping',{},950).catch(()=>{if(this.socket===s&&!this.updating)this.close('応答がありません。制御接続を解除しました。');});
        this.tx('state',{},950).catch(()=>{if(this.socket===s&&!this.updating)this.close('状態を取得できないため切断しました。');});
      },250);
    }catch(e){if(this.socket===s)this.close((e as Error).message);throw e;}
  }
  private tx(op:string,args:Record<string,unknown>,wait:number){
    const s=this.socket;
    if(s?.readyState!==WebSocket.OPEN)return Promise.reject(Error('本体が未接続です。'));
    const id=++this.counter;
    const data=JSON.stringify({...args,op,id});
    if(new TextEncoder().encode(data).length>12288)return Promise.reject(Error('指令が12,288バイトを超えます。'));
    return new Promise<unknown>((ok,fail)=>{
      const timeout=window.setTimeout(()=>{this.pending.delete(id);fail(Error(op+' の応答がありません。'));},wait);
      this.pending.set(id,{ok,fail,timeout});
      try{s.send(data);}catch(e){this.pending.delete(id);window.clearTimeout(timeout);fail(e);}
    });
  }
  act(op:string,args:Record<string,unknown>={}){
    if(!this.ready)return Promise.reject(Error('制御接続が必要です。'));
    return this.tx(op,args,op==='import'||op==='save'||op==='load'?4000:1800);
  }
  close(message='本体未接続'){
    const s=this.socket;this.socket=null;this.lease=false;this.token='';
    window.clearInterval(this.heartbeat);this.heartbeat=0;
    for(const p of this.pending.values()){window.clearTimeout(p.timeout);p.fail(Error(message));}
    this.pending.clear();
    if(s?.readyState===WebSocket.OPEN||s?.readyState===WebSocket.CONNECTING)s.close();
    this.onLink(false,message);
  }
  async ota(file:File){
    if(!this.ready)throw Error('制御接続が必要です。');
    if(file.size<512||file.size>0x380000||!file.name.toLowerCase().endsWith('.bin'))throw Error('サイズ3.5 MiB以下のアプリ用 .bin を指定してください。');
    this.updating=true;
    try{const r=await fetch('/api/ota',{method:'POST',cache:'no-store',credentials:'omit',redirect:'error',
      headers:{'Content-Type':'application/octet-stream','X-MR6-Token':this.token,'X-MR6-Confirm':'apply-ota'},body:file,signal:AbortSignal.timeout(75000)});
    if(!r.ok){const hint=(await r.text()).slice(0,128);throw Error('OTA 拒否 HTTP '+r.status+' '+hint);}
    }finally{this.updating=false;}
  }
}
