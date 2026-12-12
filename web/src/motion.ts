export type Vec = [number, number, number];
export type Angles = [number, number, number, number, number, number];
export type Pose = { position: Vec; rotation: number[][] };
export type Joint = { a: number; alpha: number; d: number; offset: number; direction: 1 | -1; min: number; max: number; deg_s: number };
export type Config = { joints: Joint[]; tcp: Vec; start: Angles; profile: 'trapezoid' | 's-curve' };

export const rad = Math.PI / 180;
const deg = 1/rad;
export const sum = (xs: number[]) => xs.reduce((a,b)=>a+b,0);
export const norm = (x: number[]) => Math.hypot(...x);
export const add = (a: Vec,b:Vec) => a.map((x,i)=>x+b[i]) as Vec;
export const sub = (a: Vec,b:Vec) => a.map((x,i)=>x-b[i]) as Vec;
const dot = (a:number[], b:number[]) => sum(a.map((x,i)=>x*b[i]));
const scale = (a:Vec,k:number) => a.map(x=>x*k) as Vec;
const cross = (a:Vec,b:Vec):Vec=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const eye = () => [[1,0,0],[0,1,0],[0,0,1]];
const trans = (m:number[][]) => m[0].map((_,i)=>m.map(r=>r[i]));
const matMul = (a:number[][],b:number[][]) => {const t=trans(b); return a.map(r=>t.map(c=>dot(r,c)));};
export const rotate = (r:number[][],p:Vec) => r.map(row=>dot(row,p)) as Vec;
const copyQ = (q:number[]) => [...q] as Angles;
const clamp = (x:number,a:number,b:number) => Math.max(a,Math.min(b,x));
const finite = (x:unknown,a:number,b:number):x is number=>typeof x==='number'&&Number.isFinite(x)&&x>=a&&x<=b;

export const makeDefaultConfig = ():Config => ({
  joints:[
    {a:0,alpha:90,d:70,offset:0,direction:1,min:-60,max:60,deg_s:45},
    {a:85,alpha:0,d:0,offset:-35,direction:1,min:-60,max:60,deg_s:45},
    {a:65,alpha:0,d:0,offset:55,direction:1,min:-60,max:60,deg_s:45},
    {a:0,alpha:90,d:28,offset:0,direction:1,min:-60,max:60,deg_s:60},
    {a:0,alpha:-90,d:0,offset:25,direction:1,min:-60,max:60,deg_s:60},
    {a:0,alpha:0,d:38,offset:0,direction:1,min:-60,max:60,deg_s:60}
  ],
  tcp:[0,0,0], start:[0,0,0,0,0,0],profile:'s-curve' 
});

export function configFrom(input: unknown):Config {
  const x=input as Config;
  if(!x||!Array.isArray(x.joints)||x.joints.length!==6||
      !Array.isArray(x.tcp)||x.tcp.length!==3||!x.tcp.every(v=>finite(v,-1000,1000))||
      !Array.isArray(x.start)||x.start.length!==6||
      (x.profile!=='trapezoid'&&x.profile!=='s-curve')) throw Error('形状設定の形式が正しくありません。');
  const joints = x.joints.map((j,i)=>{
    if(!j||!finite(j.a,-1000,1000)||!finite(j.d,-1000,1000)||!finite(j.alpha,-360,360)||!finite(j.offset,-360,360)||
        (j.direction!==1&&j.direction!==-1)||!finite(j.min,-180,180)||!finite(j.max,-180,180)||j.min>=j.max||
        !finite(j.deg_s,1,360)||!finite(x.start[i],j.min,j.max)) throw Error('J'+(i+1)+' のリンク・可動範囲・初期位置を確認してください。');
    const {a,alpha,d,offset,direction,min,max,deg_s}=j; return {a,alpha,d,offset,direction,min,max,deg_s};
  });
  return {joints,tcp:[...x.tcp] as Vec,start:copyQ(x.start),profile:x.profile};
}

export function inLimits(q:unknown,c:Config):q is Angles {
  return Array.isArray(q)&&q.length===6&&q.every((v,i)=>finite(v,c.joints[i].min,c.joints[i].max));
}

// Classic DH: Rz(theta) Tz(d) Tx(a) Rx(alpha), positive Z is up.
export function fk(q: Angles,c:Config) {
  let position:Vec=[0,0,0], rotation=eye();
  const frames:Pose[]=[{position,rotation}];
  c.joints.forEach((j,i)=>{
    const theta=(j.offset+j.direction*q[i])*rad, a=j.alpha*rad;
    const ct=Math.cos(theta),st=Math.sin(theta),ca=Math.cos(a),sa=Math.sin(a);
    position=add(position,rotate(rotation,[j.a*ct,j.a*st,j.d]));
    rotation=matMul(rotation,[[ct,-st*ca,st*sa],[st,ct*ca,-ct*sa],[0,sa,ca]]);
    frames.push({position,rotation});
  });
  const tcp:Pose={position:add(position,rotate(rotation,c.tcp)),rotation};
  return {frames,tcp};
}

export function rpy(m:number[][]):Vec {
  const pitch=Math.asin(clamp(-m[2][0],-1,1));
  if(Math.abs(Math.cos(pitch))<1e-8) return [0,pitch*deg,Math.atan2(-m[0][1],m[1][1])*deg];
  return [Math.atan2(m[2][1],m[2][2])*deg,pitch*deg,Math.atan2(m[1][0],m[0][0])*deg];
}

function toQua(r:number[][]): [number,number,number,number] {
  const t=r[0][0]+r[1][1]+r[2][2];
  let w:number,x:number,y:number,z:number;
  if(t>0){const s=2*Math.sqrt(Math.max(0,1+t)); w=s/4; x=(r[2][1]-r[1][2])/s; y=(r[0][2]-r[2][0])/s; z=(r[1][0]-r[0][1])/s;}
  else if(r[0][0]>=r[1][1]&&r[0][0]>=r[2][2]){const s=2*Math.sqrt(Math.max(0,1+r[0][0]-r[1][1]-r[2][2])); w=(r[2][1]-r[1][2])/s; x=s/4; y=(r[0][1]+r[1][0])/s; z=(r[0][2]+r[2][0])/s;}
  else if(r[1][1]>=r[2][2]){const s=2*Math.sqrt(Math.max(0,1-r[0][0]+r[1][1]-r[2][2])); w=(r[0][2]-r[2][0])/s; x=(r[0][1]+r[1][0])/s; y=s/4; z=(r[1][2]+r[2][1])/s;}
  else{const s=2*Math.sqrt(Math.max(0,1-r[0][0]-r[1][1]+r[2][2])); w=(r[1][0]-r[0][1])/s; x=(r[0][2]+r[2][0])/s; y=(r[1][2]+r[2][1])/s; z=s/4;}
  const n=Math.hypot(w,x,y,z); return [w/n,x/n,y/n,z/n];
}
function fromQua([w,x,y,z]:number[]) {
  return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],[2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],[2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]];
}
function orientationError(now:number[][],target:number[][]):Vec {
  let [w,x,y,z]=toQua(matMul(target,trans(now)));
  if(w<0){w=-w; x=-x; y=-y; z=-z;}
  const s=Math.hypot(x,y,z),f=s>1e-9?2*Math.atan2(s,w)/s:2;
  return [f*x,f*y,f*z];
}
function blendRot(a:number[][],b:number[][],u:number) {
  const x=toQua(a); let y:number[]=toQua(b); let d=dot(x,y);
  if(d<0){y=y.map(v=>-v); d=-d;}
  const a0=Math.acos(clamp(d,-1,1)),sin0=Math.sin(a0);
  const c0=sin0>1e-6?Math.sin((1-u)*a0)/sin0:1-u, c1=sin0>1e-6?Math.sin(u*a0)/sin0:u;
  const q=x.map((v,i)=>v*c0+y[i]*c1),n=norm(q);
  return fromQua(q.map(v=>v/n));
}
const characteristic=(c:Config)=>Math.max(30, sum(c.joints.map(j=>Math.hypot(j.a,j.d)))/3);
function jac(q:Angles,c:Config,f=characteristic(c)) {
  const {frames,tcp}=fk(q,c);
  return trans(frames.slice(0,6).map((p,i)=>{
    const a=scale(rotate(p.rotation,[0,0,1]),c.joints[i].direction);
    return [...scale(cross(a,sub(tcp.position,p.position)),1/f),...a];
  }));
}
function solve(A:number[][],b:number[],eps=1e-10):number[]|null {
  const n=b.length, a=A.map((r,i)=>[...r,b[i]]);
  for(let i=0;i<n;i++){
    let p=i; for(let j=i+1;j<n;j++) if(Math.abs(a[j][i])>Math.abs(a[p][i])) p=j;
    if(Math.abs(a[p][i])<eps)return null;
    [a[i],a[p]]=[a[p],a[i]];
    const pivot=a[i][i]; for(let k=i;k<=n;k++) a[i][k]/=pivot;
    for(let j=0;j<n;j++) if(j!==i){const d=a[j][i]; for(let k=i;k<=n;k++) a[j][k]-=d*a[i][k];}
  }
  const x=a.map(r=>r[n]);return x.every(Number.isFinite)?x:null;
}
function jacobianSign(q:Angles,c:Config):number{
  const a=jac(q,c);
  let sign=1;
  for(let i=0;i<6;i++){
    let p=i;
    for(let j=i+1;j<6;j++) if(Math.abs(a[j][i])>Math.abs(a[p][i]))p=j;
    if(Math.abs(a[p][i])<0.012)return 0;
    if(p!==i){[a[i],a[p]]=[a[p],a[i]];sign=-sign;}
    sign*=Math.sign(a[i][i]); 
    for(let j=i+1;j<6;j++){
      const ratio=a[j][i]/a[i][i];
      for(let k=i+1;k<6;k++)a[j][k]-=ratio*a[i][k];
    }
  }
  return sign;
}
export const singular = (q:Angles,c:Config) => jacobianSign(q,c)===0;
export type IKResult={ok:true; angles:Angles}|{ok:false; reason:'singular'|'limit'|'unreachable'};
export function ik(target:Pose,seed:Angles,c:Config):IKResult {
  const reach=sum(c.joints.map(j=>Math.hypot(j.a,j.d)))+norm(c.tcp);
  if(!target.position.every(Number.isFinite)||norm(target.position)>reach+0.01)return {ok:false,reason:'unreachable'};
  const f=characteristic(c);
  let q=copyQ(seed), limited=false;
  function error(q0:Angles){
    const p=fk(q0,c).tcp;
    return [...scale(sub(target.position,p.position),1/f),...orientationError(p.rotation,target.rotation)];
  }
  for(let i=0;i<90;i++){
    const e=error(q);
    if(norm(e.slice(0,3))*f<0.045&&norm(e.slice(3))<0.0015){
      return singular(q,c)?{ok:false,reason:'singular'}:{ok:true,angles:q};
    }
    const j=jac(q,c,f),jt=trans(j), jtj=matMul(jt,j);
    jtj.forEach((r,i)=>r[i]+=0.012*0.012);
    const s=solve(jtj,jt.map(r=>dot(r,e)));
    if(!s) return {ok:false,reason:'singular'};
    const k=Math.min(1,0.23/(norm(s)||1));
    let found=false;
    for(let attempt=0;attempt<7;attempt++){
      const h=k*2**(-attempt);
      const candidate=q.map((v,i)=>{
        const {min,max}=c.joints[i], x=v+h*s[i]*deg;
        if(x<min||x>max)limited=true;
        return clamp(x,min,max);
      }) as Angles;
      if(norm(error(candidate))<norm(e)-1e-8){q=candidate;found=true;break;}
    }
    if(!found)break;
  }
  return {ok:false,reason:limited?'limit':singular(q,c)?'singular':'unreachable'};
}
export const ikError = (reason: 'singular'|'limit'|'unreachable') => ({
  singular:'特異点の近くです。関節 JOG で姿勢を変えてください。',
  limit:'関節の可動範囲を超えます。',
  unreachable:'目標に到達できません。距離または姿勢を変えてください。'
}[reason]);

export const blendQ = (a:Angles,b:Angles,u:number):Angles=>a.map((v,i)=>v+(b[i]-v)*u) as Angles;
export function profile(p:Config['profile'],u:number) {
  u=clamp(u,0,1);
  if(p==='s-curve')return u*u*u*(10+u*(-15+6*u));
  const slope=4/3;
  return u<0.25?2*slope*u*u:u>0.75?1-2*slope*(1-u)*(1-u):slope*(u-0.125);
}
export const peak = (p:Config['profile']) => p==='s-curve'?1.875:4/3;
export function planJoint(from:Angles,to:Angles, percent:number,c:Config){
  if(!inLimits(from,c)||!inLimits(to,c)||!finite(percent,1,100)) throw Error('PTP の角度、または速度が範囲外です。');
  const t=from.map((x,i)=>{
    const d=Math.abs(to[i]-x),v=c.joints[i].deg_s*(percent/100);
    return Math.max(d*peak(c.profile)/v,Math.sqrt(d*(c.profile==='s-curve'?5.773502692:16/3)/(v*2)),
      c.profile==='s-curve'?Math.cbrt(d*60/(v*8)):0);
  });
  return {q:[copyQ(from),copyQ(to)],duration:Math.max(...t,0.05)};
}
export function planLinear(from:Angles,to:Angles,mmSec:number,c:Config){
  if(!inLimits(from,c)||!inLimits(to,c)||!finite(mmSec,1,150)) throw Error('直線移動の速度または角度が範囲外です。');
  if([...from].every((v,i)=>Math.abs(v-to[i])<1e-8))return {q:[copyQ(from),copyQ(to)],duration:0.05};
  if(singular(from,c)||singular(to,c))throw Error(ikError('singular'));
  const a=fk(from,c).tcp,b=fk(to,c).tcp;
  const displacement=sub(b.position,a.position), length=norm(displacement), rot=norm(orientationError(a.rotation,b.rotation));
  const n=Math.ceil(Math.max(4,length/2.5,rot/0.04));
  if(n>600)throw Error('直線移動が長すぎます。分割してください。');
  const q:Angles[]=[copyQ(from)];
  for(let i=1;i<=n;i++){
    const u=i/n, v=ik({position:add(a.position,scale(displacement,u)),rotation:blendRot(a.rotation,b.rotation,u)},q[i-1],c);
    if(!v.ok) throw Error(ikError(v.reason)+' 直線補間を開始していません。');
    q.push(v.angles);
  }
  if(q[n].some((v,i)=>Math.abs(v-to[i])>1.5)) throw Error('直線経路と目標点の関節姿勢が一致しません。別の点を教示してください。');
  q[n]=copyQ(to);
  const branch=jacobianSign(from,c);
  for(let i=1;i<q.length;i++) for(const u of [0.25,0.5,0.75,1]){
    if(jacobianSign(blendQ(q[i-1],q[i],u),c)!==branch)throw Error(ikError('singular')+' 直線補間を開始していません。');
  }
  let t=length/mmSec;
  for(let i=1;i<q.length;i++) q[i].forEach((v,j)=>{t=Math.max(t,Math.abs(v-q[i-1][j])*n/c.joints[j].deg_s);});
  return {q,duration:Math.max(t*peak(c.profile),0.05)};
}

export function cartTarget(current:Pose,axis:number,delta:number,frame:'base'|'tool'):Pose{
  if(!Number.isInteger(axis)||!finite(axis,0,5)||!finite(delta,-5,5)||!delta||(frame!=='base'&&frame!=='tool')) throw Error('JOG の増分または座標系が範囲外です。');
  if(axis<3){
    const x:Vec=[0,0,0]; x[axis]=delta;
    return {position:add(current.position,frame==='tool'?rotate(current.rotation,x):x),rotation:current.rotation};
  }
  const x=(axis-3), c=Math.cos(delta*rad), s=Math.sin(delta*rad), a=(x+1)%3,b=(x+2)%3, r=eye();
  r[a][a]=c;r[b][b]=c;r[a][b]=-s;r[b][a]=s;
  return {position:current.position,rotation:frame==='base'?matMul(r,current.rotation):matMul(current.rotation,r)};
}
