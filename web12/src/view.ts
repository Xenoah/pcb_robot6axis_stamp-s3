import * as T from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import {type Angles,type Config,type Vec,fk} from './motion.ts';
const p=(v:Vec)=>new T.Vector3(v[0],v[2],-v[1]);
const makeMat=(color:number,roughness=0.5,metalness=0.2)=>new T.MeshStandardMaterial({color,roughness,metalness});
const Y=new T.Vector3(0,1,0);
export function createView(container:HTMLElement) {
  const renderer=new T.WebGLRenderer({antialias:true,alpha:true,powerPreference:'low-power'});
  renderer.outputColorSpace=T.SRGBColorSpace;renderer.toneMapping=T.ACESFilmicToneMapping;renderer.toneMappingExposure=1.22;
  renderer.setPixelRatio(Math.min(devicePixelRatio||1,1.6));
  renderer.domElement.setAttribute('aria-label','6軸ロボットの3Dシミュレーション');
  container.appendChild(renderer.domElement);
  const scene=new T.Scene(), camera=new T.PerspectiveCamera(38,1,1,2500);
  const controls=new OrbitControls(camera,renderer.domElement);
  controls.enableDamping=true;controls.dampingFactor=0.13;controls.minDistance=145;controls.maxDistance=950;
  const setHome=()=>{camera.position.set(311,215,297);controls.target.set(42,45,-12);controls.update();};
  setHome();
  const key=new T.DirectionalLight(0xe5f6ff,3.1);key.position.set(-110,340,200);
  const accent=new T.DirectionalLight(0x5ab2ff,2.0);accent.position.set(200,130,-240);
  const fill=new T.HemisphereLight(0xcfe4ff,0x294054,2.3);
  scene.add(key,accent,fill);
  const floor=new T.Mesh(new T.PlaneGeometry(285,285),makeMat(0x172130,0.8));
  floor.rotation.x=-Math.PI/2;floor.position.y=-3;
  scene.add(floor);
  const grid=new T.GridHelper(280,14,0x456b85,0x2b4559);grid.position.y=-2.7;scene.add(grid);
  const outer=new T.LineLoop(
    new T.BufferGeometry().setFromPoints([[-143,-143],[143,-143],[143,143],[-143,143]].map(([x,z])=>new T.Vector3(x,-2.4,z))),
    new T.LineBasicMaterial({color:0x557d9d}));
  scene.add(outer);
  const xArrow=new T.ArrowHelper(new T.Vector3(1,0,0),new T.Vector3(-125,0,120),37,0xe87f6e,6,3);
  const yArrow=new T.ArrowHelper(new T.Vector3(0,0,-1),new T.Vector3(-125,0,120),37,0x75d0ab,6,3);
  const zArrow=new T.ArrowHelper(new T.Vector3(0,1,0),new T.Vector3(-125,0,120),37,0x71adff,6,3);
  scene.add(xArrow,yArrow,zArrow);
  const dark=makeMat(0x1b2731,0.52,0.45), metal=makeMat(0x899eae,0.28,0.6),
        enamel=makeMat(0xe99638,0.43,0.25), stripe=makeMat(0xfebe57,0.45,0.16), smooth=makeMat(0x283649,0.43,0.43),
        cap=makeMat(0x8ab1c8,0.47,0.35), turquoise=makeMat(0x30d2cb,0.4,0.2);
  function mesh(g:T.BufferGeometry, m:T.Material,parent:T.Object3D=scene){const body=new T.Mesh(g,m);parent.add(body);return body;}
  mesh(new T.CylinderGeometry(38,42,7,40),dark).position.y=1;
  mesh(new T.CylinderGeometry(28,32,9,36),metal).position.y=8;
  mesh(new T.CylinderGeometry(24,26,10,36),smooth).position.y=16;
  mesh(new T.CylinderGeometry(21,21,3,40),turquoise).position.y=22;
  for(let i=0;i<8;i++){
    const a=i*Math.PI/4.0;mesh(new T.CylinderGeometry(2,2,1.6,8),metal).position.set(Math.cos(a)*34,5,Math.sin(a)*34);
  }
  const shaft=new T.CylinderGeometry(1,1,1,14);
  const bars=Array.from({length:6},(_,i)=>{
    const group=new T.Group();
    scene.add(group);
    const main=mesh(shaft,i===0?smooth:i===5?metal:enamel,group);
    const over=mesh(new T.BoxGeometry(1,1,1),i===0?metal:stripe,group);
    const trim=mesh(shaft,dark,group);
    return {group,main,over,trim};
  });
  const joints=Array.from({length:6},(_,i)=>{
    const g=new T.Group();scene.add(g);
    const w=i<3?17:i===3?13:10;
    mesh(new T.CylinderGeometry(w,w,16*(w/17),28),i>=4?smooth:dark,g);
    for(const d of [-1,1]){
      mesh(new T.CylinderGeometry(w*0.77,w*0.77,1.8,24),cap,g).position.y=d*(8*(w/17)+0.5);
      mesh(new T.CylinderGeometry(w*0.5,w*0.5,2.25,20),i===5?turquoise:enamel,g).position.y=d*(8*(w/17)+1.1);
      for(let k=0;k<6;k++){
        const a=k*Math.PI/3;
        mesh(new T.CylinderGeometry(w/13,w/13,1.4,8),dark,g).position.set(Math.sin(a)*w*0.63,d*(8*(w/17)+1.5),Math.cos(a)*w*0.63);
      }
    }
    return g;
  });
  const toolTip=new T.Group();scene.add(toolTip);
  mesh(new T.BoxGeometry(19,5,13),dark,toolTip).position.y=-2.5;
  for(const s of [-1,1]){
    mesh(new T.BoxGeometry(4.5,9,5),metal,toolTip).position.set(s*7,-7,0);
    mesh(new T.BoxGeometry(6,3,5),dark,toolTip).position.set(s*5,-12,0);
  }
  const target=new T.Mesh(new T.SphereGeometry(2.9,16,12),new T.MeshBasicMaterial({color:0x52e1d1}));
  scene.add(target);
  const localAxes=new T.AxesHelper(21);scene.add(localAxes);
  let resize=true, frameDirty=true;
  const ro=new ResizeObserver(()=>{resize=true;});ro.observe(container);
  controls.addEventListener('change',()=>{frameDirty=true;});
  let old='';
  function sync(q:Angles,c:Config) {
    const sig=q.join(',')+JSON.stringify(c);
    if(sig===old)return;old=sig;frameDirty=true;
    const {frames,tcp}=fk(q,c);
    const ps=frames.map(f=>p(f.position));
    for(const [i,b] of bars.entries()){
      const a=ps[i], end=ps[i+1], d=end.clone().sub(a), len=d.length(), width=i===0?21:i<3?13:i===3?10:7.5;
      b.group.visible=len>=0.5;
      if(len>=0.5){
        b.group.position.copy(a).lerp(end,0.5);
        b.group.quaternion.setFromUnitVectors(Y,d.normalize());
        b.main.scale.set(width,len,width);
        b.over.position.set(0,0,width*0.7);b.over.scale.set(width*0.92,len*0.7,width*0.95);
        b.trim.scale.set(width*1.05,Math.min(6,len),width*1.05);b.trim.position.y=len*0.35;
      }
    }
    joints.forEach((g,i)=>{
      const where=i===0?ps[0].clone().setY(27):ps[i];g.position.copy(where);
      const r=frames[i].rotation;g.quaternion.setFromUnitVectors(Y,p([r[0][2],r[1][2],r[2][2]]).normalize());
    });
    target.position.copy(p(tcp.position));
    const r=tcp.rotation,x=p([r[0][0],r[1][0],r[2][0]]),y=p([r[0][1],r[1][1],r[2][1]]),z=p([r[0][2],r[1][2],r[2][2]]);
    localAxes.position.copy(target.position);localAxes.setRotationFromMatrix(new T.Matrix4().makeBasis(x,y,z));
    toolTip.position.copy(target.position).addScaledVector(z,-13);toolTip.setRotationFromMatrix(new T.Matrix4().makeBasis(x,z,y.clone().negate()));
  }
  function draw(){
    if(resize){resize=false;const width=container.clientWidth,height=container.clientHeight;if(width<5||height<5)return;
      renderer.setSize(width,height,false);camera.aspect=width/height;camera.updateProjectionMatrix();frameDirty=true;}
    controls.update();
    if(frameDirty){renderer.render(scene,camera);frameDirty=false;}
  }
  return {sync,draw,home:setHome,cleanup(){ro.disconnect();controls.dispose();renderer.dispose();}};
}
