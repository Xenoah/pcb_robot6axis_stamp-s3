import test from 'node:test';
import assert from 'node:assert/strict';
import {fk,ik,norm,sub,cartTarget,planLinear,planJoint,profile,makeDefaultConfig,configFrom,singular,type Angles} from '../src/motion.ts';
import {parse,Simulator,normalizeProject} from '../src/sim.ts';

const q=(a:number,b=0,c=0,d=0,e=0,f=0):Angles=>[a,b,c,d,e,f];
const tick=(s:Simulator,t=5)=>{for(let x=0;x<t*100;x++)s.tick(.01);};
const work = (source:string,points={1:q(2),2:q(3)}) => new Simulator({points,program:source});
test('default standard DH has finite nonsingular start, seeded inverse, directional TOOL motion',()=>{
  const c=makeDefaultConfig(), a=q(0), b=q(4,-2,6,0,3,1), target=fk(b,c).tcp;
  assert.equal(singular(a,c),false);
  const inv=ik(target,a,c);
  assert.equal(inv.ok,true); if(!inv.ok)return;
  assert.ok(norm(sub(fk(inv.angles,c).tcp.position,target.position))<.047);
  assert.ok(inv.angles.every((x,i)=>Math.abs(x-b[i])<.4));
  const base=fk(a,c).tcp;
  const p=cartTarget(base,0,1,'tool');
  assert.ok(Math.abs(norm(sub(p.position,base.position))-1)<1e-8);
  assert.notDeepEqual(p.position,cartTarget(base,0,1,'base').position);
  assert.deepEqual(cartTarget(base,5,2,'base').position,base.position);
  assert.equal(ik({position:[10000,10000,10000],rotation:base.rotation},a,c).ok,false);
});
test('bounds, quintic/trapezoidal profiles and preflight singular crossing',()=>{
  const c=makeDefaultConfig();
  assert.throws(()=>planJoint(q(0),q(61),20,c));
  assert.throws(()=>planLinear(q(0),q(2),151,c));
  assert.throws(()=>planLinear(q(0,0,0,0,-21),q(0,0,0,0,-29),30,c),/特異/);
  for(const type of ['trapezoid','s-curve'] as const){
    assert.equal(profile(type,0),0);assert.equal(profile(type,1),1);
    assert.equal(profile(type,.5),.5);
  }
  const invalid=makeDefaultConfig();invalid.joints[0].min=-181;
  assert.throws(()=>configFrom(invalid));
});
test('parser and validation accept exact conventions, reject range, jumps and invalid references',()=>{
  const p=parse('J P[1] 30% FINE\nL P[2] 50mm/s FINE\nWAIT 600\nWAIT DI[16]=ON\nDO[1]=OFF\nLBL[1]\nJMP LBL[1]\nEND');
  assert.equal(p.ops.length,8);
  assert.throws(()=>parse('L P[2] 151mm/s FINE\nEND'));
  assert.throws(()=>parse('WAIT 600.1\nEND'));
  assert.throws(()=>parse('DO[17]=ON\nEND'));
  assert.throws(()=>parse('JMP LBL[1]\nEND'));
  assert.throws(()=>parse('WAIT 1'));
  assert.throws(()=>normalizeProject({points:{},program:'J P[1] 30% FINE\nEND'}),/登録/);
  assert.throws(()=>normalizeProject({points:Object.fromEntries(Array.from({length:65},(_,i)=>[i+1,q(2)])),program:'END'}),/64/);
});
test('independent JOINT JOG, exact TEACH point and project roundtrip preserve commands only',()=>{
  const s=new Simulator();
  s.act('joint_jog',{axis:4,delta:5});
  tick(s);
  assert.deepEqual(s.state.axes,[0,0,0,5,0,0]);
  s.act('teach',{point:3});assert.deepEqual(s.state.points[3],s.state.axes);
  assert.equal(s.state.actual_angles,null);assert.equal(s.state.power_good,false); 
  const out=s.export(), t=new Simulator(JSON.parse(JSON.stringify(out)));
  assert.deepEqual(t.export(),out);
  assert.throws(()=>s.act('joint_jog',{axis:4,delta:6}));
  assert.throws(()=>s.act('arm'));
  s.act('remove_point',{point:3});assert.equal(s.state.points[3],undefined);
});
test('AUTO one instruction, pause/run/resume, WAIT DI and safety stop',()=>{
  const s=work('J P[1] 50% FINE\nWAIT DI[1]=ON\nDO[1]=ON\nWAIT 1\nEND');
  assert.throws(()=>s.act('run'),/AUTO/);assert.throws(()=>s.act('step'),/AUTO/);
  s.act('mode',{mode:'AUTO'});
  s.act('step');tick(s);
  assert.equal(s.state.status,'PAUSED');assert.equal(s.state.line,2);
  s.act('step');tick(s,.1);assert.equal(s.state.status,'RUN');
  s.act('set_di',{index:1,value:true});tick(s,.1);assert.equal(s.state.status,'PAUSED');
  s.act('resume');tick(s,.1);assert.equal(s.state.do[0],true);
  s.act('pause');tick(s,2);assert.equal(s.state.status,'PAUSED');
  s.act('stop');tick(s);
  assert.equal(s.state.status,'IDLE');assert.equal(s.state.do[0],false);
  assert.deepEqual(s.state.axes,q(2));
});
test('PTP then LIN reaches taught command, DONE clears DO, and busy motion cannot be queued',()=>{
  const s=work('J P[1] 50% FINE\nL P[2] 35mm/s FINE\nDO[2]=ON\nEND',{1:q(5,0,0,0,2),2:q(7,2,-2,0,3)});
  s.act('mode',{mode:'AUTO'});s.act('run');assert.throws(()=>s.act('run'));
  tick(s);assert.deepEqual(s.state.axes,q(7,2,-2,0,3));assert.equal(s.state.status,'IDLE');
  assert.equal(s.state.do[1],false);assert.equal(s.state.alarm,null);
});
test('malformed import is atomic and loop ends with a fault, not UI lockup',()=>{
  const s=work('LBL[1]\nJMP LBL[1]\nEND'), before=s.export();
  assert.throws(()=>s.act('import',{project:{points:{1:q(90)},program:'END'}}));
  assert.deepEqual(s.export(),before);
  s.act('mode',{mode:'AUTO'});s.act('run');tick(s,4);
  assert.equal(s.state.status,'IDLE');assert.match(s.state.alarm??'',/ループ/);
});
