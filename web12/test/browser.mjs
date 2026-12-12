import assert from 'node:assert/strict';
import fs from 'node:fs/promises';
import path from 'node:path';
import {pathToFileURL} from 'node:url';
import {chromium} from 'playwright-core';

const browser=await chromium.launch({executablePath:process.env.CHROMIUM_BIN||'/usr/bin/chromium',headless:true,args:['--no-sandbox','--disable-dev-shm-usage','--no-proxy-server','--use-gl=angle','--use-angle=swiftshader','--enable-unsafe-swiftshader']});
const file=path.resolve('dist/index.html'),url=pathToFileURL(file).href;
const out=path.resolve('docs');
await fs.mkdir(out,{recursive:true});
const result=[];
const wait=async(f,p,optional)=>p.waitForFunction(f,optional,{timeout:8000});
const launchErrors=p=>{const errors=[];p.on('pageerror',e=>errors.push(String(e)));return errors;};
try{
  const ctx=await browser.newContext({offline:true,viewport:{width:1440,height:1040},acceptDownloads:true});
  const page=await ctx.newPage(), errors=launchErrors(page), requests=[];
  page.on('request',r=>{if(/^(https?|wss?):/.test(r.url()))requests.push(r.url());});
  page.on('dialog',d=>d.accept());
  await page.goto(url);await page.locator('#viewport canvas').waitFor({state:'visible'});
  await wait(()=>document.querySelector('#source-label').textContent==='オフライン SIM',page);
  assert.equal(await page.locator('#no-3d').isHidden(),true);
  await page.screenshot({path:path.join(out,'desktop.png'),fullPage:true});
  const jog=page.getByRole('button',{name:'J1 プラス'});
  await jog.click();
  await wait(()=>document.querySelector('[data-joint="0"]').textContent==='5.0°'&&document.getElementById('run-status').textContent==='IDLE',page);
  await page.locator('#cart-frame').click();
  await page.getByLabel('JOG刻み').selectOption('1');
  const pose=await page.locator('[data-pose="0"]').textContent();
  await page.getByRole('button',{name:'X プラス',exact:true}).click();
  await wait(prev=>document.getElementById('run-status').textContent==='IDLE'&&document.querySelector('[data-pose="0"]').textContent!==prev,page,pose);
  await page.locator('[data-tab="points"]').click();
  await page.locator('#capture').click();await page.getByRole('button',{name:'P[3] 編集'}).click();
  await page.locator('#pt0').fill('7');
  await page.locator('#point-form button[type="submit"]').click();
  await wait(()=>[...document.querySelectorAll('.point p')].some(x=>x.textContent.startsWith('7.00°')),page);
  await page.locator('[data-tab="script"]').click();
  await page.locator('#script').fill('L P[2] 151mm/s FINE\nEND');await page.locator('#apply-program').click();
  await wait(()=>document.getElementById('toast').textContent.includes('速度が範囲外'),page);
  await page.locator('#script').fill('J P[3] 90% FINE\nWAIT DI[1]=ON\nDO[1]=ON\nWAIT 1.0\nEND');
  await page.locator('#apply-program').click();
  await page.locator('#auto-mode').click();await page.locator('#step').click();
  await wait(()=>document.getElementById('run-status').textContent==='PAUSED'&&document.getElementById('line-number').textContent==='LINE 2',page);
  await page.locator('#resume').click();await wait(()=>document.getElementById('run-status').textContent==='RUN',page);
  await page.locator('[data-tab="io"]').click();await page.getByRole('button',{name:'DI 01 / OFF'}).click();
  await page.getByRole('button',{name:'DO 01 / ON'}).waitFor({state:'visible'});
  await page.locator('#stop').click();await wait(()=>document.getElementById('run-status').textContent==='IDLE',page);
  await page.getByRole('button',{name:'DO 01 / OFF'}).waitFor({state:'visible'});
  await page.locator('[data-tab="settings"]').click();await page.locator('#local-save').click();
  const download=page.waitForEvent('download');await page.locator('#export').click();
  const asset=await download, bundle=JSON.parse(await fs.readFile(await asset.path(),'utf8'));
  assert.equal(asset.suggestedFilename(),'microrobot6-project.json');
  assert.equal(bundle.points[3][0],7);assert.equal(bundle.config.joints.length,6);
  bundle.points[3][0]=9;
  await page.locator('#import-file').setInputFiles({name:'project.json',mimeType:'application/json',buffer:Buffer.from(JSON.stringify(bundle))});
  await page.locator('[data-tab="points"]').click();
  await wait(()=>[...document.querySelectorAll('.point p')].some(x=>x.textContent.startsWith('9.00°')),page);
  await page.locator('[data-tab="settings"]').click();await page.locator('#local-load').click();await page.locator('[data-tab="points"]').click();
  await wait(()=>[...document.querySelectorAll('.point p')].some(x=>x.textContent.startsWith('7.00°')),page);
  assert.equal(requests.length,0);assert.deepEqual(errors,[]);result.push('PASS desktop offline file://, WebGL, JOG joint/base, teach/edit, parse/speed limit, AUTO step/snapshot, DI/DO, STOP, JSON and browser store; zero HTTP/WS requests');
  await ctx.close();
  const mobile=await browser.newContext({offline:true,viewport:{width:390,height:844},deviceScaleFactor:1,isMobile:true,hasTouch:true});
  const mp=await mobile.newPage(),me=launchErrors(mp);
  await mp.goto(url);await mp.locator('#viewport canvas').waitFor();
  await mp.locator('[data-tab="jog"]').scrollIntoViewIfNeeded();
  await wait(()=>document.getElementById('stop').getBoundingClientRect().top>=0&&document.getElementById('stop').getBoundingClientRect().bottom<innerHeight,mp);
  assert.equal(await mp.evaluate(()=>document.documentElement.scrollWidth<=innerWidth),true);
  await mp.evaluate(()=>window.scrollTo(0,0));await mp.screenshot({path:path.join(out,'mobile.png'),fullPage:true});assert.deepEqual(me,[]);
  result.push('PASS mobile 390 px with touch; no horizontal page overflow; sticky software STOP visible after scrolling');
  await mobile.close();

  const net=await browser.newContext({viewport:{width:1180,height:850}});
  const mock=await net.newPage(), we=launchErrors(mock), actions=[];
  const html=await fs.readFile(file,'utf8'), z=[0,0,0,0,0,0];
  const current={type:'state',mode:'TEACH',axes:z,pose:z,armed:true,pending_arm:false,stop_ok:true,power_good:true,position_known:true,status:'IDLE',alarm:null,millivolts:5030,milliamps:140,points:{1:z},program:'END',di:Array(16).fill(false),do:Array(16).fill(false),percent:60,actual_angles:null,line:0,
    config:{axes:Array.from({length:6},()=>({a:34,d:14,alpha:90,offset:0,min:-60,max:60,direction:1,deg_s:45,low_us:1100,high_us:1900,pwm_direction:1})),profile:'SCurve'}};
  let websocket;
  await mock.route('http://192.168.4.1/',r=>r.fulfill({status:200,contentType:'text/html; charset=utf-8',body:html}));
  await mock.routeWebSocket('ws://192.168.4.1/ws',ws=>{
    websocket=ws;
    ws.onMessage(m=>{
      const x=JSON.parse(m);actions.push(x.op);
      const ok=x.op==='auth'?x.token==='bench-test-token':x.op==='run'?current.mode==='AUTO'&&current.armed&&current.power_good:true;
      if(ok&&x.op==='mode'){current.mode=x.mode;current.armed=false;current.pending_arm=false;current.power_good=false;current.position_known=false;}
      if(ok&&x.op==='arm'){assert.equal(x.pose_confirmed,true);assert.equal(x.axes.length,6);current.pending_arm=true;}
      if(ok&&x.op==='run'){current.status='RUN';current.line=1;}
      if(ok&&x.op==='stop'){current.armed=false;current.power_good=false;current.pending_arm=false;current.position_known=false;current.status='IDLE';}
      ws.send(JSON.stringify({type:'ack',id:x.id,ok,error:ok?undefined:'mock denied'}));
      if(x.op==='state'||x.op==='auth')ws.send(JSON.stringify(current));
    });
  });
  await mock.goto('http://192.168.4.1/');await mock.locator('#device-view').click();await mock.locator('#device-token').fill('bench-test-token');
  await mock.locator('#connection-go').click();
  await wait(()=>document.getElementById('source-label').textContent==='実機接続'&&document.getElementById('power').textContent.includes('ON'),mock);
  assert.equal(actions.filter(x=>x==='arm').length,0);
  await mock.locator('#auto-mode').click();await wait(()=>document.getElementById('arm')!==null,mock);
  assert.equal(actions.filter(x=>x==='arm').length,0);
  await mock.locator('[data-tab="script"]').click();assert.equal(await mock.locator('#run').isDisabled(),true);
  await mock.locator('#arm').click();
  for(let i=0;i<6;i++){assert.equal(await mock.locator('#am'+i).inputValue(),'');await mock.locator('#am'+i).fill('0');}
  await mock.locator('#arm-confirm').check();await mock.locator('#arm-form button[type="submit"]').click();
  await wait(()=>document.getElementById('arm-note').textContent.includes('物理 ARM 待ち'),mock);
  assert.equal(await mock.locator('#run').isDisabled(),true);
  assert.equal(actions.filter(x=>x==='arm').length,1);
  current.power_good=true;current.armed=true;current.position_known=true;current.pending_arm=false;
  websocket.send(JSON.stringify(current));
  await mock.locator('#run').click();await wait(()=>document.getElementById('run-status').textContent==='RUN',mock);
  await mock.locator('#stop').click();await wait(()=>document.getElementById('run-status').textContent==='IDLE'&&document.getElementById('power').textContent.includes('OFF'),mock);
  assert.equal(actions.filter(x=>x==='arm').length,1);
  assert.ok(actions.includes('ping')&&actions.includes('state'));
  assert.deepEqual(we,[]);
  result.push('PASS mocked device same-origin WS; connect/auth, periodic state+ping, mode change disarm, manual pose entry, explicit ARM request only, separate mock physical ARM before AUTO run, stop; not a physical device test');
  await net.close();
  for(const x of result)console.log(x);
  await fs.writeFile(path.join(out,'browser-tests.txt'),result.join('\n')+'\n','utf8');
} finally {await browser.close();}
