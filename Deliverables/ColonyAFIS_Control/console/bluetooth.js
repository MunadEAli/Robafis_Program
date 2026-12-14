'use strict';
let link={}, points=[], firstTick, linking=false, mode='sim', simBusy=false, simSteer=1;
const radioKey=key=>send('ble',{key});
const requestedTime=()=>Number($('legTime').value);
const launchModes={sim:'Webots · Virtual stripe',real:'MegaPi · USB serial',radio:'MegaPi · Makeblock_LE703E97931507'};
function cleanLine(){
 points=[];firstTick=null;
 $('outbound').hidden=true;$('trend').replaceChildren();$('trackState').textContent='No samples';
 $('balance').textContent='Right − left PWM';$('edge').textContent='Edge —';
 for(const k of ['eyeL','eyeR','angle'])$(k).textContent='—';
 $('bleResult').textContent=mode==='sim'?'Simulated data · Webots':'Physical readings · Saved to the session folder';
}
function linePanel(next){
 if(!c||busy||pending||linking||simBusy)return;
 if(profileDirty){notice('Save or discard calibration edits first.',true);return}
 mode=next;window.bleMode=true;link={};
 $('wireless').hidden=false;
 display('wireless');notice('');cleanLine();
 $('log').textContent=launchModes[mode]+' · Ready';
 $('bias').textContent='Keep still for two seconds during calibration.';
 $('lineNav').classList.add('on');
 document.body.classList.toggle('physical',mode!=='sim');
 for(const id in launchModes)$(id).classList.toggle('on',id===mode);
 paintLink();
}
$('lineNav').onclick=()=>linePanel(real?'real':'sim');
for(const id in nav) {
 const original=$('nav-'+id).onclick;
 $('nav-'+id).onclick=()=>{
  if(linking||simBusy)return;
  if(window.bleMode){
   window.bleMode=false;$('lineNav').classList.remove('on');$('wireless').hidden=true;
   $('radio').classList.remove('on');notice('');
   changeMode(mode!=='sim');render();
   document.body.classList.toggle('physical',real);
   $('log').textContent='Test bench · No active connection';
  }
  original();
 };
}
for(const id in launchModes)$(id).onclick=()=>{
 if(window.bleMode||id==='radio')linePanel(id);
 else changeMode(id==='real');
};
function paintLink(){
 if(!window.bleMode)return;
 const sim=mode==='sim',ok=link.ready&&link.connected,t=requestedTime();
 const valid=$('legTime').checkValidity(), changed=t!==link.runSeconds;
 for(const id in launchModes)$(id).disabled=linking||simBusy;
 document.querySelectorAll('#nav button').forEach(b=>b.disabled=linking||simBusy);
 document.querySelectorAll('.physicalOnly').forEach(el=>el.hidden=sim);
 document.querySelectorAll('.virtualOnly').forEach(el=>el.hidden=!sim);
 $('lineContext').textContent=launchModes[mode];
 $('pair').textContent=link.connected?'Disconnect':linking?'Cancel':'Connect';
 $('pair').disabled=!!link.motion;
 $('stop').disabled=sim?!simBusy:!link.connected;
 $('state').textContent=sim?(simBusy?'Simulating':'Simulation idle'):link.phase||'Disconnected';
 $('radioInfo').textContent=link.firmware?'hw_robot '+link.firmware:mode==='real'?'Connect one MegaPi by USB and close other serial monitors.':'Close other Bluetooth clients before connecting.';
 document.querySelectorAll('#wireless [data-key]').forEach(b=>b.disabled=!ok);
 $('strength').disabled=sim?simBusy:!ok;
 $('strength').textContent=['Steering —','Smooth','Medium','Strong'][sim?simSteer:link.steering||0]+' ↻';
 $('legTime').disabled=simBusy||!!link.motion||!!(linking&&!ok);
 $('applyTime').hidden=sim;
 $('applyTime').disabled=!ok||!changed||!valid;
 $('playback').disabled=simBusy;
 $('settingsInfo').textContent=sim?'Webots · PWM 140 · Timed stop':!ok&&!link.motion?'Choose a duration, then connect to apply it.':changed?'Apply the selected time before starting.':link.hostTimed?'Mac requests stop at '+t+' s. If the link drops, the board can run for '+link.seconds+' s.':'Board timer · '+link.seconds+' s · PWM '+link.speed;
 $('settingsInfo').className=link.hostTimed&&!changed?'note warn':'';
 $('eyes').textContent=link.eyes?'Pause eyes':'Read eyes';
 $('gyro').textContent=link.live?'Pause gyro':'Read gyro';
 $('turnOption').disabled=$('roundOption').disabled=sim||!link.turn||!link.cal||link.hostTimed;
 if($('turnOption').disabled)$('finish').value='g';
 $('finish').disabled=!ok||$('turnOption').disabled;
 $('turnHint').textContent=sim?'This Webots test follows the stripe for one leg.':!link.firmware?'Connect to check turn support.':!link.turn?'Half-turn requires updated hw_robot.':link.hostTimed?'Half-turn requires board timing.':!link.cal?'Calibrate the gyro for turns.':$('finish').value==='round'?t+' s out and '+t+' s back.':'Allow room to turn on the stripe.';
 $('bleRun').disabled=!valid||(sim?simBusy:!ok||changed||!link.speed||!link.steering);
 $('bleRun').textContent=simBusy||link.motion?'Run in progress':sim?'Run simulation':$('finish').value==='round'?'Review round trip':'Review physical run';
}
$('pair').onclick=()=>{
 if(linking){radioKey('disconnect');return}
 linking=true;link={phase:'Connecting'};notice('');cleanLine();
 $('log').textContent='Connecting…';paintLink();radioKey(mode==='real'?'usb':'connect');
};
document.querySelectorAll('#wireless [data-key]').forEach(b=>b.onclick=()=>{
 if(mode==='sim'&&b.id==='strength'){simSteer=simSteer%3+1;paintLink();return}
 radioKey(b.dataset.key);
});
$('legTime').oninput=paintLink;
$('applyTime').onclick=()=>{
 if(!link.ready||!$('legTime').reportValidity())return;
 link.ready=false;paintLink();radioKey('time:'+Math.round(requestedTime()*10));
};
$('legTime').onkeydown=e=>{if(e.key==='Enter'&&mode!=='sim')$('applyTime').click()};
$('finish').onchange=paintLink;
$('bleRun').onclick=()=>{
 if(mode!=='sim'){radioKey($('finish').value);return}
 cleanLine();notice('');simBusy=true;paintLink();
 $('log').textContent='Webots · Follow line';
 send('start',{mode:'simulation',task:'line',confirm:'',values:{...s,duration:Math.round(requestedTime()*1000),linePreset:simSteer,speed:$('playback').value}});
};
function simLine(m){
 if(m.line)log(m.line);
 if(m.frame){
  const f=m.frame;
  if(f.eyes){$('eyeL').textContent=f.eyes[0]?'Black':'White';$('eyeR').textContent=f.eyes[1]?'Black':'White'}
  if(f.pwm)plotTurn(f.ms,f.pwm[1]-f.pwm[0]);
  if(Number.isFinite(f.heading))$('angle').textContent=fmt(f.heading)+'°';
  $('trackState').textContent='Webots';
 }
 if(m.result){
  const r=m.result;
  $('trackState').textContent=r.outcome;$('edge').textContent='Edge '+fmt(r.edge_pct)+'%';
  $('bleResult').textContent=fmt(r.ms/1000)+' s · Wheel ticks '+r.left+' / '+r.right+' · Drift '+fmt(r.offset_mm)+' mm';
 }
 if(m.problem||m.error)notice(m.problem||m.error,true);
 if(m.done||m.running===false){simBusy=false;paintLink();log(m.done||'Stopped')}
}
function plotTurn(time,delta){
 if(!Number.isFinite(time)||!Number.isFinite(delta))return;
 if(firstTick==null)firstTick=time;
 points.push([time-firstTick,delta]);
 const span=Math.max(1000,time-firstTick),amp=Math.max(12,...points.map(p=>Math.abs(p[1])));
 const path=points.map(([t,d])=>(8+444*t/span).toFixed(1)+','+(52-d*44/amp).toFixed(1)).join(' ');
 $('trend').innerHTML='<path d="M8 52H452" stroke="#becfd5" stroke-dasharray="4 4"/><polyline fill="none" stroke="#007865" stroke-width="2" points="'+path+'"/>';
 $('balance').textContent=((time-firstTick)/1000).toFixed(1)+' s · ΔPWM '+delta;
}
function bleLine(line){
 if(!line)return;
 log(line);
 const f=line.split(',');
 if(line.startsWith('# Return cancelled')||line.startsWith('# Recovery stop'))notice(line.slice(2),true);
 if(line==='> g'||line==='> G'){
  const returning=link.phase==='Returning';
  $('outbound').hidden=!returning;
  if(returning)$('outbound').textContent='Outbound · '+$('edge').textContent+' · '+$('bleResult').textContent;
  $('trackState').textContent=link.phase;
  points=[];firstTick=null;$('trend').replaceChildren();$('edge').textContent='Edge —';
  $('bleResult').textContent='Following · Esc requests a stop.';
 }
 if(line==='> c')$('bias').textContent='Calibrating… keep the robot still.';
 if(line.startsWith('# IMU: gyro z bias')||line.startsWith('# gyro rejected')||line.startsWith('# IMU read failed')||line.startsWith('# IMU not found'))$('bias').textContent=line.slice(2);
 if(line.startsWith('# turn ')||line.startsWith('# G requires')||line.startsWith('# all motors off'))$('bleResult').textContent=line.slice(2);
 if(line.startsWith('# measured turn deg'))$('angle').textContent=line.split(' ').pop()+'°';
 if(f[0]==='G'&&f.length===9)$('angle').textContent=f[8]+'°';
 if(f[0]==='N'&&f.length===4){
  $('eyeL').textContent=f[3]==='0'?'Black':'White';
  $('eyeR').textContent=f[2]==='0'?'Black':'White';
 }
 if(f[0]==='L'&&f.length===8){
  $('eyeL').textContent=f[3]==='B'?'Black':'White';
  $('eyeR').textContent=f[4]==='B'?'Black':'White';
  $('angle').textContent=f[7]+'°';$('trackState').textContent=txt(f[2]);
  plotTurn(+f[1],f[6]-f[5]);
 }
 if(f[0]==='R'&&f.length===12){
  $('trackState').textContent=txt(f[1]);
  $('edge').textContent=+f[3]?'Edge '+Math.round(100*f[5]/f[3])+'%':'Edge —';
  $('bleResult').textContent=fmt(+f[3]/1000)+' s · Wheel ticks '+f[9]+' / '+f[10]+' · Heading change '+f[11]+'°';
 }
}
function bleReceive(raw){
 const event=JSON.parse(new TextDecoder().decode(Uint8Array.from(atob(raw),c=>c.charCodeAt(0))));
 if(event.warning){notice(event.warning,true);return}
 link=event;bleLine(event.line);
 if(event.closed){
  linking=false;link={};notice(event.line,event.line!=='Disconnected by operator.');
 }
 paintLink();
}
