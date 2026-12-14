'use strict';
const $=id=>document.getElementById(id), send=(cmd,data={})=>window.webkit.messageHandlers.desk.postMessage({cmd,...data});
const esc=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const fmt=x=>Number.isFinite(x)?+x.toFixed(2):'—';
const txt=x=>String(x).replaceAll('_',' ').replace(/^./,s=>s.toUpperCase());
const labels={straight:'Straight drive',line:'Line comparison',stationary:'Stationary pickup',nominal:'Water to Habitat',delivery:'Water to Habitat',empty:'Empty deposit',direct:'Direct PWM',balanced:'Balance candidate',photo:'30 mm optical offset',manual:'Manual controls',verify:'Offline checks',governor:'Governor',inspect:'Read sensors',stripe:'Check line eyes',jog:'Jaw pulse',rates:'Wheel rate report',robot:'Blocked turn',box:'Wide obstacle',slip:'Low grip',shifted:'Shifted cube',rotated:'Rotated cube',near:'Near cube',far:'Far cube','wrong-colour':'Wrong colour','short-close':'Short close'};
const info={
straight:'Speed control at request 140. Measure wheel travel and sideways drift.',
line:'Start with S2 on black and S1 on white. Preset 1 follows the left edge of the 10 mm stripe.',
direct:'Open-loop power. The real bench uses PWM 140. Compare at the same setting.',
balanced:'Simulate the candidate correction that slows the leading wheel.',
nominal:'Approach D2, identify Water, retract and deliver to Habitat.',
empty:'Leave D2 empty. Expect a stop after scanning.',
stationary:'Wheels stay still. Grip, retract and return Water at the pickup point.',
manual:'Click the Webots scene. WASD to drive, E/R for rack and C/O for jaws. Space stops.',
governor:'Open Webots with the Governor for supervised start and emergency stop.',
verify:'Run the offline checks, USB replay and Webots cases. Allow several minutes.',
inspect:'Use usb_delivery. Capture encoder, range, colour and gyro readings while disarmed.',
jog:'Use usb_delivery. One confirmed 100 ms pulse on 4B. Negative closes, positive opens.',
stripe:'Use hw_robot. Follow the prompts to check white, black and each line edge.',
rates:'Summarise the latest direct-drive measurements. No connection required.',
photo:'Test the reported 30 mm optical displacement. Grip confirmation may fail.'};
const nav={run:['Other tests','M3 3h7v7H3z M14 3h7v7h-7z M3 14h7v7H3z M14 14h7v7h-7z'],modules:['Modules','M5 5h14v14H5z M9 9h6v6H9z M9 2v3m6-3v3M9 19v3m6-3v3M2 9h3m-3 6h3m14-6h3m-3 6h3'],tune:['Parameters','M3 6h5m5 0h8M3 18h10m5 0h3M8 3h5v6H8zM13 15h5v6h-5z'],records:['Run history','M4 10a8.5 8.5 0 1 1 1 7 M4 4v6h6 M12 7v6l4 2']};
let c,s,task='straight',real=false,page='run',busy=false,data=[],records=[],promptAction,profileDirty=false,pending=false;
$('nav').innerHTML=Object.entries(nav).map(([id,[label,path]])=>`<button id="nav-${id}"><svg width="18" height="18" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linejoin="round"><path d="${path}"/></svg>${label}</button>`).join('');
const main=document.querySelector('main');
function notice(msg,warn=false){
 $('notice').hidden=!msg;$('notice').textContent=msg;$('notice').className=warn?'warn':'';
 if(msg)main.scrollTop=0;
}
function log(line){let v=$('log');v.textContent=(v.textContent+'\n'+line).slice(-20000);v.scrollTop=v.scrollHeight}
function display(id){page=id;for(let key in nav){$(key).hidden=id!==key;$('nav-'+key).classList.toggle('on',id===key)}main.scrollTop=0}
for(let id in nav)$('nav-'+id).onclick=()=>{if(!c)return;display(id)};
document.addEventListener('click',e=>{if(e.target.dataset.show)send('show',{target:e.target.dataset.show})});
$('manage').onclick=()=>display('modules');
function ask(title,note,cb,button='Continue',withInput=true){
 $('cancel').textContent='Cancel';$('cancel').onclick=()=>{$('dialog').close();if(busy)stop()};
 $('question').textContent=title;$('detail').textContent=note;$('answer').hidden=!withInput;$('answer').value='';$('proceed').textContent=button;
 promptAction=cb;$('dialog').showModal();if(withInput)$('answer').focus();
}
$('cancel').onclick=()=>{$('dialog').close();if(busy)stop()};
$('dialog').oncancel=()=>{if(busy)stop()};
$('proceed').onclick=()=>{let value=$('answer').value;$('dialog').close();promptAction(value)};
$('answer').onkeydown=e=>{if(e.key==='Enter')$('proceed').click()};
function stop(){if(window.bleMode){if(simBusy)send('stop');else if(link.connected)send('ble',{key:'s'});return}if(!busy)return;send('stop');$('stop').disabled=true;$('state').textContent='Stopping…';$('dialog').close()}
$('stop').onclick=stop;
document.addEventListener('keydown',e=>{if(e.key==='Escape'&&(busy||window.bleMode)){e.preventDefault();stop()}});
function setBusy(val){
 if(window.bleMode)return;
 busy=val;$('example').hidden=real||busy||data.length>0;
 document.querySelectorAll('section input:not(#cursor),section select,section button:not(.link),header .switch button').forEach(el=>{el.disabled=val||el.hasAttribute('data-locked')});
 $('stop').disabled=!busy;
 $('state').textContent=busy?(real?'USB session':'Running'):(real?'USB idle':'Simulation idle');
}
function changeMode(v){
 if(!c||busy||real===v)return;
 if(profileDirty){notice('Save or discard the calibration edits first.',true);display('tune');return}
 real=v;document.body.classList.toggle('physical',v);
 if(!(v?c.real:c.simulation).includes(task))task='straight';
 notice('');reset();render();display('run');
}
$('sim').onclick=()=>changeMode(false);$('real').onclick=()=>changeMode(true);
const isDrive=()=>['straight','line','direct','balanced'].includes(task);
const mission=()=>c.cases.includes(task);
const applies=f=>!real&&(mission()||isDrive())&&['trial',mission()?'mission':'drive',task].includes(f.scope);
function field(k,compact=false){
 const f=c.schema[k],v=s[k],a=f.limits;
 const sel=typeof a[0]==='string';
 return `<label>${compact?'':f.title} <em>${f.unit}</em>${sel?`<select aria-label="${f.title}" data-param="${k}">${a.map(z=>`<option value="${z}" ${v===z?'selected':''}>${txt(z)}</option>`).join('')}</select>`:`<input type="number" data-param="${k}" min="${a[0]}" max="${a[1]}" step="${a[2]}" value="${v??''}" title="${a[0]} to ${a[1]} ${f.unit}" required>`}</label>`;
}
const grid=keys=>'<div class="grid">'+keys.map(field).join('')+'</div>';
function faultNote(){
 const faults=Object.entries(c.schema).filter(([k,f])=>applies(f)&&f.group==='Module states'&&s[k]!=='normal');
 $('faults').hidden=!faults.length;
 $('faults').textContent=faults.map(([k,f])=>f.title+' · '+s[k]).join('   /   ');
}
document.addEventListener('input',e=>{
 const k=e.target.dataset.param;
 if(k){s[k]=e.target.type==='number'?(e.target.value===''?null:+e.target.value):e.target.value;
 document.querySelectorAll('[data-param="'+k+'"]').forEach(el=>{if(el!==e.target)el.value=s[k]??''});faultNote()}
 if(e.target.dataset.phys){profileDirty=true;if(!['geometry_verified','route_and_retention_verified','dc_jaws_4b_confirmed'].includes(e.target.dataset.phys)){
   for(let id of ['geometry_verified','route_and_retention_verified'])$('phys-'+id).checked=false;
 }}
});
function valid(){for(let el of document.querySelectorAll('[data-param]'))if(!el.checkValidity()){display(el.closest('section').id);el.reportValidity();return false}return true}
function setup(){
 const list=real?c.real:c.simulation;
 const choices=(title,keys)=>`<optgroup label="${title}">${keys.filter(k=>list.includes(k)).map(k=>`<option value="${k}" ${k===task?'selected':''}>${labels[k]}</option>`).join('')}</optgroup>`;
 const locked=real&&['nominal','empty'].includes(task)&&c.missing;
 let active=Object.keys(c.schema).filter(k=>applies(c.schema[k])&&['Starting pose','Direct power','Webots'].includes(c.schema[k].group));
 $('setup').innerHTML=`<label>Experiment<select id="task">${choices('Core tests',['straight','line','stationary','nominal','empty'])}${choices('Diagnostics',list.filter(k=>!['straight','line','stationary','nominal','empty'].includes(k)))}</select></label>
 <p>${info[task]||'Run a delivery challenge and inspect the stop reason and final cube position.'}</p>
 ${active.length?grid(active):''}
 ${real&&isDrive()?'<div class="note warn">hw_robot · 700 ms · request 140<br>Stow the rack and clear the path.</div>':''}
 ${real&&task==='straight'?'<p>Stationary pickup uses the separate hw_team commissioning controls.</p>':''}
 ${locked?'<div class="note warn">Delivery locked. Complete the physical measurements in Parameters.</div>':''}
 ${!real&&mission()?'<p>USB rehearsal · '+(task==='photo'?'offset head':'aligned optics')+' · simulated gyro</p>':''}
 ${!real&&isDrive()?'<p>Positive offset is left. Runs over 700 ms use a longer test strip.</p>':''}
 <div id="faults" class="note warn" hidden></div>
 <hr><div class="row"><button id="settings" class="link">${real?'Calibration':'Parameters'} →</button><span class="spacer"></span><button class="link" id="mods">Modules →</button></div>
 <button id="start" class="primary" ${locked?'data-locked disabled':''}>${locked?'Delivery locked':real?(task==='rates'?'Show report':'Review USB session'):task==='verify'?'Run offline checks':task==='manual'||task==='governor'?'Open '+labels[task]:'▶ &nbsp; Run simulation'}</button>`;
 $('settings').onclick=()=>display('tune');$('mods').onclick=()=>display('modules');
 $('task').onchange=e=>{task=e.target.value;reset();notice('');setup();modules();tuneSim()};
 $('start').onclick=start;faultNote();
 $('context').textContent=real?'MegaPi  /  USB':'Webots  /  R2025b';
}
function modules(){
 const keys=Object.keys(c.schema).filter(k=>c.schema[k].group==='Module states');
 $('modules').innerHTML=`<div class="title"><h1>Modules</h1><button id="back">Back to bench</button></div>
 <p>${real?'Readings come from the selected firmware. A dash means no sample. The 4B jaw state is a timing estimate.':'Change one simulated input at a time. Only states used by '+labels[task]+' apply to this run. Choices persist when switching experiments.'}</p>
 <div class="cards">${keys.map(k=>`<article><div class="row"><h2>${c.schema[k].title}</h2><span class="spacer"></span><span class="tag" id="module-${k}">—</span></div>${real?'':field(k,true)+`<p style="margin:8px 0 0">${applies(c.schema[k])?'Used in this test':({line:'Line test only',mission:'Pickup and delivery',trial:'Drive and delivery'})[c.schema[k].scope]}</p>`}</article>`).join('')}</div>
 <br>${real?'<button id="inspect">Go to disarmed sensor check</button>':'<button id="clearMods">Restore normal module states</button>'}`;
 $('back').onclick=()=>display('run');
 if(real)$('inspect').onclick=()=>{task='inspect';reset();render();display('run')};
 else $('clearMods').onclick=()=>{keys.forEach(k=>s[k]='normal');render();notice('All simulated modules restored.')};
}
function tuneSim(){
 if(real)return;
 $('tune').innerHTML=`<div class="title"><h1>Simulation parameters</h1><button id="saveSim" class="primary">Save defaults</button></div>
 <p>Changes apply to the next Webots trial. Defaults are local to this console. Physical calibration stays separate.</p>
 <div class="cards">${['Starting pose','Motor response','Webots','Line sensor'].map(group=>`<article><h2>${group}</h2><p>${group==='Starting pose'?'Drive only. Markings apply to line following.':group==='Line sensor'?'Simulation only. Both eyes use a finite footprint. Contrast changes detection on the same printed stripe.':group==='Motor response'?'Both bench and USB rehearsal. Rates model motor response at PWM 140.':'Playback for bench and delivery. Manual, Governor and offline checks use their original settings.'}</p>${grid(Object.keys(c.schema).filter(k=>c.schema[k].group===group))}</article>`).join('')}
 <article><h2>Reset values</h2><p>Includes module states. Save defaults to keep the change after relaunch.</p><div class="row"><button id="saved">Last saved</button><button id="factory">Project values</button></div></article></div><br><button id="toBench">Back to bench</button>`;
 $('saveSim').onclick=()=>{if(valid())send('preset',{values:s,preset:c.preset})};
 $('saved').onclick=()=>{s={...c.sim};render()};$('factory').onclick=()=>{s=Object.fromEntries(Object.entries(c.schema).map(([k,f])=>[k,f.default]));render()};
 $('toBench').onclick=()=>display('run');
}
function calibration(){
 const groups={'Drive & gyro':['wheel_radius_mm','wheel_track_mm','wheel_ticks_per_rev','gyro_z_sign','left_ticks_per_rev','right_ticks_per_rev','wheel_dead_pwm'],
 'Rack & jaws':['rack_stroke_mm','rack_ticks_out','rack_pwm_to_encoder_sign','rack_pwm_cap','jaw_pwm_cap','jaw_close_ms','jaw_open_ms'],
 'Mounted sensors':['sonar_port','sonar_left_mm','sonar_to_jaws_forward_mm','sonar_max_mm','jaw_home_left_mm','jaw_forward_mm','optical_to_jaws_mm','colour_tolerance','empty_rgb_over_clear']};
 const names={rack_ticks_out:'Usable ticks (40–800)',rack_pwm_to_encoder_sign:'Rack polarity (+1)',gyro_z_sign:'Gyro Z sign (−1 or 1)',empty_rgb_over_clear:'Empty R, G, B divided by clear (comma separated)',jaw_pwm_cap:'Jaw PWM cap (1–120)',rack_pwm_cap:'Rack PWM cap (1–180)',sonar_max_mm:'Echo gate (100–220 mm)',left_ticks_per_rev:'Left ticks/rev (optional)',right_ticks_per_rev:'Right ticks/rev (optional)',wheel_dead_pwm:'Dead PWM (optional)'};
 const checks={dc_jaws_4b_confirmed:'I verified jaw wiring and polarity on 4B',geometry_verified:'I measured and verified the physical geometry',route_and_retention_verified:'I verified clearance, IMU and held-cube detection'};
 $('tune').innerHTML=`<div class="title"><h1>Physical calibration</h1><button class="primary" id="saveReal">Review changes</button></div>
 <div class="note warn">Delivery profile only. Use measured values. Blank fields can be saved for later. Changes reset geometry and route approval. Existing firmware limits remain in force.</div>
 <div class="cards">${Object.entries(groups).map(([name,keys])=>`<article><h2>${name}</h2><div class="grid">${keys.map(k=>`<label class="${k==='empty_rgb_over_clear'?'wide':''}">${names[k]||txt(k)}<input type="${k==='empty_rgb_over_clear'?'text':'number'}" step="any" data-phys="${k}" value="${esc(c.profile[k])}" placeholder="Unmeasured"></label>`).join('')}</div></article>`).join('')}
 <article><h2>Physical checks</h2>${Object.entries(checks).map(([k,v])=>`<label class="check"><input type="checkbox" id="phys-${k}" data-phys="${k}" ${c.profile[k]===true?'checked':''}>${v}</label>`).join('')}
 <p>${c.missing?'Locked · '+esc(txt(c.missing)):'Profile complete. Board checks still apply.'}</p>
 <button id="discard">Discard edits</button></article></div>`;
 $('discard').onclick=()=>{profileDirty=false;send('init')};
 $('saveReal').onclick=()=>{
   let values={};
   for(const el of document.querySelectorAll('[data-phys]')){
     const k=el.dataset.phys,v=el.value.trim();
     if(!el.checkValidity()){el.reportValidity();return}
     if(k==='empty_rgb_over_clear'&&v&&(v.split(',').length!==3||v.split(',').some(t=>!t.trim()||!Number.isFinite(+t)))){notice('Enter three comma-separated RGB ratios.',true);return}
     values[k]=el.type==='checkbox'?el.checked:v===''?null:k==='empty_rgb_over_clear'?v.split(',').map(Number):+v;
   }
   const diff=Object.keys(values).filter(k=>JSON.stringify(values[k])!==JSON.stringify(c.profile[k]??null));
   if(!diff.length){profileDirty=false;notice('No physical changes.');return}
   ask('Update the physical profile?',diff.map(k=>txt(k)+'   '+(c.profile[k]??'—')+' → '+(values[k]??'—')).join('\n')+'\n\nType SAVE to back up and replace the profile.',confirm=>send('profile',{values,revision:c.revision,confirm}),'Save profile');
 };
}
function start(){
 if(busy||pending||(!real&&!valid()))return;
 if(profileDirty){notice('Save or discard physical edits before starting.',true);display('tune');return}
 const launch=confirm=>{pending=true;reset();notice('');$('log').textContent=labels[task]+' · '+(real?'Physical':'Simulation');
 setBusy(true);send('start',{mode:real?'real':'simulation',task,values:s,confirm})};
 if(real&&task!=='rates')ask('Connect to MegaPi?',labels[task]+'\nClose other monitors. Keep motor power within reach. Use '+(isDrive()||task==='stripe'?'hw_robot':'usb_delivery')+'.\n\nType USB to connect. Motion has a separate confirmation.',v=>{if(v==='USB')launch(v);else notice('Connection cancelled.',true)},'Connect');
 else launch('');
}
$('example').onclick=()=>{
 if(!busy){
   $('source').textContent='Example · Webots';
   notice('Recorded simulation · 700 ms straight drive. The graph shows command-time samples.');
   send('replay',{id:'example'});
 }
};
function reset(){data=[];$('source').textContent='Waiting';$('cursor').hidden=true;draw()}
function draw(index=data.length-1){
 $('example').hidden=real||busy||data.length>0;
 const frame=data[index]||{},d=frame.sensor||frame, a=frame.action||frame;
 const pairs=[['Left ticks',fmt(d.left)],['Right ticks',fmt(d.right)],frame.sensor?['Heading °',fmt(a.heading_deg)]:['Drift mm',fmt(d.offset_mm)]];
 $('metrics').innerHTML=pairs.map(([k,v])=>`<div><span class="muted">${k}</span><b>${v}</b></div>`).join('');
 const time=r=>r.ms??r.sensor?.tick??0,dt=data.length?time(frame)-time(data[0]):0;
 $('elapsed').textContent=data.length?(dt/1000).toFixed(2)+' s · '+txt(frame.phase||'drive'):'No samples';
 const keys=['left','right'],pts=data.slice(0,index+1).map(r=>r.sensor||r);
 const vals=pts.flatMap(r=>[r.left,r.right]).filter(Number.isFinite);
 let lo=Math.min(0,...vals),hi=Math.max(1,...vals),span=hi-lo;
 let svg='';
 for(let i=0;i<5;i++){
  const y=12+i*32;
  svg+=`<path d="M47 ${y}H493" stroke="#e4ebee"/><text x="40" y="${y+4}" text-anchor="end" fill="#627888" font-size="11">${data.length?Math.round(hi-i*span/4):''}</text>`;
 }
 if(!pts.length)svg+='<text x="255" y="80" text-anchor="middle" fill="#65798c" font-size="13">Run a test or replay a recorded trace</text>';
 else {
  keys.forEach((k,i)=>svg+=`<polyline fill="none" stroke="${i?'#466cdc':'#00816e'}" stroke-linejoin="round" stroke-width="2.6" points="${pts.map((r,j)=>(47+446*(time(data[j])-time(data[0]))/Math.max(1,dt))+','+(140-128*(r[k]-lo)/span)).join(' ')}"/>`);
  svg+=`<text x="47" y="160" fill="#627888" font-size="11">0 s</text><text x="493" y="160" text-anchor="end" fill="#627888" font-size="11">${(dt/1000).toFixed(2)} s</text>`;
 }
 $('chart').innerHTML=svg;
 const cells={motorL:['Left · 1',d.left!=null?d.left+' ticks':'—'],motorR:['Right · 2',d.right!=null?d.right+' ticks':'—'],
 eyes:['S2 / S1 · P5',d.eyes?d.eyes.map(x=>x?'Black':'White').join(' / '):'—'],
 gyro:['Gyro Z · P8',d.gyro_ok?fmt(d.gz/65.5)+' °/s':d.gyro_ok===0?'Missing':'—'],
 sonar:['Sonar · P6',d.sonar?d.sonar+' mm':d.sonar===0?'No echo':'—'],
 colour:['Colour · P7',d.colour_status===1?(d.colour_kind===2?'Water':d.colour_kind?'Other':'Unclassified'):d.colour_status!=null?'Invalid':'—'],
 rack:['Rack · 3',d.rack!=null?d.rack+' ticks':'—'],jaw:['Jaws · 4B',['Unknown','Open ref.','Closing','Closed est.','Opening','Released est.'][d.jaw_state]||'—']};
 $('readings').innerHTML=Object.entries(cells).map(([k,[n,v]])=>{if($('module-'+k))$('module-'+k).textContent=v;return `<div>${n}<strong>${esc(v)}</strong></div>`}).join('');
 if(d.ratios?.length)$('readings').innerHTML+='<div>RGB / clear<strong>'+esc(d.ratios.map(fmt).join(' / '))+'</strong></div>';
 if(frame.pwm)$('readings').innerHTML+='<div>PWM · L / R<strong>'+esc(frame.pwm.slice(0,2).join(' / '))+'</strong></div>';
}
$('cursor').oninput=e=>draw(+e.target.value);
function review(){
 $('cursor').hidden=data.length<2;$('cursor').max=Math.max(0,data.length-1);$('cursor').value=data.length-1;draw();
}
function renderHistory(){
 $('records').innerHTML=`<div class="title"><h1>Run history</h1><button id="reload">Refresh</button></div>
 <article><div class="row"><select id="filter" aria-label="Filter runs"><option value="">All experiments</option>${[...new Set(records.map(r=>r.task))].map(k=>`<option value="${esc(k)}">${esc(labels[k]||k)}</option>`).join('')}</select><button id="compare">Compare latest</button></div>
 <p style="margin-top:12px">Review a trace without connecting to hardware. Drift is measured in mm, right is negative.</p><div style="overflow:auto"><table><thead><tr><th>Date / source</th><th>Experiment</th><th>L / R ticks</th><th>Drift</th><th>Edge</th><th>Outcome</th><th></th></tr></thead><tbody id="rows"></tbody></table></div></article>`;
 const rows=(compare=false)=>{
   const filter=$('filter').value;
   let list=records.filter(r=>!filter||r.task===filter);
   if(compare){
     const key=filter||list[0]?.task;
     $('filter').value=key;
     list=['simulation','real'].map(mode=>list.find(r=>r.mode===mode&&r.task===key)).filter(Boolean);
     notice(!list.length?'No runs available for comparison.':list.length===2?'Latest pair. Verify conditions and control modes before comparing.':'Only one source has a saved run for this experiment.',list.length!==2);
   }
   $('rows').innerHTML=list.map(r=>`<tr><td>${esc((r.time||r.name).slice(0,16).replace('T',' '))}<br><span class="tag">${esc(r.mode)}</span></td><td>${esc(labels[r.task]||r.task)}<br><small>${esc(r.ms!=null?r.ms+' ms':r.finish_s?r.finish_s+' s':'')}</small></td><td>${fmt(r.left)} / ${fmt(r.right)}</td><td>${fmt(r.offset_mm)}</td><td>${r.edge_pct==null?'—':fmt(r.edge_pct)+'%'}</td><td>${esc(r.outcome)}</td><td><button class="link" data-replay="${r.id}">Review</button><br>${r.mode==='simulation'&&r.options?'<button class="link" data-reuse="'+r.id+'">Use settings</button><br>':''}<button class="link" data-file="${r.id}">File ↗</button></td></tr>`).join('')||'<tr><td colspan="7">No saved runs</td></tr>';
 };
 $('rows').onclick=e=>{
   const id=e.target.dataset.replay;
   if(e.target.dataset.reuse&&!busy){
     if(profileDirty){display('tune');notice('Save or discard physical edits first.',true);return}
     const r=records.find(x=>x.id===e.target.dataset.reuse);
     const next=r.task==='delivery'?'nominal':r.task;
     if(!c.simulation.includes(next)){notice('This experiment is unavailable.',true);return}
     if(real)changeMode(false);
     task=next;
     for(const [k,f] of Object.entries(c.schema))if(applies(f))s[k]=r.options[k]??f.default;
     reset();render();display('run');
     notice('Loaded '+labels[task]+' settings. Check the starting values and module states before running.');
     return;
   }
   if(e.target.dataset.file)send('show',{id:e.target.dataset.file});
   if(id&&!busy){
     const r=records.find(x=>x.id===id);
     display('run');reset();$('source').textContent='Replay · '+r.mode;
     notice('Recorded '+(labels[r.task]||r.task)+' · '+r.mode+' · '+r.outcome+' · '+(r.time||r.name));
     $('log').textContent=JSON.stringify(r,null,2);send('replay',{id});
   }
 };
 $('filter').onchange=()=>rows();$('compare').onclick=()=>rows(true);$('reload').onclick=()=>send('history');rows();
}
function render(){
 $('real').classList.toggle('on',real);$('sim').classList.toggle('on',!real);
 setup();modules();if(real)calibration();else tuneSim();renderHistory();draw();setBusy(busy);
}
function receive64(raw){
 const m=JSON.parse(new TextDecoder().decode(Uint8Array.from(atob(raw),c=>c.charCodeAt(0))));
 if(window.bleMode&&simBusy){simLine(m);return}
 if(m.config){c=m.config;if(!real||!s)s={...c.sim};profileDirty=false;render();if(!window.started){window.started=true;linePanel(window.openRadioOnReady?"radio":"sim")}}
 if(m.history){records=m.history;renderHistory();if(busy)setBusy(true)}
 if(m.notice)notice(m.notice);
 if(m.running!==undefined){pending=false;setBusy(m.running)}
 if(m.line)log(m.line);
 if(m.snapshot){data=[m.snapshot];review();$('source').textContent='USB capture'}
 if(m.summary)notice(m.summary);
 if(m.error)notice(m.error,true);
 if(m.prompt&&busy&&!$('stop').disabled){
  if(m.prompt.startsWith('Capture')){
    ask('Disarmed sensor capture','Position the sample, then choose Capture. Finish ends this sensor session.'+(data.length?'\n\n'+$('readings').innerText:''),()=>send('answer',{key:m.key,value:''}),'Capture',false);
    $('cancel').textContent='Finish';
    $('cancel').onclick=()=>{$('dialog').close();send('answer',{key:m.key,value:'q'})};
    return;
  }
  let recent=$('log').textContent.split('\n').slice(-4).join('\n');
  ask('Operator confirmation',recent+'\n\n'+m.prompt,value=>send('answer',{key:m.key,value}));
 }
 if(m.frame){data.push(m.frame);$('source').textContent=real?'USB · sampled':'Webots · sampled';draw()}
 if(m.replay){data=m.replay;review();if(!data.length)notice($('notice').textContent+' · Summary only. See session log.')}
 if(m.problem){log(m.problem);notice(m.problem,true)}
 if(m.result){
   const r=m.result;
   log(JSON.stringify(r,null,2));
   notice([r.outcome,r.left!=null?'L / R '+r.left+' / '+r.right+' ticks':'',r.offset_mm!=null?'Settled drift '+r.offset_mm+' mm':'',r.edge_pct!=null?'Edge '+r.edge_pct+'%':'',r.finish_s?r.finish_s+' s':'',r.cube_xy_mm?'Cube '+r.cube_xy_mm.join(', ')+' mm':''].filter(Boolean).join('  ·  '),!['timed stop','in Habitat','expected stop','stationary pickup and return'].includes(r.outcome)||r.edge_pct===0)
 }
 if(m.done){$('dialog').close();$('state').textContent=m.done;$('source').textContent=data.length?'Last session':'No samples';review();log(m.done);
 if(m.done==='Stopped')notice(real?'Session interrupted. Verify the robot has stopped and check motor power. '+$('notice').textContent:'Session stopped.',true);
 else if($('notice').hidden)notice(m.done+' · '+labels[task]+'. See the session log.',!!m.code)}
}
window.onerror=(msg,url,line)=>notice(msg+' · '+line,true);
display('run');
send('init');
