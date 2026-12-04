/* Remote presentation uses the same UI and real telemetry; no credentials in JS. */
(function(){
 if(window.busaCloudInstalled)return;window.busaCloudInstalled=true;
 const localLiquidPanels=updateLiquidPanels;
 let waterSample=null,waterRate=null;
 updateLiquidPanels=function(s){
  localLiquidPanels(s);
  const w=s?.water,at=s?.uptime_ms;
  // Prefer the actual device rate. A rejected or explicitly unavailable sample must not become an inferred zero.
  if(w?.credible===false){
   waterSample=null;waterRate=null;setMeasured('coolingLph',null);
   get('homeCoolingRate').textContent='— л/ч';get('rigArtStage').classList.toggle('hasCooling',false);return;
  }
  if(w && Object.prototype.hasOwnProperty.call(w,'lpm')){
   waterSample=null;waterRate=null;return;
  }
  // Legacy telemetry without lpm may derive an average only from complete cumulative readings.
  if(w?.volume_complete===false||w?.seen_pulses!==true||!measured(w?.total_l_estimate)||!measured(at)){
   waterSample=null;waterRate=null;return;
  }
  if(!waterSample)waterRate=null;
  else if(at!==waterSample.at||w.total_l_estimate!==waterSample.total){
   waterRate=at>waterSample.at&&w.total_l_estimate>=waterSample.total?
    (w.total_l_estimate-waterSample.total)*3600000/(at-waterSample.at):null;
  }
  waterSample={at,total:w.total_l_estimate};
  setMeasured('coolingLph',waterRate);
  get('homeCoolingRate').textContent=(measured(waterRate)?decimal1.format(waterRate):'—')+' л/ч';
  get('rigArtStage').classList.toggle('hasCooling',measured(waterRate)&&waterRate>0);
 };
 const localMessage=message;
 message=function(text,kind){
  if(text==='Нет ответа ESP32: проверь локальный Wi-Fi')text='Нет свежих данных Google. Проверь интернет и отправку БУСА.';
  if(text==='Связь с ESP32 восстановлена')text='Получены свежие показания БУСА через интернет';
  localMessage(text,kind);
 };
 wifiRefreshNetworks=async function(){
  const select=get('net');select.disabled=true;
  try{
   const r=await fetch('/api/status');if(!r.ok)throw Error();const s=await r.json();
   const name=s.station?.ssid||'Нет подключения';select.replaceChildren(new Option(name,name));
   get('response').textContent=s.station?.connected?'Wi-Fi прибора: '+name:'ESP32 не подключён к Wi-Fi';
  }catch(e){get('response').textContent='Нет свежих данных о Wi-Fi прибора';}
 };
 networkLeds=function(info,station){
  const fresh=info?.cloud_fresh===true;
  get('internetLed').classList.toggle('internetOn',fresh&&station?.connected===true);
  get('googleLed').classList.toggle('googleOn',fresh);
  get('localLed').classList.toggle('localOn',fresh);
  get('internetLabel').textContent=fresh&&station?.connected===true?'ПОДКЛ':'ОТКЛ';
  get('googleLabel').textContent=fresh?'ПОДКЛ':'ОТКЛ';
  get('localLabel').textContent=fresh?'ДАННЫЕ':'НЕТ ДАННЫХ';
 };
 // Google is a telemetry channel. Device setup and uploading firmware require
 // a direct connection; these controls must not falsely report a remote save.
 for(const id of ['temperatureSave','tempCalSave','save','disconnectWifi','wifiRetry',
  'googleSave','googleTest','googleStop','manualUpdate','firmwareFile',
  'keyStart','keyNext','keyUndo','keyCancel','tftSave','tftTest','tftTheme',
  'screenSleep','screenWake','rmStart','rmStop','rmCheck']){
  const element=get(id);if(element)element.disabled=true;
 }
 for(const id of ['net','pass','googleUrl','googleToken','tftDriver','tftRotation','themeModeSelect']){
  const element=get(id);if(element)element.disabled=true;
 }
 for(const index of [0,1,2,3,5,7]){
  const panel=document.querySelector('[data-stab="'+index+'"]');
  if(panel&&!panel.querySelector('.cloudNote')){
   const note=document.createElement('p');note.className='hint cloudNote';
   note.textContent='Изменение настроек прибора доступно при подключении к Wi-Fi БУСА. Через интернет показываются данные из Google.';
   panel.prepend(note);
  }
 }
 const connectMenu=document.createElement('button');connectMenu.type='button';connectMenu.textContent='Подключение через интернет';
 connectMenu.className='btn';connectMenu.onclick=()=>{location.href='busa://connection';};
 const google=get('googleResult');if(google)google.after(connectMenu);
})();
