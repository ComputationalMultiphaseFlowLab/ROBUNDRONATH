// ROBU remote, the iPad app. It only shows and sends: rc_remote3 on the Mac does all the computing
// (connectivity/web_remote.h has the messages). Nothing here talks to anything but the Mac.
'use strict';
const $ = id => document.getElementById(id);
const SEND_MS = 50;            // the sticks, 20 times a second, also at rest: the Mac stops ROBU when they stop coming
const LOST_MS = 1500;          // nothing from the Mac for this long: connect again
const VIDEO_STALE_MS = 1000;

let ws = null, joined = false, replaced = false, S = null;
let heardAt = 0, frameAt = 0, retry = 500, retryTimer = 0;

// ---- the connection ----
const send = text => { if (ws && ws.readyState === 1) ws.send(performance.now().toFixed(1) + ' ' + text); };
const cmd = text => { if (joined) send('cmd ' + text); };
const store = {   // (storage can be refused)
  get: () => { try { return localStorage.getItem('robu-key'); } catch { return null; } },
  set: v => { try { v ? localStorage.setItem('robu-key', v) : localStorage.removeItem('robu-key'); } catch {} }
};

function connect(code) {
  clearTimeout(retryTimer);
  if (ws) { ws.onclose = ws.onmessage = null; ws.close(); }
  joined = replaced = false;
  release();
  const key = store.get();
  if (!code && !key) { pairing(''); return; }
  const w = ws = new WebSocket('wss://' + location.host + '/ws');
  w.binaryType = 'blob';
  heardAt = performance.now() + 4000;   // time to connect
  let refused = false;
  w.onopen = () => send(code ? 'code ' + code : 'key ' + key);
  w.onclose = () => {
    if (ws !== w) return;
    ws = null; joined = false; release(); micOff();
    if (refused || replaced || document.hidden || (S && S.phase === 'closed' && !retry)) return;
    cover('Connecting to the Mac', 'ROBU has stopped. Keep the remote running on the Mac, and both on the same Wi-Fi.');
    retryTimer = setTimeout(connect, retry);
    retry = Math.min(4000, retry * 1.5);
  };
  w.onmessage = e => {
    if (ws !== w) return;
    heardAt = performance.now();
    if (typeof e.data !== 'string') { picture(e.data, w); return; }
    const m = JSON.parse(e.data);
    if ('paired' in m) { if (m.paired) store.set(m.paired); joined = true; retry = 500; awake(); }
    else if (m.refused) {
      refused = true;
      if (m.refused === 'key') store.set(null);
      pairing(m.refused === 'locked' ? 'Too many wrong codes. Wait a minute, then use the new code from the Mac.'
            : m.refused === 'code' ? 'That code is not right.' : '');
    }
    else if (m.replaced) { replaced = true; cover('Another device is driving ROBU', 'Only one can be connected at a time.', 'Take over'); }
    else { S = m; show(); }
  };
}
// the app closed, the iPad locked: say so, so ROBU stops at once
function leave() { if (joined) { release(); send('in 0 0 0 0'); send('bye'); } if (ws) { const w = ws; ws = null; w.close(); } joined = false; micOff(); }
document.addEventListener('visibilitychange', () => { if (document.hidden) leave(); else if (!replaced) { retry = 500; connect(); } });
addEventListener('pagehide', leave);
setInterval(() => {
  const now = performance.now();
  if (joined) send(`in ${drive.x.toFixed(3)} ${drive.y.toFixed(3)} ${cam.x.toFixed(3)} ${cam.y.toFixed(3)}`);
  if (ws && !replaced && now - heardAt > LOST_MS) {
    const w = ws;
    w.onmessage = null;
    const closed = w.onclose;
    w.onclose = null;
    w.close();
    if (closed) closed();
  }
  $('stale').hidden = !(S && S.video && frameAt && now - frameAt > VIDEO_STALE_MS);
}, SEND_MS);

let lock = null;
async function awake() {   // the screen stays on
  try { if (navigator.wakeLock && (!lock || lock.released)) lock = await navigator.wakeLock.request('screen'); } catch {}
}
document.addEventListener('pointerdown', awake);

// ---- the video ----
const ctx = $('video').getContext('2d');
let drawing = false, waiting = null;
async function picture(blob, w) {
  if (drawing) { if (waiting && w.readyState === 1) w.send('ack'); waiting = blob; return; }   // only the newest
  drawing = true;
  try {
    const url = URL.createObjectURL(blob), img = new Image();
    img.src = url;
    try { await img.decode(); ctx.drawImage(img, 0, 0, 800, 600); frameAt = performance.now(); } finally { URL.revokeObjectURL(url); }
  } catch {}
  drawing = false;
  if (w.readyState === 1) w.send('ack');
  if (waiting) { const b = waiting; waiting = null; picture(b, w); }
}

// ---- the sticks ----
let blocked = false;   // after STOP, or a lost connection: both thumbs off before driving again
function stick(id, twice) {
  const el = $(id), knob = el.firstElementChild, s = {x: 0, y: 0, id: null};
  let tapAt = 0, far = 0;
  const put = (x, y) => { s.x = x; s.y = y; knob.style.transform = `translate(${x * 68}%, ${y * 68}%)`; };
  const move = e => {
    const r = el.getBoundingClientRect(), R = r.width * 0.36;
    let x = (e.clientX - r.left - r.width / 2) / R, y = (e.clientY - r.top - r.height / 2) / R;
    const d = Math.hypot(x, y);
    far = Math.max(far, d);
    if (d > 1) { x /= d; y /= d; }
    if (blocked || !joined) put(0, 0); else put(x, y);
  };
  s.drop = () => { put(0, 0); };
  s.end = () => { s.id = null; el.classList.remove('held'); put(0, 0); if (drive.id === null && cam.id === null) blocked = false; };
  el.addEventListener('pointerdown', e => {
    e.preventDefault();
    if (s.id !== null) return;
    s.id = e.pointerId; far = 0;
    try { el.setPointerCapture(e.pointerId); } catch {}
    el.classList.add('held');
    move(e);
  });
  el.addEventListener('pointermove', e => { if (e.pointerId === s.id) move(e); });
  for (const t of ['pointerup', 'pointercancel', 'lostpointercapture']) el.addEventListener(t, e => {
    if (e.pointerId !== s.id) return;
    if (t === 'pointerup' && twice && far < 0.4) {
      if (e.timeStamp - tapAt < 350) { twice(); tapAt = 0; } else tapAt = e.timeStamp;
    }
    s.end();
    if (joined) send(`in ${drive.x.toFixed(3)} ${drive.y.toFixed(3)} ${cam.x.toFixed(3)} ${cam.y.toFixed(3)}`);   // at once
  });
  return s;
}
const drive = {x: 0, y: 0, id: null, drop() {}}, cam = {x: 0, y: 0, id: null, drop() {}};
function join(to, s) { for (const k of ['x', 'y', 'id']) Object.defineProperty(to, k, {get: () => s[k]}); to.drop = s.drop; }
join(drive, stick('s-drive'));
join(cam, stick('s-cam', () => cmd('centre')));
function release() { blocked = drive.id !== null || cam.id !== null; drive.drop(); cam.drop(); }
$('stop').addEventListener('pointerdown', e => { e.preventDefault(); release(); cmd('stop'); });
for (const t of ['touchstart', 'touchmove']) $('sticks').addEventListener(t, e => e.preventDefault(), {passive: false});
document.addEventListener('gesturestart', e => e.preventDefault());

// ---- the buttons ----
const NAMES = {0: 'Stop', 1: 'Forward', 2: 'Left', 3: 'Right', 4: 'Backward'};
const MODES = ['Remote control', 'Starting avoidance', 'Avoiding obstacles', 'Starting Find Mickey', 'Finding Mickey'];
const GEARS = [380, 410, 440, 460, 480, 500], OVERLAYS = ['Objects', 'Floor', 'Both', 'None'];
function row(id, names, press) {
  $(id).append(...names.map((n, i) => { const b = document.createElement('button'); b.textContent = n; b.onclick = () => press(i); return b; }));
}
row('gears', ['1', '2', '3', '4', '5', '6'], i => cmd('speed ' + GEARS[i]));
row('overlays', OVERLAYS, i => cmd('overlay ' + i));
for (const b of document.querySelectorAll('[data-c]')) b.onclick = () => cmd(b.dataset.c);
for (const b of document.querySelectorAll('[data-t]')) b.onclick = () => { if (S) cmd(b.dataset.t + (S[b.dataset.t] ? ' 0' : ' 1')); };
$('slower').onclick = () => cmd('slower');
$('faster').onclick = () => cmd('faster');
$('b-panel').onclick = () => { const a = $('app'); a.dataset.panel = (+a.dataset.panel + 1) % 3; };
$('b-help').onclick = () => { release(); $('help').hidden = false; };
$('help-close').onclick = () => { $('help').hidden = true; };
function confirmThen(title, text, yes, what) {
  release();
  $('q-title').textContent = title; $('q-text').textContent = text; $('q-yes').textContent = yes;
  $('confirm').hidden = false;
  $('q-yes').onclick = () => { $('confirm').hidden = true; cmd(what); };
}
$('q-no').onclick = () => { $('confirm').hidden = true; };
$('restart').onclick = () => confirmThen(S && S.off ? 'Reconnect to ROBU?' : 'Restart ROBU?', 'ROBU stops, and the remote reconnects once it is back.', 'Restart', 'restart');
$('quit').onclick = () => confirmThen('Close the remote?', 'ROBU stops and the remote on the Mac closes. It has to be started again on the Mac.', 'Close remote', 'quit');
$('shutdown').onclick = () => confirmThen('Shut ROBU down?', 'ROBU switches off and the remote on the Mac closes. ROBU can only be switched on again by hand.', 'Shut down', 'shutdown');

// ---- pairing, the start questions, a lost connection ----
function cover(title, text, again) {
  $('cover').hidden = false; $('cover').classList.remove('solid');
  $('c-title').textContent = title; $('c-text').textContent = text || '';
  $('c-pair').hidden = $('c-ask').hidden = true;
  $('c-again').hidden = !again; $('c-again').textContent = again || '';
  $('confirm').hidden = true;
}
function pairing(why) {
  cover('Pair this iPad', why);
  $('cover').classList.add('solid');
  $('c-pair').hidden = false;
  $('code').value = '';
}
$('c-pair').onsubmit = e => { e.preventDefault(); const c = $('code').value.trim(); if (/^\d{6}$/.test(c)) { $('code').blur(); connect(c); } };
$('c-again').onclick = () => { retry = 500; connect(); };
$('yes').onclick = () => cmd('yes');
$('no').onclick = () => cmd('no');

// ---- what the Mac says ----
const text = (id, v) => { const e = $(id); if (e.textContent !== v) e.textContent = v; };
function show() {
  $('p-mac').classList.add('ok');
  if (S.phase !== 'run') {
    release();
    cover(S.phase === 'ask' ? S.text : S.phase === 'closed' ? 'The remote is closed' : S.text,
          S.phase === 'closed' ? 'Start rc_remote3 on the Mac. This app connects by itself.' : '');
    $('c-ask').hidden = S.phase !== 'ask';
    return;
  }
  $('cover').hidden = true;
  $('p-robu').classList.toggle('ok', S.link);
  text('badge', MODES[S.mode] || MODES[0]); $('badge').dataset.m = S.mode;
  text('status', S.restarting || S.off ? S.text.replace('ROBU remote - ', '') : !S.link ? 'No reply from ROBU'
     : S.mac ? 'The Mac is driving' : S.doing ? S.doing : S.record ? 'Recording' : '');
  $('s-drive').classList.toggle('off', S.mode !== 0 || !S.link || S.mac);
  for (const b of document.querySelectorAll('[data-t]')) b.classList.toggle('on', !!S[b.dataset.t]);
  document.querySelector('[data-t=follow]').disabled = S.seek;

  $('novideo').hidden = S.video && frameAt > 0;
  text('novideo', !S.camera ? 'The camera is off' : S.cam === 2 ? 'The camera is not running on ROBU' : 'Waiting for ROBU\'s camera');
  if (!S.video && frameAt) { frameAt = 0; ctx.clearRect(0, 0, 800, 600); }

  const st = S.stalled;
  text('dir', !S.link ? 'No telemetry' : st ? (st === 3 ? 'Both wheels' : st === 1 ? 'Left wheel' : 'Right wheel') + ' stalled' : NAMES[S.dir] || 'Stop');
  $('dir').className = !S.link || st ? 'bad' : S.dir ? 'go' : '';
  for (const [bar, n, v] of [['wl', 'wln', S.wl], ['wr', 'wrn', S.wr]]) {
    $(bar).style.width = Math.max(0, Math.min(100, v / S.scale * 100)) + '%';
    text(n, v >= 0 ? v.toFixed(1) : '--');
  }
  text('pwm', S.link ? `PWM ${S.l} / ${S.r}` : '');
  text('dist', !S.link ? '--' : S.dist < 0 ? 'none' : S.dist + ' cm');
  $('obst').className = S.guard === 2 || (S.dist >= 0 && S.dist < 25) ? 'near' : S.guard === 1 ? 'warn' : '';

  text('speed', String(S.speed));
  [...$('gears').children].forEach((b, i) => b.classList.toggle('on', GEARS[i] === S.speed));
  [...$('overlays').children].forEach((b, i) => b.classList.toggle('on', i === S.overlay));
  text('balance', S.balance === 0 ? 'Equal' : (S.balance > 0 ? 'Left +' : 'Right +') + Math.abs(S.balance));
  text('head', `Pan ${S.pan}°, tilt ${S.tilt}°`);
  if (S.voice === 'error') { if (micOn) text('micsay', 'No voice control on the Mac: see its terminal'); }
  else if (S.heardn > heardUpTo) { text('micsay', S.heard); }
  else if (micOn) text('micsay', S.mic > -99 ? 'Listening' : 'The Mac hears nothing yet');
  if ($('app').dataset.panel === '2') stats();
}
function stats() {
  const n = (v, d = 0) => v == null || v < 0 ? '--' : v.toFixed(d), rows = [];
  const add = (k, v, c = '') => rows.push([k, v, c]);
  if (!S.sys) add('System', 'No data from ROBU');
  else {
    add('CPU', `${n(S.cpu)} %, load ${n(S.load, 2)}`, S.cpu > 85 ? 'bad' : S.cpu > 60 ? 'warn' : '');
    add('Clock', S.mhz < 0 ? '--' : `${S.mhz} of ${S.mhzmax} MHz, ${n(S.core, 2)} V`, S.mhz >= 0 && S.mhz < 0.95 * S.mhzmax ? 'warn' : '');
    add('RAM', `${n(S.ram)} / ${n(S.ramall)} MB`, S.ram > 0.85 * S.ramall ? 'bad' : '');
    add('SD card', `${n(S.sd, 1)} / ${n(S.sdall, 1)} GB`);
    add('Temp', `${n(S.temp, 1)} °C`, S.temp > 80 ? 'bad' : S.temp > 70 ? 'warn' : '');
    add('Power', (S.volt === 2 ? 'Voltage low: battery or supply' : S.volt === 1 ? 'OK now, was low since boot' : 'OK') + (S.slow ? ', throttled' : ''),
        S.volt === 2 ? 'bad' : S.volt === 1 ? 'warn' : '');
    add('Up', `${n(S.up)} min`);
    add('Wi-Fi', S.wifi ? `${S.wifi} dBm` + (S.wifirate > 0 ? `, ${S.wifirate} Mbit/s` : '') : '--', S.wifi && S.wifi < -75 ? 'bad' : S.wifi && S.wifi < -67 ? 'warn' : '');
    add('Delay', `${n(S.rtt)} ms round trip`, S.rtt > 100 ? 'bad' : '');
    add('Lost', `${n(S.lostup)} % to ROBU, ${n(S.lostdown)} % from`, S.lostup > 10 || S.lostdown > 10 ? 'bad' : '');
    add('Address', S.ip + (S.ssid ? ` on ${S.ssid}` : ''));
    add('Sonar', S.echo < 0 ? '--' : `echo on ${n(S.echo)} % of ${S.pings} a second`, S.echo >= 0 && S.echo < 80 ? 'bad' : '');
    add('Driven', `left ${n(S.ml, 1)} m, right ${n(S.mr, 1)} m`);
    add('Camera', S.fps < 0 ? 'off' : `${S.fps} fps` + (S.light >= 0 ? `, light ${S.light} %` : ''));
  }
  $('stats').replaceChildren(...rows.flatMap(([k, v, c]) => {
    const a = document.createElement('dt'), b = document.createElement('dd');
    a.textContent = k; b.textContent = v; b.className = c;
    return [a, b];
  }));
}

// ---- voice control: while "Hold to talk" is held, the sound goes to the Mac, which understands it
// (nothing is kept, and nothing leaves the local network) ----
let heardUpTo = 1e9, micOn = false, stream = null, audio = null;
async function micStart() {
  if (micOn || !joined) return;
  micOn = true;
  heardUpTo = S && S.heardn || 0;
  text('micsay', 'Starting the microphone');
  try {
    if (!navigator.mediaDevices) throw new Error('no microphone on this page');
    const st = await navigator.mediaDevices.getUserMedia({audio: {channelCount: 1, echoCancellation: true, noiseSuppression: true}});
    if (!micOn) { st.getTracks().forEach(t => t.stop()); return; }   // let go meanwhile
    stream = st;
    const a = audio = new AudioContext();
    await a.audioWorklet.addModule('/mic.js');
    if (!micOn || audio !== a) return;
    const node = new AudioWorkletNode(a, 'mic');
    node.port.onmessage = e => { if (!micOn || !joined || !ws || ws.readyState !== 1) return;
      const b = new Uint8Array(8 + e.data.byteLength);   // the time first: late sound is thrown away
      new DataView(b.buffer).setFloat64(0, performance.now(), true);
      b.set(new Uint8Array(e.data), 8);
      ws.send(b);
    };
    a.createMediaStreamSource(st).connect(node).connect(a.destination);
    await a.resume();
  } catch (e) { micOff(); text('micsay', 'No microphone: ' + (e.name === 'NotAllowedError' ? 'not allowed. Hold again and allow it.' : e.message)); }
}
function micOff() {
  micOn = false;
  $('mic').classList.remove('held');
  if (stream) stream.getTracks().forEach(t => t.stop());
  if (audio) audio.close().catch(() => {});
  stream = audio = null;
}
$('mic').addEventListener('pointerdown', e => { e.preventDefault(); $('mic').classList.add('held'); try { $('mic').setPointerCapture(e.pointerId); } catch {} micStart(); });
for (const t of ['pointerup', 'pointercancel']) $('mic').addEventListener(t, () => { if (micOn) { micOff(); text('micsay', ''); } });

cover('Connecting to the Mac', '');
connect();
