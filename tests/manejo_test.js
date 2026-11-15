// Prueba de la web de manejo (main/www/manejo.html) con DOM, WebSocket y reloj falsos.
// Uso: node manejo_test.js manejo.html
const fs = require('fs');
const html = fs.readFileSync(process.argv[2], 'utf8');
const code = html.slice(html.indexOf('<script>') + 8, html.indexOf('</script>'));

let now = 0;
const intervals = [];
global.performance = { now: () => now };
global.setInterval = (fn, ms) => { intervals.push({ fn, ms, next: now + ms }); return intervals.length; };
global.setTimeout = (fn, ms) => 0;
global.clearTimeout = () => {};
function advance(ms) {
  const end = now + ms;
  while (true) {
    const due = intervals.filter(i => i.next <= end).sort((a, b) => a.next - b.next)[0];
    if (!due) break;
    now = due.next; due.next += due.ms; due.fn();
  }
  now = end;
}

function el(id) {
  const h = {};
  const e = {
    id, h, style: {}, dataset: {}, textContent: '', innerHTML: '', className: '', checked: false,
    clientHeight: 300, clientWidth: 300,
    classList: { s: new Set(), add(c) { this.s.add(c); }, remove(c) { this.s.delete(c); }, toggle(c, on) { on ? this.s.add(c) : this.s.delete(c); }, contains(c) { return this.s.has(c); } },
    addEventListener(ev, fn) { (h[ev] = h[ev] || []).push(fn); },
    setPointerCapture() {}, removeAttribute() {},
    getBoundingClientRect() { return { top: 0, left: 0, width: 300, height: 300 }; },
    fire(ev, o) { (h[ev] || []).forEach(f => f(Object.assign({ preventDefault() {}, pointerId: 1 }, o))); },
  };
  return e;
}
const els = {};
const docH = {}, winH = {};
const modeBtns = [25, 50, 100].map(v => { const b = el('m' + v); b.dataset.v = String(v); return b; });
global.document = {
  getElementById: id => (els[id] = els[id] || el(id)),
  querySelectorAll: () => modeBtns,
  addEventListener: (ev, fn) => { docH[ev] = fn; },
  hidden: false, documentElement: { requestFullscreen() {} }, exitFullscreen() {},
};
global.addEventListener = (ev, fn) => { winH[ev] = fn; };
global.window = { addEventListener: (ev, fn) => { winH[ev] = fn; } };
global.location = { host: 'rover', hostname: 'rover' };
global.localStorage = { getItem: () => null, setItem() {} };
const sent = [];
let sock = null;
global.WebSocket = function () { this.readyState = 1; this.bufferedAmount = 0; this.send = m => sent.push(m); sock = this; };

eval(code);
sock.onopen();

let fails = 0;
const check = (name, cond) => { console.log((cond ? 'OK   ' : 'FALLA') + ' ' + name); if (!cond) fails++; };
const lastT = () => [...sent].reverse().find(m => m.startsWith('T '));
const tVals = () => lastT().slice(2).split(' ').map(Number);

check('al conectar manda "disarm"', sent.includes('disarm'));

// Desarmado: mover el acelerador no mueve nada
els.zl.fire('pointerdown', { clientY: 0 });   // arriba del todo = acelerar
advance(60);
check('desarmado: aunque acelere manda T 0 0', lastT() === 'T 0 0');
els.zl.fire('pointerup', {});

// Armar
els.arm.fire('click');
check('ARMAR manda "arm"', sent[sent.length - 2] === 'arm' || sent.includes('arm'));

// Acelerar a fondo (modo MEDIO 50 %)
sent.length = 0;
els.zl.fire('pointerdown', { clientY: 0 });
advance(40);
let [L, R] = tVals();
check('acelerador a fondo en MEDIO: L = R = 500', L === 500 && R === 500);

// Doblar a la izquierda con el acelerador a fondo: rueda izq > der (cableado cruzado: izq = L+)
els.zr.fire('pointerdown', { pointerId: 2, clientX: 0 });
advance(40);
[L, R] = tVals();
check('acelerando y doblando a la izquierda: L > R', L > R);
check('nunca pasa del máximo del modo', Math.abs(L) <= 500 && Math.abs(R) <= 500);

// Giro en el lugar a la izquierda: L+, R- (como el D-pad clásico)
els.zl.fire('pointerup', {});
advance(40);
[L, R] = tVals();
check('giro en el lugar a la izquierda: L > 0 y R < 0', L > 0 && R < 0);

// Soltar todo: frena
els.zr.fire('pointerup', { pointerId: 2 });
advance(40);
check('al soltar los dos sticks: T 0 0', lastT() === 'T 0 0');

// Keepalive: con todo quieto sigue mandando cada ~100 ms
sent.length = 0; advance(1000);
const n = sent.filter(m => m.startsWith('T ')).length;
check('keepalive: 8 a 12 comandos por segundo quieto (' + n + ')', n >= 8 && n <= 12);

// Pestaña en segundo plano con el acelerador apretado: frena
els.zl.fire('pointerdown', { clientY: 0 }); advance(40);
document.hidden = true; docH.visibilitychange(); document.hidden = false; advance(40);
check('pestaña oculta con el acelerador apretado: T 0 0', lastT() === 'T 0 0');

// Ventana pierde el foco
els.zl.fire('pointerdown', { clientY: 0 }); advance(40);
winH.blur(); advance(40);
check('ventana sin foco: T 0 0', lastT() === 'T 0 0');

// Si el WebSocket está atascado (bufferedAmount > 0) no encola comandos viejos
sock.bufferedAmount = 500; sent.length = 0;
els.zl.fire('pointerdown', { clientY: 0 }); advance(100);
check('con el envío atascado no encola nada', sent.filter(m => m.startsWith('T ')).length === 0);
sock.bufferedAmount = 0; advance(40);
check('apenas se destraba manda el comando actual', lastT() === 'T 500 500');
els.zl.fire('pointerup', {}); advance(40);

// Teclado
winH.keydown({ code: 'KeyW', preventDefault() {}, repeat: false }); advance(40);
check('teclado W acelera', tVals()[0] === 500);
winH.keyup({ code: 'KeyW' }); advance(40);
check('soltar W frena', lastT() === 'T 0 0');

// Telemetría: el Blackpill dice desarmado durante > 2 s -> la pantalla se desarma
advance(2500);
sock.onmessage({ data: 'p 999 {"tm":300,"arm":0,"fs":0,"lk":1,"fl":0,"er":0,"rl":0,"rr":0,"bat":4012,"wfs":0,"rssi":-71}' });
els.zl.fire('pointerdown', { clientY: 0 }); advance(40);
check('si el Blackpill está desarmado, la web deja de mandar movimiento', lastT() === 'T 0 0');
check('muestra la batería', els.bat.textContent === '40.1 V');
els.zl.fire('pointerup', {});

// Reconexión: queda desarmado
els.arm.fire('click'); advance(40);
sock.onclose(); sock.onopen && null;
check('al cortarse el WebSocket queda desarmado y en 0', !els.arm.classList.contains('on'));

// Ping: la respuesta actualiza la latencia
sent.length = 0; advance(300);
const ping = sent.find(m => m.startsWith('p '));
check('manda ping cada 300 ms', !!ping);

console.log(fails ? `\n${fails} FALLA(S)` : '\nTodo OK');
process.exit(fails ? 1 : 0);
