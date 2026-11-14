// Mide la latencia del WebSocket de la web de manejo (solo pings: no arma ni mueve nada).
const host = process.argv[2] || '192.168.2.96';
const ws = new WebSocket(`ws://${host}/ws`);
const sentAt = new Map(); const rtts = []; let last = '';
ws.onopen = () => {
  let i = 0;
  const t = setInterval(() => {
    if (i >= 50) { clearInterval(t); setTimeout(done, 500); return; }
    sentAt.set(i, performance.now()); ws.send('p ' + i); i++;
  }, 100);
};
ws.onmessage = e => {
  const m = String(e.data); const sp = m.indexOf(' ', 2); const n = +m.slice(2, sp);
  if (sentAt.has(n)) { rtts.push(performance.now() - sentAt.get(n)); last = m.slice(sp + 1); }
};
ws.onerror = e => { console.log('error', e.message || e); process.exit(1); };
function done() {
  rtts.sort((a, b) => a - b);
  const p = q => rtts[Math.min(rtts.length - 1, Math.floor(q * rtts.length))].toFixed(1);
  console.log(`respuestas ${rtts.length}/50  mín ${p(0)}  mediana ${p(0.5)}  p90 ${p(0.9)}  máx ${p(1)} ms`);
  console.log('telemetría:', last);
  ws.close(); process.exit(0);
}
