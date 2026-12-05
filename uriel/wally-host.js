'use strict';
// begin jarvis-tailscale-20261128 -- picks the address Uriel uses for Wally.
// Home LAN address first (lowest latency, unchanged behaviour at home); when that is unreachable,
// Wally's tailnet name ("wally", MagicDNS). Probes TCP 22 every 20 s; current() is synchronous and cached.
const net = require('net');
const LAN = process.env.WALLY_HOST || 'wally.local'; // Wall-E's home network address, set on the machine
const TAIL = 'wally';
let cur = LAN;
let info = { current: LAN, lan_ok: null, tail_ok: null, checked: null };
let timer = null;

function probe(host, port, ms) {
  return new Promise(resolve => {
    let done = false;
    const s = net.connect({ host, port });
    const fin = ok => { if (done) return; done = true; try { s.destroy(); } catch (e) {} resolve(ok); };
    s.setTimeout(ms, () => fin(false));
    s.on('connect', () => fin(true));
    s.on('error', () => fin(false));
  });
}
async function refresh() {
  const [lan, tail] = await Promise.all([probe(LAN, 22, 1200), probe(TAIL, 22, 2000)]);
  if (lan) cur = LAN; else if (tail) cur = TAIL;
  info = { current: cur, lan_ok: lan, tail_ok: tail, checked: new Date().toISOString() };
}
function start() {
  if (timer) return;
  refresh().catch(() => {});
  timer = setInterval(() => { refresh().catch(() => {}); }, 20000);
  if (timer.unref) timer.unref();
}
module.exports = { LAN, TAIL, current: () => cur, info: () => info, refresh, start };
// end jarvis-tailscale-20261128