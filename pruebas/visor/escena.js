// El visor de una escena de gaussianas (.html de esc_html), abierto desde el disco en Chromium a tamaño de iPhone.
//   node escena.js <escena.html>                              → comprueba que abre, pasea, limita la mirada y ordena
//   node escena.js <escena.html> <dataset> <salida> [lado]    → además la pinta desde las fotos de un dataset (sparse/0, PINHOLE), en salida/<foto>.png
// Hace falta Playwright. Sin GPU va lento: aquí no se miden fotogramas.
const { chromium, devices } = require('playwright'), fs = require('fs'), path = require('path');
const [, , html, dataset, salida, lado = '960'] = process.argv;
const cerca = (a, b, t) => Math.abs(a - b) <= t;
let fallos = 0;
const mira = (bien, que) => { console.log(bien ? 'bien ' : 'MAL  ', que); if (!bien) fallos++ };

async function abre(b, opciones, antes) {
  const c = await b.newContext({ ...devices['iPhone 15 Pro Max'], deviceScaleFactor: 1, ...opciones }), p = await c.newPage(), errores = [];
  p.on('pageerror', e => errores.push(String(e))); p.on('console', m => { if (m.type() === 'error') errores.push(m.text()) });
  p.on('request', r => { if (!/^(file|data|blob):/.test(r.url())) errores.push('pide ' + r.url()) });
  if (antes) await p.addInitScript(antes);
  const t = Date.now(); await p.goto('file://' + path.resolve(html));
  await p.waitForFunction(() => document.body.dataset.listo && typeof escena === 'object' && escena.estado?.().listo, null, { timeout: 60000 }).catch(async () => errores.push('no abre: ' + await p.locator('#aviso').textContent()));
  return { p, c, errores, ms: Date.now() - t };
}

(async () => {
  const b = await chromium.launch({ args: ['--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
  const { p, c, errores, ms } = await abre(b), e = await p.evaluate(() => escena.estado());
  mira(!errores.length, `abre desde el disco en ${ms} ms, sin pedir nada fuera: ${e.n} gaussianas, ${e.np} pasos ${errores.join(' | ')}`);
  mira(e.hilo, 'ordena en otro hilo');
  // El deslizador mueve la cámara por el recorrido.
  const ojo = () => p.evaluate(() => escena.camara());
  const espera = () => p.waitForFunction(() => Object.keys(meta).every(k => Math.abs(meta[k] - vista[k]) < 1e-3), null, { timeout: 60000 });
  const a = await ojo(), r = await p.locator('#donde').boundingBox();
  await p.touchscreen.tap(r.x + r.width / 2, r.y + r.height / 2); await espera();
  const m = await ojo();
  mira(cerca(await p.evaluate(() => meta.s), .5, .06) && Math.hypot(...a.ojo.map((v, i) => v - m.ojo[i])) > 1e-3, 'el deslizador pasea');
  // Arrastrar mucho no pasa de los límites.
  for (let k = 0; k < 8; k++) { await p.mouse.move(60, 300); await p.mouse.down(); await p.mouse.move(400, 420, { steps: 4 }); await p.mouse.up() }
  await p.waitForTimeout(2500); await espera();
  const g = await p.evaluate(() => { const q = escena.limites(); return { ...meta, q } });
  mira(g.q[1] - g.q[0] > 6 || g.a >= g.q[0] - 1e-3 && g.a <= g.q[1] + 1e-3, `la mirada se queda en lo grabado: ${g.a.toFixed(2)} en [${g.q.slice(0, 2).map(v => v.toFixed(2))}]`);
  mira(g.b >= g.q[2] - 1e-3 && g.b <= g.q[3] + 1e-3, 'y de arriba abajo también');
  await p.locator('#inicio').tap(); await espera();
  mira(cerca(await p.evaluate(() => vista.s), 0, 1e-3), 'el botón de la casa vuelve al principio');
  await p.locator('#anda').tap(); await p.waitForTimeout(3000); await p.locator('#anda').tap();
  mira(await p.evaluate(() => meta.s) > 0, '«Pasear solo» avanza y se para');
  await p.touchscreen.tap(200, 300); await p.waitForTimeout(400);
  mira(await p.evaluate(() => document.body.classList.contains('sin')), 'un toque esconde los botones');
  // El orden: de atrás a delante, y lo que tarda.
  const o = await p.evaluate(() => { const { ojo, d } = escena.camara(), v = [...ojo, ...d]; escena.ordena(v); const t = performance.now(), o = escena.ordena(v), ms = performance.now() - t, P = escena.sitios; let peor = 0, max = Infinity;
    for (const i of o) { const z = [0, 1, 2].reduce((s, k) => s + (P[i * 3 + k] - ojo[k]) * d[k], 0); peor = Math.max(peor, z - max); max = Math.min(max, z) } return { ms, peor, n: o.length } });
  mira(o.peor < .01, `ordena ${o.n} en ${o.ms.toFixed(0)} ms`);
  await c.close();
  // Sin hilos (hay navegadores que no los dejan desde un archivo), igual.
  const s = await abre(b, {}, () => { window.Worker = class { constructor() { throw Error('no') } } });
  mira(!s.errores.length && !(await s.p.evaluate(() => escena.estado().hilo)), 'sin hilos también abre ' + s.errores.join(' | ')); await s.c.close();
  if (dataset) {
    fs.mkdirSync(salida, { recursive: true });
    const lee = f => fs.readFileSync(path.join(dataset, 'sparse/0', f), 'utf8').split('\n').filter(l => l && l[0] !== '#').map(l => l.split(/\s+/)), K = Object.fromEntries(lee('cameras.txt').map(l => [l[0], l.slice(2).map(Number)]));
    const { p } = await abre(b, { viewport: { width: 400, height: 400 } });
    for (const l of lee('images.txt').filter(l => l.length === 10)) {
      const [w, h, fx, fy, cx, cy] = K[l[8]], k = Math.min(1, +lado / Math.max(w, h)), url = await p.evaluate(([q, t, w, h, fx, fy, cx, cy]) => {
        const [a, x, y, z] = q, R = [[1 - 2 * (y * y + z * z), 2 * (x * y - a * z), 2 * (x * z + a * y)], [2 * (x * y + a * z), 1 - 2 * (x * x + z * z), 2 * (y * z - a * x)], [2 * (x * z - a * y), 2 * (y * z + a * x), 1 - 2 * (x * x + y * y)]];
        const ojo = [0, 1, 2].map(i => -(R[0][i] * t[0] + R[1][i] * t[1] + R[2][i] * t[2])), dx = (cx - w / 2) / fx, dy = (cy - h / 2) / fy;
        // De COLMAP (y abajo, z delante) a WebGL; el centro óptico, inclinando la vista.
        const F = [[...R[0], t[0]].map((v, i) => v + dx * [...R[2], t[2]][i]), [...R[1], t[1]].map((v, i) => -(v + dy * [...R[2], t[2]][i])), [...R[2], t[2]].map(v => -v), [0, 0, 0, 1]], M = []; for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) M.push(F[r][c]);
        lienzo.width = w; lienzo.height = h; gl.viewport(0, 0, w, h); gl.clearColor(0, 0, 0, 1); gl.clear(gl.COLOR_BUFFER_BIT); escena.pon([...ojo, ...R[2]]); escena.dibuja(M, fx, fy, w, h); return lienzo.toDataURL('image/png') }, [l.slice(1, 5).map(Number), l.slice(5, 8).map(Number), Math.floor(w * k), Math.floor(h * k), fx * k, fy * k, cx * k, cy * k]);
      fs.writeFileSync(path.join(salida, l[9].replace(/\.\w+$/, '.png')), Buffer.from(url.split(',')[1], 'base64'));
    }
  }
  await b.close(); process.exit(fallos ? 1 : 0);
})();
