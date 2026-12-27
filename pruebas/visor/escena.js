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
  // Lo que abarca, medido en lo que se manda a la GPU.
  const abarca = () => p.evaluate(() => { const d = escena.dibuja, h = {}; escena.dibuja = (M, fx, fy, w, alto) => { h.g = 2 * Math.atan(alto / 2 / fy) * 180 / Math.PI; d(M, fx, fy, w, alto) }; escena.pinta(lienzo.width, lienzo.height); escena.dibuja = d; return h.g });
  mira(cerca(await abarca(), 68, .01), 'en vertical abarca 68° de alto, como la app');
  const v0 = p.viewportSize(); await p.setViewportSize({ width: v0.height, height: v0.width }); await p.waitForFunction(() => lienzo.width > lienzo.height);
  mira(cerca(await abarca(), 50, .01), 'y apaisado, 50°'); await p.setViewportSize(v0); await p.waitForFunction(() => lienzo.width < lienzo.height);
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
  const g = await p.evaluate(() => ({ ...meta, l: escena.limites }));
  mira(cerca(Math.abs(g.a), g.l[0], 1e-3) && cerca(Math.abs(g.b), g.l[1], 1e-3), `la mirada se queda en lo grabado: ${g.a.toFixed(2)} y ${g.b.toFixed(2)}`);
  // Los gestos, con toques de verdad (los de Chromium: Safari hay que verlo en un iPhone).
  const cdp = await c.newCDPSession(p), dedos = (type, ...t) => cdp.send('Input.dispatchTouchEvent', { type, touchPoints: t.map(([x, y], id) => ({ x, y, id })) }), pausa = ms => p.waitForTimeout(ms);
  const arrastra = async (de, a, n = 6) => { await dedos('touchStart', de); for (let k = 1; k <= n; k++) await dedos('touchMove', [de[0] + (a[0] - de[0]) * k / n, de[1] + (a[1] - de[1]) * k / n]); await dedos('touchEnd') };
  const est = () => p.evaluate(() => ({ s: meta.s, a: meta.a, b: meta.b, z: meta.z, zoom: visualViewport.scale, x: scrollX + visualViewport.offsetLeft, y: scrollY + visualViewport.offsetTop, sin: document.body.classList.contains('sin') }));
  await p.locator('#inicio').tap(); await espera();
  const y = r.y + r.height / 2, W = await p.evaluate(() => innerWidth), H = await p.evaluate(() => innerHeight);
  mira(r.x > 40 && W - r.x - r.width >= 24, `el carril no llega a los bordes de Safari: ${r.x.toFixed(0)} a la izquierda, ${(W - r.x - r.width).toFixed(0)} a la derecha`);
  await arrastra([r.x + r.width * .3, y], [r.x + r.width * .7, y - 60]); let q = await est();
  mira(cerca(q.s, .7, .05) && q.a === 0 && q.b === 0, `arrastrar por el carril pasea y no gira la vista: ${q.s.toFixed(2)}`);
  await arrastra([r.x + r.width * q.s + 8, y], [r.x + r.width * q.s - 92, y]); const q2 = await est();
  mira(cerca(q.s - q2.s, 100 / (r.width - 14), .02), 'cogida por la bolita, no salta');
  await arrastra([2, 300], [150, 330]); await pausa(300); q = await est();
  mira(q.a < 0 && cerca(q.s, q2.s, 1e-6), 'desde el borde, el dedo gira la vista y no toca el paseo');
  await dedos('touchStart', [100, 300]); await dedos('touchMove', [140, 300]); await dedos('touchCancel'); await pausa(100);
  mira(await p.evaluate(() => dedos.size) === 0, 'si Safari se queda con el dedo, no se queda enganchado');
  for (const [x, yy, que] of [[200, 250, 'la escena'], [r.x + 100, y, 'el carril'], ...await Promise.all(['#anda', '#inicio'].map(async i => { const c = await p.locator(i).boundingBox(); return [c.x + 24, c.y + 24, i] }))]) {
    for (let k = 0; k < 2; k++) { await dedos('touchStart', [x, yy]); await dedos('touchEnd'); await pausa(60) }
    await pausa(350); q = await est(); mira(q.zoom === 1 && q.x === 0 && q.y === 0 && !q.sin, `dos toques en ${que} no amplían la página`);
  }
  const pellizca = async (A, B, k) => { await dedos('touchStart', A, B); for (let i = 1; i <= 6; i++) await dedos('touchMove', [A[0] - k * i, A[1]], [B[0] + k * i, B[1]]); await dedos('touchEnd'); await pausa(200) };
  await p.locator('#inicio').tap(); await espera(); await pellizca([180, 300], [240, 300], 10); q = await est();
  mira(q.zoom === 1 && q.z < 1, `pellizcar acerca la escena, no la página: ${q.z.toFixed(2)}`);
  await pellizca([r.x + 60, y], [r.x + 160, y], 8); await pellizca([r.x + 60, y], [200, H - 200], 8); q = await est();
  mira(q.zoom === 1 && await p.evaluate(() => dedos.size) === 0, 'ni pellizcando sobre el carril');
  mira(await p.evaluate(() => [...document.body.querySelectorAll('*')].every(e => getComputedStyle(e).touchAction === 'none')), 'ningún elemento deja gestos al navegador');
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
