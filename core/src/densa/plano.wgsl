// Un plano por píxel, buscado comparando la foto con sus vecinas. PatchMatch en tablero con propagación adaptable y consistencia
// geométrica, según los artículos de Gipuma (Galliani 2015) y ACMH/ACMM (Xu y Tao 2019); escrito desde cero.

struct Par {
    w: u32, h: u32, nv: u32, y0: u32,
    color: u32, vuelta: u32, modo: u32, semilla: u32,
    cerca: f32, lejos: f32, paso: f32, ruido: f32,
    k: vec4<f32>,
    pw: u32, ph: u32, peso_previo: f32, peso_geo: f32,
    mejores: u32, dw: u32, dh: u32, libre: f32,
    peso_liso: f32, cerca1: f32, lejos1: f32, peso_guia: f32,
    sigma_guia: f32, textura: f32, creible: f32, falta: f32,
    seguir: f32, na: f32, nb: f32, nc: f32,
}
// modo: 1 = hay plano previo (con profundidad negativa, ese píxel no se busca); 2 = hay profundidad de las vecinas;
// 4 = se siguen probando planos al azar; 8 = las vecinas se eligen entre todas las hipótesis; 16 = propagación larga en lo liso. cerca1 y lejos1: donde más se busca.
struct Cam { a: vec4<f32>, b: vec4<f32>, c: vec4<f32>, k: vec4<f32>, capa: u32, ruido: f32, x0: u32, x1: u32 }

@group(0) @binding(0) var<uniform> par: Par;
@group(0) @binding(1) var<storage, read> cams: array<Cam>;
@group(0) @binding(2) var fotos: texture_2d_array<f32>;
@group(0) @binding(3) var lee: sampler;
@group(0) @binding(4) var profs: texture_2d_array<u32>;
@group(0) @binding(5) var<storage, read_write> planos: array<vec4<f32>>;
@group(0) @binding(6) var<storage, read_write> costes: array<f32>;
@group(0) @binding(7) var<storage, read> previos: array<vec4<f32>>;
// Plano de la guía en lo que las fotos no han confirmado (z = 0: nada), en la misma rejilla que los previos. Es otra hipótesis: no sustituye a lo que ya lleva la foto.
@group(0) @binding(8) var<storage, read> guias: array<vec4<f32>>;

const R: i32 = 5;
const N: u32 = 36u;
const MAL: f32 = 9.0;

var<private> az: u32;
fn azar() -> f32 {
    az = az * 747796405u + 2891336453u;
    var x = ((az >> ((az >> 28u) + 4u)) ^ az) * 277803737u;
    x = (x >> 22u) ^ x;
    return f32(x >> 8u) / 16777216.0;
}
fn dos() -> f32 { return 2.0 * azar() - 1.0; }
fn siembra(x: vec2<i32>, k: u32) { az = (u32(x.y) * par.w + u32(x.x)) * 2654435761u + k * 40503u + par.semilla * 7919u; _ = azar(); }

fn rayo(q: vec2<f32>) -> vec3<f32> { return vec3((q - par.k.zw) / par.k.xy, 1.0); }
fn medio(x: vec2<i32>) -> vec2<f32> { return vec2<f32>(x) + 0.5; }
fn indice(x: vec2<i32>) -> u32 { return u32(x.y) * par.w + u32(x.x); }

// Parche de referencia: desplazamiento fijo, peso y gris sin media.
var<private> pg: array<f32, 36>;
var<private> pw: array<f32, 36>;
var<private> pvar: f32;
var<private> solo_fotos: bool;

fn parche(x: vec2<i32>) {
    let capa = i32(cams[par.nv].capa);
    let lim = vec2(i32(par.w) - 1, i32(par.h) - 1);
    let c = textureLoad(fotos, x, capa, 0).x;
    var i = 0u; var sw = 0.0; var sg = 0.0;
    for (var dy = -R; dy <= R; dy += 2) {
        for (var dx = -R; dx <= R; dx += 2) {
            let g = textureLoad(fotos, clamp(x + vec2(dx, dy), vec2(0), lim), capa, 0).x;
            let e = (g - c) * 8.5;
            let w = exp(-e * e - f32(dx * dx + dy * dy) * 0.02);
            pg[i] = g; pw[i] = w; sw += w; sg += w * g; i++;
        }
    }
    let m = sg / sw; pvar = 0.0;
    for (var j = 0u; j < 12u; j++) { vista[j] = NO_VE; }
    for (var j = 0u; j < N; j++) { pw[j] /= sw; pg[j] -= m; pvar += pw[j] * pg[j] * pg[j]; }
}

fn gira(c: Cam, v: vec3<f32>) -> vec3<f32> { return vec3(dot(c.a.xyz, v), dot(c.b.xyz, v), dot(c.c.xyz, v)); }
fn trasla(c: Cam) -> vec3<f32> { return vec3(c.a.w, c.b.w, c.c.w); }

fn profundidad(capa: u32, p: vec2<i32>) -> f32 {
    let u = textureLoad(profs, p, i32(capa), 0).x;
    return select(1.0 / (1.0 / par.lejos + f32(u - 1u) / 65534.0 * (1.0 / par.cerca - 1.0 / par.lejos)), 0.0, u == 0u);
}

// Píxeles que se desvía el punto al ir a la vecina, tomar su profundidad y volver.
fn vuelta(c: Cam, q: vec2<f32>, x: vec3<f32>, p: vec2<f32>) -> f32 {
    let d = vec2(f32(par.dw), f32(par.dh)); let s = vec2(f32(par.w), f32(par.h));
    let z = profundidad(c.capa, clamp(vec2<i32>(p * d / s), vec2(0), vec2<i32>(d) - 1));
    if (z <= 0.0) { return par.falta; }
    let y = vec3((p - c.k.zw) / c.k.xy, 1.0) * z - trasla(c);
    let b = c.a.xyz * y.x + c.b.xyz * y.y + c.c.xyz * y.z;
    if (b.z < 0.01) { return 3.0; }
    return min(length(par.k.xy * b.xy / b.z + par.k.zw - q), 3.0);
}

// Coste de cada vecina para el último plano mirado (uno = no lo ve), y cuánto cuenta cada una en este píxel.
const NO_VE: f32 = 8.0;
var<private> vista: array<f32, 12>;
var<private> pesa: array<f32, 12>;
var<private> elegidas: bool;

// Media de las mejores vecinas de 1 − correlación.
fn coste(x: vec2<i32>, z: f32, n: vec3<f32>) -> f32 {
    let q = medio(x); let r0 = rayo(q); let rn = dot(n, r0);
    if (rn > -0.12 * length(r0) || z <= 0.0) { return MAL; }
    let inv = 1.0 / (z * rn);
    var lista: array<f32, 12>; var hay = 0u;
    let s = vec2(f32(par.w), f32(par.h));
    for (var i = 0u; i < par.nv; i++) {
        vista[i] = NO_VE; let c = cams[i]; let t = trasla(c);
        let o = gira(c, r0) + t / z;
        let ex = (vec3(c.a.x, c.b.x, c.c.x) + t * n.x * inv) / par.k.x;
        let ey = (vec3(c.a.y, c.b.y, c.c.y) + t * n.y * inv) / par.k.y;
        if (o.z < 0.02) { continue; }
        let p = c.k.xy * o.xy / o.z + c.k.zw;
        if (any(p < vec2(4.0)) || any(p > s - 4.0)) { continue; }
        // Aumento: ni muy de canto ni mucho más cerca.
        let jx = c.k.xy * (ex.xy * o.z - o.xy * ex.z) / (o.z * o.z); let jy = c.k.xy * (ey.xy * o.z - o.xy * ey.z) / (o.z * o.z);
        let area = abs(jx.x * jy.y - jx.y * jy.x);
        if (area < 0.12 || area > 8.0) { continue; }
        var sg = 0.0; var s2 = 0.0; var sx = 0.0; var j = 0u;
        for (var dy = -R; dy <= R; dy += 2) {
            for (var dx = -R; dx <= R; dx += 2) {
                let v = o + ex * f32(dx) + ey * f32(dy);
                let g = textureSampleLevel(fotos, lee, (c.k.xy * v.xy / v.z + c.k.zw) / s, i32(c.capa), 0.0).x;
                let w = pw[j] * g; sg += w; s2 += w * g; sx += w * pg[j]; j++;
            }
        }
        let va = max(s2 - sg * sg, 0.0);
        var e = clamp(1.0 - sx / sqrt((pvar + par.ruido * par.ruido) * (va + c.ruido * c.ruido)), 0.0, 1.0);
        if ((par.modo & 2u) != 0u) { e += par.peso_geo * vuelta(c, q, r0 * z, p); }
        vista[i] = e;
        var a = hay; hay++;
        while (a > 0u && lista[a - 1u] > e) { lista[a] = lista[a - 1u]; a--; }
        lista[a] = e;
    }
    if (hay < 2u) { return MAL; }
    let m = min(par.mejores, hay); var suma = 0.0;
    for (var i = 0u; i < m; i++) { suma += lista[i]; }
    // Con pocas fotos se cree menos.
    var total = suma / f32(m) + 0.1 * f32(par.mejores - m);
    if (elegidas) { total = junta(); }
    return con_previo(x, z, total);
}

fn con_previo(x: vec2<i32>, z: f32, fotos_solas: f32) -> f32 {
    var total = fotos_solas;
    if ((par.modo & 1u) != 0u) {
        let v = previo(x);
        let peso = select(par.peso_previo, par.peso_liso, v.x > 1.5);
        if (v.w > 0.0) { total += peso * min(abs(z - v.w) / (par.libre * v.w), 1.0); } else { total += peso; }
    }
    // La guía manda tanto como poco dibujo haya: con dibujo, nada.
    if (par.peso_guia > 0.0 && !solo_fotos) {
        let g = guia(x);
        if (g.w > 0.0) { total = mix(total, min(abs(z - g.w) / (par.sigma_guia * g.w), 1.0), liso()); }
    }
    return total;
}

fn sin_dibujo() -> f32 { let r = par.textura * par.ruido; return exp(-pvar / (r * r)); }
fn liso() -> f32 { return par.peso_guia * sin_dibujo(); }

// Los planos propuestos para zonas lisas llegan con 4 sumado a la x de la normal: atan más.
fn previo(x: vec2<i32>) -> vec4<f32> { return traido(x, previos[celda(x)]); }
fn guia(x: vec2<i32>) -> vec4<f32> { return traido(x, guias[celda(x)]); }
fn rejilla() -> vec2<f32> { return vec2(f32(par.pw) / f32(par.w), f32(par.ph) / f32(par.h)); }
fn donde(x: vec2<i32>) -> vec2<u32> { return min(vec2<u32>(medio(x) * rejilla()), vec2(par.pw - 1u, par.ph - 1u)); }
fn celda(x: vec2<i32>) -> u32 { let p = donde(x); return p.y * par.pw + p.x; }

// El plano de la celda, en el centro de este píxel.
fn traido(x: vec2<i32>, b: vec4<f32>) -> vec4<f32> {
    var a = b;
    if (a.w <= 0.0) { return a; }
    let mas = suma(a.x); a.x -= mas;
    let r = dot(a.xyz, rayo(medio(x)));
    if (r > -0.05) { return vec4(a.xyz, 0.0); }
    return vec4(a.xyz + vec3(mas, 0.0, 0.0), clamp(a.w * dot(a.xyz, rayo((vec2<f32>(donde(x)) + 0.5) / rejilla())) / r, par.cerca, par.lejos));
}

fn suma(x: f32) -> f32 { return select(0.0, 4.0, x > 1.5); }
fn mueve(n: vec3<f32>, cuanto: f32) -> vec3<f32> { return normalize(n + vec3(dos(), dos(), dos()) * cuanto + vec3(1e-6)); }
fn suelta() -> f32 {
    let u = azar();
    if (azar() < 0.75) { return 1.0 / mix(1.0 / par.lejos1, 1.0 / par.cerca1, u); }
    return 1.0 / mix(1.0 / par.lejos, 1.0 / par.cerca, u);
}

@compute @workgroup_size(8, 8)
fn inicia(@builtin(global_invocation_id) g: vec3<u32>) {
    let x = vec2<i32>(vec2(g.x, g.y + par.y0));
    if (u32(x.x) >= par.w || u32(x.y) >= par.h) { return; }
    siembra(x, 1u); parche(x);
    let r = normalize(rayo(medio(x))); var e = vec4(-r, 0.0); var c = MAL;
    if ((par.modo & 1u) != 0u) {
        let p = previo(x);
        if (p.w < 0.0) { let i = indice(x); planos[i] = p; costes[i] = MAL; return; }
        if (p.w > 0.0) { e = vec4(p.x - suma(p.x), p.yzw); c = coste(x, e.w, e.xyz); }
    }
    if (par.peso_guia > 0.0) {
        let g = guia(x);
        if (g.w > 0.0) { let d = coste(x, g.w, g.xyz); if (d < c) { e = g; c = d; } }
    }
    if (c >= MAL) {
        for (var k = 0; k < 4; k++) {
            let n = mueve(-r, 0.7); let z = suelta(); let d = coste(x, z, n);
            if (d < c || k == 0) { e = vec4(n, z); c = d; }
        }
    }
    let i = indice(x); planos[i] = e; costes[i] = c;
}

// El mejor plano de cada una de las ocho zonas del otro color: cuatro cercanas en V y cuatro tiras largas.
fn mejor(x: vec2<i32>, lado: u32) -> i32 {
    let d = array(vec2(0, -1), vec2(0, 1), vec2(-1, 0), vec2(1, 0))[lado & 3u]; let p = vec2(d.y, d.x);
    var m = -1; var c = MAL;
    if (lado < 4u) {
        for (var i = 0; i < 4; i++) { for (var s = -1; s <= 1; s += 2) {
            let o = x + d * (1 + i) + p * i * s;
            if (any(o < vec2(0)) || o.x >= i32(par.w) || o.y >= i32(par.h)) { continue; }
            let j = indice(o); if (costes[j] < c) { c = costes[j]; m = i32(j); }
        } }
    } else {
        for (var i = 0; i < 11; i++) {
            let o = x + d * (3 + 2 * i);
            if (any(o < vec2(0)) || o.x >= i32(par.w) || o.y >= i32(par.h)) { break; }
            let j = indice(o); if (costes[j] < c) { c = costes[j]; m = i32(j); }
        }
    }
    return m;
}

// Media de las vecinas con los pesos de `elige`; la que no ve el plano cuenta como que no se parece.
fn junta() -> f32 {
    var s = 0.0; var w = 0.0;
    for (var i = 0u; i < par.nv; i++) { s += pesa[i] * min(vista[i], 1.0); w += pesa[i]; }
    return s / max(w, 1e-6);
}

var<private> tabla: array<array<f32, 12>, 9>;
// Elección conjunta de vecinas de ACMH (Xu y Tao 2019, MIT): cuenta la vecina en la que varias hipótesis salen bien y pocas mal, tanto más cuanto mejores.
fn elige(n: u32) {
    let tau = 0.65 * exp(-f32(par.vuelta * par.vuelta) / 90.0); var alguna = 0.0;
    for (var i = 0u; i < par.nv; i++) {
        var bien = 0u; var mal = 0u; var w = 0.0;
        for (var h = 0u; h < n; h++) {
            let m = tabla[h][i];
            if (m < tau) { bien++; w += exp(-m * m / 0.18); } else if (m > 0.95) { mal++; }
        }
        pesa[i] = select(0.0, w / f32(max(bien, 1u)), bien > 2u && mal < 3u); alguna += f32(pesa[i] > 0.0);
    }
    elegidas = alguna >= 2.0;
}

// En lo liso, a lo largo de cada dirección hasta que cambia el gris (la idea de frenar en los bordes es de DPE-MVS): el mejor plano pasado el alcance normal.
fn lejos(x: vec2<i32>, lado: u32) -> i32 {
    let d = array(vec2(0, -1), vec2(0, 1), vec2(-1, 0), vec2(1, 0))[lado]; let capa = i32(cams[par.nv].capa);
    let tope = max(4.0 * par.ruido, 0.02); let g0 = textureLoad(fotos, x, capa, 0).x; var g = g0; var m = -1; var c = MAL;
    for (var i = 1; i <= 48; i++) {
        let o = x + d * 3 * i;
        if (any(o < vec2(0)) || o.x >= i32(par.w) || o.y >= i32(par.h)) { break; }
        let v = textureLoad(fotos, o, capa, 0).x;
        if (abs(v - g) > tope || abs(v - g0) > 3.0 * tope) { break; }
        g = v;
        // El color contrario, y más allá de lo que ya mira `mejor`.
        if (i < 8 || (i & 1) == 0) { continue; }
        let j = indice(o); if (costes[j] < c) { c = costes[j]; m = i32(j); }
    }
    return m;
}

// Premio, solo donde falta dibujo, al plano que sigue al de sus cuatro vecinos (los del otro color: no cambian en esta pasada). Idea y medida de la sesión de estudio.
fn con_vecinos(x: vec2<i32>, z: f32, n: vec3<f32>, c: f32) -> f32 {
    if (par.seguir <= 0.0 || c >= MAL) { return c; }
    let ve = par.seguir * sin_dibujo(); if (ve < 0.005) { return c; }
    let r = dot(n, rayo(medio(x))); var v = 1.0;
    for (var l = 0; l < 4; l++) {
        let o = x + array(vec2(0, -1), vec2(0, 1), vec2(-1, 0), vec2(1, 0))[l];
        if (any(o < vec2(0)) || o.x >= i32(par.w) || o.y >= i32(par.h)) { continue; }
        let q = planos[indice(o)]; if (q.w <= 0.0) { continue; }
        let a = dot(n, rayo(medio(o))); if (a > -0.05) { continue; }
        let d = (z * r / a - q.w) / (q.w * 0.02); let g = (1.0 - dot(n, q.xyz)) / 0.026;
        v *= (1.0 - ve * exp(-0.5 * d * d)) * (1.0 - ve * exp(-g));
    }
    return c * v;
}

@compute @workgroup_size(8, 8)
fn propaga(@builtin(global_invocation_id) g: vec3<u32>) {
    let y = i32(g.y + par.y0); let x = vec2(i32(g.x) * 2 + ((y + i32(par.color)) & 1), y);
    if (u32(x.x) >= par.w || u32(x.y) >= par.h) { return; }
    let i = indice(x); if (planos[i].w < 0.0) { return; }
    siembra(x, 2u + par.vuelta * 2u + par.color); parche(x);
    let q = medio(x); let r = rayo(q); let u = normalize(r);
    var e = planos[i]; var c = con_vecinos(x, e.w, e.xyz, coste(x, e.w, e.xyz));
    let juntas = (par.modo & 8u) != 0u; var n = 1u; var hip: array<vec4<f32>, 9>; hip[0] = e; tabla[0] = vista;
    let largo = (par.modo & 16u) != 0u && pvar < 4.0 * par.ruido * par.ruido;
    for (var l = 0u; l < select(8u, 12u, largo); l++) {
        var j = -1; if (l < 8u) { j = mejor(x, l); } else { j = lejos(x, l - 8u); }
        if (j < 0) { continue; }
        let o = planos[j]; let a = dot(o.xyz, r); if (a > -0.05) { continue; }
        let z = o.w * dot(o.xyz, rayo(medio(vec2(j % i32(par.w), j / i32(par.w))))) / a;
        if (z < par.cerca || z > par.lejos) { continue; }
        let d = coste(x, z, o.xyz);
        if (juntas && l < 8u && d < MAL) { hip[n] = vec4(o.xyz, z); tabla[n] = vista; n++; }
        let dv = con_vecinos(x, z, o.xyz, d); if (dv < c) { c = dv; e = vec4(o.xyz, z); }
    }
    if (juntas) {
        elige(n);
        if (elegidas) {
            c = coste(x, e.w, e.xyz);
            for (var h = 0u; h < n; h++) {
                vista = tabla[h]; let d = con_previo(x, hip[h].w, junta());
                if (d < c) { c = d; e = hip[h]; }
            }
        }
    }
    // Variaciones: cada vuelta, más pequeñas. `paso` es relativo a la profundidad.
    let s = par.paso * exp2(-f32(par.vuelta));
    for (var k = 0u; k < 4u; k++) {
        var n = e.xyz; var z = e.w;
        if (k != 1u) { z = clamp(z * (1.0 + s * dos()), par.cerca, par.lejos); }
        if (k == 3u) { z = clamp(e.w * (1.0 + 0.15 * s * dos()), par.cerca, par.lejos); }
        if (k != 0u) { n = mueve(n, 0.6 * exp2(-f32(par.vuelta)) * select(1.0, 0.2, k == 3u)); }
        if (dot(n, u) > -0.12) { continue; }
        let d = con_vecinos(x, z, n, coste(x, z, n)); if (d < c) { c = d; e = vec4(n, z); }
    }
    if ((par.modo & 4u) != 0u) { let z = suelta(); let n = mueve(-u, 0.7); let d = con_vecinos(x, z, n, coste(x, z, n)); if (d < c) { c = d; e = vec4(n, z); } }
    planos[i] = e; costes[i] = c;
}

// Al terminar, con guía: el coste que vale es el de las fotos solas, y lo que ellas no sostienen y está en la guía es de la guía (3).
@compute @workgroup_size(8, 8)
fn acaba(@builtin(global_invocation_id) g: vec3<u32>) {
    let x = vec2<i32>(vec2(g.x, g.y + par.y0));
    if (u32(x.x) >= par.w || u32(x.y) >= par.h) { return; }
    let i = indice(x); if (planos[i].w < 0.0) { return; }
    var v = vec4(0.0); if (par.peso_guia > 0.0) { v = guia(x); }
    if (v.w <= 0.0 && (par.modo & 8u) == 0u && par.seguir <= 0.0) { return; }
    solo_fotos = v.w > 0.0; parche(x);
    let c = coste(x, planos[i].w, planos[i].xyz);
    costes[i] = select(c, 3.0, c > par.creible && v.w > 0.0 && abs(planos[i].w - v.w) < par.sigma_guia * v.w);
}
