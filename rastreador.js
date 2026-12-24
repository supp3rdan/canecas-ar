/* Reconhece uma imagem plana (a logo) num quadro de vídeo e devolve a posição dela.
   1) detectar(): cantos FAST + descritores ORB em vários tamanhos + homografia RANSAC.
   2) seguir(): redesenha a logo na última posição e mede o deslocamento até o quadro
      atual por fluxo óptico. Como compara sempre com a logo original, não acumula desvio.
   3) procurarPerto(): se a câmera tremeu, busca a logo em volta da última posição numa
      versão bem reduzida do quadro, que quase não sente o borrão do movimento.
   Uma correlação final (0 a 1) descarta falsos positivos. */
(function (raiz) {
  function criarRastreador(jsfeat, logos, N) {
    // logos: lista de versões da logo, cada uma Uint8 N x N em cinza. Só o círculo inscrito é usado.
    const U8 = jsfeat.U8_t | jsfeat.C1_t, F32 = jsfeat.F32_t | jsfeat.C1_t;
    const TAMANHOS = [420, 300, 212, 150, 106], RAIO = 0.485;
    const LADO = 512, LADOS = [640, 896, 480]; // maior lado do quadro ao seguir e, em rodízio, ao procurar
    const CORR_ACHAR = 0.6, CORR_SEGUIR = 0.42, novo = n => { const a = []; for (let i = 0; i < n; i++) a.push(new jsfeat.keypoint_t()); return a; };

    // ---- versões reduzidas da logo
    let mips, modelo, guia; // da versão da logo em uso
    function reduzir(logoCinza) {
    const mips = [{ n: N, d: logoCinza }];
    while (mips[mips.length - 1].n > 40) {
      const a = mips[mips.length - 1], n = a.n >> 1, d = new Uint8Array(n * n);
      for (let y = 0; y < n; y++) for (let x = 0; x < n; x++) {
        const p = 2 * y * a.n + 2 * x;
        d[y * n + x] = (a.d[p] + a.d[p + 1] + a.d[p + a.n] + a.d[p + a.n + 1] + 2) >> 2;
      }
      mips.push({ n, d });
    }
    return mips;
    }
    function mipPara(lado) { let k = 0; while (k < mips.length - 1 && mips[k + 1].n >= lado * 0.9) k++; return mips[k]; }
    function amostra(m, u, v) { // u,v de 0 a 1
      let x = u * m.n - 0.5, y = v * m.n - 0.5;
      x = x < 0 ? 0 : x > m.n - 1.001 ? m.n - 1.001 : x; y = y < 0 ? 0 : y > m.n - 1.001 ? m.n - 1.001 : y;
      const xi = x | 0, yi = y | 0, fx = x - xi, fy = y - yi, p = yi * m.n + xi, d = m.d;
      return (d[p] * (1 - fx) + d[p + 1] * fx) * (1 - fy) + (d[p + m.n] * (1 - fx) + d[p + m.n + 1] * fx) * fy;
    }

    // ---- pontos característicos, bem distribuídos pela imagem
    const BORDA = 17, brutos = novo(100000);
    function pontos(img, max, limiar) {
      jsfeat.fast_corners.set_threshold(limiar);
      const n = jsfeat.fast_corners.detect(img, brutos, BORDA), C = 8, cel = Array.from({ length: C * C }, () => []);
      for (let i = 0; i < n; i++) {
        const k = brutos[i];
        if (k.x < BORDA || k.y < BORDA || k.x >= img.cols - BORDA || k.y >= img.rows - BORDA) continue; // a jsfeat às vezes devolve lixo
        cel[(k.y * C / img.rows | 0) * C + (k.x * C / img.cols | 0)].push(k);
      }
      const saida = [], cota = Math.ceil(max / (C * C) * 1.8);
      for (const c of cel) { c.sort((a, b) => b.score - a.score); for (const k of c.slice(0, cota)) saida.push(k); }
      saida.sort((a, b) => b.score - a.score);
      return saida.slice(0, max).map(k => { const q = new jsfeat.keypoint_t(k.x, k.y, k.score, 0, 0); q.angle = angulo(img, k.x, k.y); return q; });
    }
    const uMax = []; for (let v = 0; v <= 15; v++) uMax.push(Math.floor(Math.sqrt(15.5 * 15.5 - v * v)));
    function angulo(img, px, py) {
      const s = img.data, w = img.cols, c = py * w + px; let a = 0, b = 0;
      for (let v = -15; v <= 15; v++) { const m = uMax[Math.abs(v)]; for (let u = -m; u <= m; u++) { const g = s[c + v * w + u]; a += u * g; b += v * g; } }
      return Math.atan2(b, a);
    }
    function descrever(img, max, limiar) {
      const liso = new jsfeat.matrix_t(img.cols, img.rows, U8);
      jsfeat.imgproc.gaussian_blur(img, liso, 5);
      const ks = pontos(liso, max, limiar), desc = new jsfeat.matrix_t(32, Math.max(1, ks.length), U8);
      if (ks.length) jsfeat.orb.describe(liso, ks, ks.length, desc);
      return { ks, d: new Int32Array(desc.buffer.i32.buffer, desc.buffer.i32.byteOffset, ks.length * 8) };
    }

    // ---- aprende a logo em vários tamanhos
    const dentro = (u, v, r) => (u - .5) * (u - .5) + (v - .5) * (v - .5) < r * r;
    const aprender = () => TAMANHOS.map(t => {
      const L = t + 60, img = new jsfeat.matrix_t(L, L, U8), m = mipPara(t);
      for (let y = 0; y < L; y++) for (let x = 0; x < L; x++) {
        const u = (x - 30 + .5) / t, v = (y - 30 + .5) / t;
        img.data[y * L + x] = dentro(u, v, RAIO + .01) ? amostra(m, u, v) : 200;
      }
      const f = descrever(img, 380, 14), k2 = [], d2 = [];
      f.ks.forEach((k, i) => {
        const u = (k.x - 30 + .5) / t, v = (k.y - 30 + .5) / t;
        if (dentro(u, v, RAIO - .02)) { k2.push(u, v); for (let j = 0; j < 8; j++) d2.push(f.d[i * 8 + j]); }
      });
      return { uv: new Float32Array(k2), d: new Int32Array(d2), n: k2.length / 2 };
    });
    // pontos usados para seguir: os melhores do tamanho médio, espaçados
    function escolherGuia() {
    const guia = [];
    for (const nivel of [modelo[1], modelo[0]]) for (let i = 0; i < nivel.n && guia.length < 110; i++) {
      const u = nivel.uv[2 * i], v = nivel.uv[2 * i + 1];
      if (dentro(u, v, RAIO - .03) && guia.every(g => Math.hypot(g[0] - u, g[1] - v) > .045)) guia.push([u, v]);
    }
    return guia;
    }
    const versoes = logos.map(l => { mips = reduzir(l); modelo = aprender(); guia = escolherGuia(); return { mips, modelo, guia }; });
    const usar = v => { ({ mips, modelo, guia } = v); };
    let versao = versoes[0];

    function bits(v) { v -= (v >> 1) & 0x55555555; v = (v & 0x33333333) + ((v >> 2) & 0x33333333); return ((v + (v >> 4) & 0xF0F0F0F) * 0x1010101) >>> 24; }

    // ---- homografia
    const kernel = new jsfeat.motion_model.homography2d(), M = new jsfeat.matrix_t(3, 3, F32);
    const aplica = (H, u, v) => { const w = H[6] * u + H[7] * v + H[8]; return [(H[0] * u + H[1] * v + H[2]) / w, (H[3] * u + H[4] * v + H[5]) / w]; };
    function ajustar(de, para, erro, minimo) {
      const n = de.length; if (n < minimo) return null;
      const masc = new jsfeat.matrix_t(n, 1, U8), par = new jsfeat.ransac_params_t(4, erro, 0.6, 0.995);
      if (!jsfeat.motion_estimator.ransac(par, kernel, de, para, n, M, masc, 700)) return null;
      const a = [], b = []; for (let i = 0; i < n; i++) if (masc.data[i]) { a.push(de[i]); b.push(para[i]); }
      if (a.length < minimo) return null;
      kernel.run(a, b, M, a.length);
      return { H: Array.from(M.data.subarray(0, 9)), n: a.length };
    }
    function valida(H, w, h) { // quadrilátero convexo, não espelhado e de tamanho razoável
      if (!H.every(Number.isFinite)) return false;
      const q = [[0, 0], [1, 0], [1, 1], [0, 1]];
      if (q.some(p => (H[6] * p[0] + H[7] * p[1] + H[8]) / H[8] < .2)) return false;
      const c = q.map(p => aplica(H, p[0], p[1])); let area = 0, menor = 1e9, maior = 0;
      for (let i = 0; i < 4; i++) {
        const a = c[i], b = c[(i + 1) % 4], d = c[(i + 2) % 4];
        if ((b[0] - a[0]) * (d[1] - b[1]) - (b[1] - a[1]) * (d[0] - b[0]) <= 0) return false;
        area += (a[0] * b[1] - b[0] * a[1]) / 2;
        const l = Math.hypot(a[0] - b[0], a[1] - b[1]); menor = Math.min(menor, l); maior = Math.max(maior, l);
      }
      return area > 50 * 50 && area < w * h * 6 && maior / menor < 5;
    }
    function inversa(m) {
      const [a, b, c, d, e, f, g, h, i] = m, A = e * i - f * h, B = f * g - d * i, C = d * h - e * g, t = 1 / (a * A + b * B + c * C);
      return [A * t, (c * h - b * i) * t, (b * f - c * e) * t, B * t, (a * i - c * g) * t, (c * d - a * f) * t, C * t, (b * g - a * h) * t, (a * e - b * d) * t];
    }

    let W = 0, HQ = 0, atual, pirA, pirB, pose = null, vel = [0, 0]; // pose em frações do quadro
    const memorias = {};
    function preparar(w, h) {
      if (w === W && h === HQ) return;
      W = w; HQ = h;
      const nova = () => { const p = new jsfeat.pyramid_t(3); p.allocate(w, h, U8); return p; };
      const m = memorias[w + 'x' + h] ||= { atual: new jsfeat.matrix_t(w, h, U8), a: nova(), b: nova() };
      atual = m.atual; pirA = m.a; pirB = m.b;
    }

    // desenha a logo na posição H (com brilho/contraste do quadro) e devolve a correlação
    function comparar(H, destino) {
      const I = inversa(H), c = [[0, 0], [1, 0], [1, 1], [0, 1]].map(p => aplica(H, p[0], p[1]));
      const x0 = Math.max(0, Math.floor(Math.min(...c.map(p => p[0])))), x1 = Math.min(W, Math.ceil(Math.max(...c.map(p => p[0]))));
      const y0 = Math.max(0, Math.floor(Math.min(...c.map(p => p[1])))), y1 = Math.min(HQ, Math.ceil(Math.max(...c.map(p => p[1]))));
      const lado = Math.max(Math.hypot(c[0][0] - c[1][0], c[0][1] - c[1][1]), Math.hypot(c[1][0] - c[2][0], c[1][1] - c[2][1]));
      const m = mipPara(lado), q = atual.data, passo = destino ? 1 : 2; let n = 0, sa = 0, sb = 0, aa = 0, bb = 0, ab = 0;
      if (destino) destino.fill(0);
      for (let y = y0; y < y1; y += passo) for (let x = x0; x < x1; x += passo) {
        const k = I[6] * x + I[7] * y + I[8], u = (I[0] * x + I[1] * y + I[2]) / k, v = (I[3] * x + I[4] * y + I[5]) / k;
        if (!dentro(u, v, RAIO)) continue;
        const a = amostra(m, u, v), b = q[y * W + x]; n++; sa += a; sb += b; aa += a * a; bb += b * b; ab += a * b;
        if (destino) destino[y * W + x] = a < 1 ? 1 : a;
      }
      if (n < 400) return 0;
      const va = aa - sa * sa / n, vb = bb - sb * sb / n, cv = ab - sa * sb / n;
      if (vb / n < 60) return 0;
      if (destino) {
        const g = cv / va, o = (sb - g * sa) / n, lut = new Uint8ClampedArray(256);
        for (let i = 0; i < 256; i++) lut[i] = g * i + o;
        const fundo = sb / n; for (let i = 0; i < destino.length; i++) destino[i] = destino[i] ? lut[destino[i]] : fundo;
      }
      return cv / Math.sqrt(va * vb);
    }

    const MAXG = 110, pA = new Float32Array(MAXG * 2), pB = new Float32Array(MAXG * 2), ok = new Uint8Array(MAXG);
    function seguir(H) {
      comparar(H, pirA.data[0].data); pirA.build(pirA.data[0], true);
      let n = 0; const uv = [];
      for (const [u, v] of guia) { const [x, y] = aplica(H, u, v); if (x > 6 && y > 6 && x < W - 6 && y < HQ - 6) { pA[2 * n] = x; pA[2 * n + 1] = y; uv.push({ x: u, y: v }); n++; } }
      if (n < 12) return null;
      jsfeat.optical_flow_lk.track(pirA, pirB, pA, pB, n, 15, 20, ok, 0.02, 0.0005);
      const de = [], para = []; for (let i = 0; i < n; i++) if (ok[i]) { de.push(uv[i]); para.push({ x: pB[2 * i], y: pB[2 * i + 1] }); }
      const r = ajustar(de, para, 2.5, 12);
      return r && valida(r.H, W, HQ) ? r.H : null;
    }
    function refinar(H, vezes, minimo) {
      for (let i = 0; i < vezes && H; i++) H = seguir(H);
      if (!H) return null;
      const c = comparar(H); return c >= minimo ? { H, corr: c } : null;
    }

    // busca por translação em volta de H, num quadro reduzido
    function procurarPerto(H) {
      const c = [[0, 0], [1, 0], [1, 1], [0, 1]].map(p => aplica(H, p[0], p[1]));
      const lado = Math.sqrt(Math.abs((c[2][0] - c[0][0]) * (c[3][1] - c[1][1]) - (c[2][1] - c[0][1]) * (c[3][0] - c[1][0])) / 2);
      const f = Math.max(2, Math.min(10, lado / 30)), w = W / f | 0, h = HQ / f | 0, q = new Float32Array(w * h), g = atual.data;
      for (let y = 0; y < h; y++) for (let x = 0; x < w; x++) { // média de cada bloco
        const x0 = x * f | 0, y0 = y * f | 0, x1 = (x + 1) * f | 0, y1 = (y + 1) * f | 0; let t = 0;
        for (let b = y0; b < y1; b++) for (let a = x0; a < x1; a++) t += g[b * W + a];
        q[y * w + x] = t / ((x1 - x0) * (y1 - y0));
      }
      const I = inversa(H), m = mipPara(lado / f), px = [], cx = (c[0][0] + c[2][0]) / 2 / f, cy = (c[0][1] + c[2][1]) / 2 / f, r = Math.ceil(lado / f * .9);
      for (let y = Math.floor(cy - r); y <= cy + r; y++) for (let x = Math.floor(cx - r); x <= cx + r; x++) {
        const X = (x + .5) * f, Y = (y + .5) * f, k = I[6] * X + I[7] * Y + I[8], u = (I[0] * X + I[1] * Y + I[2]) / k, v = (I[3] * X + I[4] * Y + I[5]) / k;
        if (dentro(u, v, RAIO)) px.push(x, y, amostra(m, u, v));
      }
      const D = Math.ceil(Math.max(W, HQ) * .2 / f), total = px.length / 3;
      const nota = (dx, dy) => {
        let n = 0, sa = 0, sb = 0, aa = 0, bb = 0, ab = 0;
        for (let i = 0; i < px.length; i += 3) {
          const x = px[i] + dx, y = px[i + 1] + dy; if (x < 0 || y < 0 || x >= w || y >= h) continue;
          const a = px[i + 2], b = q[y * w + x]; n++; sa += a; sb += b; aa += a * a; bb += b * b; ab += a * b;
        }
        if (n < total * .5 || n < 60) return -1;
        const va = aa - sa * sa / n, vb = bb - sb * sb / n;
        return vb / n < 25 ? -1 : (ab - sa * sb / n) / Math.sqrt(va * vb);
      };
      let melhor = -1, mx = 0, my = 0;
      for (let dy = -D; dy <= D; dy++) for (let dx = -D; dx <= D; dx++) { const t = nota(dx, dy); if (t > melhor) { melhor = t; mx = dx; my = dy; } }
      if (melhor < .45) return null;
      const pico = (a, b, c) => { const k = a - 2 * b + c; return k < 0 ? Math.max(-.5, Math.min(.5, (a - c) / (2 * k))) : 0; };
      const tx = (mx + pico(nota(mx - 1, my), melhor, nota(mx + 1, my))) * f, ty = (my + pico(nota(mx, my - 1), melhor, nota(mx, my + 1))) * f;
      return { H: mover(H, tx, ty), corr: melhor };
    }
    const mover = (H, x, y) => [H[0] + x * H[6], H[1] + x * H[7], H[2] + x * H[8], H[3] + y * H[6], H[4] + y * H[7], H[5] + y * H[8], H[6], H[7], H[8]];
    const escalar = (H, x, y) => H.map((v, i) => i < 3 ? v * x : i < 6 ? v * y : v);
    const parecidas = (A, B, tol) => [[0, 0], [1, 0], [1, 1], [0, 1]].every(p => { const a = aplica(A, p[0], p[1]), b = aplica(B, p[0], p[1]); return Math.hypot(a[0] - b[0], a[1] - b[1]) < tol; });

    function acompanhar() {
      const H0 = escalar(pose, W, HQ), previsto = mover(H0, vel[0] * W, vel[1] * HQ);
      let r = refinar(previsto, 2, .7); if (r) return r;
      const perto = procurarPerto(H0);
      if (perto) {
        r = refinar(perto.H, 2, CORR_SEGUIR); if (r && parecidas(r.H, perto.H, Math.max(W, HQ) * .06)) return r;
        if (perto.corr > .7) return perto; // borrado demais para o ajuste fino: usa só o deslocamento
      }
      return refinar(previsto, 2, CORR_SEGUIR);
    }

    function detectar() {
      const f = descrever(atual, 520, 12);
      let melhor = null;
      for (const v of versoes) {
        usar(v); const r = casar(f);
        if (r && (!melhor || r.corr > melhor.corr)) { melhor = r; versao = v; }
        if (melhor && melhor.corr > .88) break; // já é esta, não precisa testar as outras
      }
      usar(versao);
      return melhor;
    }
    function casar(f) {
      const de = [], para = [], cand = [];
      for (let i = 0; i < f.ks.length; i++) {
        let m1 = 76, m2 = 76, bu = 0, bv = 0;
        for (const niv of modelo) { const D = niv.d; for (let j = 0; j < niv.n; j++) {
          let s = 0; for (let k = 0; k < 8 && s < m2; k++) s += bits(f.d[i * 8 + k] ^ D[j * 8 + k]);
          if (s >= m2) continue;
          const u = niv.uv[2 * j], v = niv.uv[2 * j + 1], perto = Math.abs(u - bu) + Math.abs(v - bv) < .04;
          if (s < m1) { if (!perto) m2 = m1; m1 = s; bu = u; bv = v; } else if (!perto) m2 = s;
        } }
        if (m1 < 70 && m1 < m2 * .92) cand.push([m1 / m2, bu, bv, f.ks[i].x, f.ks[i].y]);
      }
      cand.sort((a, b) => a[0] - b[0]);
      for (const c of cand.slice(0, 160)) { de.push({ x: c[1], y: c[2] }); para.push({ x: c[3], y: c[4] }); }
      const r = ajustar(de, para, 5, 9);
      if (!r || !valida(r.H, W, HQ)) return null;
      return refinar(r.H, 3, CORR_ACHAR);
    }

    return {
      // rgba: dados de getImageData. Devolve {H, corr} (H leva 0..1 da logo para pixels do quadro) ou null.
      processar(rgba, w, h) {
        preparar(w, h);
        const g = atual.data; for (let i = 0, p = 0; i < w * h; i++, p += 4) g[i] = (rgba[p] * 77 + rgba[p + 1] * 150 + rgba[p + 2] * 29) >> 8;
        pirB.data[0].data.set(g.subarray(0, w * h)); pirB.build(pirB.data[0], true);
        usar(versao); const antes = pose; let r = pose && acompanhar();
        if (!r) r = detectar();
        pose = r && escalar(r.H, 1 / w, 1 / h);
        if (pose && antes) { const a = aplica(antes, .5, .5), b = aplica(pose, .5, .5); vel = [(b[0] - a[0]) * .6, (b[1] - a[1]) * .6]; } else vel = [0, 0];
        return r;
      },
      temPose: () => !!pose, versao: () => versoes.indexOf(versao), LADO, LADOS,
      zerar() { pose = null; vel = [0, 0]; }
    };
  }
  raiz.criarRastreador = criarRastreador;
})(typeof window !== 'undefined' ? window : globalThis);
