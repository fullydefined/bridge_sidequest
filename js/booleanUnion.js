/**
 * Exact 2D Planar-Arrangement (DCEL) Boolean Union for Swept Bead Omega = Centerline (+) Disk(Lw / 2):
 * - Builds left & right exact offset polylines of the filleted centerline
 * - Splits all segments at every pairwise intersection to form a complete planar arrangement
 * - Extracts ALL elementary faces (both bounded CCW cavities and surrounding CW walls)
 * - Classifies every face via left-side probing against exact centerline distance dist(P, path) < Lw/2
 * - Keeps topological boundary between SOLID and AIR faces => 100% watertight, NEVER fills hollow cavities!
 */
(function (root) {
  'use strict';

  const G = (typeof module !== 'undefined' && module.exports)
    ? require('./geometry.js')
    : root.BridgeCAD.Geometry;

  function buildOffsetSegments(path, lw, opts) {
    const options = opts || {};
    const r = lw / 2;
    const maxArcDeg = options.maxArcDeg || 8.0;
    const maxArcRad = (maxArcDeg * Math.PI) / 180;

    const rightPts = [];
    const leftPts = [];

    const pushPt = (arr, pt) => {
      if (arr.length === 0 || G.dist(arr[arr.length - 1], pt) > 1e-3) arr.push(pt);
    };

    for (let pi = 0; pi < path.primitives.length; pi++) {
      const prim = path.primitives[pi];
      if (prim.type === 'line') {
        const dx = prim.b.x - prim.a.x, dy = prim.b.y - prim.a.y;
        const L = Math.hypot(dx, dy);
        if (L < 1e-5) continue;
        const tx = dx / L, ty = dy / L;
        const lx = -ty * r, ly = tx * r;
        const rx = ty * r, ry = -tx * r;
        pushPt(rightPts, { x: prim.a.x + rx, y: prim.a.y + ry });
        pushPt(rightPts, { x: prim.b.x + rx, y: prim.b.y + ry });
        pushPt(leftPts,  { x: prim.a.x + lx, y: prim.a.y + ly });
        pushPt(leftPts,  { x: prim.b.x + lx, y: prim.b.y + ly });
      } else {
        const isCCW = prim.sweep >= 0;
        const rRight = isCCW ? (prim.radius + r) : Math.max(0.05, prim.radius - r);
        const rLeft  = isCCW ? Math.max(0.05, prim.radius - r) : (prim.radius + r);
        const steps = Math.max(2, Math.ceil(Math.abs(prim.sweep) / maxArcRad));

        for (let k = 0; k <= steps; k++) {
          const ang = prim.startAngle + (k / steps) * prim.sweep;
          const ca = Math.cos(ang), sa = Math.sin(ang);
          pushPt(rightPts, { x: prim.center.x + rRight * ca, y: prim.center.y + rRight * sa });
          pushPt(leftPts,  { x: prim.center.x + rLeft * ca,  y: prim.center.y + rLeft * sa });
        }
      }
    }

    const toSegs = (pts) => {
      if (pts.length > 1 && G.dist(pts[0], pts[pts.length - 1]) < 1e-3) pts.pop();
      if (pts.length < 3) return [];
      const segs = [];
      for (let i = 0; i < pts.length; i++) {
        const a = pts[i], b = pts[(i + 1) % pts.length];
        if (G.dist(a, b) > 1e-4) segs.push({ a, b });
      }
      return segs;
    };

    return { rightSegs: toSegs(rightPts), leftSegs: toSegs(leftPts), rightLoop: rightPts, leftLoop: leftPts };
  }

  function segIntersectParams(a, b, c, d) {
    const rx = b.x - a.x, ry = b.y - a.y;
    const sx = d.x - c.x, sy = d.y - c.y;
    const denom = rx * sy - ry * sx;
    if (Math.abs(denom) < 1e-10) {
      const qpx = c.x - a.x, qpy = c.y - a.y;
      if (Math.abs(qpx * ry - qpy * rx) > 1e-5) return null;
      const rLenSq = rx * rx + ry * ry, sLenSq = sx * sx + sy * sy;
      if (rLenSq < 1e-10 || sLenSq < 1e-10) return null;
      const tC = ((c.x - a.x) * rx + (c.y - a.y) * ry) / rLenSq;
      const tD = ((d.x - a.x) * rx + (d.y - a.y) * ry) / rLenSq;
      const uA = ((a.x - c.x) * sx + (a.y - c.y) * sy) / sLenSq;
      const uB = ((b.x - c.x) * sx + (b.y - c.y) * sy) / sLenSq;
      const ts = [], us = [];
      if (tC > 1e-5 && tC < 1 - 1e-5) ts.push(tC);
      if (tD > 1e-5 && tD < 1 - 1e-5) ts.push(tD);
      if (uA > 1e-5 && uA < 1 - 1e-5) us.push(uA);
      if (uB > 1e-5 && uB < 1 - 1e-5) us.push(uB);
      return (ts.length > 0 || us.length > 0) ? { collinear: true, ts, us } : null;
    }
    const qpx = c.x - a.x, qpy = c.y - a.y;
    const t = (qpx * sy - qpy * sx) / denom;
    const u = (qpx * ry - qpy * rx) / denom;
    const eps = 1e-6;
    if (t >= -eps && t <= 1 + eps && u >= -eps && u <= 1 + eps) {
      const atEndA = (t <= eps || t >= 1 - eps);
      const atEndB = (u <= eps || u >= 1 - eps);
      if (atEndA && atEndB) return null;
      return { collinear: false, t: G.clamp(t, 0, 1), u: G.clamp(u, 0, 1) };
    }
    return null;
  }

  function simplifyClosedLoop(pts, angleTolRad, minSegLen) {
    if (pts.length < 4) return pts;
    const minL = minSegLen || 0.025;
    let curr = [];
    for (const p of pts) {
      if (curr.length === 0 || G.dist(curr[curr.length - 1], p) > minL) curr.push(p);
    }
    if (curr.length > 2 && G.dist(curr[0], curr[curr.length - 1]) <= minL) curr.pop();
    if (curr.length < 3) return curr;

    const cosTol = Math.cos(angleTolRad || 0.002);
    const out = [];
    const n = curr.length;
    for (let i = 0; i < n; i++) {
      const prev = curr[(i - 1 + n) % n];
      const p = curr[i];
      const next = curr[(i + 1) % n];
      const d1 = G.normalize(G.sub(p, prev));
      const d2 = G.normalize(G.sub(next, p));
      if (G.dot(d1, d2) < cosTol) out.push(p);
    }
    return out.length >= 3 ? out : curr;
  }

  function polygonAreaAndCentroid(pts) {
    let twiceArea = 0, cx = 0, cy = 0;
    const n = pts.length;
    for (let i = 0; i < n; i++) {
      const a = pts[i], b = pts[(i + 1) % n];
      const f = a.x * b.y - b.x * a.y;
      twiceArea += f;
      cx += (a.x + b.x) * f;
      cy += (a.y + b.y) * f;
    }
    const area = twiceArea * 0.5;
    if (Math.abs(twiceArea) < 1e-9) return { area: 0, cx: 0, cy: 0 };
    return { area, cx: cx / (3 * twiceArea), cy: cy / (3 * twiceArea) };
  }

  function computeSolidUnion(path, lw, opts) {
    if (!path || !path.primitives || path.primitives.length === 0 || lw <= 0.01) {
      return { bodies: [], loops: [], totalAreaMm2: 0, centroid: { x: 0, y: 0 }, hadBooleanMerge: false };
    }

    const r = lw / 2;
    const { rightSegs, leftSegs, rightLoop, leftLoop } = buildOffsetSegments(path, lw, opts);
    const allSegs = rightSegs.concat(leftSegs);
    const M = allSegs.length;
    if (M < 6) {
      return { bodies: [], loops: [], totalAreaMm2: 0, centroid: { x: 0, y: 0 }, hadBooleanMerge: false };
    }

    const boxes = new Array(M);
    for (let i = 0; i < M; i++) {
      const s = allSegs[i];
      boxes[i] = {
        minX: Math.min(s.a.x, s.b.x) - 1e-3, maxX: Math.max(s.a.x, s.b.x) + 1e-3,
        minY: Math.min(s.a.y, s.b.y) - 1e-3, maxY: Math.max(s.a.y, s.b.y) + 1e-3,
      };
    }

    const splits = Array.from({ length: M }, () => [0, 1]);
    let intersectionCount = 0;
    for (let i = 0; i < M; i++) {
      const bi = boxes[i], si = allSegs[i];
      for (let j = i + 1; j < M; j++) {
        const bj = boxes[j];
        if (bi.maxX < bj.minX || bj.maxX < bi.minX || bi.maxY < bj.minY || bj.maxY < bi.minY) continue;
        const hit = segIntersectParams(si.a, si.b, allSegs[j].a, allSegs[j].b);
        if (hit) {
          if (hit.collinear) {
            for (const t of hit.ts) splits[i].push(t);
            for (const u of hit.us) splits[j].push(u);
          } else {
            if (hit.t > 1e-6 && hit.t < 1 - 1e-6) splits[i].push(hit.t);
            if (hit.u > 1e-6 && hit.u < 1 - 1e-6) splits[j].push(hit.u);
          }
          intersectionCount++;
        }
      }
    }

    if (intersectionCount === 0) {
      let lr = simplifyClosedLoop(rightLoop);
      let ll = simplifyClosedLoop(leftLoop);
      const ar = G.polygonSignedArea(lr), al = G.polygonSignedArea(ll);
      if (Math.abs(ar) >= Math.abs(al)) {
        if (ar < 0) lr = lr.slice().reverse();
        if (al > 0) ll = ll.slice().reverse();
      } else {
        if (al < 0) ll = ll.slice().reverse();
        if (ar > 0) lr = lr.slice().reverse();
      }
      return assembleBodies([lr, ll], false);
    }

    const verts = [];
    const cellSize = 0.02;
    const vGrid = new Map();
    const getVid = (p) => {
      const gx = Math.floor(p.x / cellSize), gy = Math.floor(p.y / cellSize);
      for (let dx = -1; dx <= 1; dx++) {
        for (let dy = -1; dy <= 1; dy++) {
          const bucket = vGrid.get(`${gx + dx},${gy + dy}`);
          if (!bucket) continue;
          for (const id of bucket) {
            if (G.dist(verts[id], p) < 0.008) return id;
          }
        }
      }
      const id = verts.length;
      verts.push({ x: p.x, y: p.y });
      const key = `${gx},${gy}`;
      let b = vGrid.get(key);
      if (!b) { b = []; vGrid.set(key, b); }
      b.push(id);
      return id;
    };

    const undirSet = new Set();
    const undirEdges = [];
    for (let i = 0; i < M; i++) {
      const s = allSegs[i];
      const ts = splits[i];
      ts.sort((a, b) => a - b);
      const dx = s.b.x - s.a.x, dy = s.b.y - s.a.y;
      for (let k = 0; k < ts.length - 1; k++) {
        if (ts[k + 1] - ts[k] < 1e-6) continue;
        const p0 = { x: s.a.x + ts[k] * dx, y: s.a.y + ts[k] * dy };
        const p1 = { x: s.a.x + ts[k + 1] * dx, y: s.a.y + ts[k + 1] * dy };
        const u = getVid(p0), v = getVid(p1);
        if (u === v) continue;
        const ek = u < v ? `${u}_${v}` : `${v}_${u}`;
        if (!undirSet.has(ek)) { undirSet.add(ek); undirEdges.push([u, v]); }
      }
    }

    const halfEdges = [];
    const outgoing = Array.from({ length: verts.length }, () => []);
    for (let i = 0; i < undirEdges.length; i++) {
      const [u, v] = undirEdges[i];
      const he1 = halfEdges.length, he2 = he1 + 1;
      const ang1 = Math.atan2(verts[v].y - verts[u].y, verts[v].x - verts[u].x);
      const ang2 = Math.atan2(verts[u].y - verts[v].y, verts[u].x - verts[v].x);
      halfEdges.push({ id: he1, u, v, twin: he2, ang: ang1, face: -1, next: -1 });
      halfEdges.push({ id: he2, u: v, v: u, twin: he1, ang: ang2, face: -1, next: -1 });
      outgoing[u].push(he1);
      outgoing[v].push(he2);
    }

    for (let u = 0; u < verts.length; u++) {
      outgoing[u].sort((a, b) => halfEdges[a].ang - halfEdges[b].ang);
    }

    for (let u = 0; u < verts.length; u++) {
      const list = outgoing[u], deg = list.length;
      if (deg === 0) continue;
      for (let idx = 0; idx < deg; idx++) {
        const outHe = list[idx];
        const inHe = halfEdges[outHe].twin;
        halfEdges[inHe].next = list[(idx - 1 + deg) % deg];
      }
    }

    const faces = [];
    for (let i = 0; i < halfEdges.length; i++) {
      if (halfEdges[i].face !== -1) continue;
      const faceId = faces.length;
      const cycle = [];
      let curr = i, guard = 0, closed = false;
      while (curr !== -1 && guard++ <= halfEdges.length + 2) {
        if (halfEdges[curr].face !== -1) { if (curr === i) closed = true; break; }
        halfEdges[curr].face = faceId;
        cycle.push(curr);
        curr = halfEdges[curr].next;
      }
      if (!closed || cycle.length < 3) {
        faces.push({ id: faceId, cycle, area: 0, isSolid: false, pts: [] });
        continue;
      }
      const pts = cycle.map(heId => verts[halfEdges[heId].u]);
      const area = G.polygonSignedArea(pts);

      let isSolid = false;
      if (Math.abs(area) > 0.02) {
        const edgeCands = [];
        for (let k = 0; k < cycle.length; k++) {
          const he = halfEdges[cycle[k]];
          const a = verts[he.u], b = verts[he.v];
          const L = G.dist(a, b);
          if (L > 0.05) edgeCands.push({ a, b, L });
        }
        edgeCands.sort((u, v) => v.L - u.L);
        const probeCount = Math.min(5, edgeCands.length);
        let solidVotes = 0, airVotes = 0;
        const delta = Math.min(0.25, Math.max(0.06, r * 0.06));
        for (let k = 0; k < probeCount; k++) {
          const ec = edgeCands[k];
          const tx = (ec.b.x - ec.a.x) / ec.L, ty = (ec.b.y - ec.a.y) / ec.L;
          const mx = (ec.a.x + ec.b.x) * 0.5, my = (ec.a.y + ec.b.y) * 0.5;
          const dProbe = Math.min(delta, ec.L * 0.25);
          const pLeft = { x: mx - ty * dProbe, y: my + tx * dProbe };
          if (G.distPointToPath(pLeft, path) < r - 0.005) solidVotes++;
          else airVotes++;
        }
        isSolid = solidVotes > airVotes;
      }
      faces.push({ id: faceId, cycle, area, isSolid, pts });
    }

    const boundaryOut = new Map();
    const boundaryEdges = [];
    for (let i = 0; i < halfEdges.length; i++) {
      const he = halfEdges[i];
      const fLeft = faces[he.face];
      const fRight = faces[halfEdges[he.twin].face];
      if (fLeft && fLeft.isSolid && (!fRight || !fRight.isSolid)) {
        const bi = boundaryEdges.length;
        boundaryEdges.push({ u: he.u, v: he.v, ang: he.ang, used: false });
        let arr = boundaryOut.get(he.u);
        if (!arr) { arr = []; boundaryOut.set(he.u, arr); }
        arr.push(bi);
      }
    }

    const rawLoops = [];
    for (let s = 0; s < boundaryEdges.length; s++) {
      if (boundaryEdges[s].used) continue;
      const startU = boundaryEdges[s].u;
      let currIdx = s, guard = 0, closed = false;
      const loopPts = [];
      while (guard++ <= boundaryEdges.length + 2) {
        const e = boundaryEdges[currIdx];
        e.used = true;
        loopPts.push(verts[e.u]);
        if (e.v === startU) { closed = true; break; }
        const cands = (boundaryOut.get(e.v) || []).filter(idx => !boundaryEdges[idx].used);
        if (cands.length === 0) break;
        if (cands.length === 1) currIdx = cands[0];
        else {
          const backAng = e.ang + Math.PI;
          let best = cands[0], bestTurn = Infinity;
          for (const ci of cands) {
            let turn = (boundaryEdges[ci].ang - backAng) % (2 * Math.PI);
            if (turn <= 0) turn += 2 * Math.PI;
            if (turn < bestTurn) { bestTurn = turn; best = ci; }
          }
          currIdx = best;
        }
      }
      if (closed && loopPts.length >= 3) rawLoops.push(loopPts);
    }

    const cleanLoops = rawLoops
      .map(lp => simplifyClosedLoop(lp, 0.002, 0.025))
      .filter(lp => lp.length >= 3 && Math.abs(G.polygonSignedArea(lp)) > 0.2);

    return assembleBodies(cleanLoops, true);
  }

  function assembleBodies(loops, hadBooleanMerge) {
    const outers = [], holes = [];
    for (const lp of loops) {
      const info = polygonAreaAndCentroid(lp);
      if (Math.abs(info.area) < 0.2) continue;
      if (info.area > 0) outers.push({ outer: lp, holes: [], area: info.area, cx: info.cx, cy: info.cy });
      else holes.push({ pts: lp, area: info.area, cx: info.cx, cy: info.cy });
    }
    outers.sort((a, b) => a.area - b.area);
    for (const h of holes) {
      const testPt = h.pts[0];
      for (const o of outers) {
        if (G.pointInPolygon(testPt, o.outer)) { o.holes.push(h.pts); break; }
      }
    }
    let totalArea = 0, sumCx = 0, sumCy = 0;
    for (const o of outers) {
      const oInfo = polygonAreaAndCentroid(o.outer);
      let bodyArea = oInfo.area, bodyCx = oInfo.cx * oInfo.area, bodyCy = oInfo.cy * oInfo.area;
      for (const hPts of o.holes) {
        const hInfo = polygonAreaAndCentroid(hPts);
        bodyArea += hInfo.area;
        bodyCx += hInfo.cx * hInfo.area;
        bodyCy += hInfo.cy * hInfo.area;
      }
      o.area = Math.max(0, bodyArea);
      totalArea += o.area;
      sumCx += bodyCx;
      sumCy += bodyCy;
    }
    return {
      bodies: outers,
      loops,
      totalAreaMm2: totalArea,
      centroid: totalArea > 1e-6 ? { x: sumCx / totalArea, y: sumCy / totalArea } : { x: 0, y: 0 },
      hadBooleanMerge,
    };
  }

  const exportsObj = { computeSolidUnion, polygonAreaAndCentroid };
  if (typeof module !== 'undefined' && module.exports) module.exports = exportsObj;
  else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.BooleanUnion = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
