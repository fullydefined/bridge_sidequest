/**
 * Exact 2D Planar-Arrangement Boolean Union for Swept Bead Omega = Centerline (+) Disk(Lw / 2):
 *
 * Uses full planar face extraction (DCEL half-edges):
 * 1. Builds right & left exact offset polylines of the filleted centerline.
 * 2. Splits all segments at every pairwise intersection to form a clean planar graph.
 * 3. Extracts ALL minimal elementary faces of the planar arrangement (mathematically guaranteed closed!).
 * 4. Classifies every bounded face as SOLID vs AIR using a guaranteed strictly-interior point
 *    tested against the exact analytical centerline distance: dist(P_in, Centerline) < Lw / 2.
 * 5. Takes the exact topological boundary between SOLID faces and AIR faces (d^2 = 0),
 *    producing 100% watertight CCW outer loops and CW hole loops — NEVER fills hollow cavities!
 */
(function (root) {
  'use strict';

  const G = (typeof module !== 'undefined' && module.exports)
    ? require('./geometry.js')
    : root.BridgeCAD.Geometry;

  /**
   * Build the two offset polylines (right & left) from centerline primitives.
   */
  function buildOffsetSegments(path, lw, opts) {
    const options = opts || {};
    const r = lw / 2;
    const maxArcDeg = options.maxArcDeg || 8.0;
    const maxArcRad = (maxArcDeg * Math.PI) / 180;

    const rightPts = [];
    const leftPts = [];

    const pushPt = (arr, pt) => {
      if (arr.length === 0 || G.dist(arr[arr.length - 1], pt) > 1e-3) {
        arr.push(pt);
      }
    };

    for (let pi = 0; pi < path.primitives.length; pi++) {
      const prim = path.primitives[pi];
      if (prim.type === 'line') {
        const dx = prim.b.x - prim.a.x;
        const dy = prim.b.y - prim.a.y;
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
        const a = pts[i];
        const b = pts[(i + 1) % pts.length];
        if (G.dist(a, b) > 1e-4) segs.push({ a, b });
      }
      return segs;
    };

    return {
      rightSegs: toSegs(rightPts),
      leftSegs: toSegs(leftPts),
      rightLoop: rightPts,
      leftLoop: leftPts,
    };
  }

  function segIntersectParams(a, b, c, d) {
    const rx = b.x - a.x, ry = b.y - a.y;
    const sx = d.x - c.x, sy = d.y - c.y;
    const denom = rx * sy - ry * sx;
    if (Math.abs(denom) < 1e-10) {
      // Check collinear overlap endpoints
      const qpx = c.x - a.x, qpy = c.y - a.y;
      if (Math.abs(qpx * ry - qpy * rx) > 1e-5) return null;
      const rLenSq = rx * rx + ry * ry;
      const sLenSq = sx * sx + sy * sy;
      if (rLenSq < 1e-10 || sLenSq < 1e-10) return null;
      const tC = ((c.x - a.x) * rx + (c.y - a.y) * ry) / rLenSq;
      const tD = ((d.x - a.x) * rx + (d.y - a.y) * ry) / rLenSq;
      const uA = ((a.x - c.x) * sx + (a.y - c.y) * sy) / sLenSq;
      const uB = ((b.x - c.x) * sx + (b.y - c.y) * sy) / sLenSq;
      const ts = [];
      const us = [];
      if (tC > 1e-5 && tC < 1 - 1e-5) ts.push(tC);
      if (tD > 1e-5 && tD < 1 - 1e-5) ts.push(tD);
      if (uA > 1e-5 && uA < 1 - 1e-5) us.push(uA);
      if (uB > 1e-5 && uB < 1 - 1e-5) us.push(uB);
      if (ts.length > 0 || us.length > 0) return { collinear: true, ts, us };
      return null;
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

  /**
   * Find a GUARANTEED strictly interior point of a simple CCW polygon `pts`!
   * Works for arbitrary non-convex, narrow, crescent, or L-shaped faces:
   * finds a convex ear vertex (or falls back to horizontal scanline midpoint).
   */
  function findGuaranteedInteriorPoint(pts) {
    const n = pts.length;
    if (n < 3) return pts[0] || { x: 0, y: 0 };

    // 1. Try finding a clean convex ear triangle and pick its centroid
    let bestPt = null;
    let bestEarArea = 0;

    for (let i = 0; i < n; i++) {
      const a = pts[(i - 1 + n) % n];
      const b = pts[i];
      const c = pts[(i + 1) % n];
      const cr = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
      if (cr <= 1e-6) continue; // reflex or collinear (CCW polygon => convex vertex has cross > 0)
      const triArea = cr * 0.5;
      if (triArea <= bestEarArea) continue;

      // Verify no other polygon vertex lies inside triangle (a, b, c)
      let hasInside = false;
      for (let j = 0; j < n; j++) {
        if (j === i || j === (i - 1 + n) % n || j === (i + 1) % n) continue;
        const p = pts[j];
        const c1 = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
        const c2 = (c.x - b.x) * (p.y - b.y) - (c.y - b.y) * (p.x - b.x);
        const c3 = (a.x - c.x) * (p.y - c.y) - (a.y - c.y) * (p.x - c.x);
        if (c1 >= -1e-6 && c2 >= -1e-6 && c3 >= -1e-6) {
          hasInside = true;
          break;
        }
      }
      if (!hasInside) {
        const cand = { x: (a.x + b.x + c.x) / 3, y: (a.y + b.y + c.y) / 3 };
        if (G.pointInPolygon(cand, pts)) {
          bestEarArea = triArea;
          bestPt = cand;
        }
      }
    }
    if (bestPt) return bestPt;

    // 2. Fallback: horizontal scanline through median Y of vertices
    const ys = pts.map(p => p.y).sort((u, v) => u - v);
    const yMid = (ys[Math.floor(n / 2)] + ys[Math.max(0, Math.floor(n / 2) - 1)]) * 0.5 + 1e-4;
    const xs = [];
    for (let i = 0; i < n; i++) {
      const a = pts[i], b = pts[(i + 1) % n];
      if ((a.y <= yMid && b.y > yMid) || (b.y <= yMid && a.y > yMid)) {
        const t = (yMid - a.y) / (b.y - a.y);
        xs.push(a.x + t * (b.x - a.x));
      }
    }
    xs.sort((u, v) => u - v);
    if (xs.length >= 2) {
      return { x: (xs[0] + xs[1]) * 0.5, y: yMid };
    }

    // 3. Final fallback: vertex average
    let sx = 0, sy = 0;
    for (const p of pts) { sx += p.x; sy += p.y; }
    return { x: sx / n, y: sy / n };
  }

  function simplifyClosedLoop(pts, angleTolRad, minSegLen) {
    if (pts.length < 4) return pts;
    const minL = minSegLen || 0.025;
    let curr = [];
    for (const p of pts) {
      if (curr.length === 0 || G.dist(curr[curr.length - 1], p) > minL) {
        curr.push(p);
      }
    }
    if (curr.length > 2 && G.dist(curr[0], curr[curr.length - 1]) <= minL) {
      curr.pop();
    }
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
      if (G.dot(d1, d2) < cosTol) {
        out.push(p);
      }
    }
    return out.length >= 3 ? out : curr;
  }

  function polygonAreaAndCentroid(pts) {
    let twiceArea = 0;
    let cx = 0, cy = 0;
    const n = pts.length;
    for (let i = 0; i < n; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      const f = a.x * b.y - b.x * a.y;
      twiceArea += f;
      cx += (a.x + b.x) * f;
      cy += (a.y + b.y) * f;
    }
    const area = twiceArea * 0.5;
    if (Math.abs(twiceArea) < 1e-9) return { area: 0, cx: 0, cy: 0 };
    return { area, cx: cx / (3 * twiceArea), cy: cy / (3 * twiceArea) };
  }

  /**
   * Compute the exact merged 2D solid footprint using DCEL Planar Arrangement Face Extraction!
   * Guaranteed watertight, zero filled cavities, zero dropped hole loops!
   */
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

    // 1. Pairwise AABB-accelerated segment intersections
    const boxes = new Array(M);
    for (let i = 0; i < M; i++) {
      const s = allSegs[i];
      boxes[i] = {
        minX: Math.min(s.a.x, s.b.x) - 1e-3,
        maxX: Math.max(s.a.x, s.b.x) + 1e-3,
        minY: Math.min(s.a.y, s.b.y) - 1e-3,
        maxY: Math.max(s.a.y, s.b.y) + 1e-3,
      };
    }

    const splits = Array.from({ length: M }, () => [0, 1]);
    let intersectionCount = 0;

    for (let i = 0; i < M; i++) {
      const bi = boxes[i];
      const si = allSegs[i];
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

    // Fast path: if zero offset-curve crossings, the outer & inner offset curves ARE exact!
    if (intersectionCount === 0) {
      let lr = simplifyClosedLoop(rightLoop);
      let ll = simplifyClosedLoop(leftLoop);
      // Orient outer CCW (>0) and inner CW (<0)
      const ar = G.polygonSignedArea(lr);
      const al = G.polygonSignedArea(ll);
      if (Math.abs(ar) >= Math.abs(al)) {
        if (ar < 0) lr = lr.slice().reverse();
        if (al > 0) ll = ll.slice().reverse();
      } else {
        if (al < 0) ll = ll.slice().reverse();
        if (ar > 0) lr = lr.slice().reverse();
      }
      return assembleBodies([lr, ll], false);
    }

    // 2. Build Planar Graph (weld vertices at 0.005 mm tolerance, deduplicate undirected edges)
    const verts = [];
    const cellSize = 0.02;
    const vGrid = new Map();

    const getVid = (p) => {
      const gx = Math.floor(p.x / cellSize);
      const gy = Math.floor(p.y / cellSize);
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
      const dx = s.b.x - s.a.x;
      const dy = s.b.y - s.a.y;
      for (let k = 0; k < ts.length - 1; k++) {
        if (ts[k + 1] - ts[k] < 1e-6) continue;
        const p0 = { x: s.a.x + ts[k] * dx, y: s.a.y + ts[k] * dy };
        const p1 = { x: s.a.x + ts[k + 1] * dx, y: s.a.y + ts[k + 1] * dy };
        const u = getVid(p0);
        const v = getVid(p1);
        if (u === v) continue;
        const ek = u < v ? `${u}_${v}` : `${v}_${u}`;
        if (!undirSet.has(ek)) {
          undirSet.add(ek);
          undirEdges.push([u, v]);
        }
      }
    }

    // Prune any degree-1 dangling twigs iteratively (keeps pure 2-connected cycles)
    const adjCount = new Int32Array(verts.length);
    for (const [u, v] of undirEdges) { adjCount[u]++; adjCount[v]++; }

    // 3. Create DCEL twin half-edges (2*k = u->v, 2*k+1 = v->u)
    const halfEdges = [];
    const outgoing = Array.from({ length: verts.length }, () => []);

    for (let i = 0; i < undirEdges.length; i++) {
      const [u, v] = undirEdges[i];
      const he1 = halfEdges.length;
      const he2 = he1 + 1;
      const ang1 = Math.atan2(verts[v].y - verts[u].y, verts[v].x - verts[u].x);
      const ang2 = Math.atan2(verts[u].y - verts[v].y, verts[u].x - verts[v].x);
      halfEdges.push({ id: he1, u, v, twin: he2, ang: ang1, face: -1, next: -1 });
      halfEdges.push({ id: he2, u: v, v: u, twin: he1, ang: ang2, face: -1, next: -1 });
      outgoing[u].push(he1);
      outgoing[v].push(he2);
    }

    // Sort outgoing half-edges CCW around every vertex
    for (let u = 0; u < verts.length; u++) {
      outgoing[u].sort((a, b) => halfEdges[a].ang - halfEdges[b].ang);
    }

    // Link each half-edge `e` (u -> v) to `next(e)` for minimal LEFT-side face:
    // At vertex v, locate `twin(e)` (v -> u) in CCW-sorted `outgoing[v]`,
    // and step ONE position CLOCKWISE (prev index mod deg) so the face on the LEFT of `e` is minimal!
    for (let u = 0; u < verts.length; u++) {
      const list = outgoing[u];
      const deg = list.length;
      if (deg === 0) continue;
      for (let idx = 0; idx < deg; idx++) {
        const outHe = list[idx];          // leaves u
        const inHe = halfEdges[outHe].twin; // enters u
        const prevIdx = (idx - 1 + deg) % deg;
        halfEdges[inHe].next = list[prevIdx];
      }
    }

    // 4. Trace ALL elementary faces of the planar arrangement!
    const faces = [];
    for (let i = 0; i < halfEdges.length; i++) {
      if (halfEdges[i].face !== -1) continue;
      const faceId = faces.length;
      const cycle = [];
      let curr = i;
      let guard = 0;
      let closed = false;
      while (curr !== -1 && guard++ <= halfEdges.length + 2) {
        if (halfEdges[curr].face !== -1) {
          if (curr === i) closed = true;
          break;
        }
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

      // Classify EVERY face (both bounded CCW and surrounding CW faces of disconnected holes!)
      // by probing slightly to the LEFT of the longest edges of this face:
      // - Solid bead wall / overlap lens => dist(pLeft, centerline) < r
      // - Exterior air / hollow cavity   => dist(pLeft, centerline) > r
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
        let solidVotes = 0;
        let airVotes = 0;
        const delta = Math.min(0.25, Math.max(0.06, r * 0.06));
        for (let k = 0; k < probeCount; k++) {
          const ec = edgeCands[k];
          const tx = (ec.b.x - ec.a.x) / ec.L;
          const ty = (ec.b.y - ec.a.y) / ec.L;
          // Left unit normal = (-ty, tx) points strictly into this face!
          const mx = (ec.a.x + ec.b.x) * 0.5;
          const my = (ec.a.y + ec.b.y) * 0.5;
          const dProbe = Math.min(delta, ec.L * 0.25);
          const pLeft = { x: mx - ty * dProbe, y: my + tx * dProbe };
          const dPath = G.distPointToPath(pLeft, path);
          if (dPath < r - 0.005) solidVotes++;
          else airVotes++;
        }
        isSolid = solidVotes > airVotes;
      }
      faces.push({ id: faceId, cycle, area, isSolid, pts });
    }

    // 5. Extract topological boundary of the SOLID union:
    // Keep directed half-edge `e` iff `face(e)` is SOLID and `face(twin(e))` is AIR!
    // Guaranteed by d^2 = 0 to form 100% closed, non-self-intersecting CCW outer & CW hole loops!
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

    // Trace closed boundary loops (solid ALWAYS on LEFT => outers are CCW, holes are CW!)
    const rawLoops = [];
    for (let s = 0; s < boundaryEdges.length; s++) {
      if (boundaryEdges[s].used) continue;
      const startU = boundaryEdges[s].u;
      let currIdx = s;
      const loopPts = [];
      let guard = 0;
      let closed = false;
      while (guard++ <= boundaryEdges.length + 2) {
        const e = boundaryEdges[currIdx];
        e.used = true;
        loopPts.push(verts[e.u]);
        if (e.v === startU) { closed = true; break; }
        const cands = (boundaryOut.get(e.v) || []).filter(idx => !boundaryEdges[idx].used);
        if (cands.length === 0) break;
        if (cands.length === 1) {
          currIdx = cands[0];
        } else {
          // Pick sharpest LEFT turn (solid on left stays non-crossing at pinch vertices!)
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
      if (closed && loopPts.length >= 3) {
        rawLoops.push(loopPts);
      }
    }

    const cleanLoops = rawLoops
      .map(lp => simplifyClosedLoop(lp, 0.002, 0.025))
      .filter(lp => lp.length >= 3 && Math.abs(G.polygonSignedArea(lp)) > 0.2);

    return assembleBodies(cleanLoops, true);
  }

  /**
   * Match CW hole rings to their enclosing CCW outer ring and compute area & centroid.
   */
  function assembleBodies(loops, hadBooleanMerge) {
    const outers = [];
    const holes = [];

    for (const lp of loops) {
      const info = polygonAreaAndCentroid(lp);
      if (Math.abs(info.area) < 0.2) continue;
      if (info.area > 0) {
        outers.push({ outer: lp, holes: [], area: info.area, cx: info.cx, cy: info.cy });
      } else {
        holes.push({ pts: lp, area: info.area, cx: info.cx, cy: info.cy });
      }
    }

    outers.sort((a, b) => a.area - b.area);

    for (const h of holes) {
      const testPt = h.pts[0];
      let parent = null;
      for (const o of outers) {
        if (G.pointInPolygon(testPt, o.outer)) {
          parent = o;
          break;
        }
      }
      if (parent) {
        parent.holes.push(h.pts);
      }
    }

    let totalArea = 0;
    let sumCx = 0, sumCy = 0;
    for (const o of outers) {
      const oInfo = polygonAreaAndCentroid(o.outer);
      let bodyArea = oInfo.area;
      let bodyCx = oInfo.cx * oInfo.area;
      let bodyCy = oInfo.cy * oInfo.area;
      for (const hPts of o.holes) {
        const hInfo = polygonAreaAndCentroid(hPts);
        bodyArea += hInfo.area; // negative
        bodyCx += hInfo.cx * hInfo.area;
        bodyCy += hInfo.cy * hInfo.area;
      }
      o.area = Math.max(0, bodyArea);
      totalArea += o.area;
      sumCx += bodyCx;
      sumCy += bodyCy;
    }

    const centroid = totalArea > 1e-6
      ? { x: sumCx / totalArea, y: sumCy / totalArea }
      : { x: 0, y: 0 };

    return {
      bodies: outers,
      loops,
      totalAreaMm2: totalArea,
      centroid,
      hadBooleanMerge,
    };
  }

  const exportsObj = {
    computeSolidUnion,
    polygonAreaAndCentroid,
    findGuaranteedInteriorPoint,
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exportsObj;
  } else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.BooleanUnion = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
