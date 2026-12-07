/**
 * Exact 2D Minkowski-Offset Boundary Arrangement Union:
 * Computes the exact merged 2D solid footprint Omega = Centerline (+) Disk(Lw / 2),
 * cleanly merging touching/overlapping double walls into watertight, non-self-intersecting
 * CCW outer loops and CW hole loops (ready for 2D area, Solid DXF, and 3D AP214 STEP export).
 */
(function (root) {
  'use strict';

  const G = (typeof module !== 'undefined' && module.exports)
    ? require('./geometry.js')
    : root.BridgeCAD.Geometry;

  /**
   * Build the two exact offset polylines (right-side forward and left-side reversed)
   * such that EVERY directed segment has the swept bead interior Omega on its LEFT
   * and exterior air on its RIGHT.
   */
  function buildOffsetSegments(path, lw, opts) {
    const options = opts || {};
    const r = lw / 2;
    const maxArcDeg = options.maxArcDeg || 7.5; // ~0.015mm max sagitta, super smooth & lean STEP
    const maxArcRad = (maxArcDeg * Math.PI) / 180;

    const rightPts = []; // oriented FORWARD (solid on LEFT)
    const leftPts = [];  // collected FORWARD, then reversed (so solid is on LEFT)

    const pushPt = (arr, pt) => {
      if (arr.length === 0 || G.dist(arr[arr.length - 1], pt) > 1e-4) {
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
        // Left normal = (-ty, tx); Right normal = (ty, -tx)
        const lx = -ty * r, ly = tx * r;
        const rx = ty * r, ry = -tx * r;
        pushPt(rightPts, { x: prim.a.x + rx, y: prim.a.y + ry });
        pushPt(rightPts, { x: prim.b.x + rx, y: prim.b.y + ry });
        pushPt(leftPts,  { x: prim.a.x + lx, y: prim.a.y + ly });
        pushPt(leftPts,  { x: prim.b.x + lx, y: prim.b.y + ly });
      } else {
        // Circular arc:
        // If sweep > 0 (CCW): left normal points INWARD (radius R - r), right normal points OUTWARD (R + r)
        // If sweep < 0 (CW):  left normal points OUTWARD (radius R + r), right normal points INWARD (R - r)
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

    // Close each polyline cleanly
    const toClosedSegs = (pts, reverse) => {
      if (pts.length > 1 && G.dist(pts[0], pts[pts.length - 1]) < 1e-4) {
        pts.pop();
      }
      if (pts.length < 3) return [];
      const ordered = reverse ? pts.slice().reverse() : pts;
      const segs = [];
      const n = ordered.length;
      for (let i = 0; i < n; i++) {
        const a = ordered[i];
        const b = ordered[(i + 1) % n];
        const L = G.dist(a, b);
        if (L > 1e-5) {
          segs.push({ a, b, len: L });
        }
      }
      return segs;
    };

    return {
      rightSegs: toClosedSegs(rightPts, false),
      leftSegs: toClosedSegs(leftPts, true),
    };
  }

  /**
   * Compute exact segment-segment intersection parameter t on AB and u on CD
   * (excluding shared endpoints).
   */
  function segIntersectParams(a, b, c, d) {
    const rx = b.x - a.x, ry = b.y - a.y;
    const sx = d.x - c.x, sy = d.y - c.y;
    const denom = rx * sy - ry * sx;
    if (Math.abs(denom) < 1e-10) return null;
    const qpx = c.x - a.x, qpy = c.y - a.y;
    const t = (qpx * sy - qpy * sx) / denom;
    const u = (qpx * ry - qpy * rx) / denom;
    const eps = 1e-7;
    if (t > eps && t < 1 - eps && u > eps && u < 1 - eps) {
      return { t, u };
    }
    // Also catch T-junctions where one endpoint touches the interior of another segment
    if (t >= -eps && t <= 1 + eps && u >= -eps && u <= 1 + eps) {
      const atEndA = (t <= eps || t >= 1 - eps);
      const atEndB = (u <= eps || u >= 1 - eps);
      if (!(atEndA && atEndB)) {
        return { t: G.clamp(t, 0, 1), u: G.clamp(u, 0, 1) };
      }
    }
    return null;
  }

  /**
   * Simplify nearly collinear consecutive vertices on a closed polygon (keeps exact corners & arcs).
   */
  function simplifyClosedLoop(pts, angleTolRad, minSegLen) {
    if (pts.length < 4) return pts;
    const minL = minSegLen || 0.02;
    // 1. Remove micro-segments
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

    // 2. Remove strictly collinear intermediate points (e.g. split straight segments)
    const cosTol = Math.cos(angleTolRad || 0.002); // ~0.11 degrees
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

  /**
   * Compute centroid & signed area of a simple polygon.
   */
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
    return {
      area,
      cx: cx / (3 * twiceArea),
      cy: cy / (3 * twiceArea),
    };
  }

  /**
   * Compute the exact merged 2D solid footprint of the swept bead path!
   *
   * Returns:
   * - bodies: Array of { outer: [{x,y}...], holes: [[{x,y}...], ...], area: number }
   *   where every `outer` is strictly CCW (positive area) and every `hole` is strictly CW (negative area)
   * - loops: flat array of all closed boundary loops
   * - totalAreaMm2: exact merged 2D solid area (mm^2)
   * - centroid: { x, y } area-weighted center of mass of the 2D solid
   * - hadBooleanMerge: boolean (whether offset curves intersected and were merged)
   */
  function computeSolidUnion(path, lw, opts) {
    if (!path || !path.primitives || path.primitives.length === 0 || lw <= 0.01) {
      return { bodies: [], loops: [], totalAreaMm2: 0, centroid: { x: 0, y: 0 }, hadBooleanMerge: false };
    }

    const r = lw / 2;
    const { rightSegs, leftSegs } = buildOffsetSegments(path, lw, opts);
    const allSegs = rightSegs.concat(leftSegs);
    const M = allSegs.length;
    if (M < 6) {
      return { bodies: [], loops: [], totalAreaMm2: 0, centroid: { x: 0, y: 0 }, hadBooleanMerge: false };
    }

    // Precompute AABBs for fast pairwise intersection detection
    const boxes = new Array(M);
    for (let i = 0; i < M; i++) {
      const s = allSegs[i];
      boxes[i] = {
        minX: Math.min(s.a.x, s.b.x) - 1e-4,
        maxX: Math.max(s.a.x, s.b.x) + 1e-4,
        minY: Math.min(s.a.y, s.b.y) - 1e-4,
        maxY: Math.max(s.a.y, s.b.y) + 1e-4,
      };
    }

    // 1. Find all segment-segment intersections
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
          if (hit.t > 1e-6 && hit.t < 1 - 1e-6) splits[i].push(hit.t);
          if (hit.u > 1e-6 && hit.u < 1 - 1e-6) splits[j].push(hit.u);
          intersectionCount++;
        }
      }
    }

    // Fast path: if zero intersections between offset curves, the two offset loops ARE the exact solid boundary!
    if (intersectionCount === 0) {
      const loopR = simplifyClosedLoop(rightSegs.map(s => s.a));
      const loopL = simplifyClosedLoop(leftSegs.map(s => s.a));
      return assembleBodies([loopR, loopL], false);
    }

    // 2. Split segments at all intersections and filter to true exterior boundary segments!
    // Outward probe distance accounts for max arc chord sagitta (~0.015 mm for 7.5 deg chords)
    const probeDelta = Math.max(0.025, Math.min(0.08, lw * 0.004));
    const keptEdges = [];

    for (let i = 0; i < M; i++) {
      const s = allSegs[i];
      const ts = splits[i];
      ts.sort((a, b) => a - b);

      const dx = s.b.x - s.a.x;
      const dy = s.b.y - s.a.y;
      const L = Math.hypot(dx, dy);
      if (L < 1e-6) continue;
      // Outward right normal (points into AIR, since solid Omega is on LEFT!)
      const nxOut = dy / L;
      const nyOut = -dx / L;

      for (let k = 0; k < ts.length - 1; k++) {
        const t0 = ts[k], t1 = ts[k + 1];
        if (t1 - t0 < 1e-6) continue;
        const p0 = { x: s.a.x + t0 * dx, y: s.a.y + t0 * dy };
        const p1 = { x: s.a.x + t1 * dx, y: s.a.y + t1 * dy };
        const subLen = G.dist(p0, p1);
        if (subLen < 1e-4) continue;

        const mid = { x: (p0.x + p1.x) * 0.5, y: (p0.y + p1.y) * 0.5 };
        // Probe slightly to the RIGHT (exterior air side)
        const probe = { x: mid.x + probeDelta * nxOut, y: mid.y + probeDelta * nyOut };
        const dProbe = G.distPointToPath(probe, path);
        // Keep if exterior probe is strictly outside the swept bead Omega (dProbe >= r - tiny eps)
        if (dProbe >= r - 0.004) {
          keptEdges.push({ a: p0, b: p1 });
        }
      }
    }

    // 3. Stitch directed boundary edges into clean closed loops
    const rawLoops = stitchDirectedEdges(keptEdges);
    const cleanLoops = rawLoops
      .map(lp => simplifyClosedLoop(lp, 0.002, 0.02))
      .filter(lp => lp.length >= 3 && Math.abs(G.polygonSignedArea(lp)) > 0.2);

    return assembleBodies(cleanLoops, true);
  }

  /**
   * Stitch a collection of directed boundary segments (solid on LEFT) into closed loops.
   * Uses quantized vertex welding + right-most turn selection at any junction vertex.
   */
  function stitchDirectedEdges(edges) {
    if (edges.length === 0) return [];

    // Quantize vertices to 0.002 mm (2 microns) for exact matching at crossing points
    const SCALE = 500;
    const vMap = new Map();
    const verts = [];

    const getVid = (p) => {
      const kx = Math.round(p.x * SCALE);
      const ky = Math.round(p.y * SCALE);
      const key = `${kx},${ky}`;
      let id = vMap.get(key);
      if (id === undefined) {
        // Also check immediate 1-cell neighbors in case of rounding boundary
        for (let dx = -1; dx <= 1 && id === undefined; dx++) {
          for (let dy = -1; dy <= 1 && id === undefined; dy++) {
            const nk = `${kx + dx},${ky + dy}`;
            const nid = vMap.get(nk);
            if (nid !== undefined && G.dist(verts[nid], p) < 0.015) {
              id = nid;
            }
          }
        }
        if (id === undefined) {
          id = verts.length;
          verts.push({ x: p.x, y: p.y });
          vMap.set(key, id);
        }
      }
      return id;
    };

    const dirEdges = [];
    const outgoing = new Map();
    for (const e of edges) {
      const u = getVid(e.a);
      const v = getVid(e.b);
      if (u === v) continue;
      const idx = dirEdges.length;
      const ang = Math.atan2(verts[v].y - verts[u].y, verts[v].x - verts[u].x);
      dirEdges.push({ u, v, ang, used: false });
      let list = outgoing.get(u);
      if (!list) { list = []; outgoing.set(u, list); }
      list.push(idx);
    }

    const loops = [];
    for (let startIdx = 0; startIdx < dirEdges.length; startIdx++) {
      if (dirEdges[startIdx].used) continue;

      const startU = dirEdges[startIdx].u;
      let currIdx = startIdx;
      const loopPts = [];
      let guard = 0;
      let closed = false;

      while (guard++ <= dirEdges.length + 2) {
        const edge = dirEdges[currIdx];
        edge.used = true;
        loopPts.push(verts[edge.u]);

        if (edge.v === startU) {
          closed = true;
          break;
        }

        const cands = outgoing.get(edge.v);
        if (!cands || cands.length === 0) break;

        // Filter unused outgoing edges
        const avail = cands.filter(ei => !dirEdges[ei].used);
        if (avail.length === 0) break;

        if (avail.length === 1) {
          currIdx = avail[0];
        } else {
          // Pick sharpest LEFT turn (keeps solid region non-crossing and encloses minimal face)
          // Incoming backward angle is edge.ang + pi
          const backAng = edge.ang + Math.PI;
          let bestEi = avail[0];
          let bestTurn = Infinity;
          for (const ei of avail) {
            let turn = (dirEdges[ei].ang - backAng) % (2 * Math.PI);
            if (turn <= 0) turn += 2 * Math.PI;
            if (turn < bestTurn) {
              bestTurn = turn;
              bestEi = ei;
            }
          }
          currIdx = bestEi;
        }
      }

      if (closed && loopPts.length >= 3) {
        loops.push(loopPts);
      }
    }

    return loops;
  }

  /**
   * Classify CCW outer rings and CW hole rings, match holes to their enclosing outer ring,
   * and compute exact total area & centroid.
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

    // Sort outers smallest-area first so nested islands match their immediate container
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
        parent.area += h.area; // h.area is negative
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
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exportsObj;
  } else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.BooleanUnion = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
