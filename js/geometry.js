/**
 * Exact 2D Geometry Engine for LFAM Bridge Design:
 * - Non-convex design space polygon construction & exact signed-distance containment
 * - Exact circular-arc filleting of closed loops with BOTH straight AND curved-arc edges (`bend`)
 * - On-curve corner apex (`curvePt`) computation & sticky on-curve anchor solver
 * - Exact analytical distance from any point/segment/arc to design space boundary & path
 */
(function (root) {
  'use strict';

  const EPS = 1e-7;

  // --- Vector Helpers ---
  function sub(a, b) { return { x: a.x - b.x, y: a.y - b.y }; }
  function add(a, b) { return { x: a.x + b.x, y: a.y + b.y }; }
  function scale(v, s) { return { x: v.x * s, y: v.y * s }; }
  function dot(a, b) { return a.x * b.x + a.y * b.y; }
  function cross(a, b) { return a.x * b.y - a.y * b.x; }
  function len(v) { return Math.hypot(v.x, v.y); }
  function dist(a, b) { return Math.hypot(a.x - b.x, a.y - b.y); }
  function distSq(a, b) { const dx = a.x - b.x, dy = a.y - b.y; return dx * dx + dy * dy; }
  function normalize(v) {
    const l = Math.hypot(v.x, v.y);
    return l > EPS ? { x: v.x / l, y: v.y / l } : { x: 0, y: 0 };
  }
  function rotate(v, rad) {
    const c = Math.cos(rad), s = Math.sin(rad);
    return { x: v.x * c - v.y * s, y: v.x * s + v.y * c };
  }
  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }

  function normAngle(a) {
    let r = a % (2 * Math.PI);
    if (r < 0) r += 2 * Math.PI;
    return r;
  }

  function isAngleInArc(theta, startAngle, sweep, tol) {
    const eps = tol || 1e-6;
    if (Math.abs(sweep) >= 2 * Math.PI - eps) return true;
    if (sweep >= 0) {
      let d = normAngle(theta - startAngle);
      if (d > 2 * Math.PI - eps) d = 0;
      return d <= sweep + eps;
    } else {
      let d = normAngle(startAngle - theta);
      if (d > 2 * Math.PI - eps) d = 0;
      return d <= -sweep + eps;
    }
  }

  // --- Analytical Line-Circle & Circle-Circle Intersections ---
  function intersectLineLine(p1, d1, p2, d2) {
    const det = cross(d1, d2);
    if (Math.abs(det) < 1e-9) return [];
    const t = cross(sub(p2, p1), d2) / det;
    return [add(p1, scale(d1, t))];
  }

  function intersectLineCircle(p, dir, center, radius) {
    if (radius <= 1e-6) return [];
    const f = sub(p, center);
    const a = dot(dir, dir);
    const b = 2 * dot(f, dir);
    const c = dot(f, f) - radius * radius;
    const disc = b * b - 4 * a * c;
    if (disc < -1e-6) return [];
    if (disc <= 1e-9) {
      const t = -b / (2 * a);
      return [add(p, scale(dir, t))];
    }
    const sq = Math.sqrt(disc);
    return [
      add(p, scale(dir, (-b - sq) / (2 * a))),
      add(p, scale(dir, (-b + sq) / (2 * a))),
    ];
  }

  function intersectCircleCircle(c1, r1, c2, r2) {
    if (r1 <= 1e-6 || r2 <= 1e-6) return [];
    const d = dist(c1, c2);
    if (d < 1e-7 || d > r1 + r2 + 1e-5 || d < Math.abs(r1 - r2) - 1e-5) return [];
    const a = (r1 * r1 - r2 * r2 + d * d) / (2 * d);
    const hSq = Math.max(0, r1 * r1 - a * a);
    const h = Math.sqrt(hSq);
    const ux = (c2.x - c1.x) / d;
    const uy = (c2.y - c1.y) / d;
    const mx = c1.x + a * ux;
    const my = c1.y + a * uy;
    if (h < 1e-6) return [{ x: mx, y: my }];
    return [
      { x: mx + h * (-uy), y: my + h * ux },
      { x: mx - h * (-uy), y: my - h * ux },
    ];
  }

  // --- Design Space Polygon (CCW orientation) ---
  function buildDesignSpacePolygon(ds) {
    const hw = ds.width / 2;
    const yTop = ds.topHeight;
    if (!ds.hasTrapezoid || ds.bottomDepth <= 0.01) {
      return [
        { x: -hw, y: 0 },
        { x:  hw, y: 0 },
        { x:  hw, y: yTop },
        { x: -hw, y: yTop },
      ];
    }
    const shelf = clamp(ds.shelfWidth, 0, hw - 10);
    const maxRun = Math.max(0, hw - shelf - 5);
    const run = clamp(ds.slopeRun, 0, maxRun);
    const yBot = -ds.bottomDepth;

    const pts = [
      { x: -hw,               y: yTop },
      { x: -hw,               y: 0 },
      { x: -hw + shelf,       y: 0 },
      { x: -hw + shelf + run, y: yBot },
      { x:  hw - shelf - run, y: yBot },
      { x:  hw - shelf,       y: 0 },
      { x:  hw,               y: 0 },
      { x:  hw,               y: yTop },
    ];
    const clean = [];
    for (const p of pts) {
      if (clean.length === 0 || dist(clean[clean.length - 1], p) > 1e-6) clean.push(p);
    }
    if (clean.length > 1 && dist(clean[0], clean[clean.length - 1]) < 1e-6) clean.pop();
    return clean;
  }

  function buildDesignSpaceEdges(poly) {
    const edges = [];
    const n = poly.length;
    for (let i = 0; i < n; i++) {
      const a = poly[i];
      const b = poly[(i + 1) % n];
      const d = sub(b, a);
      const l = len(d);
      if (l < EPS) continue;
      const dir = { x: d.x / l, y: d.y / l };
      const inward = { x: -dir.y, y: dir.x };
      const outward = { x: dir.y, y: -dir.x };
      edges.push({ a, b, dir, length: l, inward, outward, index: i });
    }
    return edges;
  }

  function getDesignSpaceBounds(poly) {
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const p of poly) {
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    }
    return { minX, maxX, minY, maxY, width: maxX - minX, height: maxY - minY };
  }

  // --- Point & Segment Distance Primitives ---
  function closestPointOnSegment(p, a, b) {
    const abx = b.x - a.x, aby = b.y - a.y;
    const lenSq = abx * abx + aby * aby;
    if (lenSq < 1e-14) return { x: a.x, y: a.y, t: 0, dist: dist(p, a) };
    const t = clamp(((p.x - a.x) * abx + (p.y - a.y) * aby) / lenSq, 0, 1);
    const cx = a.x + t * abx;
    const cy = a.y + t * aby;
    return { x: cx, y: cy, t, dist: Math.hypot(p.x - cx, p.y - cy) };
  }

  function distPointToSegment(p, a, b) {
    return closestPointOnSegment(p, a, b).dist;
  }

  function segmentsIntersectProper(a, b, c, d, eps) {
    const tol = eps || 1e-9;
    const r = sub(b, a);
    const s = sub(d, c);
    const denom = cross(r, s);
    if (Math.abs(denom) < tol) return null;
    const qp = sub(c, a);
    const t = cross(qp, s) / denom;
    const u = cross(qp, r) / denom;
    if (t >= -tol && t <= 1 + tol && u >= -tol && u <= 1 + tol) {
      return { x: a.x + t * r.x, y: a.y + t * r.y, t: clamp(t, 0, 1), u: clamp(u, 0, 1) };
    }
    return null;
  }

  function segmentToSegmentDist(a, b, c, d) {
    if (segmentsIntersectProper(a, b, c, d)) return 0;
    return Math.min(
      distPointToSegment(a, c, d),
      distPointToSegment(b, c, d),
      distPointToSegment(c, a, b),
      distPointToSegment(d, a, b)
    );
  }

  function pointInPolygon(p, poly) {
    let inside = false;
    const n = poly.length;
    for (let i = 0, j = n - 1; i < n; j = i++) {
      const xi = poly[i].x, yi = poly[i].y;
      const xj = poly[j].x, yj = poly[j].y;
      const intersect = ((yi > p.y) !== (yj > p.y)) &&
        (p.x < (xj - xi) * (p.y - yi) / ((yj - yi) || 1e-15) + xi);
      if (intersect) inside = !inside;
    }
    return inside;
  }

  function signedDistanceToPolygon(p, poly) {
    let minD = Infinity;
    const n = poly.length;
    for (let i = 0; i < n; i++) {
      const d = distPointToSegment(p, poly[i], poly[(i + 1) % n]);
      if (d < minD) minD = d;
    }
    return pointInPolygon(p, poly) ? minD : -minD;
  }

  function distArcToSegment(arc, a, b) {
    const { center, radius, startAngle, sweep } = arc;
    const pStart = { x: center.x + radius * Math.cos(startAngle), y: center.y + radius * Math.sin(startAngle) };
    const endAngle = startAngle + sweep;
    const pEnd = { x: center.x + radius * Math.cos(endAngle), y: center.y + radius * Math.sin(endAngle) };
    let minD = Math.min(distPointToSegment(pStart, a, b), distPointToSegment(pEnd, a, b));

    const cp = closestPointOnSegment(center, a, b);
    const angleToCp = Math.atan2(cp.y - center.y, cp.x - center.x);
    if (isAngleInArc(angleToCp, startAngle, sweep, 1e-5)) {
      minD = Math.min(minD, Math.abs(cp.dist - radius));
    }

    const ab = sub(b, a);
    const f = sub(a, center);
    const A = dot(ab, ab);
    if (A > 1e-12) {
      const B = 2 * dot(f, ab);
      const C = dot(f, f) - radius * radius;
      const disc = B * B - 4 * A * C;
      if (disc >= 0) {
        const sq = Math.sqrt(disc);
        for (const t of [(-B - sq) / (2 * A), (-B + sq) / (2 * A)]) {
          if (t >= 0 && t <= 1) {
            const ang = Math.atan2(a.y + t * ab.y - center.y, a.x + t * ab.x - center.x);
            if (isAngleInArc(ang, startAngle, sweep, 1e-5)) return 0;
          }
        }
      }
    }

    for (const pt of [a, b]) {
      const ang = Math.atan2(pt.y - center.y, pt.x - center.x);
      if (isAngleInArc(ang, startAngle, sweep, 1e-5)) {
        minD = Math.min(minD, Math.abs(dist(pt, center) - radius));
      }
    }
    return minD;
  }

  function distPointToArc(p, arc) {
    const dx = p.x - arc.center.x;
    const dy = p.y - arc.center.y;
    const ang = Math.atan2(dy, dx);
    if (isAngleInArc(ang, arc.startAngle, arc.sweep, 1e-5)) {
      return Math.abs(Math.hypot(dx, dy) - arc.radius);
    }
    const p1 = { x: arc.center.x + arc.radius * Math.cos(arc.startAngle), y: arc.center.y + arc.radius * Math.sin(arc.startAngle) };
    const ea = arc.startAngle + arc.sweep;
    const p2 = { x: arc.center.x + arc.radius * Math.cos(ea), y: arc.center.y + arc.radius * Math.sin(ea) };
    return Math.min(dist(p, p1), dist(p, p2));
  }

  // --- Curved Edge Descriptor Helper ---
  /**
   * Describe edge i -> (i+1)%n. If `nodes[i].bend` is non-zero (radians, |bend| < pi/2.2),
   * the edge is a circular arc passing through a and b with half-sweep `|bend|`.
   * Positive bend bows LEFT of a->b (CW sweep = -2*bend).
   * Negative bend bows RIGHT of a->b (CCW sweep = -2*bend).
   */
  function buildEdgeDescriptor(a, b, bendRaw) {
    const d = sub(b, a);
    const L = len(d);
    if (L < 1e-5) {
      return { isArc: false, a, b, chordLen: 0, arcLen: 0, bend: 0 };
    }
    const u = { x: d.x / L, y: d.y / L };
    const bend = (typeof bendRaw === 'number' && Math.abs(bendRaw) >= 1e-4)
      ? clamp(bendRaw, -1.25, 1.25)
      : 0;

    if (bend === 0) {
      return {
        isArc: false,
        a, b,
        u,
        chordLen: L,
        arcLen: L,
        bend: 0,
        radius: Infinity,
        tanAtStart: u,                     // forward leaving a
        tanAtEnd: u,                       // forward arriving at b
        backTanAtEnd: { x: -u.x, y: -u.y }, // pointing away from b toward a
      };
    }

    const absB = Math.abs(bend);
    const signB = Math.sign(bend);
    const R = L / (2 * Math.sin(absB));
    const nL = { x: -u.y, y: u.x };
    const mid = { x: (a.x + b.x) * 0.5, y: (a.y + b.y) * 0.5 };
    const hCenter = R * Math.cos(absB);
    const center = add(mid, scale(nL, -signB * hCenter));
    const startAngle = Math.atan2(a.y - center.y, a.x - center.x);
    const sweep = -2 * bend; // +bend bows left => CW sweep (-2*bend)
    const tanAtStart = rotate(u, bend);
    const tanAtEnd = rotate(u, -bend);

    return {
      isArc: true,
      a, b,
      u,
      chordLen: L,
      arcLen: R * 2 * absB,
      bend,
      radius: R,
      center,
      startAngle,
      sweep,
      tanAtStart,
      tanAtEnd,
      backTanAtEnd: { x: -tanAtEnd.x, y: -tanAtEnd.y },
    };
  }

  /**
   * Solve exact circular fillet of radius `R_f` between incoming edge `eIn` and outgoing edge `eOut`
   * meeting at vertex `V` (works for line-line, line-arc, and arc-arc!).
   */
  function solveCornerFillet(V, eIn, eOut, R_f) {
    const uIn = eIn.backTanAtEnd;  // unit vector pointing away from V along eIn
    const uOut = eOut.tanAtStart;  // unit vector pointing away from V along eOut
    const dVal = clamp(dot(uIn, uOut), -1, 1);
    const theta = Math.acos(dVal);
    const fIn = { x: -uIn.x, y: -uIn.y };
    const cr = cross(fIn, uOut);

    if (theta > Math.PI - 1e-3) {
      return { isStraight: true, degenerate: false, theta, turnSign: 0, tInDist: 0, tOutDist: 0, tIn: V, tOut: V, center: null, actualR: Infinity };
    }
    if (theta < 0.035) {
      return { isStraight: false, degenerate: true, theta, turnSign: cr >= 0 ? 1 : -1, tInDist: Infinity, tOutDist: Infinity };
    }

    const turnSign = cr >= 0 ? 1 : -1;
    const bisector = normalize(add(uIn, uOut));
    const halfTheta = theta / 2;
    const sinHalf = Math.sin(halfTheta);
    const tanHalf = Math.tan(halfTheta);

    // Pure straight-line fast path
    if (!eIn.isArc && !eOut.isArc) {
      const t = R_f / tanHalf;
      const center = add(V, scale(bisector, R_f / sinHalf));
      const tIn = add(V, scale(uIn, t));
      const tOut = add(V, scale(uOut, t));
      const startAngle = Math.atan2(tIn.y - center.y, tIn.x - center.x);
      const sweep = turnSign * (Math.PI - theta);
      return {
        isStraight: false, degenerate: false, theta, halfTheta, tanHalf, sinHalf,
        uIn, uOut, bisector, turnSign,
        actualR: R_f, center, tIn, tOut,
        t: t, tInDist: t, tOutDist: t,
        startAngle, endAngle: startAngle + sweep, sweep,
        arcLength: R_f * Math.abs(sweep),
      };
    }

    // General exact Line/Arc + Line/Arc tangent fillet via offset intersection!
    // Inward unit normal pointing toward turn interior (+1 CCW left => left of forward tangent)
    const nInEdge = turnSign > 0
      ? { x: -fIn.y, y: fIn.x }
      : { x: fIn.y, y: -fIn.x };
    const nOutEdge = turnSign > 0
      ? { x: -uOut.y, y: uOut.x }
      : { x: uOut.y, y: -uOut.x };

    const makeOffset = (edge, nIn) => {
      if (!edge.isArc) {
        return { kind: 'line', p: add(V, scale(nIn, R_f)), dir: edge.isArc ? null : edge.u };
      }
      const toC = normalize(sub(edge.center, V));
      const sameSide = dot(toC, nIn) > 0;
      const rOff = sameSide ? (edge.radius - R_f) : (edge.radius + R_f);
      if (rOff <= 1e-4) return null;
      return { kind: 'circle', center: edge.center, radius: rOff };
    };

    const offIn = makeOffset(eIn, nInEdge);
    const offOut = makeOffset(eOut, nOutEdge);
    if (!offIn || !offOut) {
      return { isStraight: false, degenerate: true, theta, turnSign, tInDist: Infinity, tOutDist: Infinity };
    }

    let cands = [];
    if (offIn.kind === 'line' && offOut.kind === 'line') {
      cands = intersectLineLine(offIn.p, offIn.dir, offOut.p, offOut.dir);
    } else if (offIn.kind === 'line' && offOut.kind === 'circle') {
      cands = intersectLineCircle(offIn.p, offIn.dir, offOut.center, offOut.radius);
    } else if (offIn.kind === 'circle' && offOut.kind === 'line') {
      cands = intersectLineCircle(offOut.p, offOut.dir, offIn.center, offIn.radius);
    } else {
      cands = intersectCircleCircle(offIn.center, offIn.radius, offOut.center, offOut.radius);
    }

    if (cands.length === 0) {
      return { isStraight: false, degenerate: true, theta, turnSign, tInDist: Infinity, tOutDist: Infinity };
    }

    // Pick candidate closest to straight-tangent estimate
    const estCenter = add(V, scale(bisector, R_f / sinHalf));
    let bestC = cands[0], bestD = dist(cands[0], estCenter);
    for (let k = 1; k < cands.length; k++) {
      const dk = dist(cands[k], estCenter);
      if (dk < bestD) { bestD = dk; bestC = cands[k]; }
    }

    // Exact tangent point & consumed arc-length along an edge
    const tangentOnEdge = (edge, isIncoming) => {
      if (!edge.isArc) {
        const u = edge.u;
        const proj = dot(sub(bestC, edge.a), u);
        const pt = add(edge.a, scale(u, proj));
        const consumed = isIncoming ? (edge.chordLen - proj) : proj;
        return { pt, consumed };
      }
      const dir = normalize(sub(bestC, edge.center));
      const pt = add(edge.center, scale(dir, edge.radius));
      const angPt = Math.atan2(pt.y - edge.center.y, pt.x - edge.center.x);
      const angStart = edge.startAngle;
      const angEnd = edge.startAngle + edge.sweep;
      let dAng;
      if (isIncoming) {
        // Distance backward from angEnd along -sweep
        dAng = edge.sweep > 0 ? normAngle(angEnd - angPt) : normAngle(angPt - angEnd);
      } else {
        // Distance forward from angStart along +sweep
        dAng = edge.sweep > 0 ? normAngle(angPt - angStart) : normAngle(angStart - angPt);
      }
      if (dAng > Math.PI * 1.8) dAng = 0;
      return { pt, consumed: dAng * edge.radius };
    };

    const resIn = tangentOnEdge(eIn, true);
    const resOut = tangentOnEdge(eOut, false);
    if (resIn.consumed < -0.05 || resOut.consumed < -0.05) {
      return { isStraight: false, degenerate: true, theta, turnSign, tInDist: Infinity, tOutDist: Infinity };
    }

    const startAngle = Math.atan2(resIn.pt.y - bestC.y, resIn.pt.x - bestC.x);
    const endAngle = Math.atan2(resOut.pt.y - bestC.y, resOut.pt.x - bestC.x);
    let sweep = turnSign > 0 ? normAngle(endAngle - startAngle) : -normAngle(startAngle - endAngle);
    if (Math.abs(sweep) > Math.PI * 1.95) sweep = 0;

    return {
      isStraight: false, degenerate: false, theta, halfTheta, tanHalf, sinHalf,
      uIn, uOut, bisector, turnSign,
      actualR: R_f, center: bestC,
      tIn: resIn.pt, tOut: resOut.pt,
      t: Math.max(resIn.consumed, resOut.consumed),
      tInDist: Math.max(0, resIn.consumed),
      tOutDist: Math.max(0, resOut.consumed),
      startAngle, endAngle, sweep,
      arcLength: R_f * Math.abs(sweep),
    };
  }

  // --- Exact Closed-Loop Fillet Computation ---
  function computeFilletedPath(nodes, rMin, opts) {
    const options = opts || {};
    const n = nodes ? nodes.length : 0;
    if (n < 3) {
      return {
        valid: false, corners: [], primitives: [], edgeLengths: [],
        totalLength: 0, minActualRadius: 0, limitingEdges: [],
        violations: [{ type: 'too_few_nodes', detail: 'Need at least 3 vertices for a closed loop' }],
      };
    }

    const edges = new Array(n);
    const edgeLengths = new Array(n);
    const violations = [];

    for (let i = 0; i < n; i++) {
      edges[i] = buildEdgeDescriptor(nodes[i], nodes[(i + 1) % n], nodes[i].bend || 0);
      edgeLengths[i] = edges[i].arcLen;
      if (edges[i].chordLen < 1e-4) {
        violations.push({ type: 'zero_edge', index: i, detail: `Edge ${i} has zero length` });
      }
      if (edges[i].isArc && edges[i].radius < rMin - 0.02) {
        violations.push({
          type: 'edge_radius_small',
          index: i,
          detail: `Curved edge ${i} radius (${edges[i].radius.toFixed(1)} mm) < r_min (${rMin.toFixed(1)} mm)`,
        });
      }
    }

    const corners = new Array(n);
    for (let i = 0; i < n; i++) {
      const eIn = edges[(i - 1 + n) % n];
      const eOut = edges[i];
      const curr = nodes[i];
      const requestedR = Math.max(rMin, (typeof curr.radius === 'number' && curr.radius > 0) ? curr.radius : rMin);

      if (eIn.chordLen < 1e-4 || eOut.chordLen < 1e-4) {
        corners[i] = { index: i, vertex: curr, degenerate: true, requestedR, actualR: 0, t: 0, tInDist: 0, tOutDist: 0, theta: 0, isStraight: false, curvePt: curr };
        continue;
      }

      const sol = solveCornerFillet(curr, eIn, eOut, requestedR);
      if (sol.degenerate) {
        violations.push({ type: 'sharp_fold', index: i, detail: `Node ${i} angle/curve cannot fit r_min` });
      }
      corners[i] = { index: i, vertex: curr, requestedR, ...sol };
    }

    // Check edge feasibility: cA.tOutDist + cB.tInDist <= edge.arcLen
    const limitingEdges = [];
    const edgeRatios = new Array(n).fill(1.0);
    let valid = violations.length === 0;

    for (let i = 0; i < n; i++) {
      const cA = corners[i];
      const cB = corners[(i + 1) % n];
      const L = edgeLengths[i];
      const sumT = (cA.tOutDist || 0) + (cB.tInDist || 0);
      if (sumT > L + 1e-4) {
        valid = false;
        limitingEdges.push(i);
        violations.push({
          type: 'min_radius_overflow',
          index: i, edgeIndex: i, required: sumT, available: L,
          detail: `Edge ${i} too short for r_min (need ${sumT.toFixed(1)} mm, have ${L.toFixed(1)} mm)`,
        });
        edgeRatios[i] = L / Math.max(sumT, 1e-6);
      } else if (sumT > L - 0.18 && sumT > 1e-4) {
        limitingEdges.push(i);
      }
    }

    // Clamp corner radii gracefully for display if invalid
    const clampForRender = options.clampForRender !== false;
    if (!valid && clampForRender) {
      for (let i = 0; i < n; i++) {
        const c = corners[i];
        if (c.degenerate || c.isStraight) continue;
        const factor = Math.min(1.0, edgeRatios[(i - 1 + n) % n], edgeRatios[i]);
        if (factor < 0.9999) {
          const newR = Math.max(0.2, c.requestedR * factor);
          const re = solveCornerFillet(nodes[i], edges[(i - 1 + n) % n], edges[i], newR);
          if (!re.degenerate) {
            corners[i] = { index: i, vertex: nodes[i], requestedR: c.requestedR, ...re };
          }
        }
      }
    }

    // Compute curvePt (exact on-curve midpoint) & minActualRadius
    let minActualRadius = Infinity;
    for (let i = 0; i < n; i++) {
      const c = corners[i];
      if (!c.degenerate && !c.isStraight && c.center && c.actualR > 1e-5) {
        const midAng = c.startAngle + c.sweep * 0.5;
        c.curvePt = {
          x: c.center.x + c.actualR * Math.cos(midAng),
          y: c.center.y + c.actualR * Math.sin(midAng),
        };
        if (c.actualR < minActualRadius) minActualRadius = c.actualR;
      } else {
        c.tIn = { x: c.vertex.x, y: c.vertex.y };
        c.tOut = { x: c.vertex.x, y: c.vertex.y };
        c.center = null;
        c.curvePt = { x: c.vertex.x, y: c.vertex.y };
      }
    }
    for (let i = 0; i < n; i++) {
      if (edges[i].isArc && edges[i].radius < minActualRadius) {
        minActualRadius = edges[i].radius;
      }
    }
    if (minActualRadius === Infinity) minActualRadius = rMin;

    // Assemble ordered LINE + ARC primitives
    const primitives = [];
    let totalLength = 0;
    for (let i = 0; i < n; i++) {
      const c = corners[i];
      const cNext = corners[(i + 1) % n];
      const e = edges[i];

      if (!c.degenerate && !c.isStraight && c.center && c.actualR > 1e-5 && Math.abs(c.sweep) > 1e-5) {
        primitives.push({
          type: 'arc',
          isCornerArc: true,
          nodeIndex: i,
          center: c.center,
          radius: c.actualR,
          startAngle: c.startAngle,
          sweep: c.sweep,
          startPt: c.tIn,
          endPt: c.tOut,
          length: c.arcLength,
          turnSign: c.turnSign,
        });
        totalLength += c.arcLength;
      }

      if (!e.isArc) {
        const segLen = dist(c.tOut, cNext.tIn);
        if (segLen > 1e-4) {
          primitives.push({
            type: 'line',
            edgeIndex: i,
            a: c.tOut,
            b: cNext.tIn,
            length: segLen,
          });
          totalLength += segLen;
        }
      } else {
        // Curved edge arc from c.tOut to cNext.tIn along e.center / e.radius
        const aStart = Math.atan2(c.tOut.y - e.center.y, c.tOut.x - e.center.x);
        const aEnd = Math.atan2(cNext.tIn.y - e.center.y, cNext.tIn.x - e.center.x);
        let sw = e.sweep > 0 ? normAngle(aEnd - aStart) : -normAngle(aStart - aEnd);
        if (Math.abs(sw) > 1e-4 && Math.abs(sw) < Math.abs(e.sweep) + 0.05) {
          const alen = e.radius * Math.abs(sw);
          primitives.push({
            type: 'arc',
            isEdgeArc: true,
            edgeIndex: i,
            center: e.center,
            radius: e.radius,
            startAngle: aStart,
            sweep: sw,
            startPt: c.tOut,
            endPt: cNext.tIn,
            length: alen,
            turnSign: sw >= 0 ? 1 : -1,
          });
          totalLength += alen;
        }
      }
    }

    return {
      valid,
      corners,
      edges,
      primitives,
      edgeLengths,
      totalLength,
      minActualRadius,
      limitingEdges,
      violations,
    };
  }

  /**
   * Solve underlying virtual sharp vertices `V` so that each corner's ON-CURVE midpoint `curvePt`
   * matches `targetCurvePts[i]`! Used to drag corners directly ON the curve AND keep snapped
   * corners glued to their exact snapped location when neighbors move!
   */
  function solveVirtualFromOnCurve(baseNodes, targetCurvePts, rMin, opts) {
    const options = opts || {};
    const iters = options.iterations || 7;
    const activeMask = options.activeMask || null; // optional boolean array of which nodes to adjust
    const n = baseNodes.length;
    const out = baseNodes.map(nd => ({ ...nd }));

    for (let it = 0; it < iters; it++) {
      const path = computeFilletedPath(out, rMin, { clampForRender: true });
      let maxErr = 0;
      for (let i = 0; i < n; i++) {
        if (activeMask && !activeMask[i]) continue;
        const tgt = targetCurvePts[i];
        if (!tgt) continue;
        const c = path.corners[i];
        if (!c || !c.curvePt) continue;
        const ex = tgt.x - c.curvePt.x;
        const ey = tgt.y - c.curvePt.y;
        const err = Math.hypot(ex, ey);
        if (err > maxErr) maxErr = err;
        if (err < 1e-4) continue;
        const gain = it < 3 ? 0.85 : 0.72;
        const nx = out[i].x + ex * gain;
        const ny = out[i].y + ey * gain;
        // Clamp runaway virtual vertex distance for extremely sharp angles
        const maxOff = Math.max(rMin * 4.0, 45);
        const dx = nx - tgt.x, dy = ny - tgt.y;
        const d = Math.hypot(dx, dy);
        if (d > maxOff) {
          out[i].x = tgt.x + (dx / d) * maxOff;
          out[i].y = tgt.y + (dy / d) * maxOff;
        } else {
          out[i].x = nx;
          out[i].y = ny;
        }
      }
      if (maxErr < 2e-3) break;
    }
    return out;
  }

  function distPointToPath(p, path) {
    let minD = Infinity;
    for (const prim of path.primitives) {
      const d = prim.type === 'line'
        ? distPointToSegment(p, prim.a, prim.b)
        : distPointToArc(p, prim);
      if (d < minD) minD = d;
    }
    return minD;
  }

  function polygonSignedArea(pts) {
    let area = 0;
    const n = pts.length;
    for (let i = 0; i < n; i++) {
      const a = pts[i], b = pts[(i + 1) % n];
      area += a.x * b.y - b.x * a.y;
    }
    return area * 0.5;
  }

  function samplePath(path, maxStepMm) {
    const step = maxStepMm || 2.0;
    const samples = [];
    let s = 0;
    for (let pi = 0; pi < path.primitives.length; pi++) {
      const prim = path.primitives[pi];
      const count = Math.max(1, Math.ceil(prim.length / step));
      if (prim.type === 'line') {
        const dx = prim.b.x - prim.a.x;
        const dy = prim.b.y - prim.a.y;
        const tx = dx / prim.length, ty = dy / prim.length;
        const nx = -ty, ny = tx;
        for (let k = 0; k < count; k++) {
          const t = k / count;
          samples.push({
            x: prim.a.x + t * dx, y: prim.a.y + t * dy,
            tx, ty, nx, ny, s: s + t * prim.length,
            primIndex: pi, primType: 'line', edgeIndex: prim.edgeIndex,
          });
        }
      } else {
        for (let k = 0; k < count; k++) {
          const t = k / count;
          const ang = prim.startAngle + t * prim.sweep;
          const ca = Math.cos(ang), sa = Math.sin(ang);
          const sign = prim.sweep >= 0 ? 1 : -1;
          const tx = -sa * sign, ty = ca * sign;
          const nx = -ty, ny = tx;
          samples.push({
            x: prim.center.x + prim.radius * ca,
            y: prim.center.y + prim.radius * sa,
            tx, ty, nx, ny, s: s + t * prim.length,
            primIndex: pi, primType: 'arc', nodeIndex: prim.nodeIndex,
          });
        }
      }
      s += prim.length;
    }
    return samples;
  }

  function checkPathInsideDesignSpace(path, designSpacePoly, lw, tol) {
    const eps = (typeof tol === 'number') ? tol : 0.02;
    const halfW = lw / 2;
    const required = halfW - eps;
    const nDS = designSpacePoly.length;

    let minClearance = Infinity;
    let worstViolation = null;
    const violatingPrimitives = [];

    for (let pi = 0; pi < path.primitives.length; pi++) {
      const prim = path.primitives[pi];
      let primMinDist = Infinity;
      let primOutside = false;

      if (prim.type === 'line') {
        const mid = { x: (prim.a.x + prim.b.x) * 0.5, y: (prim.a.y + prim.b.y) * 0.5 };
        if (!pointInPolygon(prim.a, designSpacePoly) ||
            !pointInPolygon(prim.b, designSpacePoly) ||
            !pointInPolygon(mid, designSpacePoly)) {
          primOutside = true;
          primMinDist = -Math.abs(signedDistanceToPolygon(mid, designSpacePoly));
        } else {
          for (let ei = 0; ei < nDS; ei++) {
            const d = segmentToSegmentDist(prim.a, prim.b, designSpacePoly[ei], designSpacePoly[(ei + 1) % nDS]);
            if (d < primMinDist) primMinDist = d;
          }
        }
      } else {
        const midAng = prim.startAngle + prim.sweep * 0.5;
        const mid = { x: prim.center.x + prim.radius * Math.cos(midAng), y: prim.center.y + prim.radius * Math.sin(midAng) };
        if (!pointInPolygon(prim.startPt, designSpacePoly) ||
            !pointInPolygon(prim.endPt, designSpacePoly) ||
            !pointInPolygon(mid, designSpacePoly)) {
          primOutside = true;
          primMinDist = -Math.abs(signedDistanceToPolygon(mid, designSpacePoly));
        } else {
          for (let ei = 0; ei < nDS; ei++) {
            const d = distArcToSegment(prim, designSpacePoly[ei], designSpacePoly[(ei + 1) % nDS]);
            if (d < primMinDist) primMinDist = d;
          }
        }
      }

      const clearance = primMinDist - halfW;
      if (clearance < minClearance) minClearance = clearance;
      if (primOutside || primMinDist < required) {
        violatingPrimitives.push({ primIndex: pi, prim, clearance });
        if (!worstViolation || clearance < worstViolation.clearance) {
          worstViolation = { primIndex: pi, prim, clearance };
        }
      }
    }

    return {
      inside: violatingPrimitives.length === 0,
      minClearance,
      violatingPrimitives,
      worstViolation,
    };
  }

  function hasCenterlineSelfIntersection(path) {
    const prims = path.primitives;
    const m = prims.length;
    if (m < 4) return false;
    const segs = [];
    for (let pi = 0; pi < m; pi++) {
      const p = prims[pi];
      if (p.type === 'line') {
        segs.push({ a: p.a, b: p.b, pi });
      } else {
        const steps = Math.max(4, Math.ceil(Math.abs(p.sweep) / (Math.PI / 12)));
        for (let k = 0; k < steps; k++) {
          const a1 = p.startAngle + (k / steps) * p.sweep;
          const a2 = p.startAngle + ((k + 1) / steps) * p.sweep;
          segs.push({
            a: { x: p.center.x + p.radius * Math.cos(a1), y: p.center.y + p.radius * Math.sin(a1) },
            b: { x: p.center.x + p.radius * Math.cos(a2), y: p.center.y + p.radius * Math.sin(a2) },
            pi,
          });
        }
      }
    }
    const S = segs.length;
    for (let i = 0; i < S; i++) {
      for (let j = i + 2; j < S; j++) {
        if (i === 0 && j === S - 1) continue;
        const pDiff = Math.min(Math.abs(segs[i].pi - segs[j].pi), m - Math.abs(segs[i].pi - segs[j].pi));
        if (pDiff <= 1) continue;
        if (segmentsIntersectProper(segs[i].a, segs[i].b, segs[j].a, segs[j].b, 1e-6)) return true;
      }
    }
    return false;
  }

  const exportsObj = {
    EPS,
    sub, add, scale, dot, cross, len, dist, distSq, normalize, rotate, clamp, normAngle, isAngleInArc,
    buildDesignSpacePolygon,
    buildDesignSpaceEdges,
    getDesignSpaceBounds,
    closestPointOnSegment,
    distPointToSegment,
    segmentsIntersectProper,
    segmentToSegmentDist,
    pointInPolygon,
    signedDistanceToPolygon,
    distArcToSegment,
    distPointToArc,
    buildEdgeDescriptor,
    computeFilletedPath,
    solveVirtualFromOnCurve,
    distPointToPath,
    polygonSignedArea,
    samplePath,
    checkPathInsideDesignSpace,
    hasCenterlineSelfIntersection,
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exportsObj;
  } else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.Geometry = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
