/**
 * Exact 2D Circle-Tangent Belt Geometry Engine for LFAM Bridge Design:
 * - Each corner node is a circular arc (cx, cy, r >= r_min, turn: +1 CCW / -1 CW, locked?)
 * - Straight segments are exact external/internal bitangents between consecutive circles
 * - Naturally supports corner bends > 180 deg (U-turns, keyholes, teardrops up to ~325 deg!)
 * - Every corner's circle stays 100% fixed where snapped/locked when other nodes move!
 * - Non-convex design space polygon construction & exact analytical containment check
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

  // --- Point, Segment & Arc Distance Primitives ---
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

  // =========================================================================
  // CIRCLE-TANGENT BELT ENGINE (SUPPORTS > 180° BENDS + PERMANENTLY STICKY CORNERS!)
  // =========================================================================

  /**
   * Convert a sharp vertex polygon [{x, y, radius?}, ...] into exact Circle-Tangent nodes
   * [{ cx, cy, turn, radius?, locked? }, ...] producing the identical filleted loop!
   */
  function polygonToCircleNodes(polyPts, rMin) {
    const n = polyPts ? polyPts.length : 0;
    if (n < 3) return [];

    // Already circle nodes? Return clean copy
    if (typeof polyPts[0].cx === 'number' && typeof polyPts[0].cy === 'number') {
      return polyPts.map(nd => {
        const lm = nd.lockMode || (nd.locked ? 'center' : 'none');
        return {
          cx: nd.cx,
          cy: nd.cy,
          turn: nd.turn === 1 ? 1 : -1,
          ...(typeof nd.radius === 'number' && nd.radius > 0 ? { radius: nd.radius } : {}),
          ...(lm !== 'none' ? { lockMode: lm } : {}),
          ...(nd.lockedAnchor ? { lockedAnchor: { x: nd.lockedAnchor.x, y: nd.lockedAnchor.y } } : {}),
        };
      });
    }

    const out = [];
    for (let i = 0; i < n; i++) {
      const prev = polyPts[(i - 1 + n) % n];
      const curr = polyPts[i];
      const next = polyPts[(i + 1) % n];
      const vIn = sub(prev, curr);
      const vOut = sub(next, curr);
      const lIn = len(vIn), lOut = len(vOut);
      const reqR = Math.max(rMin, (typeof curr.radius === 'number' && curr.radius > 0) ? curr.radius : rMin);

      if (lIn < 1e-4 || lOut < 1e-4) {
        out.push({ cx: curr.x, cy: curr.y, turn: -1 });
        continue;
      }

      const uIn = { x: vIn.x / lIn, y: vIn.y / lIn };
      const uOut = { x: vOut.x / lOut, y: vOut.y / lOut };
      const d = clamp(dot(uIn, uOut), -1, 1);
      const theta = Math.acos(d);
      const fIn = { x: -uIn.x, y: -uIn.y };
      const cr = cross(fIn, uOut);
      const turn = cr >= 0 ? 1 : -1;

      if (theta > Math.PI - 0.01) {
        // Collinear straight vertex -> place circle tangent on interior side
        const nIn = turn > 0 ? { x: -uOut.y, y: uOut.x } : { x: uOut.y, y: -uOut.x };
        out.push({
          cx: curr.x + nIn.x * reqR,
          cy: curr.y + nIn.y * reqR,
          turn,
          ...(curr.radius ? { radius: curr.radius } : {}),
          ...(curr.locked ? { locked: true } : {}),
        });
        continue;
      }

      const halfTheta = Math.max(0.08, theta / 2);
      const sinHalf = Math.sin(halfTheta);
      const tanHalf = Math.tan(halfTheta);
      // Cap setback so adjacent corners never invert when converting rough/loose sketches
      const maxT = Math.min(lIn, lOut) * 0.48;
      const tEff = Math.min(reqR / tanHalf, maxT);
      const rEff = tEff * tanHalf;
      const bis = normalize(add(uIn, uOut));
      const dC = rEff / sinHalf;

      out.push({
        cx: curr.x + bis.x * dC,
        cy: curr.y + bis.y * dC,
        turn,
        ...(curr.radius ? { radius: curr.radius } : {}),
        ...(curr.locked ? { locked: true } : {}),
      });
    }
    return out;
  }

  /**
   * Ensure any node array is in circle-node format `{ cx, cy, turn, radius?, locked? }`.
   */
  function normalizeToCircleNodes(nodes, rMin) {
    if (!nodes || nodes.length === 0) return [];
    if (typeof nodes[0].cx === 'number' && typeof nodes[0].cy === 'number') {
      return nodes;
    }
    return polygonToCircleNodes(nodes, rMin);
  }

  /**
   * Exact analytical bitangent between Circle 1 (c1, r1, s1) and Circle 2 (c2, r2, s2).
   * Unified formula for ALL 4 cases (CCW-CCW, CW-CW external; CCW-CW, CW-CCW internal!):
   *   deltaR = r2 * s2 - r1 * s1
   *   alpha  = atan2(c2 - c1) - asin(deltaR / D)
   *   u      = (cos alpha, sin alpha)
   *   n_k    = (s_k * u.y, -s_k * u.x)
   */
  function computeCircleBitangent(c1, r1, s1, c2, r2, s2) {
    const dx = c2.x - c1.x;
    const dy = c2.y - c1.y;
    const D = Math.hypot(dx, dy);
    const deltaR = r2 * s2 - r1 * s1;
    const minD = Math.abs(deltaR);

    if (D < 1e-6 || D < minD - 1e-5) {
      return { valid: false, D, minD, deltaR };
    }

    const ratio = clamp(deltaR / D, -1, 1);
    const baseAngle = Math.atan2(dy, dx);
    const alpha = baseAngle - Math.asin(ratio);
    const ux = Math.cos(alpha), uy = Math.sin(alpha);

    const n1x = s1 * uy, n1y = -s1 * ux;
    const n2x = s2 * uy, n2y = -s2 * ux;

    const t1 = { x: c1.x + r1 * n1x, y: c1.y + r1 * n1y };
    const t2 = { x: c2.x + r2 * n2x, y: c2.y + r2 * n2y };
    const length = Math.hypot(t2.x - t1.x, t2.y - t1.y);

    return { valid: true, D, minD, deltaR, t1, t2, u: { x: ux, y: uy }, length };
  }

  /**
   * Compute the G1-continuous closed centerline path from Circle-Tangent nodes!
   * Also accepts legacy `{x, y}` polygon arrays transparently via `normalizeToCircleNodes`.
   *
   * Supports arbitrary bend angles > 180° (U-turns, keyholes, teardrops up to ~325°)!
   */
  function computeFilletedPath(rawNodes, rMin, opts) {
    const options = opts || {};
    const n = rawNodes ? rawNodes.length : 0;
    if (n < 3) {
      return {
        valid: false, corners: [], primitives: [], edgeLengths: [],
        totalLength: 0, minActualRadius: 0, limitingEdges: [],
        violations: [{ type: 'too_few_nodes', detail: 'Need at least 3 corners for a closed loop' }],
      };
    }

    const nodes = normalizeToCircleNodes(rawNodes, rMin);
    const reqRadii = nodes.map(nd => Math.max(rMin, (typeof nd.radius === 'number' && nd.radius > 0) ? nd.radius : rMin));
    const effRadii = reqRadii.slice();
    const turns = nodes.map(nd => (nd.turn === 1 ? 1 : -1));
    const centers = nodes.map(nd => ({ x: nd.cx, y: nd.cy }));

    const violations = [];
    const limitingEdges = [];

    // 1. Check bitangent feasibility on every edge (i -> i+1)
    let valid = true;
    const bitangents = new Array(n);
    const edgeLengths = new Array(n);

    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      const bt = computeCircleBitangent(centers[i], reqRadii[i], turns[i], centers[j], reqRadii[j], turns[j]);
      bitangents[i] = bt;
      if (!bt.valid) {
        valid = false;
        limitingEdges.push(i);
        violations.push({
          type: 'min_radius_overflow',
          index: i,
          edgeIndex: i,
          required: bt.minD,
          available: bt.D,
          detail: `Corners ${i}–${j} too close for r_min (need ${bt.minD.toFixed(1)} mm, have ${bt.D.toFixed(1)} mm)`,
        });
      } else if (bt.D < bt.minD + 0.35 && bt.minD > 1e-3) {
        limitingEdges.push(i);
      }
    }

    // If invalid AND clampForRender is enabled, gracefully shrink conflicting radii for visual preview & FEM
    const clampForRender = options.clampForRender !== false;
    if (!valid && clampForRender) {
      for (let pass = 0; pass < 6; pass++) {
        for (let i = 0; i < n; i++) {
          const j = (i + 1) % n;
          const D = dist(centers[i], centers[j]);
          if (turns[i] !== turns[j]) {
            const sumR = effRadii[i] + effRadii[j];
            if (sumR > D && D > 0.2) {
              const s = (D * 0.995) / sumR;
              effRadii[i] *= s;
              effRadii[j] *= s;
            }
          } else {
            const diffR = Math.abs(effRadii[i] - effRadii[j]);
            if (diffR > D && D > 0.2) {
              if (effRadii[i] > effRadii[j]) effRadii[i] = effRadii[j] + D * 0.995;
              else effRadii[j] = effRadii[i] + D * 0.995;
            }
          }
        }
      }
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        bitangents[i] = computeCircleBitangent(centers[i], effRadii[i], turns[i], centers[j], effRadii[j], turns[j]);
      }
    }

    // 2. Build corner arcs (with full 0°..335° sweep support!) & primitives
    const corners = new Array(n);
    const primitives = [];
    let totalLength = 0;
    let minActualRadius = Infinity;
    const maxWrapDeg = (typeof options.maxWrapDeg === 'number' && options.maxWrapDeg >= 60 && options.maxWrapDeg <= 355)
      ? options.maxWrapDeg
      : 220;
    const maxWrapRad = (maxWrapDeg * Math.PI) / 180; // User-configurable max corner bend/wrap limit (default 220°)

    for (let i = 0; i < n; i++) {
      const prevBt = bitangents[(i - 1 + n) % n];
      const nextBt = bitangents[i];
      const c = centers[i];
      const R = effRadii[i];
      const s = turns[i];

      if (!prevBt || !prevBt.valid || !nextBt || !nextBt.valid) {
        const lm = nodes[i].lockMode || (nodes[i].locked ? 'center' : 'none');
        corners[i] = {
          index: i, center: c, vertex: c, virtualPt: c, actualR: R, requestedR: reqRadii[i],
          turnSign: s, lockMode: lm, locked: lm !== 'none', degenerate: true, isStraight: false,
          tIn: c, tOut: c, curvePt: c, startAngle: 0, sweep: 0, sweepDeg: 0, arcLength: 0,
        };
        continue;
      }

      const tIn = prevBt.t2;
      const tOut = nextBt.t1;
      const startAngle = Math.atan2(tIn.y - c.y, tIn.x - c.x);
      const endAngle = Math.atan2(tOut.y - c.y, tOut.x - c.x);
      let sweep = s > 0 ? normAngle(endAngle - startAngle) : -normAngle(startAngle - endAngle);

      // Guard tiny floating-point wrap right around 0° (e.g. 359.999° -> 0°)
      if (Math.abs(sweep) > 2 * Math.PI - 1e-4) sweep = 0;

      const absSweep = Math.abs(sweep);
      const isStraight = absSweep < 1e-3;

      if (absSweep > maxWrapRad) {
        valid = false;
        violations.push({
          type: 'excessive_wrap',
          index: i,
          detail: `Corner ${i} wraps ${(absSweep * 180 / Math.PI).toFixed(0)}° (limit ${maxWrapDeg}°)`,
        });
      }

      const midAng = startAngle + sweep * 0.5;
      const curvePt = {
        x: c.x + R * Math.cos(midAng),
        y: c.y + R * Math.sin(midAng),
      };

      // Virtual sharp corner V_i (intersection of incoming & outgoing straight bitangent lines)
      // For bends >= 165° (parallel/pinched legs) or < 2° (flat), gracefully fall back to curvePt
      let virtualPt = curvePt;
      if (absSweep >= 0.035 && absSweep <= (165 * Math.PI) / 180) {
        const dIn = prevBt.u;
        const dOut = nextBt.u;
        const det = cross(dIn, dOut);
        if (Math.abs(det) > 1e-4) {
          const tParam = cross(sub(tOut, tIn), dOut) / det;
          const candV = add(tIn, scale(dIn, tParam));
          if (dist(candV, curvePt) < R * 6.0) virtualPt = candV;
        }
      }

      const arcLength = R * absSweep;
      if (!isStraight && R < minActualRadius) minActualRadius = R;
      const lm = nodes[i].lockMode || (nodes[i].locked ? 'center' : 'none');

      corners[i] = {
        index: i,
        center: c,
        vertex: virtualPt,
        virtualPt,
        actualR: R,
        requestedR: reqRadii[i],
        turnSign: s,
        lockMode: lm,
        locked: lm !== 'none',
        degenerate: false,
        isStraight,
        tIn,
        tOut,
        curvePt,
        startAngle,
        endAngle,
        sweep,
        sweepDeg: absSweep * 180 / Math.PI,
        arcLength,
      };
    }

    if (minActualRadius === Infinity) minActualRadius = rMin;

    // 3. Assemble ordered primitives: arc[0], line[0], arc[1], line[1], ...
    for (let i = 0; i < n; i++) {
      const cor = corners[i];
      const bt = bitangents[i];
      edgeLengths[i] = (bt && bt.valid) ? bt.length : 0;

      if (!cor.degenerate && !cor.isStraight && cor.arcLength > 1e-4) {
        primitives.push({
          type: 'arc',
          isCornerArc: true,
          nodeIndex: i,
          center: cor.center,
          radius: cor.actualR,
          startAngle: cor.startAngle,
          sweep: cor.sweep,
          startPt: cor.tIn,
          endPt: cor.tOut,
          length: cor.arcLength,
          turnSign: cor.turnSign,
        });
        totalLength += cor.arcLength;
      }

      if (bt && bt.valid && bt.length > 1e-4) {
        primitives.push({
          type: 'line',
          edgeIndex: i,
          a: bt.t1,
          b: bt.t2,
          length: bt.length,
        });
        totalLength += bt.length;
      }
    }

    return {
      valid,
      corners,
      primitives,
      edgeLengths,
      totalLength,
      minActualRadius,
      limitingEdges,
      violations,
    };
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
        // Check multiple points along >180° arcs too so a large arc can never straddle outside!
        const checkFracs = Math.abs(prim.sweep) > Math.PI ? [0, 0.25, 0.5, 0.75, 1] : [0, 0.5, 1];
        for (const f of checkFracs) {
          const ang = prim.startAngle + prim.sweep * f;
          const pt = { x: prim.center.x + prim.radius * Math.cos(ang), y: prim.center.y + prim.radius * Math.sin(ang) };
          if (!pointInPolygon(pt, designSpacePoly)) {
            primOutside = true;
            primMinDist = Math.min(primMinDist, -Math.abs(signedDistanceToPolygon(pt, designSpacePoly)));
          }
        }
        if (!primOutside) {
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
    sub, add, scale, dot, cross, len, dist, distSq, normalize, clamp, normAngle, isAngleInArc,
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
    polygonToCircleNodes,
    normalizeToCircleNodes,
    computeCircleBitangent,
    computeFilletedPath,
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
