/**
 * Exact 2D Geometry Engine for LFAM Bridge Design:
 * - Non-convex design space polygon construction & exact signed-distance containment
 * - Exact circular-arc filleting of closed loops (preserving G1 tangency)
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
  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }

  function normAngle(a) {
    let r = a % (2 * Math.PI);
    if (r < 0) r += 2 * Math.PI;
    return r;
  }

  /**
   * Check whether angle `theta` lies on the arc starting at `startAngle` with signed `sweep`.
   */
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
  /**
   * Build the design space polygon vertices in CCW order (math coords: +X right, +Y up).
   * Origin (0,0) is at center of the support line.
   */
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

    // CCW order: start top-left -> left vertical down -> left shelf -> left slope -> bottom -> right slope -> right shelf -> right vertical up -> top
    const pts = [
      { x: -hw,              y: yTop },
      { x: -hw,              y: 0 },
      { x: -hw + shelf,      y: 0 },
      { x: -hw + shelf + run, y: yBot },
      { x:  hw - shelf - run, y: yBot },
      { x:  hw - shelf,      y: 0 },
      { x:  hw,              y: 0 },
      { x:  hw,              y: yTop },
    ];
    // Remove consecutive duplicate vertices if shelf=0 or run=0
    const clean = [];
    for (const p of pts) {
      if (clean.length === 0 || dist(clean[clean.length - 1], p) > 1e-6) {
        clean.push(p);
      }
    }
    if (clean.length > 1 && dist(clean[0], clean[clean.length - 1]) < 1e-6) {
      clean.pop();
    }
    return clean;
  }

  /**
   * Build design space edge descriptors with outward & inward unit normals (assuming CCW polygon).
   */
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
      // For CCW polygon, interior is on the LEFT of a->b:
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
      return {
        x: a.x + t * r.x,
        y: a.y + t * r.y,
        t: clamp(t, 0, 1),
        u: clamp(u, 0, 1),
      };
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

  /**
   * Standard ray-casting point-in-polygon (works for convex AND non-convex polygons!).
   */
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

  /**
   * Exact signed distance from point P to polygon boundary:
   * Positive inside, negative outside.
   */
  function signedDistanceToPolygon(p, poly) {
    let minD = Infinity;
    const n = poly.length;
    for (let i = 0; i < n; i++) {
      const d = distPointToSegment(p, poly[i], poly[(i + 1) % n]);
      if (d < minD) minD = d;
    }
    return pointInPolygon(p, poly) ? minD : -minD;
  }

  /**
   * Exact analytical minimum distance from a circular arc (center, radius, startAngle, sweep)
   * to a line segment AB.
   */
  function distArcToSegment(arc, a, b) {
    const { center, radius, startAngle, sweep } = arc;
    // 1. Check arc endpoints to segment
    const pStart = { x: center.x + radius * Math.cos(startAngle), y: center.y + radius * Math.sin(startAngle) };
    const endAngle = startAngle + sweep;
    const pEnd = { x: center.x + radius * Math.cos(endAngle), y: center.y + radius * Math.sin(endAngle) };
    let minD = Math.min(distPointToSegment(pStart, a, b), distPointToSegment(pEnd, a, b));

    // 2. Check closest point on segment to arc center
    const cp = closestPointOnSegment(center, a, b);
    const angleToCp = Math.atan2(cp.y - center.y, cp.x - center.x);
    if (isAngleInArc(angleToCp, startAngle, sweep, 1e-5)) {
      minD = Math.min(minD, Math.abs(cp.dist - radius));
    }

    // 3. Check if segment intersects the circle at any point inside the arc sweep
    const ab = sub(b, a);
    const f = sub(a, center);
    const A = dot(ab, ab);
    if (A > 1e-12) {
      const B = 2 * dot(f, ab);
      const C = dot(f, f) - radius * radius;
      const disc = B * B - 4 * A * C;
      if (disc >= 0) {
        const sq = Math.sqrt(disc);
        const t1 = (-B - sq) / (2 * A);
        const t2 = (-B + sq) / (2 * A);
        for (const t of [t1, t2]) {
          if (t >= 0 && t <= 1) {
            const ix = a.x + t * ab.x;
            const iy = a.y + t * ab.y;
            const ang = Math.atan2(iy - center.y, ix - center.x);
            if (isAngleInArc(ang, startAngle, sweep, 1e-5)) {
              return 0;
            }
          }
        }
      }
    }

    // 4. Check segment endpoints facing the arc
    for (const pt of [a, b]) {
      const ang = Math.atan2(pt.y - center.y, pt.x - center.x);
      if (isAngleInArc(ang, startAngle, sweep, 1e-5)) {
        minD = Math.min(minD, Math.abs(dist(pt, center) - radius));
      }
    }

    return minD;
  }

  /**
   * Exact analytical minimum distance from a point P to a circular arc.
   */
  function distPointToArc(p, arc) {
    const dx = p.x - arc.center.x;
    const dy = p.y - arc.center.y;
    const ang = Math.atan2(dy, dx);
    if (isAngleInArc(ang, arc.startAngle, arc.sweep, 1e-5)) {
      return Math.abs(Math.hypot(dx, dy) - arc.radius);
    }
    const p1 = {
      x: arc.center.x + arc.radius * Math.cos(arc.startAngle),
      y: arc.center.y + arc.radius * Math.sin(arc.startAngle),
    };
    const ea = arc.startAngle + arc.sweep;
    const p2 = {
      x: arc.center.x + arc.radius * Math.cos(ea),
      y: arc.center.y + arc.radius * Math.sin(ea),
    };
    return Math.min(dist(p, p1), dist(p, p2));
  }

  // --- Exact Closed-Loop Fillet Computation ---
  /**
   * Compute the G1-continuous filleted closed loop for control polygon `nodes`.
   * Each node may optionally have `.radius` (custom override >= rMin).
   *
   * Returns:
   * - valid: boolean (true iff every edge fits its requested radii without overlap & no degenerate fold)
   * - corners: array of per-vertex fillet records
   * - primitives: ordered list of { type:'line', a, b, length, edgeIndex } and
   *               { type:'arc', center, radius, startAngle, sweep, startPt, endPt, length, nodeIndex, turnSign }
   * - totalLength: exact centerline perimeter (mm)
   * - minActualRadius: smallest corner radius present
   * - limitingEdges: array of edge indices where t_i + t_{i+1} >= L_i - margin
   * - violations: array of { type, index, detail }
   */
  function computeFilletedPath(nodes, rMin, opts) {
    const options = opts || {};
    const n = nodes ? nodes.length : 0;
    if (n < 3) {
      return {
        valid: false,
        corners: [],
        primitives: [],
        totalLength: 0,
        minActualRadius: 0,
        limitingEdges: [],
        violations: [{ type: 'too_few_nodes', detail: 'Need at least 3 vertices for a closed loop' }],
      };
    }

    const corners = new Array(n);
    const edgeLengths = new Array(n);
    const violations = [];

    for (let i = 0; i < n; i++) {
      edgeLengths[i] = dist(nodes[i], nodes[(i + 1) % n]);
      if (edgeLengths[i] < 1e-4) {
        violations.push({ type: 'zero_edge', index: i, detail: `Edge ${i} has zero length` });
      }
    }

    // 1. Compute geometry & requested tangent setback t_i at each vertex
    for (let i = 0; i < n; i++) {
      const prev = nodes[(i - 1 + n) % n];
      const curr = nodes[i];
      const next = nodes[(i + 1) % n];

      const vIn = sub(prev, curr);   // points from curr toward prev
      const vOut = sub(next, curr);  // points from curr toward next
      const lIn = len(vIn);
      const lOut = len(vOut);

      const requestedR = Math.max(rMin, (typeof curr.radius === 'number' && curr.radius > 0) ? curr.radius : rMin);

      if (lIn < 1e-4 || lOut < 1e-4) {
        corners[i] = {
          index: i, vertex: curr, degenerate: true, requestedR, actualR: 0,
          t: 0, theta: 0, isStraight: false,
        };
        continue;
      }

      const uIn = { x: vIn.x / lIn, y: vIn.y / lIn };
      const uOut = { x: vOut.x / lOut, y: vOut.y / lOut };
      const d = clamp(dot(uIn, uOut), -1, 1);
      const theta = Math.acos(d); // interior angle in [0, pi]
      // cross(uIn, uOut) > 0 means turning CW along path prev->curr->next (since uIn points backward!)
      // Let's check using forward vectors: fIn = -uIn, fOut = uOut.
      // cross(fIn, fOut) = cross(-uIn, uOut) = -cross(uIn, uOut).
      // Positive turnSign = CCW left turn; negative turnSign = CW right turn.
      const fIn = { x: -uIn.x, y: -uIn.y };
      const cr = cross(fIn, uOut);

      if (theta > Math.PI - 1e-3) {
        // Collinear straight vertex — no fillet needed
        corners[i] = {
          index: i, vertex: curr, degenerate: false, isStraight: true,
          requestedR, actualR: Infinity, t: 0, theta,
          uIn, uOut, turnSign: 0,
          tIn: { x: curr.x, y: curr.y },
          tOut: { x: curr.x, y: curr.y },
        };
        continue;
      }

      if (theta < 0.035) { // < ~2 degrees sharp fold
        violations.push({ type: 'sharp_fold', index: i, detail: `Node ${i} folds back (${(theta * 180 / Math.PI).toFixed(1)}°)` });
        corners[i] = {
          index: i, vertex: curr, degenerate: true, isStraight: false,
          requestedR, actualR: 0, t: Infinity, theta, uIn, uOut, turnSign: cr >= 0 ? 1 : -1,
        };
        continue;
      }

      const halfTheta = theta / 2;
      const tanHalf = Math.tan(halfTheta);
      const sinHalf = Math.sin(halfTheta);
      const tReq = requestedR / tanHalf;
      const bisector = normalize(add(uIn, uOut));
      const turnSign = cr >= 0 ? 1 : -1;

      corners[i] = {
        index: i,
        vertex: curr,
        degenerate: false,
        isStraight: false,
        requestedR,
        actualR: requestedR,
        tReq,
        t: tReq,
        theta,
        halfTheta,
        tanHalf,
        sinHalf,
        uIn,
        uOut,
        bisector,
        turnSign,
      };
    }

    // 2. Check edge feasibility: t_i + t_{i+1} <= L_i
    const limitingEdges = [];
    let valid = violations.length === 0;
    const edgeRatios = new Array(n).fill(1.0);

    for (let i = 0; i < n; i++) {
      const cA = corners[i];
      const cB = corners[(i + 1) % n];
      const L = edgeLengths[i];
      const sumT = (cA.tReq || 0) + (cB.tReq || 0);
      if (sumT > L + 1e-5) {
        valid = false;
        limitingEdges.push(i);
        violations.push({
          type: 'min_radius_overflow',
          index: i,
          edgeIndex: i,
          required: sumT,
          available: L,
          detail: `Edge ${i} too short for r_min (need ${sumT.toFixed(1)} mm, have ${L.toFixed(1)} mm)`,
        });
        edgeRatios[i] = L / Math.max(sumT, 1e-6);
      } else if (sumT > L - 0.15 && sumT > 1e-4) {
        limitingEdges.push(i);
      }
    }

    // If invalid AND caller wants preview clamping (so we can still render gracefully if user manually raises rMin)
    const clampForRender = options.clampForRender !== false;
    if (!valid && clampForRender) {
      for (let i = 0; i < n; i++) {
        const c = corners[i];
        if (c.degenerate || c.isStraight) continue;
        const rPrev = edgeRatios[(i - 1 + n) % n];
        const rNext = edgeRatios[i];
        const factor = Math.min(1.0, rPrev, rNext);
        c.actualR = c.requestedR * factor;
        c.t = c.tReq * factor;
      }
    }

    // 3. Finalize arc centers, tangent points, angles, and primitive list
    let minActualRadius = Infinity;
    for (let i = 0; i < n; i++) {
      const c = corners[i];
      if (c.degenerate || c.isStraight || c.actualR < 1e-5) {
        c.tIn = { x: c.vertex.x, y: c.vertex.y };
        c.tOut = { x: c.vertex.x, y: c.vertex.y };
        c.center = null;
        continue;
      }
      const dCenter = c.actualR / c.sinHalf;
      c.center = add(c.vertex, scale(c.bisector, dCenter));
      c.tIn = add(c.vertex, scale(c.uIn, c.t));
      c.tOut = add(c.vertex, scale(c.uOut, c.t));
      c.startAngle = Math.atan2(c.tIn.y - c.center.y, c.tIn.x - c.center.x);
      c.endAngle = Math.atan2(c.tOut.y - c.center.y, c.tOut.x - c.center.x);

      // Compute exact signed sweep matching turnSign (+1 = CCW, -1 = CW)
      // Angle swept by a fillet between edges meeting at interior angle theta is (pi - theta)
      const sweepMag = Math.PI - c.theta;
      c.sweep = c.turnSign * sweepMag;
      c.arcLength = c.actualR * sweepMag;
      if (c.actualR < minActualRadius) minActualRadius = c.actualR;
    }

    if (minActualRadius === Infinity) minActualRadius = rMin;

    // 4. Assemble ordered primitives around the closed loop
    const primitives = [];
    let totalLength = 0;
    for (let i = 0; i < n; i++) {
      const c = corners[i];
      const cNext = corners[(i + 1) % n];

      // Corner i arc
      if (!c.degenerate && !c.isStraight && c.center && c.actualR > 1e-5) {
        primitives.push({
          type: 'arc',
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

      // Straight segment from c.tOut to cNext.tIn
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

  /**
   * Exact analytical minimum distance from point P to a filleted centerline path.
   */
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

  /**
   * Compute signed area of a closed polygon (positive = CCW, negative = CW).
   */
  function polygonSignedArea(pts) {
    let area = 0;
    const n = pts.length;
    for (let i = 0; i < n; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      area += a.x * b.y - b.x * a.y;
    }
    return area * 0.5;
  }

  /**
   * Sample a filleted centerline path into dense ordered points with arc-length parameter `s`,
   * tangent `tx, ty`, normal `nx, ny`, and primitive index.
   */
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
        const tx = dx / prim.length;
        const ty = dy / prim.length;
        const nx = -ty, ny = tx;
        for (let k = 0; k < count; k++) {
          const t = k / count;
          samples.push({
            x: prim.a.x + t * dx,
            y: prim.a.y + t * dy,
            tx, ty, nx, ny,
            s: s + t * prim.length,
            primIndex: pi,
            primType: 'line',
            edgeIndex: prim.edgeIndex,
          });
        }
      } else {
        for (let k = 0; k < count; k++) {
          const t = k / count;
          const ang = prim.startAngle + t * prim.sweep;
          const ca = Math.cos(ang), sa = Math.sin(ang);
          // Tangent along sweep direction
          const sign = prim.sweep >= 0 ? 1 : -1;
          const tx = -sa * sign;
          const ty = ca * sign;
          const nx = -ty, ny = tx;
          samples.push({
            x: prim.center.x + prim.radius * ca,
            y: prim.center.y + prim.radius * sa,
            tx, ty, nx, ny,
            s: s + t * prim.length,
            primIndex: pi,
            primType: 'arc',
            nodeIndex: prim.nodeIndex,
          });
        }
      }
      s += prim.length;
    }
    return samples;
  }

  /**
   * EXACT analytical check whether the swept bead (filleted centerline inflated by lw/2)
   * lies completely inside the (possibly non-convex!) design space polygon.
   *
   * Theorem: Disk(P, r) subset Omega  <=>  P in Omega AND dist(P, dOmega) >= r.
   * For every straight segment AB and circular arc of the centerline:
   * - Endpoints must be inside Omega
   * - Primitive must not cross any boundary edge of Omega
   * - Minimum distance from primitive to EVERY boundary edge of Omega must be >= lw/2 - tol
   */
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
            const ea = designSpacePoly[ei];
            const eb = designSpacePoly[(ei + 1) % nDS];
            const d = segmentToSegmentDist(prim.a, prim.b, ea, eb);
            if (d < primMinDist) primMinDist = d;
          }
        }
      } else {
        const midAng = prim.startAngle + prim.sweep * 0.5;
        const mid = {
          x: prim.center.x + prim.radius * Math.cos(midAng),
          y: prim.center.y + prim.radius * Math.sin(midAng),
        };
        if (!pointInPolygon(prim.startPt, designSpacePoly) ||
            !pointInPolygon(prim.endPt, designSpacePoly) ||
            !pointInPolygon(mid, designSpacePoly)) {
          primOutside = true;
          primMinDist = -Math.abs(signedDistanceToPolygon(mid, designSpacePoly));
        } else {
          for (let ei = 0; ei < nDS; ei++) {
            const ea = designSpacePoly[ei];
            const eb = designSpacePoly[(ei + 1) % nDS];
            const d = distArcToSegment(prim, ea, eb);
            if (d < primMinDist) primMinDist = d;
          }
        }
      }

      const clearance = primMinDist - halfW;
      if (clearance < minClearance) {
        minClearance = clearance;
      }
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

  /**
   * Check whether the centerline polygon itself has any self-crossing edges
   * (non-adjacent primitives intersecting).
   */
  function hasCenterlineSelfIntersection(path) {
    const prims = path.primitives;
    const m = prims.length;
    if (m < 4) return false;
    // Sample to polylines for robust line-arc and arc-arc crossing detection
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
        // Skip segments of the same or immediately adjacent primitives
        const pDiff = Math.min(Math.abs(segs[i].pi - segs[j].pi), m - Math.abs(segs[i].pi - segs[j].pi));
        if (pDiff <= 1) continue;
        if (segmentsIntersectProper(segs[i].a, segs[i].b, segs[j].a, segs[j].b, 1e-6)) {
          return true;
        }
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
