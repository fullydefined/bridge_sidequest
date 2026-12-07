/**
 * Constraint Engine for LFAM Bridge CAD:
 * - X-Symmetry topology mapping & enforcement
 * - Exact Rounded-Corner Outer-Bead-to-Box Snapping (single wall & 2-wall corner)
 * - Exact Stepover Snapping (Arc-to-Segment, Arc-to-Arc, Segment-to-Segment at SO = factor * Lw)
 * - Hard Dead-Stop Drag Solver (Min Radius + Design Space + Boundary Sliding)
 * - 3+ Adjacent Lines Hotspot & Excessive Overlap Analyzer
 */
(function (root) {
  'use strict';

  const G = (typeof module !== 'undefined' && module.exports)
    ? require('./geometry.js')
    : root.BridgeCAD.Geometry;

  function cloneNodes(nodes) {
    return nodes.map(n => {
      const c = { x: n.x, y: n.y };
      if (typeof n.radius === 'number' && n.radius > 0) c.radius = n.radius;
      return c;
    });
  }

  // =========================================================================
  // 1. X-SYMMETRY TOPOLOGY
  // =========================================================================

  /**
   * Build mirror index map for an X-symmetric closed loop.
   * Centerline nodes (|x| <= tol) map to themselves.
   * Returns { isSymmetric, mirrorMap, centerlineIndices }.
   */
  function analyzeSymmetry(nodes, tol) {
    const eps = tol || 1.5;
    const n = nodes.length;
    const mirrorMap = new Array(n).fill(-1);
    const centerlineIndices = [];
    const used = new Array(n).fill(false);

    // 1. Detect centerline nodes first
    for (let i = 0; i < n; i++) {
      if (Math.abs(nodes[i].x) <= eps) {
        mirrorMap[i] = i;
        used[i] = true;
        centerlineIndices.push(i);
      }
    }

    // 2. Pair remaining nodes with their closest mirror (-x, y)
    let isSymmetric = true;
    for (let i = 0; i < n; i++) {
      if (used[i]) continue;
      let bestJ = -1;
      let bestD = Infinity;
      const target = { x: -nodes[i].x, y: nodes[i].y };
      for (let j = i + 1; j < n; j++) {
        if (used[j]) continue;
        const d = G.dist(nodes[j], target);
        if (d < bestD) {
          bestD = d;
          bestJ = j;
        }
      }
      if (bestJ !== -1 && bestD <= Math.max(eps * 2, 2.5)) {
        mirrorMap[i] = bestJ;
        mirrorMap[bestJ] = i;
        used[i] = true;
        used[bestJ] = true;
      } else {
        isSymmetric = false;
      }
    }

    return { isSymmetric, mirrorMap, centerlineIndices };
  }

  /**
   * Symmetrize any closed loop across X = 0.
   * - If already structurally symmetric, snaps pairs to exact (-x, y) & centerline to x=0.
   * - Otherwise clips to the chosen half (default: 'left', i.e. x <= 0) and mirrors cleanly.
   */
  function enforceXSymmetry(nodes, keepSide) {
    const side = keepSide || 'left';
    const n = nodes.length;
    if (n < 3) return cloneNodes(nodes);

    const sym = analyzeSymmetry(nodes, 2.0);
    if (sym.isSymmetric) {
      const out = cloneNodes(nodes);
      const visited = new Array(n).fill(false);
      for (let i = 0; i < n; i++) {
        if (visited[i]) continue;
        const j = sym.mirrorMap[i];
        if (j === i) {
          out[i].x = 0;
          visited[i] = true;
        } else if (j >= 0) {
          const keepIdx = (side === 'left')
            ? (out[i].x <= out[j].x ? i : j)
            : (out[i].x >= out[j].x ? i : j);
          const otherIdx = keepIdx === i ? j : i;
          const xAbs = Math.abs(out[keepIdx].x);
          const sign = side === 'left' ? -1 : 1;
          out[keepIdx].x = sign * xAbs;
          out[otherIdx].x = -sign * xAbs;
          out[otherIdx].y = out[keepIdx].y;
          if (out[keepIdx].radius) out[otherIdx].radius = out[keepIdx].radius;
          else delete out[otherIdx].radius;
          visited[i] = true;
          visited[j] = true;
        }
      }
      return out;
    }

    // General asymmetric loop -> clip to half-plane (x <= 0 for left, x >= 0 for right)
    // Sutherland-Hodgman clip against x <= 0 (or x >= 0)
    const isInside = (p) => side === 'left' ? p.x <= 1e-6 : p.x >= -1e-6;
    const clipped = [];
    for (let i = 0; i < n; i++) {
      const a = nodes[i];
      const b = nodes[(i + 1) % n];
      const inA = isInside(a);
      const inB = isInside(b);
      if (inA && inB) {
        clipped.push({ x: a.x, y: a.y, radius: a.radius });
      } else if (inA && !inB) {
        clipped.push({ x: a.x, y: a.y, radius: a.radius });
        const t = (0 - a.x) / (b.x - a.x);
        clipped.push({ x: 0, y: a.y + t * (b.y - a.y) });
      } else if (!inA && inB) {
        const t = (0 - a.x) / (b.x - a.x);
        clipped.push({ x: 0, y: a.y + t * (b.y - a.y) });
      }
    }

    // Deduplicate near-coincident consecutive points
    const clean = [];
    for (const p of clipped) {
      if (clean.length === 0 || G.dist(clean[clean.length - 1], p) > 1e-3) {
        clean.push(p);
      }
    }
    if (clean.length > 1 && G.dist(clean[0], clean[clean.length - 1]) < 1e-3) clean.pop();

    // Find the two crossings on x = 0 and build an open chain from crossing1 -> interior -> crossing2
    const zeroIdx = [];
    for (let i = 0; i < clean.length; i++) {
      if (Math.abs(clean[i].x) < 1e-3) {
        clean[i].x = 0;
        zeroIdx.push(i);
      }
    }

    if (zeroIdx.length >= 2) {
      // Take the longest chain between two x=0 vertices that has non-zero x interior
      let bestChain = null;
      for (let a = 0; a < zeroIdx.length; a++) {
        const start = zeroIdx[a];
        const end = zeroIdx[(a + 1) % zeroIdx.length];
        const chain = [];
        let idx = start;
        let guard = 0;
        while (guard++ <= clean.length) {
          chain.push(clean[idx]);
          if (idx === end) break;
          idx = (idx + 1) % clean.length;
        }
        const hasInterior = chain.some(p => Math.abs(p.x) > 1.0);
        if (hasInterior && (!bestChain || chain.length > bestChain.length)) {
          bestChain = chain;
        }
      }

      if (bestChain && bestChain.length >= 3) {
        // Mirror interior points of bestChain (excluding the two x=0 endpoints if they stay on axis,
        // or omit endpoints if collinear across x=0? Keep them if they form a corner, or drop if straight!)
        const result = [];
        for (let i = 0; i < bestChain.length; i++) {
          result.push({ x: bestChain[i].x, y: bestChain[i].y, ...(bestChain[i].radius ? { radius: bestChain[i].radius } : {}) });
        }
        for (let i = bestChain.length - 2; i >= 1; i--) {
          const p = bestChain[i];
          result.push({ x: -p.x, y: p.y, ...(p.radius ? { radius: p.radius } : {}) });
        }
        // Clean out any redundant collinear x=0 vertices (e.g. flat horizontal top chord crossing x=0)
        return removeCollinearAxisVertices(result);
      }
    }

    return cloneNodes(nodes);
  }

  function removeCollinearAxisVertices(nodes) {
    const out = cloneNodes(nodes);
    let changed = true;
    while (changed && out.length > 3) {
      changed = false;
      for (let i = 0; i < out.length; i++) {
        if (Math.abs(out[i].x) > 1e-4) continue;
        const prev = out[(i - 1 + out.length) % out.length];
        const next = out[(i + 1) % out.length];
        if (Math.abs(prev.y - out[i].y) < 0.25 && Math.abs(next.y - out[i].y) < 0.25 && prev.x * next.x < 0) {
          out.splice(i, 1);
          changed = true;
          break;
        }
      }
    }
    return out;
  }

  /**
   * Apply a vertex position update respecting X-symmetry.
   */
  function applyVertexMove(nodes, nodeIndex, pos, symmetry, mirrorMap) {
    const next = cloneNodes(nodes);
    const m = symmetry && mirrorMap ? mirrorMap[nodeIndex] : -1;
    if (symmetry && m === nodeIndex) {
      next[nodeIndex].x = 0;
      next[nodeIndex].y = pos.y;
    } else {
      next[nodeIndex].x = pos.x;
      next[nodeIndex].y = pos.y;
      if (symmetry && m >= 0 && m !== nodeIndex) {
        next[m].x = -pos.x;
        next[m].y = pos.y;
      }
    }
    return next;
  }

  /**
   * Apply a segment translation delta respecting X-symmetry.
   */
  function applySegmentMove(nodes, edgeIndex, delta, symmetry, mirrorMap) {
    const next = cloneNodes(nodes);
    const n = next.length;
    const iA = edgeIndex;
    const iB = (edgeIndex + 1) % n;

    if (!symmetry || !mirrorMap) {
      next[iA].x += delta.x;
      next[iA].y += delta.y;
      next[iB].x += delta.x;
      next[iB].y += delta.y;
      return next;
    }

    const mA = mirrorMap[iA];
    const mB = mirrorMap[iB];

    // If this edge crosses x=0 symmetrically (mA === iB), move purely vertically!
    if (mA === iB && mB === iA) {
      next[iA].y += delta.y;
      next[iB].y += delta.y;
      return next;
    }

    const moved = new Set();
    const moveOne = (idx, dx, dy) => {
      if (moved.has(idx)) return;
      moved.add(idx);
      const mir = mirrorMap[idx];
      if (mir === idx) {
        // Centerline node can only move vertically
        next[idx].x = 0;
        next[idx].y += dy;
      } else {
        next[idx].x += dx;
        next[idx].y += dy;
        if (mir >= 0 && !moved.has(mir)) {
          moved.add(mir);
          next[mir].x -= dx;
          next[mir].y += dy;
        }
      }
    };
    moveOne(iA, delta.x, delta.y);
    moveOne(iB, delta.x, delta.y);
    return next;
  }

  // =========================================================================
  // 2. CONFIGURATION VALIDITY (DEAD-STOP PREDICATE)
  // =========================================================================

  /**
   * Evaluate whether a candidate node configuration satisfies hard dead-stop constraints.
   */
  function evaluateHardConstraints(nodes, ctx) {
    const path = G.computeFilletedPath(nodes, ctx.rMin, { clampForRender: false });
    if (ctx.deadStopRadius && !path.valid) {
      return {
        valid: false,
        reason: 'min_radius',
        detail: path.violations[0] ? path.violations[0].detail : 'Minimum turning radius limit reached',
        path,
      };
    }

    if (ctx.deadStopSelfCross !== false && G.hasCenterlineSelfIntersection(path)) {
      return {
        valid: false,
        reason: 'self_intersect',
        detail: 'Centerline cannot cross itself',
        path,
      };
    }

    if (ctx.deadStopBox && ctx.designSpacePoly) {
      const boxCheck = G.checkPathInsideDesignSpace(path, ctx.designSpacePoly, ctx.lw, 0.03);
      if (!boxCheck.inside) {
        return {
          valid: false,
          reason: 'design_space',
          detail: 'Outer bead edge reached design space boundary',
          path,
          boxCheck,
        };
      }
    }

    return { valid: true, reason: null, path };
  }

  // =========================================================================
  // 3. SMART SNAPPING ENGINE
  //    A. Rounded-Corner Outer-Bead-to-Box-Edge Snap (1-wall & 2-wall corners!)
  //    B. Stepover Snap (Arc-to-Segment, Arc-to-Arc, Segment-to-Segment at SO)
  //    C. Axis / Alignment / Grid Snap
  // =========================================================================

  /**
   * Iteratively solve for the exact vertex position `V` where corner `nodeIndex`'s
   * rounded outer bead sits dead-flush against one design space wall `edge`.
   */
  function solveCornerFlushToWall(baseNodes, nodeIndex, startPos, wallEdge, ctx, mirrorMap) {
    let pos = { x: startPos.x, y: startPos.y };
    const halfW = ctx.lw / 2;
    const isCenterline = ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === nodeIndex;

    // Outward normal m points toward the wall; inward normal n = -m
    const m = wallEdge.outward;
    const n = wallEdge.inward;

    // If centerline node (locked to x=0), we can only move along Y!
    // Check if wall isn't vertical (|n.y| > 0.1)
    if (isCenterline && Math.abs(n.y) < 0.1) return null;

    let lastContact = null;
    for (let iter = 0; iter < 8; iter++) {
      const cand = applyVertexMove(baseNodes, nodeIndex, pos, ctx.symmetry, mirrorMap);
      const path = G.computeFilletedPath(cand, ctx.rMin, { clampForRender: true });
      const corner = path.corners[nodeIndex];
      if (!corner || corner.degenerate) return null;

      let gap;
      if (!corner.isStraight && corner.center) {
        const angM = Math.atan2(m.y, m.x);
        const outerR = corner.actualR + halfW;
        if (G.isAngleInArc(angM, corner.startAngle, corner.sweep, 0.12)) {
          // Rounded arc faces this wall directly!
          gap = G.dot(G.sub(corner.center, wallEdge.a), n) - outerR;
          lastContact = {
            x: corner.center.x + outerR * m.x,
            y: corner.center.y + outerR * m.y,
          };
        } else {
          // Check tangent points (e.g., straight edge parallel to wall)
          const gIn = G.dot(G.sub(corner.tIn, wallEdge.a), n) - halfW;
          const gOut = G.dot(G.sub(corner.tOut, wallEdge.a), n) - halfW;
          if (gIn <= gOut) {
            gap = gIn;
            lastContact = { x: corner.tIn.x + halfW * m.x, y: corner.tIn.y + halfW * m.y };
          } else {
            gap = gOut;
            lastContact = { x: corner.tOut.x + halfW * m.x, y: corner.tOut.y + halfW * m.y };
          }
        }
      } else {
        gap = G.dot(G.sub(corner.vertex, wallEdge.a), n) - halfW;
        lastContact = { x: corner.vertex.x + halfW * m.x, y: corner.vertex.y + halfW * m.y };
      }

      if (Math.abs(gap) < 1e-4) break;

      if (isCenterline) {
        // Shift purely in Y so deltaY * n.y = -gap => deltaY = -gap / n.y
        pos = { x: 0, y: pos.y - (gap / n.y) * 0.9 };
      } else {
        // Shift along outward normal m by gap (so signed dist along n decreases by gap)
        pos = { x: pos.x + gap * m.x * 0.92, y: pos.y + gap * m.y * 0.92 };
      }
    }

    // Verify contact point projects onto the finite wall segment (with small margin)
    if (!lastContact) return null;
    const proj = G.dot(G.sub(lastContact, wallEdge.a), wallEdge.dir);
    if (proj < -halfW || proj > wallEdge.length + halfW) return null;

    return { pos, contact: lastContact, wallEdge };
  }

  /**
   * Iteratively solve for the exact vertex position `V` where corner `nodeIndex`'s
   * rounded outer bead is SIMULTANEOUSLY dead-flush against TWO non-parallel design space walls!
   */
  function solveCornerFlushToTwoWalls(baseNodes, nodeIndex, startPos, e1, e2, ctx, mirrorMap) {
    if (ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === nodeIndex) return null;
    const det = G.cross(e1.inward, e2.inward);
    if (Math.abs(det) < 0.15) return null; // nearly parallel walls

    let pos = { x: startPos.x, y: startPos.y };
    const halfW = ctx.lw / 2;
    let c1 = null, c2 = null;

    const evalGap = (corner, wall) => {
      const m = wall.outward, n = wall.inward;
      if (!corner.isStraight && corner.center) {
        const angM = Math.atan2(m.y, m.x);
        const outerR = corner.actualR + halfW;
        if (G.isAngleInArc(angM, corner.startAngle, corner.sweep, 0.18)) {
          return {
            gap: G.dot(G.sub(corner.center, wall.a), n) - outerR,
            contact: { x: corner.center.x + outerR * m.x, y: corner.center.y + outerR * m.y },
          };
        }
        const gIn = G.dot(G.sub(corner.tIn, wall.a), n) - halfW;
        const gOut = G.dot(G.sub(corner.tOut, wall.a), n) - halfW;
        return gIn <= gOut
          ? { gap: gIn, contact: { x: corner.tIn.x + halfW * m.x, y: corner.tIn.y + halfW * m.y } }
          : { gap: gOut, contact: { x: corner.tOut.x + halfW * m.x, y: corner.tOut.y + halfW * m.y } };
      }
      return {
        gap: G.dot(G.sub(corner.vertex, wall.a), n) - halfW,
        contact: { x: corner.vertex.x + halfW * m.x, y: corner.vertex.y + halfW * m.y },
      };
    };

    for (let iter = 0; iter < 10; iter++) {
      const cand = applyVertexMove(baseNodes, nodeIndex, pos, ctx.symmetry, mirrorMap);
      const path = G.computeFilletedPath(cand, ctx.rMin, { clampForRender: true });
      const corner = path.corners[nodeIndex];
      if (!corner || corner.degenerate) return null;

      const r1 = evalGap(corner, e1);
      const r2 = evalGap(corner, e2);
      c1 = r1.contact;
      c2 = r2.contact;
      if (Math.abs(r1.gap) < 1e-4 && Math.abs(r2.gap) < 1e-4) break;

      // Solve:
      // dx * n1.x + dy * n1.y = -r1.gap
      // dx * n2.x + dy * n2.y = -r2.gap
      const n1 = e1.inward, n2 = e2.inward;
      const dx = (-r1.gap * n2.y - (-r2.gap) * n1.y) / det;
      const dy = (n1.x * (-r2.gap) - n2.x * (-r1.gap)) / det;
      pos = { x: pos.x + dx * 0.9, y: pos.y + dy * 0.9 };
    }

    if (!c1 || !c2) return null;
    const p1 = G.dot(G.sub(c1, e1.a), e1.dir);
    const p2 = G.dot(G.sub(c2, e2.a), e2.dir);
    if (p1 < -halfW || p1 > e1.length + halfW || p2 < -halfW || p2 > e2.length + halfW) return null;
    return { pos, contacts: [c1, c2] };
  }

  /**
   * Iteratively solve for the exact vertex position `V` where corner `nodeIndex`'s
   * rounded arc centerline sits at exact stepover distance `SO` from a non-adjacent segment `seg`.
   */
  function solveCornerStepoverToSegment(baseNodes, nodeIndex, startPos, seg, targetSO, ctx, mirrorMap) {
    let pos = { x: startPos.x, y: startPos.y };
    const isCenterline = ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === nodeIndex;
    let lastGuide = null;

    for (let iter = 0; iter < 8; iter++) {
      const cand = applyVertexMove(baseNodes, nodeIndex, pos, ctx.symmetry, mirrorMap);
      const path = G.computeFilletedPath(cand, ctx.rMin, { clampForRender: true });
      const corner = path.corners[nodeIndex];
      if (!corner || corner.degenerate || corner.isStraight || !corner.center) return null;

      const cp = G.closestPointOnSegment(corner.center, seg.a, seg.b);
      if (cp.dist < 1e-5) return null;
      const u = { x: (cp.x - corner.center.x) / cp.dist, y: (cp.y - corner.center.y) / cp.dist };
      const angU = Math.atan2(u.y, u.x);
      if (!G.isAngleInArc(angU, corner.startAngle, corner.sweep, 0.2)) return null;

      const currentCenterlineGap = cp.dist - corner.actualR;
      const err = currentCenterlineGap - targetSO;
      lastGuide = {
        from: { x: corner.center.x + corner.actualR * u.x, y: corner.center.y + corner.actualR * u.y },
        to: { x: cp.x, y: cp.y },
      };
      if (Math.abs(err) < 1e-4) break;

      if (isCenterline) {
        if (Math.abs(u.y) < 0.2) return null;
        pos = { x: 0, y: pos.y + (err / u.y) * 0.88 };
      } else {
        pos = { x: pos.x + err * u.x * 0.88, y: pos.y + err * u.y * 0.88 };
      }
    }
    return lastGuide ? { pos, guide: lastGuide } : null;
  }

  /**
   * Iteratively solve for vertex position `V` where corner `nodeIndex`'s rounded arc
   * kisses non-adjacent corner `otherIndex`'s rounded arc back-to-back at exact distance `SO`.
   */
  function solveCornerStepoverToArc(baseNodes, nodeIndex, startPos, otherNodeIndex, targetSO, ctx, mirrorMap) {
    let pos = { x: startPos.x, y: startPos.y };
    const isCenterline = ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === nodeIndex;
    let lastGuide = null;

    for (let iter = 0; iter < 8; iter++) {
      const cand = applyVertexMove(baseNodes, nodeIndex, pos, ctx.symmetry, mirrorMap);
      const path = G.computeFilletedPath(cand, ctx.rMin, { clampForRender: true });
      const cA = path.corners[nodeIndex];
      const cB = path.corners[otherNodeIndex];
      if (!cA || !cB || cA.degenerate || cB.degenerate || !cA.center || !cB.center) return null;

      const dCenters = G.dist(cA.center, cB.center);
      if (dCenters < 1e-4) return null;
      const u = { x: (cB.center.x - cA.center.x) / dCenters, y: (cB.center.y - cA.center.y) / dCenters };
      const angAB = Math.atan2(u.y, u.x);
      const angBA = Math.atan2(-u.y, -u.x);
      if (!G.isAngleInArc(angAB, cA.startAngle, cA.sweep, 0.25) ||
          !G.isAngleInArc(angBA, cB.startAngle, cB.sweep, 0.25)) return null;

      const currentGap = dCenters - cA.actualR - cB.actualR;
      const err = currentGap - targetSO;
      lastGuide = {
        from: { x: cA.center.x + cA.actualR * u.x, y: cA.center.y + cA.actualR * u.y },
        to: { x: cB.center.x - cB.actualR * u.x, y: cB.center.y - cB.actualR * u.y },
      };
      if (Math.abs(err) < 1e-4) break;

      if (isCenterline) {
        if (Math.abs(u.y) < 0.2) return null;
        pos = { x: 0, y: pos.y + (err / u.y) * 0.85 };
      } else {
        // If otherNodeIndex is our own symmetry mirror, moving us moves both by err!
        const factor = (ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === otherNodeIndex) ? 0.45 : 0.85;
        pos = { x: pos.x + err * u.x * factor, y: pos.y + err * u.y * factor };
      }
    }
    return lastGuide ? { pos, guide: lastGuide } : null;
  }

  /**
   * Compute the best snapped position when dragging vertex `nodeIndex` to `rawPos`.
   * Returns { pos, snapInfo } where snapInfo describes visual guides for the canvas.
   */
  function computeVertexSnap(baseNodes, nodeIndex, rawPos, ctx, mirrorMap) {
    const snapDist = ctx.snapThresholdMm || 8.0;
    const isCenterline = ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === nodeIndex;
    let candidatePos = isCenterline ? { x: 0, y: rawPos.y } : { x: rawPos.x, y: rawPos.y };

    const bestSnaps = [];

    // Helper to record a candidate snap with priority (lower priority score wins)
    const addSnap = (priority, distErr, pos, snapInfo) => {
      if (!pos || !Number.isFinite(pos.x) || !Number.isFinite(pos.y)) return;
      if (G.dist(pos, candidatePos) > snapDist * 2.8) return; // guard runaway iteration
      bestSnaps.push({ priority, distErr, pos, snapInfo });
    };

    // --- A. ROUNDED CORNER OUTER-BEAD TO DESIGN SPACE WALLS ---
    if (ctx.snapBox && ctx.designSpaceEdges && ctx.designSpaceEdges.length > 0) {
      const probeNodes = applyVertexMove(baseNodes, nodeIndex, candidatePos, ctx.symmetry, mirrorMap);
      const probePath = G.computeFilletedPath(probeNodes, ctx.rMin, { clampForRender: true });
      const corner = probePath.corners[nodeIndex];
      const halfW = ctx.lw / 2;

      if (corner && !corner.degenerate) {
        const nearWalls = [];
        for (const edge of ctx.designSpaceEdges) {
          let gap;
          if (!corner.isStraight && corner.center) {
            const angM = Math.atan2(edge.outward.y, edge.outward.x);
            if (G.isAngleInArc(angM, corner.startAngle, corner.sweep, 0.2)) {
              gap = G.dot(G.sub(corner.center, edge.a), edge.inward) - (corner.actualR + halfW);
            } else {
              gap = Math.min(
                G.dot(G.sub(corner.tIn, edge.a), edge.inward) - halfW,
                G.dot(G.sub(corner.tOut, edge.a), edge.inward) - halfW
              );
            }
          } else {
            gap = G.dot(G.sub(corner.vertex, edge.a), edge.inward) - halfW;
          }

          if (Math.abs(gap) <= snapDist * 1.45) {
            nearWalls.push({ edge, absGap: Math.abs(gap) });
          }
        }
        nearWalls.sort((a, b) => a.absGap - b.absGap);

        // Try 2-wall corner snap first (highest precision!)
        if (nearWalls.length >= 2 && !isCenterline) {
          const twoRes = solveCornerFlushToTwoWalls(
            baseNodes, nodeIndex, candidatePos,
            nearWalls[0].edge, nearWalls[1].edge, ctx, mirrorMap
          );
          if (twoRes) {
            const moveDist = G.dist(twoRes.pos, candidatePos);
            if (moveDist <= snapDist * 2.0) {
              addSnap(1, moveDist, twoRes.pos, {
                type: 'box-corner',
                label: 'CORNER FLUSH TO BOX',
                contacts: twoRes.contacts,
              });
            }
          }
        }

        // Single-wall rounded-corner flush snap
        for (const nw of nearWalls.slice(0, 3)) {
          const oneRes = solveCornerFlushToWall(baseNodes, nodeIndex, candidatePos, nw.edge, ctx, mirrorMap);
          if (oneRes) {
            const moveDist = G.dist(oneRes.pos, candidatePos);
            if (moveDist <= snapDist * 1.6) {
              addSnap(2, moveDist, oneRes.pos, {
                type: 'box-edge',
                label: 'ROUNDED EDGE FLUSH',
                contacts: [oneRes.contact],
                wallEdge: nw.edge,
              });
            }
          }
        }
      }
    }

    // --- B. STEPOVER SNAP (SO = stepoverFactor * Lw) ---
    if (ctx.snapStepover) {
      const targetSO = ctx.stepoverFactor * ctx.lw;
      const n = baseNodes.length;
      const probeNodes = applyVertexMove(baseNodes, nodeIndex, candidatePos, ctx.symmetry, mirrorMap);
      const probePath = G.computeFilletedPath(probeNodes, ctx.rMin, { clampForRender: true });
      const corner = probePath.corners[nodeIndex];

      if (corner && !corner.degenerate && !corner.isStraight && corner.center) {
        const prevEdge = (nodeIndex - 1 + n) % n;
        const nextEdge = nodeIndex;
        const mirrorIdx = (ctx.symmetry && mirrorMap) ? mirrorMap[nodeIndex] : -1;

        // B1. Rounded Corner Arc -> Non-Adjacent Straight Segment at exact SO
        for (const prim of probePath.primitives) {
          if (prim.type !== 'line') continue;
          if (prim.edgeIndex === prevEdge || prim.edgeIndex === nextEdge) continue;
          // Skip segments incident to our mirror if they share a centerline node with us
          const cp = G.closestPointOnSegment(corner.center, prim.a, prim.b);
          const clGap = cp.dist - corner.actualR;
          if (Math.abs(clGap - targetSO) <= snapDist * 1.25) {
            const res = solveCornerStepoverToSegment(baseNodes, nodeIndex, candidatePos, prim, targetSO, ctx, mirrorMap);
            if (res) {
              const md = G.dist(res.pos, candidatePos);
              if (md <= snapDist * 1.6) {
                addSnap(3, md, res.pos, {
                  type: 'stepover-arc-seg',
                  label: `STEPOVER ${(ctx.stepoverFactor * 100).toFixed(0)}% (${targetSO.toFixed(1)} mm)`,
                  guide: res.guide,
                });
              }
            }
          }
        }

        // B2. Rounded Corner Arc -> Non-Adjacent Corner Arc back-to-back at exact SO
        for (let j = 0; j < n; j++) {
          if (j === nodeIndex) continue;
          const stepDiff = Math.min(Math.abs(j - nodeIndex), n - Math.abs(j - nodeIndex));
          if (stepDiff <= 1 && j !== mirrorIdx) continue;
          const other = probePath.corners[j];
          if (!other || other.degenerate || other.isStraight || !other.center) continue;
          const dCenters = G.dist(corner.center, other.center);
          const clGap = dCenters - corner.actualR - other.actualR;
          if (Math.abs(clGap - targetSO) <= snapDist * 1.25) {
            const res = solveCornerStepoverToArc(baseNodes, nodeIndex, candidatePos, j, targetSO, ctx, mirrorMap);
            if (res) {
              const md = G.dist(res.pos, candidatePos);
              if (md <= snapDist * 1.6) {
                addSnap(3, md, res.pos, {
                  type: 'stepover-arc-arc',
                  label: `ARC STEPOVER (${targetSO.toFixed(1)} mm)`,
                  guide: res.guide,
                });
              }
            }
          }
        }
      }
    }

    // --- C. AXIS & NEIGHBOR ALIGNMENT SNAP (X=0, Horizontal/Vertical with adjacent nodes) ---
    if (ctx.snapAlign !== false && !isCenterline) {
      const n = baseNodes.length;
      const prev = baseNodes[(nodeIndex - 1 + n) % n];
      const next = baseNodes[(nodeIndex + 1) % n];
      const alignDist = snapDist * 0.65;

      let sx = candidatePos.x, sy = candidatePos.y;
      let snappedX = false, snappedY = false;
      const alignGuides = [];

      if (Math.abs(candidatePos.x) <= alignDist) {
        sx = 0; snappedX = true;
        alignGuides.push({ a: { x: 0, y: candidatePos.y - 40 }, b: { x: 0, y: candidatePos.y + 40 } });
      } else {
        for (const nb of [prev, next]) {
          if (Math.abs(candidatePos.x - nb.x) <= alignDist) {
            sx = nb.x; snappedX = true;
            alignGuides.push({ a: nb, b: { x: sx, y: sy } });
            break;
          }
        }
      }

      for (const nb of [prev, next]) {
        if (Math.abs(candidatePos.y - nb.y) <= alignDist) {
          sy = nb.y; snappedY = true;
          alignGuides.push({ a: nb, b: { x: sx, y: sy } });
          break;
        }
      }

      if (snappedX || snappedY) {
        addSnap(5, G.dist({ x: sx, y: sy }, candidatePos), { x: sx, y: sy }, {
          type: 'align',
          label: snappedX && snappedY ? 'ORTHO ALIGN' : (snappedX ? 'VERTICAL ALIGN' : 'HORIZONTAL ALIGN'),
          guides: alignGuides,
        });
      }
    }

    // --- D. GRID SNAP (lowest priority) ---
    if (ctx.snapGrid && ctx.gridStepMm > 0) {
      const g = ctx.gridStepMm;
      const gx = isCenterline ? 0 : Math.round(candidatePos.x / g) * g;
      const gy = Math.round(candidatePos.y / g) * g;
      addSnap(8, G.dist({ x: gx, y: gy }, candidatePos), { x: gx, y: gy }, {
        type: 'grid',
        label: `GRID ${g} mm`,
      });
    }

    if (bestSnaps.length === 0) {
      return { pos: candidatePos, snapInfo: null };
    }

    // Pick best snap: prioritize geometric snaps (1..3) that are valid!
    bestSnaps.sort((a, b) => (a.priority !== b.priority) ? (a.priority - b.priority) : (a.distErr - b.distErr));

    for (const s of bestSnaps) {
      const candNodes = applyVertexMove(baseNodes, nodeIndex, s.pos, ctx.symmetry, mirrorMap);
      const check = evaluateHardConstraints(candNodes, ctx);
      if (check.valid || (!ctx.deadStopRadius && !ctx.deadStopBox)) {
        return { pos: s.pos, snapInfo: s.snapInfo };
      }
    }

    return { pos: candidatePos, snapInfo: null };
  }

  /**
   * Compute parallel stepover & box-edge snapping when dragging an entire segment `edgeIndex`.
   */
  function computeSegmentSnap(baseNodes, edgeIndex, rawDelta, ctx, mirrorMap) {
    const snapDist = ctx.snapThresholdMm || 8.0;
    const n = baseNodes.length;
    const iA = edgeIndex;
    const iB = (edgeIndex + 1) % n;
    const movedNodes = applySegmentMove(baseNodes, edgeIndex, rawDelta, ctx.symmetry, mirrorMap);
    const a = movedNodes[iA];
    const b = movedNodes[iB];
    const dir = G.normalize(G.sub(b, a));
    if (G.len(dir) < 1e-4) return { delta: rawDelta, snapInfo: null };
    const normal = { x: -dir.y, y: dir.x };
    const halfW = ctx.lw / 2;

    const candidates = [];

    // 1. Snap segment parallel & flush to a design space edge
    if (ctx.snapBox && ctx.designSpaceEdges) {
      for (const wall of ctx.designSpaceEdges) {
        if (Math.abs(G.dot(dir, wall.dir)) > 0.995) {
          const gap = G.dot(G.sub(a, wall.a), wall.inward) - halfW;
          if (Math.abs(gap) <= snapDist * 1.4) {
            const shift = G.scale(wall.outward, gap);
            candidates.push({
              priority: 1,
              err: Math.abs(gap),
              delta: G.add(rawDelta, shift),
              snapInfo: {
                type: 'box-edge',
                label: 'EDGE FLUSH TO BOX',
                contacts: [
                  G.add(G.add(a, shift), G.scale(wall.outward, halfW)),
                  G.add(G.add(b, shift), G.scale(wall.outward, halfW)),
                ],
                wallEdge: wall,
              },
            });
          }
        }
      }
    }

    // 2. Snap segment parallel at exact stepover SO to another non-adjacent segment
    if (ctx.snapStepover) {
      const targetSO = ctx.stepoverFactor * ctx.lw;
      for (let j = 0; j < n; j++) {
        if (j === edgeIndex) continue;
        const jNext = (j + 1) % n;
        if (j === iB || jNext === iA) continue; // adjacent
        const c = movedNodes[j];
        const d = movedNodes[jNext];
        const dir2 = G.normalize(G.sub(d, c));
        if (Math.abs(G.dot(dir, dir2)) > 0.98) {
          const signedPerp = G.dot(G.sub(a, c), normal);
          const absPerp = Math.abs(signedPerp);
          if (Math.abs(absPerp - targetSO) <= snapDist * 1.2) {
            const sign = signedPerp >= 0 ? 1 : -1;
            const shiftMag = sign * targetSO - signedPerp;
            const shift = G.scale(normal, shiftMag);
            const midA = { x: (a.x + b.x) * 0.5 + shift.x, y: (a.y + b.y) * 0.5 + shift.y };
            const cp = G.closestPointOnSegment(midA, c, d);
            candidates.push({
              priority: 2,
              err: Math.abs(absPerp - targetSO),
              delta: G.add(rawDelta, shift),
              snapInfo: {
                type: 'stepover-seg-seg',
                label: `PARALLEL STEPOVER (${targetSO.toFixed(1)} mm)`,
                guide: { from: midA, to: { x: cp.x, y: cp.y } },
              },
            });
          }
        }
      }
    }

    candidates.sort((u, v) => (u.priority !== v.priority) ? (u.priority - v.priority) : (u.err - v.err));
    for (const c of candidates) {
      const candNodes = applySegmentMove(baseNodes, edgeIndex, c.delta, ctx.symmetry, mirrorMap);
      const chk = evaluateHardConstraints(candNodes, ctx);
      if (chk.valid || (!ctx.deadStopRadius && !ctx.deadStopBox)) {
        return { delta: c.delta, snapInfo: c.snapInfo };
      }
    }

    return { delta: rawDelta, snapInfo: null };
  }

  // =========================================================================
  // 4. HARD DEAD-STOP DRAG SOLVER (WITH SMOOTH BOUNDARY SLIDING)
  // =========================================================================

  /**
   * Solve a vertex drag from current valid `nodesOld` to `targetPos`,
   * applying snapping first and then enforcing hard dead-stops (min radius & box)
   * with binary search + smooth constraint-boundary sliding!
   */
  function solveVertexDrag(nodesOld, nodeIndex, rawTargetPos, ctx, mirrorMap) {
    // 1. Apply smart snapping first
    const snapped = computeVertexSnap(nodesOld, nodeIndex, rawTargetPos, ctx, mirrorMap);
    const desiredPos = snapped.pos;

    const startPos = { x: nodesOld[nodeIndex].x, y: nodesOld[nodeIndex].y };
    const directNodes = applyVertexMove(nodesOld, nodeIndex, desiredPos, ctx.symmetry, mirrorMap);
    const directCheck = evaluateHardConstraints(directNodes, ctx);

    if (directCheck.valid) {
      return {
        nodes: directNodes,
        hitStop: false,
        stopReason: null,
        snapInfo: snapped.snapInfo,
        path: directCheck.path,
      };
    }

    // If dead stops are disabled, allow freely
    if (!ctx.deadStopRadius && !ctx.deadStopBox) {
      return {
        nodes: directNodes,
        hitStop: false,
        stopReason: directCheck.reason,
        snapInfo: snapped.snapInfo,
        path: directCheck.path,
      };
    }

    // Check if starting state is already invalid (e.g. user bumped rMin higher than current geometry)
    const startCheck = evaluateHardConstraints(nodesOld, ctx);
    if (!startCheck.valid) {
      // Allow moving freely if it reduces violation or keeps user unstuck!
      // Specifically: allow if directNodes has fewer/smaller violations or lets them fix it
      return {
        nodes: directNodes,
        hitStop: true,
        stopReason: directCheck.reason,
        stopDetail: directCheck.detail,
        snapInfo: snapped.snapInfo,
        path: G.computeFilletedPath(directNodes, ctx.rMin, { clampForRender: true }),
      };
    }

    // 2. Binary search along ray startPos -> desiredPos (22 iterations => ~1e-6 precision!)
    let lo = 0.0, hi = 1.0;
    let bestNodes = nodesOld;
    let bestPos = startPos;
    let stopReason = directCheck.reason;
    let stopDetail = directCheck.detail;

    for (let iter = 0; iter < 22; iter++) {
      const mid = (lo + hi) * 0.5;
      const pMid = {
        x: startPos.x + (desiredPos.x - startPos.x) * mid,
        y: startPos.y + (desiredPos.y - startPos.y) * mid,
      };
      const cand = applyVertexMove(nodesOld, nodeIndex, pMid, ctx.symmetry, mirrorMap);
      const chk = evaluateHardConstraints(cand, ctx);
      if (chk.valid) {
        lo = mid;
        bestNodes = cand;
        bestPos = pMid;
      } else {
        hi = mid;
        stopReason = chk.reason;
        stopDetail = chk.detail;
      }
    }

    // 3. Smooth Constraint-Boundary Sliding:
    // Try sliding from `bestPos` along X, Y, and design-space wall tangents (including ±45° trapezoid slopes!)
    const rem = G.sub(desiredPos, bestPos);
    if (G.len(rem) > 0.05) {
      const slideDirs = [
        { x: 1, y: 0 },
        { x: 0, y: 1 },
        { x: Math.SQRT1_2, y: Math.SQRT1_2 },
        { x: Math.SQRT1_2, y: -Math.SQRT1_2 },
      ];
      // Add actual design space edge directions (handles custom trapezoid slope angles!)
      if (ctx.designSpaceEdges) {
        for (const e of ctx.designSpaceEdges) {
          if (Math.abs(e.dir.x) > 0.05 && Math.abs(e.dir.y) > 0.05) {
            slideDirs.push(e.dir);
          }
        }
      }

      let slidBestPos = bestPos;
      let slidBestNodes = bestNodes;
      let slidBestDist = G.dist(bestPos, desiredPos);

      for (const d of slideDirs) {
        const proj = G.dot(rem, d);
        if (Math.abs(proj) < 0.05) continue;
        const slideTarget = G.add(bestPos, G.scale(d, proj));

        let sLo = 0.0, sHi = 1.0;
        let sNodes = bestNodes;
        let sPos = bestPos;
        for (let iter = 0; iter < 16; iter++) {
          const sm = (sLo + sHi) * 0.5;
          const sp = {
            x: bestPos.x + (slideTarget.x - bestPos.x) * sm,
            y: bestPos.y + (slideTarget.y - bestPos.y) * sm,
          };
          const cand = applyVertexMove(nodesOld, nodeIndex, sp, ctx.symmetry, mirrorMap);
          if (evaluateHardConstraints(cand, ctx).valid) {
            sLo = sm;
            sNodes = cand;
            sPos = sp;
          } else {
            sHi = sm;
          }
        }
        const dToDesired = G.dist(sPos, desiredPos);
        if (dToDesired < slidBestDist - 1e-3) {
          slidBestDist = dToDesired;
          slidBestPos = sPos;
          slidBestNodes = sNodes;
        }
      }

      bestPos = slidBestPos;
      bestNodes = slidBestNodes;
    }

    const finalPath = G.computeFilletedPath(bestNodes, ctx.rMin, { clampForRender: true });
    return {
      nodes: bestNodes,
      hitStop: true,
      stopReason,
      stopDetail,
      snapInfo: null,
      path: finalPath,
    };
  }

  /**
   * Solve an entire segment drag with snapping & hard dead-stop.
   */
  function solveSegmentDrag(nodesOld, edgeIndex, rawDelta, ctx, mirrorMap) {
    const snapped = computeSegmentSnap(nodesOld, edgeIndex, rawDelta, ctx, mirrorMap);
    const desiredDelta = snapped.delta;

    const directNodes = applySegmentMove(nodesOld, edgeIndex, desiredDelta, ctx.symmetry, mirrorMap);
    const directCheck = evaluateHardConstraints(directNodes, ctx);
    if (directCheck.valid || (!ctx.deadStopRadius && !ctx.deadStopBox)) {
      return {
        nodes: directNodes,
        hitStop: !directCheck.valid,
        stopReason: directCheck.reason,
        stopDetail: directCheck.detail,
        snapInfo: snapped.snapInfo,
        path: directCheck.path,
      };
    }

    const startCheck = evaluateHardConstraints(nodesOld, ctx);
    if (!startCheck.valid) {
      return {
        nodes: directNodes,
        hitStop: true,
        stopReason: directCheck.reason,
        stopDetail: directCheck.detail,
        snapInfo: snapped.snapInfo,
        path: G.computeFilletedPath(directNodes, ctx.rMin, { clampForRender: true }),
      };
    }

    let lo = 0, hi = 1;
    let bestNodes = nodesOld;
    let bestDelta = { x: 0, y: 0 };
    let stopReason = directCheck.reason;
    let stopDetail = directCheck.detail;

    for (let iter = 0; iter < 20; iter++) {
      const mid = (lo + hi) * 0.5;
      const dMid = { x: desiredDelta.x * mid, y: desiredDelta.y * mid };
      const cand = applySegmentMove(nodesOld, edgeIndex, dMid, ctx.symmetry, mirrorMap);
      const chk = evaluateHardConstraints(cand, ctx);
      if (chk.valid) {
        lo = mid;
        bestNodes = cand;
        bestDelta = dMid;
      } else {
        hi = mid;
        stopReason = chk.reason;
        stopDetail = chk.detail;
      }
    }

    // Try axis sliding on remaining delta
    const rem = G.sub(desiredDelta, bestDelta);
    for (const axisDelta of [{ x: rem.x, y: 0 }, { x: 0, y: rem.y }]) {
      if (G.len(axisDelta) < 0.05) continue;
      let sLo = 0, sHi = 1;
      for (let iter = 0; iter < 14; iter++) {
        const sm = (sLo + sHi) * 0.5;
        const dTest = { x: bestDelta.x + axisDelta.x * sm, y: bestDelta.y + axisDelta.y * sm };
        const cand = applySegmentMove(nodesOld, edgeIndex, dTest, ctx.symmetry, mirrorMap);
        if (evaluateHardConstraints(cand, ctx).valid) {
          sLo = sm;
          bestNodes = cand;
          bestDelta = dTest;
        } else {
          sHi = sm;
        }
      }
    }

    return {
      nodes: bestNodes,
      hitStop: true,
      stopReason,
      stopDetail,
      snapInfo: null,
      path: G.computeFilletedPath(bestNodes, ctx.rMin, { clampForRender: true }),
    };
  }

  // =========================================================================
  // 5. 3+ ADJACENT LINES HOTSPOT & SELF-OVERLAP ANALYZER
  // =========================================================================

  /**
   * Detect:
   * - 3+ adjacent touching lines (thermal hotspots forbidden by TPAC Printing Guidelines)
   * - Severe self-overlap (centerlines closer than ~0.68 * Lw)
   * - Valid 2-line double walls (for telemetry & visualization)
   */
  function analyzeBeadAdjacency(path, lw, rMin, stepoverFactor) {
    if (!path || !path.primitives || path.primitives.length === 0 || path.totalLength < 1) {
      return {
        maxAdjacentCount: 1,
        hasHotspotViolation: false,
        hasExcessiveOverlap: false,
        hotspots: [],
        overlaps: [],
        doubleWallPoints: [],
        doubleWallLengthMm: 0,
      };
    }

    const step = Math.max(1.8, Math.min(3.0, lw * 0.25));
    const samples = G.samplePath(path, step);
    const N = samples.length;
    const L = path.totalLength;

    // Circular arc-length separation required to consider two points as distinct strands
    // (must exceed a single smooth fillet arc so a corner doesn't flag itself)
    const minArcSep = Math.max(lw * 2.4, Math.PI * Math.max(rMin, lw) * 0.92);
    const touchThresh = lw * 1.03; // beads of width Lw touch when centerlines <= Lw (plus tiny tol)
    const touchThreshSq = touchThresh * touchThresh;
    // Excessive overlap threshold: significantly tighter than allowed stepover
    const overlapThresh = lw * Math.min(0.70, Math.max(0.55, (stepoverFactor || 0.85) - 0.14));

    const circularArcDist = (s1, s2) => {
      const d = Math.abs(s1 - s2);
      return Math.min(d, L - d);
    };

    const rawHotspots = [];
    const rawOverlaps = [];
    const doubleWallPoints = [];
    let maxAdjacentCount = 1;

    // Spatial hash for O(N) speed even on long paths
    const cellSize = Math.max(touchThresh, 4.0);
    const grid = new Map();
    const keyOf = (cx, cy) => `${cx},${cy}`;
    for (let i = 0; i < N; i++) {
      const cx = Math.floor(samples[i].x / cellSize);
      const cy = Math.floor(samples[i].y / cellSize);
      const k = keyOf(cx, cy);
      let bucket = grid.get(k);
      if (!bucket) { bucket = []; grid.set(k, bucket); }
      bucket.push(i);
    }

    for (let i = 0; i < N; i++) {
      const si = samples[i];
      const cx = Math.floor(si.x / cellSize);
      const cy = Math.floor(si.y / cellSize);
      const touchingIndices = [];
      let minNonLocalD = Infinity;

      for (let dx = -1; dx <= 1; dx++) {
        for (let dy = -1; dy <= 1; dy++) {
          const bucket = grid.get(keyOf(cx + dx, cy + dy));
          if (!bucket) continue;
          for (let b = 0; b < bucket.length; b++) {
            const j = bucket[b];
            if (j === i) continue;
            if (circularArcDist(si.s, samples[j].s) < minArcSep) continue;
            const dSq = G.distSq(si, samples[j]);
            if (dSq <= touchThreshSq) {
              const d = Math.sqrt(dSq);
              if (d < minNonLocalD) minNonLocalD = d;
              touchingIndices.push({ idx: j, s: samples[j].s, d });
            }
          }
        }
      }

      if (touchingIndices.length === 0) continue;

      // Cluster touchingIndices into distinct non-contiguous strands along the loop
      touchingIndices.sort((a, b) => a.s - b.s);
      const strandGap = Math.max(lw * 2.4, step * 4);
      const clusters = [[touchingIndices[0]]];
      for (let k = 1; k < touchingIndices.length; k++) {
        const prev = touchingIndices[k - 1];
        const curr = touchingIndices[k];
        if (curr.s - prev.s <= strandGap) {
          clusters[clusters.length - 1].push(curr);
        } else {
          clusters.push([curr]);
        }
      }
      // Check wrap-around merge between last and first cluster
      if (clusters.length > 1) {
        const firstS = clusters[0][0].s;
        const lastCluster = clusters[clusters.length - 1];
        const lastS = lastCluster[lastCluster.length - 1].s;
        if ((L - lastS) + firstS <= strandGap) {
          clusters[0] = lastCluster.concat(clusters[0]);
          clusters.pop();
        }
      }

      const totalStrandsHere = 1 + clusters.length;
      if (totalStrandsHere > maxAdjacentCount) maxAdjacentCount = totalStrandsHere;

      if (totalStrandsHere >= 3) {
        rawHotspots.push({ x: si.x, y: si.y, strandCount: totalStrandsHere, minDist: minNonLocalD });
      } else if (minNonLocalD < overlapThresh) {
        rawOverlaps.push({ x: si.x, y: si.y, minDist: minNonLocalD, ratio: minNonLocalD / lw });
      } else {
        doubleWallPoints.push({ x: si.x, y: si.y, dist: minNonLocalD });
      }
    }

    // Spatially cluster raw warning points into clean UI markers
    const clusterMarkers = (pts, radius) => {
      const clusters = [];
      for (const p of pts) {
        let found = null;
        for (const c of clusters) {
          if (G.dist(p, c) <= radius) { found = c; break; }
        }
        if (found) {
          found.count++;
          found.x = found.x + (p.x - found.x) / found.count;
          found.y = found.y + (p.y - found.y) / found.count;
          if (p.strandCount && p.strandCount > found.strandCount) found.strandCount = p.strandCount;
          if (p.minDist < found.minDist) found.minDist = p.minDist;
        } else {
          clusters.push({ ...p, count: 1 });
        }
      }
      return clusters;
    };

    const hotspots = clusterMarkers(rawHotspots, lw * 1.6);
    const overlaps = clusterMarkers(rawOverlaps, lw * 1.4);

    return {
      maxAdjacentCount,
      hasHotspotViolation: hotspots.length > 0,
      hasExcessiveOverlap: overlaps.length > 0,
      hotspots,
      overlaps,
      doubleWallPoints,
      doubleWallLengthMm: doubleWallPoints.length * step * 0.5, // pair length
    };
  }

  /**
   * Auto-snap outer vertices so their rounded outer bead sits flush on the nearest design space wall(s).
   */
  function autoSnapNodesToDesignSpace(nodes, ctx) {
    const mirrorMap = ctx.symmetry ? analyzeSymmetry(nodes).mirrorMap : null;
    let current = cloneNodes(nodes);
    const visited = new Set();
    let snappedCount = 0;

    for (let i = 0; i < current.length; i++) {
      if (visited.has(i)) continue;
      if (ctx.symmetry && mirrorMap && mirrorMap[i] >= 0) {
        visited.add(mirrorMap[i]);
      }
      visited.add(i);

      const snapCtx = {
        ...ctx,
        snapBox: true,
        snapStepover: false,
        snapAlign: false,
        snapGrid: false,
        snapThresholdMm: ctx.lw * 2.2, // generous search for outer perimeter corners
      };
      const res = computeVertexSnap(current, i, current[i], snapCtx, mirrorMap);
      if (res.snapInfo && (res.snapInfo.type === 'box-corner' || res.snapInfo.type === 'box-edge')) {
        const cand = applyVertexMove(current, i, res.pos, ctx.symmetry, mirrorMap);
        if (evaluateHardConstraints(cand, ctx).valid) {
          if (G.dist(res.pos, current[i]) > 0.05) snappedCount++;
          current = cand;
        }
      }
    }

    return { nodes: current, snappedCount };
  }

  const exportsObj = {
    cloneNodes,
    analyzeSymmetry,
    enforceXSymmetry,
    applyVertexMove,
    applySegmentMove,
    evaluateHardConstraints,
    solveCornerFlushToWall,
    solveCornerFlushToTwoWalls,
    computeVertexSnap,
    computeSegmentSnap,
    solveVertexDrag,
    solveSegmentDrag,
    analyzeBeadAdjacency,
    autoSnapNodesToDesignSpace,
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exportsObj;
  } else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.Constraints = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
