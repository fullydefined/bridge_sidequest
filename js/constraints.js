/**
 * Constraint, Snapping, Auto-Curve & Freehand-Fit Engine for LFAM Bridge CAD:
 * - X-Symmetry topology mapping & enforcement (preserving per-node radius & per-edge bend)
 * - On-curve corner dragging with sticky snapped anchors
 * - Exact Rounded-Corner Outer-Bead-to-Box Snapping (1-wall & 2-wall corners)
 * - Exact Stepover Snapping (Arc-to-Segment, Arc-to-Arc, Segment-to-Segment at SO = factor * Lw)
 * - Auto-Curve Segments (tend to be straight, smoothly curve only when needed!)
 * - 3 Drag Modes: 'dead_stop' | 'auto_curve' | 'loose'
 * - Freehand Stroke Simplification & "Fit to Requirements" Repair Solver (with short bevel lines!)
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
      if (typeof n.bend === 'number' && Math.abs(n.bend) > 1e-5) c.bend = n.bend;
      if (n.pinned) c.pinned = true;
      return c;
    });
  }

  // =========================================================================
  // 1. X-SYMMETRY TOPOLOGY
  // =========================================================================

  function analyzeSymmetry(nodes, tol) {
    const eps = tol || 1.5;
    const n = nodes.length;
    const mirrorMap = new Array(n).fill(-1);
    const centerlineIndices = [];
    const used = new Array(n).fill(false);

    for (let i = 0; i < n; i++) {
      if (Math.abs(nodes[i].x) <= eps) {
        mirrorMap[i] = i;
        used[i] = true;
        centerlineIndices.push(i);
      }
    }

    let isSymmetric = true;
    for (let i = 0; i < n; i++) {
      if (used[i]) continue;
      let bestJ = -1;
      let bestD = Infinity;
      const target = { x: -nodes[i].x, y: nodes[i].y };
      for (let j = i + 1; j < n; j++) {
        if (used[j]) continue;
        const d = G.dist(nodes[j], target);
        if (d < bestD) { bestD = d; bestJ = j; }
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

  function findMirroredEdgeIndex(edgeIndex, n, mirrorMap) {
    if (!mirrorMap) return -1;
    const iA = edgeIndex;
    const iB = (edgeIndex + 1) % n;
    const mA = mirrorMap[iA];
    const mB = mirrorMap[iB];
    if (mA < 0 || mB < 0) return -1;
    if (mA === iB && mB === iA) return edgeIndex;
    for (let e = 0; e < n; e++) {
      const en = (e + 1) % n;
      if ((e === mB && en === mA) || (e === mA && en === mB)) return e;
    }
    return -1;
  }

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
      // Sync mirrored edge bends (same sign under loop reversal!)
      for (let e = 0; e < n; e++) {
        const me = findMirroredEdgeIndex(e, n, sym.mirrorMap);
        if (me >= 0 && me !== e) {
          const midX = (out[e].x + out[(e + 1) % n].x) * 0.5;
          const isKeep = side === 'left' ? midX <= 0 : midX >= 0;
          if (isKeep) {
            if (out[e].bend) out[me].bend = out[e].bend;
            else delete out[me].bend;
          }
        }
      }
      return out;
    }

    // Clip asymmetric loop to half-plane and mirror cleanly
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

    const clean = [];
    for (const p of clipped) {
      if (clean.length === 0 || G.dist(clean[clean.length - 1], p) > 1e-3) clean.push(p);
    }
    if (clean.length > 1 && G.dist(clean[0], clean[clean.length - 1]) < 1e-3) clean.pop();

    const zeroIdx = [];
    for (let i = 0; i < clean.length; i++) {
      if (Math.abs(clean[i].x) < 1e-3) { clean[i].x = 0; zeroIdx.push(i); }
    }

    if (zeroIdx.length >= 2) {
      let bestChain = null;
      for (let a = 0; a < zeroIdx.length; a++) {
        const start = zeroIdx[a];
        const end = zeroIdx[(a + 1) % zeroIdx.length];
        const chain = [];
        let idx = start, guard = 0;
        while (guard++ <= clean.length) {
          chain.push(clean[idx]);
          if (idx === end) break;
          idx = (idx + 1) % clean.length;
        }
        const hasInterior = chain.some(p => Math.abs(p.x) > 1.0);
        if (hasInterior && (!bestChain || chain.length > bestChain.length)) bestChain = chain;
      }

      if (bestChain && bestChain.length >= 3) {
        const result = [];
        for (let i = 0; i < bestChain.length; i++) {
          result.push({ x: bestChain[i].x, y: bestChain[i].y, ...(bestChain[i].radius ? { radius: bestChain[i].radius } : {}) });
        }
        for (let i = bestChain.length - 2; i >= 1; i--) {
          const p = bestChain[i];
          result.push({ x: -p.x, y: p.y, ...(p.radius ? { radius: p.radius } : {}) });
        }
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

  function applySegmentMove(nodes, edgeIndex, delta, symmetry, mirrorMap) {
    const next = cloneNodes(nodes);
    const n = next.length;
    const iA = edgeIndex;
    const iB = (edgeIndex + 1) % n;

    if (!symmetry || !mirrorMap) {
      next[iA].x += delta.x; next[iA].y += delta.y;
      next[iB].x += delta.x; next[iB].y += delta.y;
      return next;
    }

    const mA = mirrorMap[iA];
    const mB = mirrorMap[iB];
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
        next[idx].x = 0; next[idx].y += dy;
      } else {
        next[idx].x += dx; next[idx].y += dy;
        if (mir >= 0 && !moved.has(mir)) {
          moved.add(mir);
          next[mir].x -= dx; next[mir].y += dy;
        }
      }
    };
    moveOne(iA, delta.x, delta.y);
    moveOne(iB, delta.x, delta.y);
    return next;
  }

  /**
   * Apply an ON-CURVE corner move: moves corner `nodeIndex`'s rounded apex `curvePt`
   * to `targetCurvePos`, AND keeps stationary corners glued to their current on-curve
   * positions (`origCurvePts`) so snapped corners stick right where they were placed!
   */
  function applyOnCurveCornerMove(nodesOld, origCurvePts, nodeIndex, targetCurvePos, ctx, mirrorMap) {
    const n = nodesOld.length;
    const m = ctx.symmetry && mirrorMap ? mirrorMap[nodeIndex] : -1;
    const targets = origCurvePts.map(p => ({ x: p.x, y: p.y }));

    if (ctx.symmetry && m === nodeIndex) {
      targets[nodeIndex] = { x: 0, y: targetCurvePos.y };
    } else {
      targets[nodeIndex] = { x: targetCurvePos.x, y: targetCurvePos.y };
      if (ctx.symmetry && m >= 0 && m !== nodeIndex) {
        targets[m] = { x: -targetCurvePos.x, y: targetCurvePos.y };
      }
    }

    // Seed initial virtual shift for dragged node (+ mirror) for instant convergence
    const seed = cloneNodes(nodesOld);
    const dx = targets[nodeIndex].x - origCurvePts[nodeIndex].x;
    const dy = targets[nodeIndex].y - origCurvePts[nodeIndex].y;
    seed[nodeIndex].x += dx;
    seed[nodeIndex].y += dy;
    if (ctx.symmetry && m >= 0 && m !== nodeIndex) {
      seed[m].x -= dx;
      seed[m].y += dy;
    }

    // Adjust dragged node + its immediate neighbors (so neighbors' on-curve points STICK where snapped!)
    const activeMask = new Array(n).fill(false);
    const markLocal = (idx) => {
      activeMask[idx] = true;
      activeMask[(idx - 1 + n) % n] = true;
      activeMask[(idx + 1) % n] = true;
    };
    markLocal(nodeIndex);
    if (ctx.symmetry && m >= 0) markLocal(m);

    const solved = G.solveVirtualFromOnCurve(seed, targets, ctx.rMin, { iterations: 7, activeMask });

    // Enforce exact X-symmetry cleanup if enabled
    if (ctx.symmetry && mirrorMap) {
      for (let i = 0; i < n; i++) {
        const mir = mirrorMap[i];
        if (mir === i) solved[i].x = 0;
        else if (mir > i) {
          const avgX = (Math.abs(solved[i].x) + Math.abs(solved[mir].x)) * 0.5;
          const avgY = (solved[i].y + solved[mir].y) * 0.5;
          const s = solved[i].x >= 0 ? 1 : -1;
          solved[i].x = s * avgX; solved[i].y = avgY;
          solved[mir].x = -s * avgX; solved[mir].y = avgY;
        }
      }
    }

    return solved;
  }

  // =========================================================================
  // 2. CONFIGURATION VALIDITY (HARD CONSTRAINT PREDICATE)
  // =========================================================================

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
  // 3. AUTO-CURVE SEGMENTS ENGINE
  //    "Make straight lines curve to meet the requirements automatically.
  //     Make them tend to be straight but curve if moving a node requires it."
  // =========================================================================

  function setEdgeBendSymmetric(nodes, edgeIdx, bendVal, symmetry, mirrorMap) {
    const out = cloneNodes(nodes);
    const n = out.length;
    if (Math.abs(bendVal) < 1e-4) delete out[edgeIdx].bend;
    else out[edgeIdx].bend = bendVal;

    if (symmetry && mirrorMap) {
      const me = findMirroredEdgeIndex(edgeIdx, n, mirrorMap);
      if (me >= 0 && me !== edgeIdx) {
        if (Math.abs(bendVal) < 1e-4) delete out[me].bend;
        else out[me].bend = bendVal;
      }
    }
    return out;
  }

  /**
   * Given a candidate node configuration, try keeping affected edges STRAIGHT first.
   * If straight fails `r_min` or `design_space` (e.g., clipping a reflex corner or acute angle),
   * find the MINIMUM edge curvature `|bend|` that makes the configuration valid!
   * Returns { nodes, curved: boolean, valid: boolean, check }.
   */
  function tryAutoCurveEdges(nodes, affectedEdges, ctx, mirrorMap) {
    const n = nodes.length;
    const strictCtx = { ...ctx, deadStopRadius: true, deadStopBox: true, deadStopSelfCross: true };

    // 1. Always try STRAIGHT first ("tend to be straight"!)
    let straight = cloneNodes(nodes);
    for (const ei of affectedEdges) {
      delete straight[ei].bend;
      if (ctx.symmetry && mirrorMap) {
        const me = findMirroredEdgeIndex(ei, n, mirrorMap);
        if (me >= 0) delete straight[me].bend;
      }
    }
    // Also check if any OTHER previously bent edges can safely relax back to straight!
    for (let e = 0; e < n; e++) {
      if (straight[e].bend) {
        const testRelax = setEdgeBendSymmetric(straight, e, 0, ctx.symmetry, mirrorMap);
        if (evaluateHardConstraints(testRelax, strictCtx).valid) {
          straight = testRelax;
        }
      }
    }

    const chkStraight = evaluateHardConstraints(straight, strictCtx);
    if (chkStraight.valid) {
      return { nodes: straight, curved: false, valid: true, check: chkStraight };
    }

    if (!ctx.autoCurveEdges) {
      return { nodes: straight, curved: false, valid: false, check: chkStraight };
    }

    // Deduplicate affected edges (avoid testing both an edge and its symmetry mirror separately)
    const uniqueEdges = [];
    const seen = new Set();
    for (const ei of affectedEdges) {
      const eMod = ((ei % n) + n) % n;
      if (seen.has(eMod)) continue;
      seen.add(eMod);
      if (ctx.symmetry && mirrorMap) {
        const me = findMirroredEdgeIndex(eMod, n, mirrorMap);
        if (me >= 0) seen.add(me);
      }
      uniqueEdges.push(eMod);
    }

    const bendSteps = [0.08, 0.16, 0.25, 0.36, 0.48, 0.62, 0.78, 0.95];

    // Helper: refine minimal winning bend between 0 and winB via binary search
    const refineSingleBend = (base, edgeIdx, winB) => {
      let lo = 0, hi = winB;
      let best = setEdgeBendSymmetric(base, edgeIdx, winB, ctx.symmetry, mirrorMap);
      for (let it = 0; it < 7; it++) {
        const mid = (lo + hi) * 0.5;
        const cand = setEdgeBendSymmetric(base, edgeIdx, mid, ctx.symmetry, mirrorMap);
        if (evaluateHardConstraints(cand, strictCtx).valid) {
          hi = mid;
          best = cand;
        } else {
          lo = mid;
        }
      }
      return best;
    };

    // 2. Try curving a single affected edge with minimal |bend|
    for (const mag of bendSteps) {
      for (const ei of uniqueEdges) {
        for (const sign of [1, -1]) {
          const cand = setEdgeBendSymmetric(straight, ei, sign * mag, ctx.symmetry, mirrorMap);
          const chk = evaluateHardConstraints(cand, strictCtx);
          if (chk.valid) {
            const refined = refineSingleBend(straight, ei, sign * mag);
            return { nodes: refined, curved: true, valid: true, check: evaluateHardConstraints(refined, strictCtx) };
          }
        }
      }
    }

    // 3. Try curving BOTH incident edges together (e.g. widening an acute V-peak like a Gothic arch!)
    if (uniqueEdges.length >= 2) {
      const e1 = uniqueEdges[0], e2 = uniqueEdges[1];
      for (const mag of bendSteps) {
        for (const [s1, s2] of [[1, -1], [-1, 1], [1, 1], [-1, -1]]) {
          let cand = setEdgeBendSymmetric(straight, e1, s1 * mag, ctx.symmetry, mirrorMap);
          cand = setEdgeBendSymmetric(cand, e2, s2 * mag, ctx.symmetry, mirrorMap);
          const chk = evaluateHardConstraints(cand, strictCtx);
          if (chk.valid) {
            // Refine scale factor t in [0, 1]
            let lo = 0, hi = 1, best = cand;
            for (let it = 0; it < 6; it++) {
              const mid = (lo + hi) * 0.5;
              let c2 = setEdgeBendSymmetric(straight, e1, s1 * mag * mid, ctx.symmetry, mirrorMap);
              c2 = setEdgeBendSymmetric(c2, e2, s2 * mag * mid, ctx.symmetry, mirrorMap);
              if (evaluateHardConstraints(c2, strictCtx).valid) { hi = mid; best = c2; }
              else lo = mid;
            }
            return { nodes: best, curved: true, valid: true, check: evaluateHardConstraints(best, strictCtx) };
          }
        }
      }
    }

    return { nodes: straight, curved: false, valid: false, check: chkStraight };
  }

  // =========================================================================
  // 4. SMART SNAPPING ENGINE (ROUNDED-CORNER TO BOX + STEPOVER + ALIGN)
  // =========================================================================

  function solveCornerFlushToWall(baseNodes, nodeIndex, startPos, wallEdge, ctx, mirrorMap) {
    let pos = { x: startPos.x, y: startPos.y };
    const halfW = ctx.lw / 2;
    const isCenterline = ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === nodeIndex;
    const m = wallEdge.outward;
    const n = wallEdge.inward;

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
          gap = G.dot(G.sub(corner.center, wallEdge.a), n) - outerR;
          lastContact = { x: corner.center.x + outerR * m.x, y: corner.center.y + outerR * m.y };
        } else {
          const gIn = G.dot(G.sub(corner.tIn, wallEdge.a), n) - halfW;
          const gOut = G.dot(G.sub(corner.tOut, wallEdge.a), n) - halfW;
          if (gIn <= gOut) {
            gap = gIn; lastContact = { x: corner.tIn.x + halfW * m.x, y: corner.tIn.y + halfW * m.y };
          } else {
            gap = gOut; lastContact = { x: corner.tOut.x + halfW * m.x, y: corner.tOut.y + halfW * m.y };
          }
        }
      } else {
        gap = G.dot(G.sub(corner.vertex, wallEdge.a), n) - halfW;
        lastContact = { x: corner.vertex.x + halfW * m.x, y: corner.vertex.y + halfW * m.y };
      }

      if (Math.abs(gap) < 1e-4) break;
      if (isCenterline) {
        pos = { x: 0, y: pos.y - (gap / n.y) * 0.9 };
      } else {
        pos = { x: pos.x + gap * m.x * 0.92, y: pos.y + gap * m.y * 0.92 };
      }
    }

    if (!lastContact) return null;
    const proj = G.dot(G.sub(lastContact, wallEdge.a), wallEdge.dir);
    if (proj < -halfW || proj > wallEdge.length + halfW) return null;
    return { pos, contact: lastContact, wallEdge };
  }

  function solveCornerFlushToTwoWalls(baseNodes, nodeIndex, startPos, e1, e2, ctx, mirrorMap) {
    if (ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === nodeIndex) return null;
    const det = G.cross(e1.inward, e2.inward);
    if (Math.abs(det) < 0.15) return null;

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
      c1 = r1.contact; c2 = r2.contact;
      if (Math.abs(r1.gap) < 1e-4 && Math.abs(r2.gap) < 1e-4) break;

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

      const err = (cp.dist - corner.actualR) - targetSO;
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
      if (!G.isAngleInArc(Math.atan2(u.y, u.x), cA.startAngle, cA.sweep, 0.25) ||
          !G.isAngleInArc(Math.atan2(-u.y, -u.x), cB.startAngle, cB.sweep, 0.25)) return null;

      const err = (dCenters - cA.actualR - cB.actualR) - targetSO;
      lastGuide = {
        from: { x: cA.center.x + cA.actualR * u.x, y: cA.center.y + cA.actualR * u.y },
        to: { x: cB.center.x - cB.actualR * u.x, y: cB.center.y - cB.actualR * u.y },
      };
      if (Math.abs(err) < 1e-4) break;
      if (isCenterline) {
        if (Math.abs(u.y) < 0.2) return null;
        pos = { x: 0, y: pos.y + (err / u.y) * 0.85 };
      } else {
        const factor = (ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === otherNodeIndex) ? 0.45 : 0.85;
        pos = { x: pos.x + err * u.x * factor, y: pos.y + err * u.y * factor };
      }
    }
    return lastGuide ? { pos, guide: lastGuide } : null;
  }

  function computeVertexSnap(baseNodes, nodeIndex, rawPos, ctx, mirrorMap) {
    const snapDist = ctx.snapThresholdMm || 8.0;
    const isCenterline = ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === nodeIndex;
    let candidatePos = isCenterline ? { x: 0, y: rawPos.y } : { x: rawPos.x, y: rawPos.y };

    const bestSnaps = [];
    const addSnap = (priority, distErr, pos, snapInfo) => {
      if (!pos || !Number.isFinite(pos.x) || !Number.isFinite(pos.y)) return;
      if (G.dist(pos, candidatePos) > snapDist * 3.0) return;
      bestSnaps.push({ priority, distErr, pos, snapInfo });
    };

    // A. Rounded corner outer-bead flush to box walls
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
          if (Math.abs(gap) <= snapDist * 1.45) nearWalls.push({ edge, absGap: Math.abs(gap) });
        }
        nearWalls.sort((a, b) => a.absGap - b.absGap);

        if (nearWalls.length >= 2 && !isCenterline) {
          const twoRes = solveCornerFlushToTwoWalls(baseNodes, nodeIndex, candidatePos, nearWalls[0].edge, nearWalls[1].edge, ctx, mirrorMap);
          if (twoRes && G.dist(twoRes.pos, candidatePos) <= snapDist * 2.2) {
            addSnap(1, G.dist(twoRes.pos, candidatePos), twoRes.pos, {
              type: 'box-corner', label: 'CORNER FLUSH TO BOX', contacts: twoRes.contacts,
            });
          }
        }
        for (const nw of nearWalls.slice(0, 3)) {
          const oneRes = solveCornerFlushToWall(baseNodes, nodeIndex, candidatePos, nw.edge, ctx, mirrorMap);
          if (oneRes && G.dist(oneRes.pos, candidatePos) <= snapDist * 1.8) {
            addSnap(2, G.dist(oneRes.pos, candidatePos), oneRes.pos, {
              type: 'box-edge', label: 'ROUNDED EDGE FLUSH', contacts: [oneRes.contact], wallEdge: nw.edge,
            });
          }
        }
      }
    }

    // B. Stepover snap (SO = stepoverFactor * Lw)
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

        for (const prim of probePath.primitives) {
          if (prim.type !== 'line') continue;
          if (prim.edgeIndex === prevEdge || prim.edgeIndex === nextEdge) continue;
          const cp = G.closestPointOnSegment(corner.center, prim.a, prim.b);
          if (Math.abs((cp.dist - corner.actualR) - targetSO) <= snapDist * 1.25) {
            const res = solveCornerStepoverToSegment(baseNodes, nodeIndex, candidatePos, prim, targetSO, ctx, mirrorMap);
            if (res && G.dist(res.pos, candidatePos) <= snapDist * 1.8) {
              addSnap(3, G.dist(res.pos, candidatePos), res.pos, {
                type: 'stepover-arc-seg',
                label: `STEPOVER ${(ctx.stepoverFactor * 100).toFixed(0)}% (${targetSO.toFixed(1)} mm)`,
                guide: res.guide,
              });
            }
          }
        }

        for (let j = 0; j < n; j++) {
          if (j === nodeIndex) continue;
          const stepDiff = Math.min(Math.abs(j - nodeIndex), n - Math.abs(j - nodeIndex));
          if (stepDiff <= 1 && j !== mirrorIdx) continue;
          const other = probePath.corners[j];
          if (!other || other.degenerate || other.isStraight || !other.center) continue;
          const clGap = G.dist(corner.center, other.center) - corner.actualR - other.actualR;
          if (Math.abs(clGap - targetSO) <= snapDist * 1.25) {
            const res = solveCornerStepoverToArc(baseNodes, nodeIndex, candidatePos, j, targetSO, ctx, mirrorMap);
            if (res && G.dist(res.pos, candidatePos) <= snapDist * 1.8) {
              addSnap(3, G.dist(res.pos, candidatePos), res.pos, {
                type: 'stepover-arc-arc',
                label: `ARC STEPOVER (${targetSO.toFixed(1)} mm)`,
                guide: res.guide,
              });
            }
          }
        }
      }
    }

    // C. Axis & Neighbor Alignment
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

    // D. Grid snap
    if (ctx.snapGrid && ctx.gridStepMm > 0) {
      const g = ctx.gridStepMm;
      const gx = isCenterline ? 0 : Math.round(candidatePos.x / g) * g;
      const gy = Math.round(candidatePos.y / g) * g;
      addSnap(8, G.dist({ x: gx, y: gy }, candidatePos), { x: gx, y: gy }, { type: 'grid', label: `GRID ${g} mm` });
    }

    if (bestSnaps.length === 0) return { pos: candidatePos, snapInfo: null };

    bestSnaps.sort((a, b) => (a.priority !== b.priority) ? (a.priority - b.priority) : (a.distErr - b.distErr));
    const loose = ctx.constraintMode === 'loose' || (!ctx.deadStopRadius && !ctx.deadStopBox);

    for (const s of bestSnaps) {
      const candNodes = applyVertexMove(baseNodes, nodeIndex, s.pos, ctx.symmetry, mirrorMap);
      if (loose || evaluateHardConstraints(candNodes, ctx).valid) {
        return { pos: s.pos, snapInfo: s.snapInfo };
      }
      // If autoCurveEdges is ON, check if curving makes this snap valid!
      if (ctx.autoCurveEdges) {
        const n = baseNodes.length;
        const ac = tryAutoCurveEdges(candNodes, [(nodeIndex - 1 + n) % n, nodeIndex], ctx, mirrorMap);
        if (ac.valid) return { pos: s.pos, snapInfo: s.snapInfo };
      }
    }

    return { pos: candidatePos, snapInfo: null };
  }

  function computeSegmentSnap(baseNodes, edgeIndex, rawDelta, ctx, mirrorMap) {
    const snapDist = ctx.snapThresholdMm || 8.0;
    const n = baseNodes.length;
    const iA = edgeIndex;
    const iB = (edgeIndex + 1) % n;
    const movedNodes = applySegmentMove(baseNodes, edgeIndex, rawDelta, ctx.symmetry, mirrorMap);
    const a = movedNodes[iA], b = movedNodes[iB];
    const dir = G.normalize(G.sub(b, a));
    if (G.len(dir) < 1e-4) return { delta: rawDelta, snapInfo: null };
    const normal = { x: -dir.y, y: dir.x };
    const halfW = ctx.lw / 2;
    const candidates = [];

    if (ctx.snapBox && ctx.designSpaceEdges) {
      for (const wall of ctx.designSpaceEdges) {
        if (Math.abs(G.dot(dir, wall.dir)) > 0.995) {
          const gap = G.dot(G.sub(a, wall.a), wall.inward) - halfW;
          if (Math.abs(gap) <= snapDist * 1.4) {
            const shift = G.scale(wall.outward, gap);
            candidates.push({
              priority: 1, err: Math.abs(gap), delta: G.add(rawDelta, shift),
              snapInfo: {
                type: 'box-edge', label: 'EDGE FLUSH TO BOX',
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

    if (ctx.snapStepover) {
      const targetSO = ctx.stepoverFactor * ctx.lw;
      for (let j = 0; j < n; j++) {
        if (j === edgeIndex) continue;
        const jNext = (j + 1) % n;
        if (j === iB || jNext === iA) continue;
        const c = movedNodes[j], d = movedNodes[jNext];
        const dir2 = G.normalize(G.sub(d, c));
        if (Math.abs(G.dot(dir, dir2)) > 0.98) {
          const signedPerp = G.dot(G.sub(a, c), normal);
          const absPerp = Math.abs(signedPerp);
          if (Math.abs(absPerp - targetSO) <= snapDist * 1.2) {
            const sign = signedPerp >= 0 ? 1 : -1;
            const shift = G.scale(normal, sign * targetSO - signedPerp);
            const midA = { x: (a.x + b.x) * 0.5 + shift.x, y: (a.y + b.y) * 0.5 + shift.y };
            const cp = G.closestPointOnSegment(midA, c, d);
            candidates.push({
              priority: 2, err: Math.abs(absPerp - targetSO), delta: G.add(rawDelta, shift),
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
    const loose = ctx.constraintMode === 'loose' || (!ctx.deadStopRadius && !ctx.deadStopBox);
    for (const c of candidates) {
      const candNodes = applySegmentMove(baseNodes, edgeIndex, c.delta, ctx.symmetry, mirrorMap);
      if (loose || evaluateHardConstraints(candNodes, ctx).valid) {
        return { delta: c.delta, snapInfo: c.snapInfo };
      }
    }
    return { delta: rawDelta, snapInfo: null };
  }

  // =========================================================================
  // 5. UNIFIED DRAG SOLVERS (ON-CURVE STICKY + DEAD STOP / AUTO-CURVE / LOOSE)
  // =========================================================================

  /**
   * Solve a corner drag (either ON-CURVE sticky handle or direct virtual vertex):
   * - Supports `constraintMode`: 'dead_stop' | 'auto_curve' | 'loose'
   * - Supports `autoCurveEdges`: straight edges tend to stay straight, curving automatically only when needed!
   */
  function solveVertexDrag(nodesOld, nodeIndex, rawTargetPos, ctx, mirrorMap) {
    const n = nodesOld.length;
    const affectedEdges = [(nodeIndex - 1 + n) % n, nodeIndex];
    const mode = ctx.constraintMode || (ctx.deadStopRadius || ctx.deadStopBox ? 'dead_stop' : 'loose');
    const useOnCurve = !!ctx.onCurveHandles;
    const origPath = G.computeFilletedPath(nodesOld, ctx.rMin, { clampForRender: true });
    const origCurvePts = origPath.corners.map(c => c.curvePt || c.vertex);

    // Build candidate node list for a target drag position
    const buildCandAt = (pos, skipSticky) => {
      if (!useOnCurve || skipSticky) {
        return applyVertexMove(nodesOld, nodeIndex, pos, ctx.symmetry, mirrorMap);
      }
      return applyOnCurveCornerMove(nodesOld, origCurvePts, nodeIndex, pos, ctx, mirrorMap);
    };

    // Map drag target to virtual space for snap probing
    let probeTarget = rawTargetPos;
    if (useOnCurve) {
      const initCand = buildCandAt(rawTargetPos, false);
      probeTarget = { x: initCand[nodeIndex].x, y: initCand[nodeIndex].y };
    }

    // 1. Smart snapping (Box Flush, Stepover SO, Ortho Align, Grid)
    const snapped = computeVertexSnap(nodesOld, nodeIndex, probeTarget, ctx, mirrorMap);
    const snapActive = !!snapped.snapInfo;

    let directNodes;
    if (snapActive) {
      // Snap solved exact virtual corner for box/stepover tangency; keep stationary neighbors sticky if onCurveHandles!
      const rawSnapNodes = applyVertexMove(nodesOld, nodeIndex, snapped.pos, ctx.symmetry, mirrorMap);
      if (useOnCurve) {
        const spPath = G.computeFilletedPath(rawSnapNodes, ctx.rMin, { clampForRender: true });
        const snapCurvePt = spPath.corners[nodeIndex] ? spPath.corners[nodeIndex].curvePt : snapped.pos;
        const stickyCand = applyOnCurveCornerMove(nodesOld, origCurvePts, nodeIndex, snapCurvePt, ctx, mirrorMap);
        directNodes = (mode === 'loose' || evaluateHardConstraints(stickyCand, ctx).valid) ? stickyCand : rawSnapNodes;
      } else {
        directNodes = rawSnapNodes;
      }
    } else {
      directNodes = buildCandAt(rawTargetPos, false);
    }

    // Effective evaluation helper (includes Auto-Curve relaxation!)
    const evalWithAutoCurve = (cand) => {
      if (ctx.autoCurveEdges || mode === 'auto_curve') {
        const ac = tryAutoCurveEdges(cand, affectedEdges, { ...ctx, autoCurveEdges: true }, mirrorMap);
        return { nodes: ac.nodes, valid: ac.valid, autoCurved: ac.curved, check: ac.check };
      }
      const chk = evaluateHardConstraints(cand, ctx);
      return { nodes: cand, valid: chk.valid, autoCurved: false, check: chk };
    };

    // LOOSE mode: allow freely (still applying auto-curve if toggled ON!)
    if (mode === 'loose') {
      const res = evalWithAutoCurve(directNodes);
      return {
        nodes: res.nodes,
        hitStop: false,
        autoCurved: res.autoCurved,
        stopReason: res.valid ? null : res.check.reason,
        snapInfo: snapped.snapInfo,
        path: G.computeFilletedPath(res.nodes, ctx.rMin, { clampForRender: true }),
      };
    }

    // Try direct target first (with Auto-Curve if enabled)
    const directRes = evalWithAutoCurve(directNodes);
    if (directRes.valid) {
      return {
        nodes: directRes.nodes,
        hitStop: false,
        autoCurved: directRes.autoCurved,
        stopReason: null,
        snapInfo: snapped.snapInfo,
        path: directRes.check.path,
      };
    }

    // If starting from an already-invalid configuration, let the user move freely to repair it!
    const startCheck = evaluateHardConstraints(nodesOld, ctx);
    if (!startCheck.valid) {
      return {
        nodes: directNodes,
        hitStop: true,
        autoCurved: false,
        stopReason: directRes.check.reason,
        stopDetail: directRes.check.detail,
        snapInfo: snapped.snapInfo,
        path: G.computeFilletedPath(directNodes, ctx.rMin, { clampForRender: true }),
      };
    }

    // AUTO-CURVE ALTERNATIVE TO DEAD STOP:
    // If straight + edge curving couldn't resolve a min_radius limit, gently flex the immediate neighbor(s)
    // away just enough so the dragged corner reaches the target while keeping r >= r_min and inside box!
    if (mode === 'auto_curve' && directRes.check.reason === 'min_radius') {
      const flexed = tryFlexNeighborsForRadius(directNodes, nodeIndex, ctx, mirrorMap);
      if (flexed) {
        return {
          nodes: flexed.nodes,
          hitStop: false,
          autoCurved: true,
          stopReason: null,
          snapInfo: snapped.snapInfo,
          path: flexed.path,
        };
      }
    }

    // DEAD STOP (or Box Boundary Stop in Auto-Curve mode):
    // Binary search along startPos -> desiredPos + smooth constraint-boundary sliding!
    const startPos = useOnCurve
      ? { x: origCurvePts[nodeIndex].x, y: origCurvePts[nodeIndex].y }
      : { x: nodesOld[nodeIndex].x, y: nodesOld[nodeIndex].y };
    const desiredPos = useOnCurve
      ? (snapActive ? (G.computeFilletedPath(directNodes, ctx.rMin, { clampForRender: true }).corners[nodeIndex].curvePt) : rawTargetPos)
      : snapped.pos;

    let lo = 0.0, hi = 1.0;
    let bestNodes = nodesOld;
    let bestPos = startPos;
    let bestAutoCurved = false;
    let stopReason = directRes.check.reason;
    let stopDetail = directRes.check.detail;

    for (let iter = 0; iter < 20; iter++) {
      const mid = (lo + hi) * 0.5;
      const pMid = {
        x: startPos.x + (desiredPos.x - startPos.x) * mid,
        y: startPos.y + (desiredPos.y - startPos.y) * mid,
      };
      const cand = buildCandAt(pMid, false);
      const r = evalWithAutoCurve(cand);
      if (r.valid) {
        lo = mid;
        bestNodes = r.nodes;
        bestPos = pMid;
        bestAutoCurved = r.autoCurved;
      } else {
        hi = mid;
        stopReason = r.check.reason;
        stopDetail = r.check.detail;
      }
    }

    // Smooth Constraint-Boundary Sliding along X, Y, ±45°, and custom wall tangents
    const rem = G.sub(desiredPos, bestPos);
    if (G.len(rem) > 0.05) {
      const slideDirs = [
        { x: 1, y: 0 }, { x: 0, y: 1 },
        { x: Math.SQRT1_2, y: Math.SQRT1_2 },
        { x: Math.SQRT1_2, y: -Math.SQRT1_2 },
      ];
      if (ctx.designSpaceEdges) {
        for (const e of ctx.designSpaceEdges) {
          if (Math.abs(e.dir.x) > 0.05 && Math.abs(e.dir.y) > 0.05) slideDirs.push(e.dir);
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
        let sNodes = bestNodes, sPos = bestPos;
        for (let iter = 0; iter < 14; iter++) {
          const sm = (sLo + sHi) * 0.5;
          const sp = {
            x: bestPos.x + (slideTarget.x - bestPos.x) * sm,
            y: bestPos.y + (slideTarget.y - bestPos.y) * sm,
          };
          const cand = buildCandAt(sp, false);
          const r = evalWithAutoCurve(cand);
          if (r.valid) {
            sLo = sm; sNodes = r.nodes; sPos = sp; bestAutoCurved = r.autoCurved;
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

    return {
      nodes: bestNodes,
      hitStop: true,
      autoCurved: bestAutoCurved,
      stopReason,
      stopDetail,
      snapInfo: null,
      path: G.computeFilletedPath(bestNodes, ctx.rMin, { clampForRender: true }),
    };
  }

  /**
   * Auto-Curve helper: when dragging corner `nodeIndex` hits `min_radius` even after curving edges,
   * gently flex immediate neighbor(s) away along the overloaded edge so the drag keeps flowing smoothly!
   */
  function tryFlexNeighborsForRadius(candNodes, nodeIndex, ctx, mirrorMap) {
    const n = candNodes.length;
    const strictCtx = { ...ctx, deadStopRadius: true, deadStopBox: true, deadStopSelfCross: true };
    let work = cloneNodes(candNodes);

    for (let step = 0; step < 12; step++) {
      const path = G.computeFilletedPath(work, ctx.rMin, { clampForRender: false });
      if (path.valid && evaluateHardConstraints(work, strictCtx).valid) {
        return { nodes: work, path };
      }
      // Push endpoints of any overloaded edge apart (keeping dragged node fixed!)
      let moved = false;
      for (const v of path.violations) {
        if (v.type !== 'min_radius_overflow') continue;
        const ei = v.edgeIndex;
        const iA = ei, iB = (ei + 1) % n;
        const overflow = Math.max(1.0, (v.required - v.available) * 0.65);
        const dir = G.normalize(G.sub(work[iB], work[iA]));
        if (G.len(dir) < 1e-4) continue;
        const pushIdx = (iA === nodeIndex) ? iB : iA;
        const sign = (pushIdx === iB) ? 1 : -1;
        const target = G.add(work[pushIdx], G.scale(dir, sign * overflow));
        work = applyVertexMove(work, pushIdx, target, ctx.symmetry, mirrorMap);
        moved = true;
      }
      if (!moved) break;
      // Also test if auto-curving makes the flexed state valid sooner!
      const ac = tryAutoCurveEdges(work, [(nodeIndex - 1 + n) % n, nodeIndex], { ...ctx, autoCurveEdges: true }, mirrorMap);
      if (ac.valid) return { nodes: ac.nodes, path: ac.check.path };
    }
    return null;
  }

  function solveSegmentDrag(nodesOld, edgeIndex, rawDelta, ctx, mirrorMap) {
    const mode = ctx.constraintMode || (ctx.deadStopRadius || ctx.deadStopBox ? 'dead_stop' : 'loose');
    const snapped = computeSegmentSnap(nodesOld, edgeIndex, rawDelta, ctx, mirrorMap);
    const desiredDelta = snapped.delta;
    const directNodes = applySegmentMove(nodesOld, edgeIndex, desiredDelta, ctx.symmetry, mirrorMap);

    if (mode === 'loose') {
      return {
        nodes: directNodes, hitStop: false, stopReason: null,
        snapInfo: snapped.snapInfo,
        path: G.computeFilletedPath(directNodes, ctx.rMin, { clampForRender: true }),
      };
    }

    const directCheck = evaluateHardConstraints(directNodes, ctx);
    if (directCheck.valid) {
      return {
        nodes: directNodes, hitStop: false, stopReason: null,
        snapInfo: snapped.snapInfo, path: directCheck.path,
      };
    }

    const startCheck = evaluateHardConstraints(nodesOld, ctx);
    if (!startCheck.valid) {
      return {
        nodes: directNodes, hitStop: true, stopReason: directCheck.reason,
        stopDetail: directCheck.detail, snapInfo: snapped.snapInfo,
        path: G.computeFilletedPath(directNodes, ctx.rMin, { clampForRender: true }),
      };
    }

    let lo = 0, hi = 1;
    let bestNodes = nodesOld;
    let bestDelta = { x: 0, y: 0 };
    let stopReason = directCheck.reason, stopDetail = directCheck.detail;

    for (let iter = 0; iter < 18; iter++) {
      const mid = (lo + hi) * 0.5;
      const dMid = { x: desiredDelta.x * mid, y: desiredDelta.y * mid };
      const cand = applySegmentMove(nodesOld, edgeIndex, dMid, ctx.symmetry, mirrorMap);
      const chk = evaluateHardConstraints(cand, ctx);
      if (chk.valid) { lo = mid; bestNodes = cand; bestDelta = dMid; }
      else { hi = mid; stopReason = chk.reason; stopDetail = chk.detail; }
    }

    const rem = G.sub(desiredDelta, bestDelta);
    for (const axisDelta of [{ x: rem.x, y: 0 }, { x: 0, y: rem.y }]) {
      if (G.len(axisDelta) < 0.05) continue;
      let sLo = 0, sHi = 1;
      for (let iter = 0; iter < 14; iter++) {
        const sm = (sLo + sHi) * 0.5;
        const dTest = { x: bestDelta.x + axisDelta.x * sm, y: bestDelta.y + axisDelta.y * sm };
        const cand = applySegmentMove(nodesOld, edgeIndex, dTest, ctx.symmetry, mirrorMap);
        if (evaluateHardConstraints(cand, ctx).valid) { sLo = sm; bestNodes = cand; bestDelta = dTest; }
        else sHi = sm;
      }
    }

    return {
      nodes: bestNodes, hitStop: true, stopReason, stopDetail, snapInfo: null,
      path: G.computeFilletedPath(bestNodes, ctx.rMin, { clampForRender: true }),
    };
  }

  // =========================================================================
  // 6. FREEHAND SKETCH SIMPLIFIER & "FIT TO REQUIREMENTS" SOLVER
  //    (Includes adding shorter bevel lines at tight/acute corners!)
  // =========================================================================

  /**
   * Ramer-Douglas-Peucker simplification for a freehand polyline.
   */
  function rdpSimplify(pts, epsilon) {
    if (pts.length <= 2) return pts.slice();
    let maxD = 0, idx = 0;
    const a = pts[0], b = pts[pts.length - 1];
    for (let i = 1; i < pts.length - 1; i++) {
      const d = G.distPointToSegment(pts[i], a, b);
      if (d > maxD) { maxD = d; idx = i; }
    }
    if (maxD > epsilon) {
      const left = rdpSimplify(pts.slice(0, idx + 1), epsilon);
      const right = rdpSimplify(pts.slice(idx), epsilon);
      return left.slice(0, -1).concat(right);
    }
    return [a, b];
  }

  /**
   * Convert a raw freehand stroke into a clean closed loop and fit it to all requirements!
   */
  function fitFreehandToClosestDesign(rawPts, ctx) {
    if (!rawPts || rawPts.length < 3) return null;

    // 1. Resample & simplify via RDP
    const eps = Math.max(5.5, ctx.lw * 0.65);
    let simp = rdpSimplify(rawPts, eps);
    if (simp.length > 2 && G.dist(simp[0], simp[simp.length - 1]) < Math.max(15, ctx.lw * 1.5)) {
      simp.pop();
    }

    // 2. If Symmetry X is ON and the user drew mostly on one side, mirror cleanly across X = 0!
    if (ctx.symmetry) {
      const allLeft = simp.every(p => p.x <= ctx.lw * 1.5);
      const allRight = simp.every(p => p.x >= -ctx.lw * 1.5);
      if ((allLeft || allRight) && simp.length >= 2) {
        const half = simp.map(p => ({ x: Math.abs(p.x) < ctx.lw * 0.8 ? 0 : p.x, y: p.y }));
        const mirrored = [];
        for (const p of half) mirrored.push({ x: p.x, y: p.y });
        for (let i = half.length - 1; i >= 0; i--) {
          if (Math.abs(half[i].x) > 0.5) mirrored.push({ x: -half[i].x, y: half[i].y });
        }
        simp = mirrored;
      } else {
        simp = enforceXSymmetry(simp, 'left');
      }
    }

    if (simp.length < 3) return null;

    // 3. Remove consecutive near-duplicates
    const clean = [];
    for (const p of simp) {
      if (clean.length === 0 || G.dist(clean[clean.length - 1], p) > ctx.lw * 0.5) {
        clean.push({ x: p.x, y: p.y });
      }
    }
    if (clean.length > 2 && G.dist(clean[0], clean[clean.length - 1]) <= ctx.lw * 0.5) clean.pop();
    if (clean.length < 3) return null;

    return fitDesignToRequirements(clean, ctx);
  }

  /**
   * Project a point `p` strictly inside the non-convex design space polygon with inset `margin`.
   */
  function projectPointInsideDesignSpace(p, dsPoly, dsEdges, margin) {
    const inside = G.pointInPolygon(p, dsPoly);
    const sd = G.signedDistanceToPolygon(p, dsPoly);
    if (inside && sd >= margin) return { x: p.x, y: p.y };

    // Find closest point on boundary and move inward by `margin`
    let bestCp = null, bestEdge = null, bestD = Infinity;
    for (const e of dsEdges) {
      const cp = G.closestPointOnSegment(p, e.a, e.b);
      if (cp.dist < bestD) { bestD = cp.dist; bestCp = cp; bestEdge = e; }
    }
    if (!bestCp || !bestEdge) return { x: 0, y: 50 };

    // Move from closest boundary point inward along edge normal
    let cand = { x: bestCp.x + bestEdge.inward.x * margin, y: bestCp.y + bestEdge.inward.y * margin };
    if (G.pointInPolygon(cand, dsPoly) && G.signedDistanceToPolygon(cand, dsPoly) >= margin * 0.85) {
      return cand;
    }
    // Fallback near a corner: pull slightly toward polygon interior centroid (0, 50)
    const center = { x: 0, y: 50 };
    const toC = G.normalize(G.sub(center, bestCp));
    for (let s = margin; s <= margin * 5; s += margin * 0.5) {
      const c2 = G.add(bestCp, G.scale(toC, s));
      if (G.pointInPolygon(c2, dsPoly) && G.signedDistanceToPolygon(c2, dsPoly) >= margin * 0.9) {
        return c2;
      }
    }
    return cand;
  }

  /**
   * Untangle self-crossing polygon edges via 2-opt reversal.
   */
  function untanglePolygon(nodes) {
    const pts = cloneNodes(nodes);
    const n = pts.length;
    if (n < 4) return pts;
    for (let pass = 0; pass < 10; pass++) {
      let swapped = false;
      for (let i = 0; i < n; i++) {
        const i2 = (i + 1) % n;
        for (let j = i + 2; j < n; j++) {
          if (i === 0 && j === n - 1) continue;
          const j2 = (j + 1) % n;
          if (G.segmentsIntersectProper(pts[i], pts[i2], pts[j], pts[j2], 1e-5)) {
            // Reverse slice [i2 .. j]
            let a = i2, b = j;
            while (a < b) {
              const tmp = pts[a]; pts[a] = pts[b]; pts[b] = tmp;
              a++; b--;
            }
            swapped = true;
          }
        }
      }
      if (!swapped) break;
    }
    return pts;
  }

  /**
   * "Snap to Nearest Valid Design" / Fit-to-Requirements Solver:
   * Repairs ANY rough, loose, or invalid closed loop into the closest valid LFAM bridge:
   * 1. Untangles self-crossings
   * 2. Projects protruding vertices/beads inside the design space (with Lw/2 clearance)
   * 3. Adds shorter bevel lines at overly sharp/acute corners so r_min fits cleanly!
   * 4. Smooths/relaxes any remaining short edges or bends
   * 5. Re-enforces X-symmetry if enabled
   */
  function fitDesignToRequirements(inputNodes, ctx) {
    const dsPoly = ctx.designSpacePoly;
    const dsEdges = ctx.designSpaceEdges;
    const margin = ctx.lw * 0.5 + 0.6;
    const rMin = ctx.rMin;

    let nodes = cloneNodes(inputNodes);
    // Clear bends initially so we start from crisp segments
    for (const nd of nodes) delete nd.bend;

    let bevelsAdded = 0;
    let clampedCount = 0;

    // 1. Untangle any self-crossings
    nodes = untanglePolygon(nodes);

    // 2. Clamp vertices inside design space with bead margin
    for (let i = 0; i < nodes.length; i++) {
      const p = nodes[i];
      const clamped = projectPointInsideDesignSpace(p, dsPoly, dsEdges, margin);
      if (G.dist(p, clamped) > 0.1) clampedCount++;
      nodes[i].x = clamped.x;
      nodes[i].y = clamped.y;
    }

    // 3. Add shorter bevel lines at overly acute corners (< 65 deg) so r_min fits without huge setbacks!
    const beveled = [];
    const n0 = nodes.length;
    for (let i = 0; i < n0; i++) {
      const prev = nodes[(i - 1 + n0) % n0];
      const curr = nodes[i];
      const next = nodes[(i + 1) % n0];
      const vIn = G.sub(prev, curr), vOut = G.sub(next, curr);
      const lIn = G.len(vIn), lOut = G.len(vOut);
      if (lIn < 1e-3 || lOut < 1e-3) continue;
      const uIn = G.scale(vIn, 1 / lIn), uOut = G.scale(vOut, 1 / lOut);
      const theta = Math.acos(G.clamp(G.dot(uIn, uOut), -1, 1));

      if (theta < (65 * Math.PI / 180) && lIn > rMin * 1.4 && lOut > rMin * 1.4) {
        // Replace sharp spike with a short bevel line segment!
        const setback = Math.min(rMin * 1.25, lIn * 0.30, lOut * 0.30);
        beveled.push({ x: curr.x + uIn.x * setback, y: curr.y + uIn.y * setback });
        beveled.push({ x: curr.x + uOut.x * setback, y: curr.y + uOut.y * setback });
        bevelsAdded++;
      } else {
        beveled.push({ x: curr.x, y: curr.y, ...(curr.radius ? { radius: curr.radius } : {}) });
      }
    }
    if (beveled.length >= 3) nodes = beveled;

    // 4. Iterative constraint-projection loop: resolve r_min edge overflows & box boundary clearance
    for (let iter = 0; iter < 18; iter++) {
      const path = G.computeFilletedPath(nodes, rMin, { clampForRender: false });
      const box = G.checkPathInsideDesignSpace(path, dsPoly, ctx.lw, 0.04);

      if (path.valid && box.inside && !G.hasCenterlineSelfIntersection(path)) {
        break;
      }

      // 4a. Collapse very short redundant edges causing overflow if removing doesn't ruin shape
      let collapsed = false;
      if (!path.valid && nodes.length > 4) {
        for (const v of path.violations) {
          if (v.type === 'min_radius_overflow' && v.available < rMin * 0.9) {
            const iA = v.edgeIndex;
            const iB = (iA + 1) % nodes.length;
            const mid = { x: (nodes[iA].x + nodes[iB].x) * 0.5, y: (nodes[iA].y + nodes[iB].y) * 0.5 };
            nodes[iA] = mid;
            nodes.splice(iB, 1);
            collapsed = true;
            break;
          }
        }
      }
      if (collapsed) continue;

      // 4b. Gently relax overloaded edges (Laplacian smoothing + edge extension)
      if (!path.valid) {
        const nextNodes = cloneNodes(nodes);
        const m = nodes.length;
        for (const v of path.violations) {
          if (v.type === 'min_radius_overflow') {
            const iA = v.edgeIndex, iB = (iA + 1) % m;
            const deficit = Math.min(rMin * 0.6, (v.required - v.available) * 0.45 + 0.5);
            const d = G.normalize(G.sub(nodes[iB], nodes[iA]));
            if (G.len(d) > 1e-4) {
              nextNodes[iA] = G.add(nextNodes[iA], G.scale(d, -deficit));
              nextNodes[iB] = G.add(nextNodes[iB], G.scale(d,  deficit));
            }
          } else if (v.type === 'sharp_fold') {
            const idx = v.index;
            const prev = nodes[(idx - 1 + m) % m];
            const next = nodes[(idx + 1) % m];
            const mid = { x: (prev.x + next.x) * 0.5, y: (prev.y + next.y) * 0.5 };
            nextNodes[idx] = { x: nodes[idx].x * 0.7 + mid.x * 0.3, y: nodes[idx].y * 0.7 + mid.y * 0.3 };
          }
        }
        nodes = nextNodes;
      }

      // 4c. Push any box-violating primitives inward
      const path2 = G.computeFilletedPath(nodes, rMin, { clampForRender: true });
      const box2 = G.checkPathInsideDesignSpace(path2, dsPoly, ctx.lw, 0.04);
      if (!box2.inside) {
        for (const vp of box2.violatingPrimitives) {
          const prim = vp.prim;
          const pushMag = Math.max(0.8, -vp.clearance + 0.6);
          const affectedIdx = prim.type === 'arc'
            ? [prim.nodeIndex]
            : [prim.edgeIndex, (prim.edgeIndex + 1) % nodes.length];
          for (const idx of affectedIdx) {
            if (idx === undefined || idx < 0 || idx >= nodes.length) continue;
            const proj = projectPointInsideDesignSpace(nodes[idx], dsPoly, dsEdges, margin + pushMag * 0.5);
            nodes[idx].x = proj.x;
            nodes[idx].y = proj.y;
          }
        }
      }

      // Re-enforce symmetry at end of pass if ON
      if (ctx.symmetry) {
        nodes = enforceXSymmetry(nodes, 'left');
      }
    }

    // 5. Final symmetry pass & snap outer corners flush to design space walls!
    if (ctx.symmetry) nodes = enforceXSymmetry(nodes, 'left');
    const snapped = autoSnapNodesToDesignSpace(nodes, {
      ...ctx,
      deadStopRadius: true,
      deadStopBox: true,
      deadStopSelfCross: true,
    });
    nodes = snapped.nodes;

    const finalPath = G.computeFilletedPath(nodes, rMin, { clampForRender: true });
    const finalBox = G.checkPathInsideDesignSpace(finalPath, dsPoly, ctx.lw, 0.05);

    return {
      nodes,
      valid: finalPath.valid && finalBox.inside,
      bevelsAdded,
      clampedCount,
      snappedCorners: snapped.snappedCount,
    };
  }

  // =========================================================================
  // 7. 3+ ADJACENT LINES HOTSPOT & SELF-OVERLAP ANALYZER
  // =========================================================================

  function analyzeBeadAdjacency(path, lw, rMin, stepoverFactor) {
    if (!path || !path.primitives || path.primitives.length === 0 || path.totalLength < 1) {
      return {
        maxAdjacentCount: 1, hasHotspotViolation: false, hasExcessiveOverlap: false,
        hotspots: [], overlaps: [], doubleWallPoints: [], doubleWallLengthMm: 0,
      };
    }

    const step = Math.max(1.8, Math.min(3.0, lw * 0.25));
    const samples = G.samplePath(path, step);
    const N = samples.length;
    const L = path.totalLength;
    const minArcSep = Math.max(lw * 2.4, Math.PI * Math.max(rMin, lw) * 0.92);
    const touchThresh = lw * 1.03;
    const touchThreshSq = touchThresh * touchThresh;
    const overlapThresh = lw * Math.min(0.70, Math.max(0.55, (stepoverFactor || 0.85) - 0.14));

    const circularArcDist = (s1, s2) => {
      const d = Math.abs(s1 - s2);
      return Math.min(d, L - d);
    };

    const rawHotspots = [];
    const rawOverlaps = [];
    const doubleWallPoints = [];
    let maxAdjacentCount = 1;

    const cellSize = Math.max(touchThresh, 4.0);
    const grid = new Map();
    for (let i = 0; i < N; i++) {
      const k = `${Math.floor(samples[i].x / cellSize)},${Math.floor(samples[i].y / cellSize)}`;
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
          const bucket = grid.get(`${cx + dx},${cy + dy}`);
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

      touchingIndices.sort((a, b) => a.s - b.s);
      const strandGap = Math.max(lw * 2.4, step * 4);
      const clusters = [[touchingIndices[0]]];
      for (let k = 1; k < touchingIndices.length; k++) {
        if (touchingIndices[k].s - touchingIndices[k - 1].s <= strandGap) {
          clusters[clusters.length - 1].push(touchingIndices[k]);
        } else {
          clusters.push([touchingIndices[k]]);
        }
      }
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

    const clusterMarkers = (pts, radius) => {
      const clusters = [];
      for (const p of pts) {
        let found = null;
        for (const c of clusters) {
          if (G.dist(p, c) <= radius) { found = c; break; }
        }
        if (found) {
          found.count++;
          found.x += (p.x - found.x) / found.count;
          found.y += (p.y - found.y) / found.count;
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
      doubleWallLengthMm: doubleWallPoints.length * step * 0.5,
    };
  }

  function autoSnapNodesToDesignSpace(nodes, ctx) {
    const mirrorMap = ctx.symmetry ? analyzeSymmetry(nodes).mirrorMap : null;
    let current = cloneNodes(nodes);
    const visited = new Set();
    let snappedCount = 0;

    for (let i = 0; i < current.length; i++) {
      if (visited.has(i)) continue;
      if (ctx.symmetry && mirrorMap && mirrorMap[i] >= 0) visited.add(mirrorMap[i]);
      visited.add(i);

      const snapCtx = {
        ...ctx,
        snapBox: true, snapStepover: false, snapAlign: false, snapGrid: false,
        snapThresholdMm: ctx.lw * 2.2,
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
    findMirroredEdgeIndex,
    enforceXSymmetry,
    applyVertexMove,
    applySegmentMove,
    applyOnCurveCornerMove,
    evaluateHardConstraints,
    tryAutoCurveEdges,
    solveCornerFlushToWall,
    solveCornerFlushToTwoWalls,
    computeVertexSnap,
    computeSegmentSnap,
    solveVertexDrag,
    solveSegmentDrag,
    rdpSimplify,
    fitFreehandToClosestDesign,
    fitDesignToRequirements,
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
