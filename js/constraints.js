/**
 * Constraint, Snapping, Locking, Freehand-Fit & Hotspot Engine for Circle-Tangent LFAM Bridges:
 * - Each corner is a circle (cx, cy, turn: +1|-1, radius?, locked?)
 * - Corners naturally bend > 180° (up to ~335°!) without singularity
 * - Snapped & locked corners STICK permanently to their exact position when other nodes move!
 * - Exact 1-step Rounded-Corner-to-Box Snap (1-wall & 2-wall corners)
 * - Exact 1-step Stepover Snap (Circle-to-Segment, Circle-to-Circle, Parallel Segment at SO = factor * Lw)
 * - Hard Dead-Stop with boundary sliding + Loose mode for sketching
 * - Freehand Sketch to Closest Fit + "Fit to Rules" (auto-inserts nodes/lines around obstacles & sharp pinches!)
 * - 3+ Adjacent Lines Hotspot & Excessive Overlap Detector
 */
(function (root) {
  'use strict';

  const G = (typeof module !== 'undefined' && module.exports)
    ? require('./geometry.js')
    : root.BridgeCAD.Geometry;

  function cloneNodes(nodes) {
    return nodes.map(n => {
      if (typeof n.cx === 'number' && typeof n.cy === 'number') {
        const c = { cx: n.cx, cy: n.cy, turn: n.turn === 1 ? 1 : -1 };
        if (typeof n.radius === 'number' && n.radius > 0) c.radius = n.radius;
        if (n.locked) c.locked = true;
        return c;
      }
      const c = { x: n.x, y: n.y };
      if (typeof n.radius === 'number' && n.radius > 0) c.radius = n.radius;
      if (n.locked) c.locked = true;
      return c;
    });
  }

  function effRadius(node, rMin) {
    return Math.max(rMin, (typeof node.radius === 'number' && node.radius > 0) ? node.radius : rMin);
  }

  // =========================================================================
  // 1. X-SYMMETRY TOPOLOGY (CIRCLE NODES)
  // =========================================================================

  function analyzeSymmetry(rawNodes, tol) {
    const eps = tol || 1.5;
    const n = rawNodes.length;
    const mirrorMap = new Array(n).fill(-1);
    const centerlineIndices = [];
    const used = new Array(n).fill(false);

    const getXY = (nd) => (typeof nd.cx === 'number' ? { x: nd.cx, y: nd.cy } : { x: nd.x, y: nd.y });

    for (let i = 0; i < n; i++) {
      const p = getXY(rawNodes[i]);
      if (Math.abs(p.x) <= eps) {
        mirrorMap[i] = i;
        used[i] = true;
        centerlineIndices.push(i);
      }
    }

    let isSymmetric = true;
    for (let i = 0; i < n; i++) {
      if (used[i]) continue;
      const pi = getXY(rawNodes[i]);
      const target = { x: -pi.x, y: pi.y };
      let bestJ = -1, bestD = Infinity;
      for (let j = i + 1; j < n; j++) {
        if (used[j]) continue;
        const d = G.dist(getXY(rawNodes[j]), target);
        if (d < bestD) { bestD = d; bestJ = j; }
      }
      if (bestJ !== -1 && bestD <= Math.max(eps * 2.5, 3.0)) {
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
    const iA = edgeIndex, iB = (edgeIndex + 1) % n;
    const mA = mirrorMap[iA], mB = mirrorMap[iB];
    if (mA < 0 || mB < 0) return -1;
    if (mA === iB && mB === iA) return edgeIndex;
    for (let e = 0; e < n; e++) {
      const en = (e + 1) % n;
      if ((e === mB && en === mA) || (e === mA && en === mB)) return e;
    }
    return -1;
  }

  /**
   * Symmetrize a circle-node closed loop cleanly across X = 0.
   */
  function enforceXSymmetry(rawNodes, keepSide, rMin) {
    const side = keepSide || 'left';
    const nodes = G.normalizeToCircleNodes(rawNodes, rMin || 10);
    const n = nodes.length;
    if (n < 3) return cloneNodes(nodes);

    const sym = analyzeSymmetry(nodes, 2.5);
    if (sym.isSymmetric) {
      const out = cloneNodes(nodes);
      const visited = new Array(n).fill(false);
      for (let i = 0; i < n; i++) {
        if (visited[i]) continue;
        const j = sym.mirrorMap[i];
        if (j === i) {
          out[i].cx = 0;
          visited[i] = true;
        } else if (j >= 0) {
          const keepIdx = (side === 'left')
            ? (out[i].cx <= out[j].cx ? i : j)
            : (out[i].cx >= out[j].cx ? i : j);
          const otherIdx = keepIdx === i ? j : i;
          const xAbs = Math.abs(out[keepIdx].cx);
          const sign = side === 'left' ? -1 : 1;
          out[keepIdx].cx = sign * xAbs;
          out[otherIdx].cx = -sign * xAbs;
          out[otherIdx].cy = out[keepIdx].cy;
          out[otherIdx].turn = out[keepIdx].turn;
          if (out[keepIdx].radius) out[otherIdx].radius = out[keepIdx].radius;
          else delete out[otherIdx].radius;
          if (out[keepIdx].locked || out[otherIdx].locked) {
            out[keepIdx].locked = true;
            out[otherIdx].locked = true;
          }
          visited[i] = true;
          visited[j] = true;
        }
      }
      return out;
    }

    // Asymmetric circle loop -> clip center polygon to half-plane and mirror!
    const poly = nodes.map(nd => ({ x: nd.cx, y: nd.cy, radius: nd.radius, locked: nd.locked }));
    const isInside = (p) => side === 'left' ? p.x <= 1e-6 : p.x >= -1e-6;
    const clipped = [];
    for (let i = 0; i < n; i++) {
      const a = poly[i], b = poly[(i + 1) % n];
      const inA = isInside(a), inB = isInside(b);
      if (inA && inB) {
        clipped.push({ ...a });
      } else if (inA && !inB) {
        clipped.push({ ...a });
        const t = (0 - a.x) / (b.x - a.x);
        clipped.push({ x: 0, y: a.y + t * (b.y - a.y) });
      } else if (!inA && inB) {
        const t = (0 - a.x) / (b.x - a.x);
        clipped.push({ x: 0, y: a.y + t * (b.y - a.y) });
      }
    }

    const clean = [];
    for (const p of clipped) {
      if (clean.length === 0 || G.dist(clean[clean.length - 1], p) > 1e-2) clean.push(p);
    }
    if (clean.length > 1 && G.dist(clean[0], clean[clean.length - 1]) < 1e-2) clean.pop();

    const zeroIdx = [];
    for (let i = 0; i < clean.length; i++) {
      if (Math.abs(clean[i].x) < 1e-2) { clean[i].x = 0; zeroIdx.push(i); }
    }

    if (zeroIdx.length >= 2) {
      let bestChain = null;
      for (let a = 0; a < zeroIdx.length; a++) {
        const start = zeroIdx[a], end = zeroIdx[(a + 1) % zeroIdx.length];
        const chain = [];
        let idx = start, guard = 0;
        while (guard++ <= clean.length) {
          chain.push(clean[idx]);
          if (idx === end) break;
          idx = (idx + 1) % clean.length;
        }
        if (chain.some(p => Math.abs(p.x) > 1.0) && (!bestChain || chain.length > bestChain.length)) {
          bestChain = chain;
        }
      }
      if (bestChain && bestChain.length >= 3) {
        const pts = [];
        for (let i = 0; i < bestChain.length; i++) pts.push({ ...bestChain[i] });
        for (let i = bestChain.length - 2; i >= 1; i--) {
          pts.push({ ...bestChain[i], x: -bestChain[i].x });
        }
        // Remove redundant collinear x=0 vertices on flat crossing chords
        const filtered = removeCollinearAxisPoints(pts);
        return assignAutoTurns(filtered.map(p => ({
          cx: p.x, cy: p.y, turn: -1,
          ...(p.radius ? { radius: p.radius } : {}),
          ...(p.locked ? { locked: true } : {}),
        })));
      }
    }
    return cloneNodes(nodes);
  }

  function removeCollinearAxisPoints(pts) {
    const out = pts.map(p => ({ ...p }));
    let changed = true;
    while (changed && out.length > 3) {
      changed = false;
      for (let i = 0; i < out.length; i++) {
        if (Math.abs(out[i].x) > 1e-3) continue;
        const prev = out[(i - 1 + out.length) % out.length];
        const next = out[(i + 1) % out.length];
        if (Math.abs(prev.y - out[i].y) < 0.5 && Math.abs(next.y - out[i].y) < 0.5 && prev.x * next.x < 0) {
          out.splice(i, 1);
          changed = true;
          break;
        }
      }
    }
    return out;
  }

  function assignAutoTurns(circleNodes) {
    const n = circleNodes.length;
    const out = cloneNodes(circleNodes);
    for (let i = 0; i < n; i++) {
      const prev = out[(i - 1 + n) % n];
      const curr = out[i];
      const next = out[(i + 1) % n];
      const cr = (curr.cx - prev.cx) * (next.cy - curr.cy) - (curr.cy - prev.cy) * (next.cx - curr.cx);
      out[i].turn = cr >= 0 ? 1 : -1;
    }
    return out;
  }

  /**
   * Reconcile UNLOCKED corner turn signs smoothly across 0° (straight line) while PRESERVING >180° wraps!
   * - LOCKED corners NEVER flip their turn sign!
   * - Only flips an unlocked corner when it genuinely crosses flat 0° (prevDeg < 35° -> currDeg > 325°).
   */
  function reconcileTurns(prevNodes, candNodes, indicesToCheck, rMin) {
    const prevPath = G.computeFilletedPath(prevNodes, rMin, { clampForRender: true });
    const candPath = G.computeFilletedPath(candNodes, rMin, { clampForRender: true });
    const out = cloneNodes(candNodes);
    let flipped = false;

    for (const idx of indicesToCheck) {
      if (idx < 0 || idx >= out.length) continue;
      if (out[idx].locked) continue; // Locked corners NEVER flip!
      const pc = prevPath.corners[idx];
      const cc = candPath.corners[idx];
      if (!pc || !cc || pc.degenerate || cc.degenerate) continue;
      const prevDeg = Math.abs(pc.sweep) * 180 / Math.PI;
      const currDeg = Math.abs(cc.sweep) * 180 / Math.PI;
      if (prevDeg < 35 && currDeg > 325) {
        out[idx].turn = out[idx].turn === 1 ? -1 : 1;
        flipped = true;
      }
    }
    return flipped ? out : candNodes;
  }

  function applyCircleMove(nodes, nodeIndex, newCenter, symmetry, mirrorMap, rMin) {
    if (nodes[nodeIndex] && nodes[nodeIndex].locked) return null;
    const m = symmetry && mirrorMap ? mirrorMap[nodeIndex] : -1;
    if (symmetry && m >= 0 && nodes[m] && nodes[m].locked) return null;

    const next = cloneNodes(nodes);
    if (symmetry && m === nodeIndex) {
      next[nodeIndex].cx = 0;
      next[nodeIndex].cy = newCenter.y;
    } else {
      next[nodeIndex].cx = newCenter.x;
      next[nodeIndex].cy = newCenter.y;
      if (symmetry && m >= 0 && m !== nodeIndex) {
        next[m].cx = -newCenter.x;
        next[m].cy = newCenter.y;
      }
    }

    if (rMin) {
      const n = next.length;
      const checkSet = new Set([nodeIndex, (nodeIndex - 1 + n) % n, (nodeIndex + 1) % n]);
      if (symmetry && m >= 0) {
        checkSet.add(m);
        checkSet.add((m - 1 + n) % n);
        checkSet.add((m + 1) % n);
      }
      return reconcileTurns(nodes, next, checkSet, rMin);
    }
    return next;
  }

  function applySegmentMove(nodes, edgeIndex, delta, symmetry, mirrorMap) {
    const n = nodes.length;
    const iA = edgeIndex, iB = (edgeIndex + 1) % n;
    const checkIndices = new Set([iA, iB]);
    if (symmetry && mirrorMap) {
      if (mirrorMap[iA] >= 0) checkIndices.add(mirrorMap[iA]);
      if (mirrorMap[iB] >= 0) checkIndices.add(mirrorMap[iB]);
    }
    for (const idx of checkIndices) {
      if (nodes[idx] && nodes[idx].locked) return null; // Locked corner blocks segment shift!
    }

    const next = cloneNodes(nodes);
    if (!symmetry || !mirrorMap) {
      next[iA].cx += delta.x; next[iA].cy += delta.y;
      next[iB].cx += delta.x; next[iB].cy += delta.y;
      return next;
    }

    const mA = mirrorMap[iA], mB = mirrorMap[iB];
    if (mA === iB && mB === iA) {
      next[iA].cy += delta.y;
      next[iB].cy += delta.y;
      return next;
    }

    const moved = new Set();
    const moveOne = (idx, dx, dy) => {
      if (moved.has(idx)) return;
      moved.add(idx);
      const mir = mirrorMap[idx];
      if (mir === idx) {
        next[idx].cx = 0; next[idx].cy += dy;
      } else {
        next[idx].cx += dx; next[idx].cy += dy;
        if (mir >= 0 && !moved.has(mir)) {
          moved.add(mir);
          next[mir].cx -= dx; next[mir].cy += dy;
        }
      }
    };
    moveOne(iA, delta.x, delta.y);
    moveOne(iB, delta.x, delta.y);
    return next;
  }

  // =========================================================================
  // 2. HARD CONSTRAINT EVALUATION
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
  // 3. EXACT 1-STEP SNAPPING FOR CIRCLE-TANGENT CORNERS
  //    Because each corner IS circle (C_i, R_i), snapping is 100% EXACT & STICKS FOREVER!
  // =========================================================================

  /**
   * Exact 1-step flush snap of circle (C_i, R_i)'s outer bead to a single design space wall.
   */
  function solveCircleFlushToWall(center, R, wallEdge, lw, isCenterline) {
    const outerR = R + lw / 2;
    const n = wallEdge.inward;
    const m = wallEdge.outward;
    if (isCenterline && Math.abs(n.y) < 0.1) return null;

    const gap = G.dot(G.sub(center, wallEdge.a), n) - outerR;
    let snapped;
    if (isCenterline) {
      snapped = { x: 0, y: center.y - gap / n.y };
    } else {
      snapped = { x: center.x + gap * m.x, y: center.y + gap * m.y };
    }
    const contact = { x: snapped.x + outerR * m.x, y: snapped.y + outerR * m.y };
    const proj = G.dot(G.sub(contact, wallEdge.a), wallEdge.dir);
    if (proj < -lw * 0.5 || proj > wallEdge.length + lw * 0.5) return null;
    return { center: snapped, contact, wallEdge };
  }

  /**
   * Exact 1-step 2x2 closed-form flush snap of circle (C_i, R_i)'s outer bead to TWO walls simultaneously!
   */
  function solveCircleFlushToTwoWalls(center, R, e1, e2, lw) {
    const det = G.cross(e1.inward, e2.inward);
    if (Math.abs(det) < 0.15) return null;
    const outerR = R + lw / 2;
    const g1 = G.dot(G.sub(center, e1.a), e1.inward) - outerR;
    const g2 = G.dot(G.sub(center, e2.a), e2.inward) - outerR;
    const n1 = e1.inward, n2 = e2.inward;
    const dx = (-g1 * n2.y - (-g2) * n1.y) / det;
    const dy = (n1.x * (-g2) - n2.x * (-g1)) / det;
    const snapped = { x: center.x + dx, y: center.y + dy };
    const c1 = { x: snapped.x + outerR * e1.outward.x, y: snapped.y + outerR * e1.outward.y };
    const c2 = { x: snapped.x + outerR * e2.outward.x, y: snapped.y + outerR * e2.outward.y };
    const p1 = G.dot(G.sub(c1, e1.a), e1.dir);
    const p2 = G.dot(G.sub(c2, e2.a), e2.dir);
    if (p1 < -lw || p1 > e1.length + lw || p2 < -lw || p2 > e2.length + lw) return null;
    return { center: snapped, contacts: [c1, c2] };
  }

  function computeCircleSnap(baseNodes, nodeIndex, rawCenter, ctx, mirrorMap) {
    const snapDist = ctx.snapThresholdMm || 8.0;
    const isCenterline = ctx.symmetry && mirrorMap && mirrorMap[nodeIndex] === nodeIndex;
    const candC = isCenterline ? { x: 0, y: rawCenter.y } : { x: rawCenter.x, y: rawCenter.y };
    const R = effRadius(baseNodes[nodeIndex], ctx.rMin);
    const outerR = R + ctx.lw / 2;

    const bestSnaps = [];
    const addSnap = (priority, distErr, center, snapInfo) => {
      if (!center || !Number.isFinite(center.x) || !Number.isFinite(center.y)) return;
      if (G.dist(center, candC) > snapDist * 2.5) return;
      bestSnaps.push({ priority, distErr, center, snapInfo });
    };

    // A. Rounded corner outer bead flush to box wall(s)
    if (ctx.snapBox && ctx.designSpaceEdges && ctx.designSpaceEdges.length > 0) {
      const nearWalls = [];
      for (const edge of ctx.designSpaceEdges) {
        const gap = G.dot(G.sub(candC, edge.a), edge.inward) - outerR;
        if (Math.abs(gap) <= snapDist * 1.4) {
          nearWalls.push({ edge, absGap: Math.abs(gap) });
        }
      }
      nearWalls.sort((a, b) => a.absGap - b.absGap);

      if (nearWalls.length >= 2 && !isCenterline) {
        const two = solveCircleFlushToTwoWalls(candC, R, nearWalls[0].edge, nearWalls[1].edge, ctx.lw);
        if (two && G.dist(two.center, candC) <= snapDist * 2.0) {
          addSnap(1, G.dist(two.center, candC), two.center, {
            type: 'box-corner', label: 'CORNER FLUSH TO BOX', contacts: two.contacts,
          });
        }
      }
      for (const nw of nearWalls.slice(0, 3)) {
        const one = solveCircleFlushToWall(candC, R, nw.edge, ctx.lw, isCenterline);
        if (one && G.dist(one.center, candC) <= snapDist * 1.6) {
          addSnap(2, G.dist(one.center, candC), one.center, {
            type: 'box-edge', label: 'ROUNDED EDGE FLUSH', contacts: [one.contact], wallEdge: nw.edge,
          });
        }
      }
    }

    // B. Exact Stepover Snap (SO = stepoverFactor * Lw)
    if (ctx.snapStepover) {
      const targetSO = ctx.stepoverFactor * ctx.lw;
      const n = baseNodes.length;
      const probeNodes = applyCircleMove(baseNodes, nodeIndex, candC, ctx.symmetry, mirrorMap, ctx.rMin);
      const probePath = probeNodes ? G.computeFilletedPath(probeNodes, ctx.rMin, { clampForRender: true }) : null;

      if (probePath) {
        const prevEdge = (nodeIndex - 1 + n) % n;
        const nextEdge = nodeIndex;
        const mirrorIdx = (ctx.symmetry && mirrorMap) ? mirrorMap[nodeIndex] : -1;

        // B1. Circle to Non-Adjacent Straight Segment at exact distance R + SO
        for (const prim of probePath.primitives) {
          if (prim.type !== 'line') continue;
          if (prim.edgeIndex === prevEdge || prim.edgeIndex === nextEdge) continue;
          const cp = G.closestPointOnSegment(candC, prim.a, prim.b);
          if (cp.dist < 1e-4) continue;
          const clGap = cp.dist - R;
          if (Math.abs(clGap - targetSO) <= snapDist * 1.25) {
            const u = { x: (cp.x - candC.x) / cp.dist, y: (cp.y - candC.y) / cp.dist };
            const err = clGap - targetSO;
            const snapped = isCenterline
              ? (Math.abs(u.y) > 0.2 ? { x: 0, y: candC.y + err / u.y } : null)
              : { x: candC.x + err * u.x, y: candC.y + err * u.y };
            if (snapped) {
              addSnap(3, Math.abs(err), snapped, {
                type: 'stepover-arc-seg',
                label: `STEPOVER ${(ctx.stepoverFactor * 100).toFixed(0)}% (${targetSO.toFixed(1)} mm)`,
                guide: { from: { x: snapped.x + R * u.x, y: snapped.y + R * u.y }, to: { x: cp.x, y: cp.y } },
              });
            }
          }
        }

        // B2. Circle to Non-Adjacent Circle back-to-back at exact distance R_i + R_j + SO
        for (let j = 0; j < n; j++) {
          if (j === nodeIndex) continue;
          const stepDiff = Math.min(Math.abs(j - nodeIndex), n - Math.abs(j - nodeIndex));
          if (stepDiff <= 1 && j !== mirrorIdx) continue;
          const other = probeNodes[j];
          const rOther = effRadius(other, ctx.rMin);
          const dC = Math.hypot(other.cx - candC.x, other.cy - candC.y);
          if (dC < 1e-4) continue;
          const clGap = dC - R - rOther;
          if (Math.abs(clGap - targetSO) <= snapDist * 1.25) {
            const u = { x: (other.cx - candC.x) / dC, y: (other.cy - candC.y) / dC };
            const err = clGap - targetSO;
            const factor = (ctx.symmetry && mirrorIdx === j) ? 0.5 : 1.0;
            const snapped = isCenterline
              ? (Math.abs(u.y) > 0.2 ? { x: 0, y: candC.y + err / u.y } : null)
              : { x: candC.x + err * u.x * factor, y: candC.y + err * u.y * factor };
            if (snapped) {
              addSnap(3, Math.abs(err), snapped, {
                type: 'stepover-arc-arc',
                label: `ARC STEPOVER (${targetSO.toFixed(1)} mm)`,
                guide: {
                  from: { x: snapped.x + R * u.x, y: snapped.y + R * u.y },
                  to: { x: other.cx - rOther * u.x, y: other.cy - rOther * u.y },
                },
              });
            }
          }
        }
      }
    }

    // C. Axis & Neighbor Circle Alignment
    if (ctx.snapAlign !== false && !isCenterline) {
      const n = baseNodes.length;
      const prev = baseNodes[(nodeIndex - 1 + n) % n];
      const next = baseNodes[(nodeIndex + 1) % n];
      const alignDist = snapDist * 0.65;
      let sx = candC.x, sy = candC.y;
      let snappedX = false, snappedY = false;
      const guides = [];

      if (Math.abs(candC.x) <= alignDist) {
        sx = 0; snappedX = true;
        guides.push({ a: { x: 0, y: candC.y - 40 }, b: { x: 0, y: candC.y + 40 } });
      } else {
        for (const nb of [prev, next]) {
          if (Math.abs(candC.x - nb.cx) <= alignDist) {
            sx = nb.cx; snappedX = true;
            guides.push({ a: { x: nb.cx, y: nb.cy }, b: { x: sx, y: sy } });
            break;
          }
        }
      }
      for (const nb of [prev, next]) {
        if (Math.abs(candC.y - nb.cy) <= alignDist) {
          sy = nb.cy; snappedY = true;
          guides.push({ a: { x: nb.cx, y: nb.cy }, b: { x: sx, y: sy } });
          break;
        }
      }
      if (snappedX || snappedY) {
        addSnap(5, G.dist({ x: sx, y: sy }, candC), { x: sx, y: sy }, {
          type: 'align',
          label: snappedX && snappedY ? 'ORTHO ALIGN' : (snappedX ? 'VERTICAL ALIGN' : 'HORIZONTAL ALIGN'),
          guides,
        });
      }
    }

    // D. Grid Snap
    if (ctx.snapGrid && ctx.gridStepMm > 0) {
      const g = ctx.gridStepMm;
      const gx = isCenterline ? 0 : Math.round(candC.x / g) * g;
      const gy = Math.round(candC.y / g) * g;
      addSnap(8, G.dist({ x: gx, y: gy }, candC), { x: gx, y: gy }, { type: 'grid', label: `GRID ${g} mm` });
    }

    if (bestSnaps.length === 0) return { center: candC, snapInfo: null };

    bestSnaps.sort((a, b) => (a.priority !== b.priority) ? (a.priority - b.priority) : (a.distErr - b.distErr));
    const loose = ctx.looseMode || (!ctx.deadStopRadius && !ctx.deadStopBox);

    for (const s of bestSnaps) {
      const cand = applyCircleMove(baseNodes, nodeIndex, s.center, ctx.symmetry, mirrorMap, ctx.rMin);
      if (!cand) continue;
      if (loose || evaluateHardConstraints(cand, ctx).valid) {
        return { center: s.center, snapInfo: s.snapInfo };
      }
    }
    return { center: candC, snapInfo: null };
  }

  function computeSegmentSnap(baseNodes, edgeIndex, rawDelta, ctx, mirrorMap) {
    const snapDist = ctx.snapThresholdMm || 8.0;
    const n = baseNodes.length;
    const iA = edgeIndex, iB = (edgeIndex + 1) % n;
    const movedNodes = applySegmentMove(baseNodes, edgeIndex, rawDelta, ctx.symmetry, mirrorMap);
    if (!movedNodes) return { delta: { x: 0, y: 0 }, snapInfo: null };

    const movedPath = G.computeFilletedPath(movedNodes, ctx.rMin, { clampForRender: true });
    const segPrim = movedPath.primitives.find(p => p.type === 'line' && p.edgeIndex === edgeIndex);
    if (!segPrim) return { delta: rawDelta, snapInfo: null };

    const a = segPrim.a, b = segPrim.b;
    const dir = G.normalize(G.sub(b, a));
    if (G.len(dir) < 1e-4) return { delta: rawDelta, snapInfo: null };
    const normal = { x: -dir.y, y: dir.x };
    const halfW = ctx.lw / 2;
    const candidates = [];

    if (ctx.snapBox && ctx.designSpaceEdges) {
      for (const wall of ctx.designSpaceEdges) {
        if (Math.abs(G.dot(dir, wall.dir)) > 0.992) {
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
      for (const other of movedPath.primitives) {
        if (other.type !== 'line' || other.edgeIndex === edgeIndex) continue;
        const j = other.edgeIndex, jNext = (j + 1) % n;
        if (j === iB || jNext === iA) continue;
        const dir2 = G.normalize(G.sub(other.b, other.a));
        if (Math.abs(G.dot(dir, dir2)) > 0.98) {
          const signedPerp = G.dot(G.sub(a, other.a), normal);
          const absPerp = Math.abs(signedPerp);
          if (Math.abs(absPerp - targetSO) <= snapDist * 1.2) {
            const sign = signedPerp >= 0 ? 1 : -1;
            const shift = G.scale(normal, sign * targetSO - signedPerp);
            const midA = { x: (a.x + b.x) * 0.5 + shift.x, y: (a.y + b.y) * 0.5 + shift.y };
            const cp = G.closestPointOnSegment(midA, other.a, other.b);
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
    const loose = ctx.looseMode || (!ctx.deadStopRadius && !ctx.deadStopBox);
    for (const c of candidates) {
      const candNodes = applySegmentMove(baseNodes, edgeIndex, c.delta, ctx.symmetry, mirrorMap);
      if (candNodes && (loose || evaluateHardConstraints(candNodes, ctx).valid)) {
        return { delta: c.delta, snapInfo: c.snapInfo };
      }
    }
    return { delta: rawDelta, snapInfo: null };
  }

  // =========================================================================
  // 4. HARD DEAD-STOP & LOOSE DRAG SOLVER (RESPECTING LOCKED NODES!)
  // =========================================================================

  /**
   * Drag corner circle `nodeIndex` to desired circle center `rawTargetCenter`.
   * Because the user drags the ON-CURVE point by (dx, dy), `rawTargetCenter = origCenter + (dx, dy)`.
   * All OTHER corners' circles stay 100% FIXED where snapped/locked!
   */
  function solveVertexDrag(nodesOld, nodeIndex, rawTargetCenter, ctx, mirrorMap) {
    // Respect locked nodes!
    const m = ctx.symmetry && mirrorMap ? mirrorMap[nodeIndex] : -1;
    if (nodesOld[nodeIndex].locked || (ctx.symmetry && m >= 0 && nodesOld[m].locked)) {
      return {
        nodes: nodesOld,
        hitStop: true,
        stopReason: 'locked',
        stopDetail: 'Corner is locked (press L or click Unlock to move)',
        snapInfo: null,
        path: G.computeFilletedPath(nodesOld, ctx.rMin, { clampForRender: true }),
      };
    }

    const snapped = computeCircleSnap(nodesOld, nodeIndex, rawTargetCenter, ctx, mirrorMap);
    const desiredCenter = snapped.center;
    const directNodes = applyCircleMove(nodesOld, nodeIndex, desiredCenter, ctx.symmetry, mirrorMap, ctx.rMin);

    if (ctx.looseMode || (!ctx.deadStopRadius && !ctx.deadStopBox)) {
      return {
        nodes: directNodes,
        hitStop: false,
        stopReason: null,
        snapInfo: snapped.snapInfo,
        path: G.computeFilletedPath(directNodes, ctx.rMin, { clampForRender: true }),
      };
    }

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

    // If starting state is already invalid, let user move freely to fix it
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

    // Binary search along startCenter -> desiredCenter (22 iterations)
    const startCenter = { x: nodesOld[nodeIndex].cx, y: nodesOld[nodeIndex].cy };
    let lo = 0.0, hi = 1.0;
    let bestNodes = nodesOld;
    let bestCenter = startCenter;
    let stopReason = directCheck.reason;
    let stopDetail = directCheck.detail;

    for (let iter = 0; iter < 22; iter++) {
      const mid = (lo + hi) * 0.5;
      const cMid = {
        x: startCenter.x + (desiredCenter.x - startCenter.x) * mid,
        y: startCenter.y + (desiredCenter.y - startCenter.y) * mid,
      };
      const cand = applyCircleMove(nodesOld, nodeIndex, cMid, ctx.symmetry, mirrorMap, ctx.rMin);
      const chk = evaluateHardConstraints(cand, ctx);
      if (chk.valid) {
        lo = mid; bestNodes = cand; bestCenter = cMid;
      } else {
        hi = mid; stopReason = chk.reason; stopDetail = chk.detail;
      }
    }

    // Smooth constraint-boundary sliding along X, Y, ±45°, and custom trapezoid wall tangents
    const rem = G.sub(desiredCenter, bestCenter);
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
      let slidBestC = bestCenter, slidBestNodes = bestNodes, slidBestDist = G.dist(bestCenter, desiredCenter);
      for (const d of slideDirs) {
        const proj = G.dot(rem, d);
        if (Math.abs(proj) < 0.05) continue;
        const slideTgt = G.add(bestCenter, G.scale(d, proj));
        let sLo = 0, sHi = 1, sNodes = bestNodes, sC = bestCenter;
        for (let iter = 0; iter < 15; iter++) {
          const sm = (sLo + sHi) * 0.5;
          const sc = { x: bestCenter.x + (slideTgt.x - bestCenter.x) * sm, y: bestCenter.y + (slideTgt.y - bestCenter.y) * sm };
          const cand = applyCircleMove(nodesOld, nodeIndex, sc, ctx.symmetry, mirrorMap, ctx.rMin);
          if (evaluateHardConstraints(cand, ctx).valid) { sLo = sm; sNodes = cand; sC = sc; }
          else sHi = sm;
        }
        const dTo = G.dist(sC, desiredCenter);
        if (dTo < slidBestDist - 1e-3) { slidBestDist = dTo; slidBestC = sC; slidBestNodes = sNodes; }
      }
      bestCenter = slidBestC;
      bestNodes = slidBestNodes;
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

  function solveSegmentDrag(nodesOld, edgeIndex, rawDelta, ctx, mirrorMap) {
    const testUnlock = applySegmentMove(nodesOld, edgeIndex, { x: 0, y: 0 }, ctx.symmetry, mirrorMap);
    if (!testUnlock) {
      return {
        nodes: nodesOld,
        hitStop: true,
        stopReason: 'locked',
        stopDetail: 'Segment touches a locked corner',
        snapInfo: null,
        path: G.computeFilletedPath(nodesOld, ctx.rMin, { clampForRender: true }),
      };
    }

    const snapped = computeSegmentSnap(nodesOld, edgeIndex, rawDelta, ctx, mirrorMap);
    const desiredDelta = snapped.delta;
    const directNodes = applySegmentMove(nodesOld, edgeIndex, desiredDelta, ctx.symmetry, mirrorMap);

    if (ctx.looseMode || (!ctx.deadStopRadius && !ctx.deadStopBox)) {
      return {
        nodes: directNodes, hitStop: false, stopReason: null, snapInfo: snapped.snapInfo,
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

    let lo = 0, hi = 1, bestNodes = nodesOld, bestDelta = { x: 0, y: 0 };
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
  // 5. FREEHAND SKETCH TO CLOSEST FIT & "FIT TO RULES" (WITH AUTO-ADDED NODES!)
  // =========================================================================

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

  function projectPointInsideDesignSpace(p, dsPoly, dsEdges, margin) {
    const inside = G.pointInPolygon(p, dsPoly);
    const sd = G.signedDistanceToPolygon(p, dsPoly);
    if (inside && sd >= margin) return { x: p.x, y: p.y };

    let bestCp = null, bestEdge = null, bestD = Infinity;
    for (const e of dsEdges) {
      const cp = G.closestPointOnSegment(p, e.a, e.b);
      if (cp.dist < bestD) { bestD = cp.dist; bestCp = cp; bestEdge = e; }
    }
    if (!bestCp || !bestEdge) return { x: 0, y: 50 };

    const cand = { x: bestCp.x + bestEdge.inward.x * margin, y: bestCp.y + bestEdge.inward.y * margin };
    if (G.pointInPolygon(cand, dsPoly) && G.signedDistanceToPolygon(cand, dsPoly) >= margin * 0.85) {
      return cand;
    }
    const center = { x: 0, y: 55 };
    const toC = G.normalize(G.sub(center, bestCp));
    for (let s = margin; s <= margin * 6; s += margin * 0.4) {
      const c2 = G.add(bestCp, G.scale(toC, s));
      if (G.pointInPolygon(c2, dsPoly) && G.signedDistanceToPolygon(c2, dsPoly) >= margin * 0.9) return c2;
    }
    return cand;
  }

  /**
   * Untangle self-crossing polygon edges via 2-opt reversal so scribbles become clean simple loops.
   */
  function untanglePolygonPoints(pts) {
    const out = pts.map(p => ({ x: p.x, y: p.y }));
    const n = out.length;
    if (n < 4) return out;
    for (let pass = 0; pass < 14; pass++) {
      let swapped = false;
      for (let i = 0; i < n; i++) {
        const i2 = (i + 1) % n;
        for (let j = i + 2; j < n; j++) {
          if (i === 0 && j === n - 1) continue;
          const j2 = (j + 1) % n;
          if (G.segmentsIntersectProper(out[i], out[i2], out[j], out[j2], 1e-5)) {
            let a = i2, b = j;
            while (a < b) {
              const tmp = out[a]; out[a] = out[b]; out[b] = tmp;
              a++; b--;
            }
            swapped = true;
          }
        }
      }
      if (!swapped) break;
    }
    return out;
  }

  /**
   * Clean a simplified freehand polygon before converting to circle-tangent nodes:
   * - Removes crossings (2-opt untangle)
   * - Removes micro-segments & spikes shorter than minSpacing so opposite-turn circles never collide
   * - Removes nearly collinear redundant points
   */
  function cleanFreehandPolygon(rawPts, minSpacing) {
    let pts = untanglePolygonPoints(rawPts);
    for (let pass = 0; pass < 4; pass++) {
      // Remove consecutive points closer than minSpacing
      const dedup = [];
      for (const p of pts) {
        if (dedup.length === 0 || G.dist(dedup[dedup.length - 1], p) >= minSpacing) {
          dedup.push(p);
        }
      }
      if (dedup.length > 3 && G.dist(dedup[0], dedup[dedup.length - 1]) < minSpacing) {
        dedup.pop();
      }
      if (dedup.length < 3) break;

      // Remove nearly-collinear points (angle > 168°) or hairpin spikes (angle < 22°)
      const pruned = [];
      const m = dedup.length;
      for (let i = 0; i < m; i++) {
        const prev = dedup[(i - 1 + m) % m];
        const curr = dedup[i];
        const next = dedup[(i + 1) % m];
        const u1 = G.normalize(G.sub(prev, curr));
        const u2 = G.normalize(G.sub(next, curr));
        const theta = Math.acos(G.clamp(G.dot(u1, u2), -1, 1));
        if (m - (m - pruned.length) > 3 && (theta > (168 * Math.PI / 180) || theta < (22 * Math.PI / 180))) {
          continue;
        }
        pruned.push(curr);
      }
      pts = untanglePolygonPoints(pruned.length >= 3 ? pruned : dedup);
    }
    return pts;
  }

  function fitFreehandToClosestDesign(rawPts, ctx) {
    if (!rawPts || rawPts.length < 3) return null;
    // Freehand resolution: lower epsilon => more nodes & finer detail; higher epsilon => fewer smoother nodes
    const eps = (typeof ctx.freehandEpsilonMm === 'number' && ctx.freehandEpsilonMm > 0.5)
      ? ctx.freehandEpsilonMm
      : Math.max(5.5, ctx.lw * 0.65);
    let simp = rdpSimplify(rawPts, eps);
    if (simp.length > 2 && G.dist(simp[0], simp[simp.length - 1]) < Math.max(12, eps * 1.6)) simp.pop();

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
      }
    }

    // Untangle crossings & enforce minimum vertex spacing so scribbles never turn into 270° pretzels!
    const minSpacing = Math.max(ctx.rMin * 1.35, ctx.lw * 1.25, eps * 1.1);
    const clean = cleanFreehandPolygon(simp, minSpacing);
    if (clean.length < 3) return null;

    // Clamp polygon vertices safely inside design space BEFORE computing circle centers
    const margin = ctx.lw * 0.5 + 0.8;
    const clampedPoly = clean.map(p => projectPointInsideDesignSpace(p, ctx.designSpacePoly, ctx.designSpaceEdges, margin));
    const simpleClamped = untanglePolygonPoints(clampedPoly);

    let cNodes = G.polygonToCircleNodes(simpleClamped, ctx.rMin);
    if (ctx.symmetry) cNodes = enforceXSymmetry(cNodes, 'left', ctx.rMin);
    return fitDesignToRequirements(cNodes, ctx);
  }

  /**
   * Snap any rough / loose / invalid closed loop to the NEAREST valid design:
   * - Respects all LOCKED corners (locked corners NEVER move!)
   * - Projects unlocked corner circles strictly inside design space (clearance = R + Lw/2)
   * - AUTO-INSERTS helper nodes & lines wherever a straight segment clips a reflex box corner (like trapezoid shelf!)
   * - Separates conflicting circles where D < |deltaR| or excessive wrap (>320°)
   * - Snaps near-wall unlocked rounded corners flush to the design space box!
   */
  function fitDesignToRequirements(rawNodes, ctx) {
    const dsPoly = ctx.designSpacePoly;
    const dsEdges = ctx.designSpaceEdges;
    const rMin = ctx.rMin;
    const halfW = ctx.lw / 2;

    let nodes = cloneNodes(G.normalizeToCircleNodes(rawNodes, rMin));
    let nodesAdded = 0;
    let movedCount = 0;

    // 1. Project every UNLOCKED circle center inside design space with margin R + Lw/2 + 0.3
    for (let i = 0; i < nodes.length; i++) {
      if (nodes[i].locked) continue;
      const R = effRadius(nodes[i], rMin);
      const reqMargin = R + halfW + 0.25;
      const p = { x: nodes[i].cx, y: nodes[i].cy };
      const proj = projectPointInsideDesignSpace(p, dsPoly, dsEdges, reqMargin);
      if (G.dist(p, proj) > 0.1) movedCount++;
      nodes[i].cx = proj.x;
      nodes[i].cy = proj.y;
    }

    // 2. Auto-insert helper corner nodes wherever a straight bitangent clips a reflex corner / exits box!
    for (let addPass = 0; addPass < 4; addPass++) {
      const path = G.computeFilletedPath(nodes, rMin, { clampForRender: true });
      const box = G.checkPathInsideDesignSpace(path, dsPoly, ctx.lw, 0.05);
      if (box.inside) break;

      const badLine = box.violatingPrimitives.find(v => v.prim.type === 'line');
      if (!badLine) break;
      const ei = badLine.prim.edgeIndex;
      const mid = { x: (badLine.prim.a.x + badLine.prim.b.x) * 0.5, y: (badLine.prim.a.y + badLine.prim.b.y) * 0.5 };
      const safeMid = projectPointInsideDesignSpace(mid, dsPoly, dsEdges, rMin + halfW + 1.2);

      // Determine turn sign for newly inserted helper corner
      const iA = ei, iB = (ei + 1) % nodes.length;
      const cr = (safeMid.x - nodes[iA].cx) * (nodes[iB].cy - safeMid.y) - (safeMid.y - nodes[iA].cy) * (nodes[iB].cx - safeMid.x);
      const newCorner = { cx: safeMid.x, cy: safeMid.y, turn: cr >= 0 ? 1 : -1 };

      if (ctx.symmetry) {
        const sym = analyzeSymmetry(nodes, 2.5);
        const mirEdge = findMirroredEdgeIndex(ei, nodes.length, sym.mirrorMap);
        const mirCorner = { cx: -safeMid.x, cy: safeMid.y, turn: newCorner.turn };
        if (mirEdge >= 0 && mirEdge !== ei) {
          if (mirEdge > ei) {
            nodes.splice(mirEdge + 1, 0, mirCorner);
            nodes.splice(ei + 1, 0, newCorner);
          } else {
            nodes.splice(ei + 1, 0, newCorner);
            nodes.splice(mirEdge + 1, 0, mirCorner);
          }
          nodesAdded += 2;
        } else {
          nodes.splice(ei + 1, 0, { cx: 0, cy: safeMid.y, turn: newCorner.turn });
          nodesAdded += 1;
        }
      } else {
        nodes.splice(ei + 1, 0, newCorner);
        nodesAdded += 1;
      }
    }

    // 3. Iterative relaxation: separate circles that violate bitangent minD or excessive wrap,
    //    and re-project any unlocked circle whose arc pokes out of design space!
    for (let iter = 0; iter < 24; iter++) {
      const path = G.computeFilletedPath(nodes, rMin, { clampForRender: false });
      const box = G.checkPathInsideDesignSpace(path, dsPoly, ctx.lw, 0.05);
      if (path.valid && box.inside && !G.hasCenterlineSelfIntersection(path)) break;

      let changed = false;

      // 3a. Fix min_radius_overflow (circles too close for internal/external bitangent)
      for (const v of path.violations) {
        if (v.type === 'min_radius_overflow') {
          const iA = v.edgeIndex, iB = (iA + 1) % nodes.length;
          const a = nodes[iA], b = nodes[iB];
          const dx = b.cx - a.cx, dy = b.cy - a.cy;
          const D = Math.hypot(dx, dy);
          const ux = D > 1e-4 ? dx / D : 1, uy = D > 1e-4 ? dy / D : 0;
          const need = (v.required - D) + 0.8;
          if (!a.locked && !b.locked) {
            a.cx -= ux * need * 0.5; a.cy -= uy * need * 0.5;
            b.cx += ux * need * 0.5; b.cy += uy * need * 0.5;
            changed = true;
          } else if (!a.locked) {
            a.cx -= ux * need; a.cy -= uy * need; changed = true;
          } else if (!b.locked) {
            b.cx += ux * need; b.cy += uy * need; changed = true;
          }
        } else if (v.type === 'excessive_wrap') {
          const idx = v.index;
          if (!nodes[idx].locked) {
            const cor = path.corners[idx];
            // If wrapped >270° (flipped over), restore turn sign; if 220°..270°, nudge circle gently toward neighbors to open bend!
            if (cor && cor.sweepDeg > 270) {
              nodes[idx].turn = nodes[idx].turn === 1 ? -1 : 1;
              changed = true;
            } else {
              const prev = nodes[(idx - 1 + nodes.length) % nodes.length];
              const next = nodes[(idx + 1) % nodes.length];
              const mid = { x: (prev.cx + next.cx) * 0.5, y: (prev.cy + next.cy) * 0.5 };
              nodes[idx].cx = nodes[idx].cx * 0.82 + mid.x * 0.18;
              nodes[idx].cy = nodes[idx].cy * 0.82 + mid.y * 0.18;
              changed = true;
            }
          }
        }
      }

      // 3b. Re-project unlocked circles inside design space
      for (let i = 0; i < nodes.length; i++) {
        if (nodes[i].locked) continue;
        const R = effRadius(nodes[i], rMin);
        const proj = projectPointInsideDesignSpace({ x: nodes[i].cx, y: nodes[i].cy }, dsPoly, dsEdges, R + halfW + 0.2);
        if (G.dist({ x: nodes[i].cx, y: nodes[i].cy }, proj) > 0.05) {
          nodes[i].cx = proj.x; nodes[i].cy = proj.y;
          changed = true;
        }
      }

      if (ctx.symmetry) nodes = enforceXSymmetry(nodes, 'left', rMin);
      if (!changed) break;
    }

    // 4. Snap near-wall unlocked corners flush to design space
    const snapped = autoSnapNodesToDesignSpace(nodes, {
      ...ctx,
      looseMode: false,
      deadStopRadius: true,
      deadStopBox: true,
      deadStopSelfCross: true,
    });
    nodes = snapped.nodes;

    const finalPath = G.computeFilletedPath(nodes, rMin, { clampForRender: true });
    const finalBox = G.checkPathInsideDesignSpace(finalPath, dsPoly, ctx.lw, 0.06);

    return {
      nodes,
      valid: finalPath.valid && finalBox.inside,
      nodesAdded,
      movedCount,
      snappedCorners: snapped.snappedCount,
    };
  }

  // =========================================================================
  // 6. 3+ ADJACENT LINES HOTSPOT & EXCESSIVE OVERLAP ANALYZER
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

    const rawHotspots = [], rawOverlaps = [], doubleWallPoints = [];
    let maxAdjacentCount = 1;

    const cellSize = Math.max(touchThresh, 4.0);
    const grid = new Map();
    for (let i = 0; i < N; i++) {
      const k = `${Math.floor(samples[i].x / cellSize)},${Math.floor(samples[i].y / cellSize)}`;
      let b = grid.get(k);
      if (!b) { b = []; grid.set(k, b); }
      b.push(i);
    }

    for (let i = 0; i < N; i++) {
      const si = samples[i];
      const cx = Math.floor(si.x / cellSize), cy = Math.floor(si.y / cellSize);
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
        for (const c of clusters) { if (G.dist(p, c) <= radius) { found = c; break; } }
        if (found) {
          found.count++;
          found.x += (p.x - found.x) / found.count;
          found.y += (p.y - found.y) / found.count;
          if (p.strandCount && p.strandCount > found.strandCount) found.strandCount = p.strandCount;
          if (p.minDist < found.minDist) found.minDist = p.minDist;
        } else clusters.push({ ...p, count: 1 });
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

  function autoSnapNodesToDesignSpace(rawNodes, ctx) {
    let current = cloneNodes(G.normalizeToCircleNodes(rawNodes, ctx.rMin));
    const mirrorMap = ctx.symmetry ? analyzeSymmetry(current).mirrorMap : null;
    const visited = new Set();
    let snappedCount = 0;

    for (let i = 0; i < current.length; i++) {
      if (visited.has(i) || current[i].locked) continue;
      const m = ctx.symmetry && mirrorMap ? mirrorMap[i] : -1;
      if (m >= 0 && current[m] && current[m].locked) continue;
      if (m >= 0) visited.add(m);
      visited.add(i);

      const snapCtx = {
        ...ctx,
        snapBox: true, snapStepover: false, snapAlign: false, snapGrid: false,
        snapThresholdMm: ctx.lw * 2.2,
      };
      const res = computeCircleSnap(current, i, { x: current[i].cx, y: current[i].cy }, snapCtx, mirrorMap);
      if (res.snapInfo && (res.snapInfo.type === 'box-corner' || res.snapInfo.type === 'box-edge')) {
        const cand = applyCircleMove(current, i, res.center, ctx.symmetry, mirrorMap, ctx.rMin);
        if (cand && evaluateHardConstraints(cand, ctx).valid) {
          if (G.dist(res.center, { x: current[i].cx, y: current[i].cy }) > 0.05) snappedCount++;
          current = cand;
        }
      }
    }
    return { nodes: current, snappedCount };
  }

  const exportsObj = {
    cloneNodes,
    effRadius,
    analyzeSymmetry,
    findMirroredEdgeIndex,
    enforceXSymmetry,
    assignAutoTurns,
    applyCircleMove,
    applySegmentMove,
    evaluateHardConstraints,
    solveCircleFlushToWall,
    solveCircleFlushToTwoWalls,
    computeCircleSnap,
    computeSegmentSnap,
    solveVertexDrag,
    solveSegmentDrag,
    rdpSimplify,
    fitFreehandToClosestDesign,
    fitDesignToRequirements,
    analyzeBeadAdjacency,
    autoSnapNodesToDesignSpace,
  };

  if (typeof module !== 'undefined' && module.exports) module.exports = exportsObj;
  else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.Constraints = exportsObj;
  }
})(typeof window !== 'undefined' ? window : globalThis);
