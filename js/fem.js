/**
 * 2D Plane-Stress Q4 Bilinear Finite Element Solver & Stiffness Shape Optimizer
 * for TPAC 2.5D LFAM Thermoplastic Composite Bridges.
 *
 * - Pure vanilla JavaScript (zero external dependencies; runs in Browser, Web Worker, & Node.js)
 * - Exact merged solid footprint rasterized directly from centerline primitives (dist <= Lw/2)
 * - Automatically exploits X-symmetry half-model (2x faster) or solves full model when asymmetric
 * - Calibrated against COMSOL Multiphysics 2D plane-stress (3.592 mm vs 3.5923 mm on v1 baseline)
 * - Dynamic fused-weld cluster + single-node shape optimizer respecting all TPAC rules & locked corners
 */
(function (root) {
  'use strict';

  const C = (typeof module !== 'undefined' && module.exports)
    ? require('./constants.js')
    : root.BridgeCAD.Constants;
  const G = (typeof module !== 'undefined' && module.exports)
    ? require('./geometry.js')
    : root.BridgeCAD.Geometry;
  const K = (typeof module !== 'undefined' && module.exports)
    ? require('./constraints.js')
    : root.BridgeCAD.Constraints;
  const O = (typeof module !== 'undefined' && module.exports)
    ? require('./optimizer.js')
    : root.BridgeCAD.Optimizer;

  // =========================================================================
  // 1. Q4 PLANE-STRESS ELEMENT STIFFNESS & FAST FOOTPRINT TESTER
  // =========================================================================

  function buildQ4Stiffness(E, nu, thickness) {
    const c = (E * thickness) / (1 - nu * nu);
    const D = [
      [c, c * nu, 0],
      [c * nu, c, 0],
      [0, 0, c * (1 - nu) * 0.5],
    ];
    const Ke = new Float64Array(64);
    const gp = [-1 / Math.sqrt(3), 1 / Math.sqrt(3)];
    // Exact 2x2 Gauss integration on any square h x h element (J = h/2 cancels in B^T D B |J|)
    for (const xi of gp) {
      for (const eta of gp) {
        const dNdxi  = [-0.25 * (1 - eta),  0.25 * (1 - eta), 0.25 * (1 + eta), -0.25 * (1 + eta)];
        const dNdeta = [-0.25 * (1 - xi),  -0.25 * (1 + xi),  0.25 * (1 + xi),   0.25 * (1 - xi)];
        const B0 = new Float64Array(8);
        const B1 = new Float64Array(8);
        const B2 = new Float64Array(8);
        for (let a = 0; a < 4; a++) {
          B0[2 * a]     = dNdxi[a];
          B1[2 * a + 1] = dNdeta[a];
          B2[2 * a]     = dNdeta[a];
          B2[2 * a + 1] = dNdxi[a];
        }
        for (let i = 0; i < 8; i++) {
          const db0 = D[0][0] * B0[i] + D[0][1] * B1[i];
          const db1 = D[1][0] * B0[i] + D[1][1] * B1[i];
          const db2 = D[2][2] * B2[i];
          for (let j = 0; j < 8; j++) {
            Ke[i * 8 + j] += B0[j] * db0 + B1[j] * db1 + B2[j] * db2;
          }
        }
      }
    }
    return Ke;
  }

  function buildFastPathTester(path, lw) {
    const halfW = lw * 0.5;
    const halfW2 = halfW * halfW;
    const items = [];
    for (const pr of path.primitives) {
      if (pr.type === 'line') {
        const dx = pr.b.x - pr.a.x;
        const dy = pr.b.y - pr.a.y;
        const len2 = dx * dx + dy * dy;
        items.push({
          type: 0,
          ax: pr.a.x, ay: pr.a.y, dx, dy,
          invLen2: len2 > 1e-12 ? 1 / len2 : 0,
          minX: Math.min(pr.a.x, pr.b.x) - halfW,
          maxX: Math.max(pr.a.x, pr.b.x) + halfW,
          minY: Math.min(pr.a.y, pr.b.y) - halfW,
          maxY: Math.max(pr.a.y, pr.b.y) + halfW,
        });
      } else if (pr.type === 'arc') {
        const rOut = pr.radius + halfW;
        items.push({
          type: 1,
          cx: pr.center.x, cy: pr.center.y, r: pr.radius,
          a0: pr.startAngle, sw: pr.sweep,
          minX: pr.center.x - rOut,
          maxX: pr.center.x + rOut,
          minY: pr.center.y - rOut,
          maxY: pr.center.y + rOut,
        });
      }
    }
    const TWO_PI = Math.PI * 2;
    return {
      bounds() {
        let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
        for (const it of items) {
          if (it.minX < minX) minX = it.minX;
          if (it.maxX > maxX) maxX = it.maxX;
          if (it.minY < minY) minY = it.minY;
          if (it.maxY > maxY) maxY = it.maxY;
        }
        return { minX, maxX, minY, maxY };
      },
      contains(x, y) {
        for (let k = 0; k < items.length; k++) {
          const it = items[k];
          if (x < it.minX || x > it.maxX || y < it.minY || y > it.maxY) continue;
          if (it.type === 0) {
            let t = ((x - it.ax) * it.dx + (y - it.ay) * it.dy) * it.invLen2;
            if (t < 0) t = 0; else if (t > 1) t = 1;
            const px = it.ax + t * it.dx - x;
            const py = it.ay + t * it.dy - y;
            if (px * px + py * py <= halfW2) return true;
          } else {
            const rx = x - it.cx, ry = y - it.cy;
            const d = Math.hypot(rx, ry);
            // Tight bend where entire arc lies within halfW of (x, y)
            if (d + it.r <= halfW) return true;
            const dr = d - it.r;
            if (dr * dr > halfW2) continue;
            const ang = Math.atan2(ry, rx);
            const rel = it.sw >= 0
              ? ((ang - it.a0) % TWO_PI + TWO_PI) % TWO_PI
              : ((it.a0 - ang) % TWO_PI + TWO_PI) % TWO_PI;
            if (rel <= Math.abs(it.sw) + 1e-6) return true;
            const ex0 = it.cx + it.r * Math.cos(it.a0) - x;
            const ey0 = it.cy + it.r * Math.sin(it.a0) - y;
            if (ex0 * ex0 + ey0 * ey0 <= halfW2) return true;
            const a1 = it.a0 + it.sw;
            const ex1 = it.cx + it.r * Math.cos(a1) - x;
            const ey1 = it.cy + it.r * Math.sin(a1) - y;
            if (ex1 * ex1 + ey1 * ey1 <= halfW2) return true;
            // Midpoint check for >180° tight U-turns
            const aMid = it.a0 + it.sw * 0.5;
            const exM = it.cx + it.r * Math.cos(aMid) - x;
            const eyM = it.cy + it.r * Math.sin(aMid) - y;
            if (exM * exM + eyM * eyM <= halfW2) return true;
          }
        }
        return false;
      },
    };
  }

  // =========================================================================
  // 2. 2D PLANE-STRESS Q4 FINITE ELEMENT SOLVER (HALF-SYMMETRIC OR FULL)
  // =========================================================================

  /**
   * Solve 2D plane-stress 3-point bending FEM on the bridge geometry.
   * Supports both X-symmetric half-model (fast!) and full asymmetric model.
   *
   * @param {Object} path - output of G.computeFilletedPath
   * @param {Object} opts - {
   *   lw, thicknessMm, E (MPa), nu, totalForceN, loadHalfWidthMm,
   *   designSpace, h (mm), useHalfSymmetry, includeField (bool), maxIter, tol
   * }
   */
  function solveBridgeFEM(path, opts) {
    const t0 = Date.now();
    const o = opts || {};
    if (!path || !path.primitives || path.primitives.length < 3) {
      return { ok: false, error: 'Bridge path must be a closed loop before simulating.' };
    }

    const h = G.clamp(o.h || 2.0, 0.5, 5.0);
    const lw = o.lw || 10.0;
    const E = o.E || C.MATERIAL_DEFAULT.flexuralModulusMPa; // 4953 MPa default (COMSOL-calibrated)
    const nu = o.nu !== undefined ? o.nu : 0.35;
    const thickness = Math.max(1.0, o.thicknessMm || 50.0);
    const totalForceN = o.totalForceN || (C.ASSIGNMENT_LIMITS.loadForceKN * 1000);
    const loadHalfWidth = o.loadHalfWidthMm !== undefined
      ? o.loadHalfWidthMm
      : (C.ASSIGNMENT_LIMITS.loadRollerDiameterMm * 0.5);

    const ds = o.designSpace || C.DEFAULT_DESIGN_SPACE;
    const supportSpanMm = (typeof ds.supportSpanMm === 'number' && ds.supportSpanMm > 20)
      ? ds.supportSpanMm
      : C.DEFAULT_DESIGN_SPACE.supportSpanMm;
    const supportHalfSpan = supportSpanMm * 0.5;
    const supportContactHalfW = o.supportContactHalfWMm !== undefined
      ? o.supportContactHalfWMm
      : Math.max(h * 1.5, 5.0);
    const supportTolY = Math.max(h * 1.25, 3.0);

    const tester = buildFastPathTester(path, lw);
    const b = tester.bounds();
    if (!Number.isFinite(b.maxX) || b.maxX <= b.minX) {
      return { ok: false, error: 'Invalid bridge bounding box.' };
    }

    const useHalf = !!o.useHalfSymmetry;
    const x0 = useHalf ? 0.0 : Math.floor(b.minX / h) * h;
    const y0 = Math.floor(b.minY / h) * h;
    const nx = Math.ceil((b.maxX - x0) / h) + 1;
    const ny = Math.ceil((b.maxY - y0) / h) + 1;

    // Rasterize solid elements
    const elems = [];
    for (let ey = 0; ey < ny; ey++) {
      const cy = y0 + (ey + 0.5) * h;
      for (let ex = 0; ex < nx; ex++) {
        const cx = x0 + (ex + 0.5) * h;
        if (tester.contains(cx, cy)) elems.push(ex, ey);
      }
    }
    const nElems = elems.length / 2;
    if (nElems < 12) {
      return { ok: false, error: 'Solid footprint too small to mesh.' };
    }

    // Compact active mesh nodes
    const nGridNodes = (nx + 1) * (ny + 1);
    const gridToNode = new Int32Array(nGridNodes).fill(-1);
    const nodeX = [];
    const nodeY = [];
    const elemNodes = new Int32Array(nElems * 4);

    const getNode = (ix, iy) => {
      const gi = iy * (nx + 1) + ix;
      let id = gridToNode[gi];
      if (id === -1) {
        id = nodeX.length;
        gridToNode[gi] = id;
        nodeX.push(x0 + ix * h);
        nodeY.push(y0 + iy * h);
      }
      return id;
    };

    for (let e = 0; e < nElems; e++) {
      const ex = elems[2 * e];
      const ey = elems[2 * e + 1];
      elemNodes[4 * e]     = getNode(ex,     ey);
      elemNodes[4 * e + 1] = getNode(ex + 1, ey);
      elemNodes[4 * e + 2] = getNode(ex + 1, ey + 1);
      elemNodes[4 * e + 3] = getNode(ex,     ey + 1);
    }

    const nNodes = nodeX.length;
    const nDof = 2 * nNodes;
    const fixed = new Uint8Array(nDof);

    // 1. Symmetry / Rigid-body horizontal constraint
    if (useHalf) {
      let symCnt = 0;
      for (let i = 0; i < nNodes; i++) {
        if (nodeX[i] < 1e-6) {
          fixed[2 * i] = 1;
          symCnt++;
        }
      }
      if (symCnt === 0) {
        return { ok: false, error: 'Symmetric bridge has no material crossing x = 0.' };
      }
    }

    // 2. Fixed 3-point bend roller support BCs centered at x = ±(supportSpanMm / 2), y ≈ 0
    const findRollerSupportNodes = (sideSign) => {
      const targetX = supportHalfSpan;
      let shelfY = Infinity;
      for (let i = 0; i < nNodes; i++) {
        const sx = sideSign * nodeX[i];
        if (Math.abs(sx - targetX) <= supportContactHalfW && nodeY[i] >= -supportTolY && nodeY[i] < shelfY) {
          shelfY = nodeY[i];
        }
      }
      const list = [];
      if (shelfY <= Math.max(6.0, h * 2.5)) {
        for (let i = 0; i < nNodes; i++) {
          const sx = sideSign * nodeX[i];
          if (Math.abs(sx - targetX) <= supportContactHalfW && Math.abs(nodeY[i] - shelfY) <= h * 0.65) {
            list.push(i);
          }
        }
      }
      return { shelfY, list };
    };

    const rightSup = findRollerSupportNodes(1);
    if (rightSup.list.length === 0) {
      return {
        ok: false,
        error: `No bridge contact on right support roller at x = +${supportHalfSpan.toFixed(1)} mm (span ${supportSpanMm.toFixed(0)} mm, y ≈ 0).`,
      };
    }
    for (const ni of rightSup.list) fixed[2 * ni + 1] = 1;

    let totalSupCount = rightSup.list.length;
    if (!useHalf) {
      const leftSup = findRollerSupportNodes(-1);
      if (leftSup.list.length === 0) {
        return {
          ok: false,
          error: `No bridge contact on left support roller at x = -${supportHalfSpan.toFixed(1)} mm (span ${supportSpanMm.toFixed(0)} mm, y ≈ 0).`,
        };
      }
      for (const ni of leftSup.list) fixed[2 * ni + 1] = 1;
      // Pin horizontal translation on the left roller center node (simply-supported pin + roller!)
      let pinNode = leftSup.list[0];
      for (const ni of leftSup.list) {
        if (Math.abs(nodeX[ni] + supportHalfSpan) < Math.abs(nodeX[pinNode] + supportHalfSpan)) pinNode = ni;
      }
      fixed[2 * pinNode] = 1;
      totalSupCount += leftSup.list.length;
    }

    // 3. Top center roller load (|x| <= loadHalfWidth)
    let topY = -Infinity;
    for (let i = 0; i < nNodes; i++) {
      const ax = useHalf ? nodeX[i] : Math.abs(nodeX[i]);
      if (ax <= loadHalfWidth + 0.5 * h && nodeY[i] > topY) {
        topY = nodeY[i];
      }
    }
    const loadNodes = [];
    for (let i = 0; i < nNodes; i++) {
      const ax = useHalf ? nodeX[i] : Math.abs(nodeX[i]);
      if (ax <= loadHalfWidth + 0.5 * h && Math.abs(nodeY[i] - topY) <= h * 0.65) {
        loadNodes.push(i);
      }
    }
    if (loadNodes.length === 0) {
      return { ok: false, error: 'No bridge material under the top center loading roller (|x| ≤ 15 mm).' };
    }

    const appliedForce = useHalf ? totalForceN * 0.5 : totalForceN;
    const f = new Float64Array(nDof);
    let totalW = 0;
    const weights = loadNodes.map(i => {
      const ax = useHalf ? nodeX[i] : Math.abs(nodeX[i]);
      const isEdge = (useHalf && nodeX[i] < 1e-6) || Math.abs(ax - loadHalfWidth) < 0.6 * h;
      const w = isEdge ? 0.5 : 1.0;
      totalW += w;
      return w;
    });
    for (let k = 0; k < loadNodes.length; k++) {
      const ni = loadNodes[k];
      f[2 * ni + 1] = -appliedForce * (weights[k] / totalW);
    }
    for (let i = 0; i < nDof; i++) if (fixed[i]) f[i] = 0;

    // 4. Assemble Ke & Jacobi preconditioner
    const Ke = buildQ4Stiffness(E, nu, thickness);
    const diag = new Float64Array(nDof);
    for (let e = 0; e < nElems; e++) {
      const n0 = elemNodes[4 * e], n1 = elemNodes[4 * e + 1], n2 = elemNodes[4 * e + 2], n3 = elemNodes[4 * e + 3];
      diag[2 * n0]     += Ke[0];  diag[2 * n0 + 1] += Ke[9];
      diag[2 * n1]     += Ke[18]; diag[2 * n1 + 1] += Ke[27];
      diag[2 * n2]     += Ke[36]; diag[2 * n2 + 1] += Ke[45];
      diag[2 * n3]     += Ke[54]; diag[2 * n3 + 1] += Ke[63];
    }
    const invDiag = new Float64Array(nDof);
    for (let i = 0; i < nDof; i++) invDiag[i] = (!fixed[i] && diag[i] > 1e-12) ? (1.0 / diag[i]) : 0.0;

    // Matrix-free matvec y = K * x
    const matvec = (x, y) => {
      y.fill(0);
      for (let e = 0; e < nElems; e++) {
        const n0 = elemNodes[4 * e], n1 = elemNodes[4 * e + 1], n2 = elemNodes[4 * e + 2], n3 = elemNodes[4 * e + 3];
        const i0 = 2 * n0, i1 = i0 + 1, i2 = 2 * n1, i3 = i2 + 1, i4 = 2 * n2, i5 = i4 + 1, i6 = 2 * n3, i7 = i6 + 1;
        const x0v = x[i0], x1v = x[i1], x2v = x[i2], x3v = x[i3], x4v = x[i4], x5v = x[i5], x6v = x[i6], x7v = x[i7];
        y[i0] += Ke[0]*x0v + Ke[1]*x1v + Ke[2]*x2v + Ke[3]*x3v + Ke[4]*x4v + Ke[5]*x5v + Ke[6]*x6v + Ke[7]*x7v;
        y[i1] += Ke[8]*x0v + Ke[9]*x1v + Ke[10]*x2v + Ke[11]*x3v + Ke[12]*x4v + Ke[13]*x5v + Ke[14]*x6v + Ke[15]*x7v;
        y[i2] += Ke[16]*x0v + Ke[17]*x1v + Ke[18]*x2v + Ke[19]*x3v + Ke[20]*x4v + Ke[21]*x5v + Ke[22]*x6v + Ke[23]*x7v;
        y[i3] += Ke[24]*x0v + Ke[25]*x1v + Ke[26]*x2v + Ke[27]*x3v + Ke[28]*x4v + Ke[29]*x5v + Ke[30]*x6v + Ke[31]*x7v;
        y[i4] += Ke[32]*x0v + Ke[33]*x1v + Ke[34]*x2v + Ke[35]*x3v + Ke[36]*x4v + Ke[37]*x5v + Ke[38]*x6v + Ke[39]*x7v;
        y[i5] += Ke[40]*x0v + Ke[41]*x1v + Ke[42]*x2v + Ke[43]*x3v + Ke[44]*x4v + Ke[45]*x5v + Ke[46]*x6v + Ke[47]*x7v;
        y[i6] += Ke[48]*x0v + Ke[49]*x1v + Ke[50]*x2v + Ke[51]*x3v + Ke[52]*x4v + Ke[53]*x5v + Ke[54]*x6v + Ke[55]*x7v;
        y[i7] += Ke[56]*x0v + Ke[57]*x1v + Ke[58]*x2v + Ke[59]*x3v + Ke[60]*x4v + Ke[61]*x5v + Ke[62]*x6v + Ke[63]*x7v;
      }
      for (let i = 0; i < nDof; i++) if (fixed[i]) y[i] = 0;
    };

    // 5. Preconditioned Conjugate Gradient (PCG)
    const u = new Float64Array(nDof);
    const r = new Float64Array(f);
    const z = new Float64Array(nDof);
    const p = new Float64Array(nDof);
    const Ap = new Float64Array(nDof);

    let rz = 0, normF2 = 0;
    for (let i = 0; i < nDof; i++) {
      z[i] = invDiag[i] * r[i];
      p[i] = z[i];
      rz += r[i] * z[i];
      normF2 += f[i] * f[i];
    }
    const normF = Math.sqrt(normF2);
    const defaultMaxIter = Math.max(useHalf ? 4000 : 6000, Math.round((useHalf ? 10000 : 14000) / Math.max(0.5, h)));
    const maxIter = o.maxIter || defaultMaxIter;
    const tol = o.tol || 1e-6;
    let iters = 0;

    for (let k = 0; k < maxIter; k++) {
      iters = k + 1;
      matvec(p, Ap);
      let pAp = 0;
      for (let i = 0; i < nDof; i++) pAp += p[i] * Ap[i];
      if (pAp <= 1e-20) break;
      const alpha = rz / pAp;
      let normR2 = 0;
      for (let i = 0; i < nDof; i++) {
        u[i] += alpha * p[i];
        r[i] -= alpha * Ap[i];
        normR2 += r[i] * r[i];
      }
      if (Math.sqrt(normR2) <= tol * normF) break;
      let rzNew = 0;
      for (let i = 0; i < nDof; i++) {
        z[i] = invDiag[i] * r[i];
        rzNew += r[i] * z[i];
      }
      const beta = rzNew / rz;
      for (let i = 0; i < nDof; i++) p[i] = z[i] + beta * p[i];
      rz = rzNew;
    }

    // 6. Post-process displacements & element von Mises stress
    let maxDisp = 0, maxDown = 0, loadAvgDisp = 0;
    let topCenterDisp = 0, bestCenterX = Infinity;
    for (let i = 0; i < nNodes; i++) {
      const dm = Math.hypot(u[2 * i], u[2 * i + 1]);
      if (dm > maxDisp) maxDisp = dm;
      if (-u[2 * i + 1] > maxDown) maxDown = -u[2 * i + 1];
    }
    for (let k = 0; k < loadNodes.length; k++) {
      const ni = loadNodes[k];
      loadAvgDisp += (-u[2 * ni + 1]) * (weights[k] / totalW);
      const ax = Math.abs(nodeX[ni]);
      if (ax < bestCenterX) {
        bestCenterX = ax;
        topCenterDisp = Math.hypot(u[2 * ni], u[2 * ni + 1]);
      }
    }
    if (!Number.isFinite(topCenterDisp) || topCenterDisp <= 1e-9) {
      return { ok: false, error: 'Solver produced zero/disconnected displacement (check bridge connectivity).' };
    }

    const includeField = o.includeField !== false;
    const outCount = includeField ? (useHalf ? nElems * 2 : nElems) : 0;
    const elemCx = includeField ? new Float32Array(outCount) : null;
    const elemCy = includeField ? new Float32Array(outCount) : null;
    const elemUx = includeField ? new Float32Array(outCount) : null;
    const elemUy = includeField ? new Float32Array(outCount) : null;
    const elemVm = includeField ? new Float32Array(outCount) : null;
    const elemTxy = includeField ? new Float32Array(outCount) : null;
    const elemTauMax = includeField ? new Float32Array(outCount) : null;

    const cStress = E / (1 - nu * nu);
    const inv2h = 0.5 / h;
    let maxVmAll = 0, maxVmBody = 0;
    let maxVmPt = { x: 0, y: 0 };
    let maxTxyAll = 0, maxTxyBody = 0, maxTxySigned = 0;
    let maxTxyPt = { x: 0, y: 0 };
    let maxTauMaxAll = 0, maxTauMaxBody = 0;
    let maxTauMaxPt = { x: 0, y: 0 };
    let maxTxyNearSupport = 0, maxTauNearSupport = 0;
    let supportShearPt = null;

    const topExclR = Math.max(12, loadHalfWidth + 4);
    const supEdgeHalfW = supportContactHalfW + h * 1.1;
    const supEdgeTolY = h * 1.15;

    for (let e = 0; e < nElems; e++) {
      const n0 = elemNodes[4 * e], n1 = elemNodes[4 * e + 1], n2 = elemNodes[4 * e + 2], n3 = elemNodes[4 * e + 3];
      const u0x = u[2*n0], u0y = u[2*n0+1];
      const u1x = u[2*n1], u1y = u[2*n1+1];
      const u2x = u[2*n2], u2y = u[2*n2+1];
      const u3x = u[2*n3], u3y = u[2*n3+1];

      // Exact Barlow superconvergent center-point strain & plane-stress tensor
      const ex  = (-u0x + u1x + u2x - u3x) * inv2h;
      const ey  = (-u0y - u1y + u2y + u3y) * inv2h;
      const gxy = (-u0y + u1y + u2y - u3y - u0x - u1x + u2x + u3x) * inv2h;
      const sx  = cStress * (ex + nu * ey);
      const sy  = cStress * (ey + nu * ex);
      const txy = cStress * 0.5 * (1 - nu) * gxy;
      const vm  = Math.sqrt(Math.max(0, sx * sx - sx * sy + sy * sy + 3 * txy * txy));

      // Principal stresses & true 3D Tresca max shear in plane stress (sigma_3 = 0)
      const sAvg = 0.5 * (sx + sy);
      const tauInPlane = Math.hypot(0.5 * (sx - sy), txy);
      const s1 = sAvg + tauInPlane;
      const s2 = sAvg - tauInPlane;
      const tauMax = Math.max(tauInPlane, 0.5 * Math.abs(s1), 0.5 * Math.abs(s2));
      const absTxy = Math.abs(txy);

      const cx = (nodeX[n0] + nodeX[n2]) * 0.5;
      const cy = (nodeY[n0] + nodeY[n2]) * 0.5;

      if (vm > maxVmAll) maxVmAll = vm;
      if (absTxy > maxTxyAll) maxTxyAll = absTxy;
      if (tauMax > maxTauMaxAll) maxTauMaxAll = tauMax;

      // Exclude only singular top-roller line & single bottom BC edge row from peak body metrics
      const nearTopRoller = Math.hypot(cx, cy - topY) <= topExclR;
      const distToSupX = Math.abs(Math.abs(cx) - supportHalfSpan);
      const onSupEdgeRow = distToSupX <= supEdgeHalfW && (cy - rightSup.shelfY) <= supEdgeTolY;
      const inBody = !nearTopRoller && !onSupEdgeRow;

      if (inBody) {
        if (vm > maxVmBody) { maxVmBody = vm; maxVmPt = { x: cx, y: cy }; }
        if (absTxy > maxTxyBody) { maxTxyBody = absTxy; maxTxySigned = txy; maxTxyPt = { x: cx, y: cy }; }
        if (tauMax > maxTauMaxBody) { maxTauMaxBody = tauMax; maxTauMaxPt = { x: cx, y: cy }; }
        if (distToSupX <= 45.0) {
          if (absTxy > maxTxyNearSupport) { maxTxyNearSupport = absTxy; supportShearPt = { x: cx, y: cy }; }
          if (tauMax > maxTauNearSupport) maxTauNearSupport = tauMax;
        }
      }

      if (includeField) {
        const avgUx = 0.25 * (u0x + u1x + u2x + u3x);
        const avgUy = 0.25 * (u0y + u1y + u2y + u3y);
        elemCx[e] = cx;
        elemCy[e] = cy;
        elemUx[e] = avgUx;
        elemUy[e] = avgUy;
        elemVm[e] = vm;
        elemTxy[e] = txy;
        elemTauMax[e] = tauMax;
        if (useHalf) {
          const em = nElems + e;
          elemCx[em] = -cx;
          elemCy[em] = cy;
          elemUx[em] = -avgUx;
          elemUy[em] = avgUy;
          elemVm[em] = vm;
          elemTxy[em] = -txy;      // Anti-symmetric across X = 0
          elemTauMax[em] = tauMax; // Symmetric across X = 0
        }
      }
    }

    const stiffnessKnPerMm = (totalForceN / 1000) / Math.max(1e-6, topCenterDisp);
    const flexLimit = C.MATERIAL_DEFAULT.maxFlexuralStressMPa || 98.9;
    const shearLimit = C.MATERIAL_DEFAULT.maxShearStressMPa || 38.9;
    const safetyFactor = maxVmBody > 1e-3 ? (flexLimit / maxVmBody) : 99;
    const shearSafetyFactor = maxTauMaxBody > 1e-3 ? (shearLimit / maxTauMaxBody) : 99;
    const xyShearSafetyFactor = maxTxyBody > 1e-3 ? (shearLimit / maxTxyBody) : 99;

    return {
      ok: true,
      useHalf,
      h,
      E,
      nu,
      thicknessMm: thickness,
      totalForceN,
      nElems: outCount || nElems,
      nSolvedElems: nElems,
      nNodes,
      iters,
      solveMs: Date.now() - t0,
      topCenterDisp,
      loadAvgDisp,
      maxDisp,
      maxDown,
      stiffnessKnPerMm,
      maxVmAll,
      maxVmBody,
      maxVmPt,
      safetyFactor,
      maxTxyAll,
      maxTxyBody,
      maxTxySigned,
      maxTxyPt,
      maxTauMaxAll,
      maxTauMaxBody,
      maxTauMaxPt,
      maxTxyNearSupport,
      maxTauNearSupport,
      supportShearPt,
      shearLimitMPa: shearLimit,
      shearSafetyFactor,
      xyShearSafetyFactor,
      supCount: totalSupCount,
      loadCount: loadNodes.length,
      topY,
      shelfY: rightSup.shelfY,
      elemCx,
      elemCy,
      elemUx,
      elemUy,
      elemVm,
      elemTxy,
      elemTauMax,
    };
  }

  // =========================================================================
  // 3. DYNAMIC FUSED-WELD CLUSTER & SHAPE STIFFNESS OPTIMIZER
  // =========================================================================

  /**
   * Automatically detect local welded-joint node clusters on the left/unique side
   * so the optimizer can slide entire fused junctions together on ANY bridge topology.
   */
  function detectWeldClusters(nodes, vars, rMin) {
    const clusters = [];
    const radius = Math.max(25, rMin * 2.6);
    const sigSet = new Set();
    for (const v of vars) {
      if (v.isCenter) continue;
      const p = nodes[v.idx];
      const members = [];
      for (const u of vars) {
        if (u.isCenter) continue;
        const q = nodes[u.idx];
        if (Math.hypot(p.cx - q.cx, p.cy - q.cy) <= radius) members.push(u.idx);
      }
      if (members.length >= 2 && members.length <= 6) {
        members.sort((a, b) => a - b);
        const key = members.join(',');
        if (!sigSet.has(key)) {
          sigSet.add(key);
          clusters.push(members);
        }
      }
    }
    return clusters;
  }

  function applySafeClusterMove(nodes, indices, mirrorMap, symmetry, rMin, dx, dy) {
    const cand = K.cloneNodes(nodes);
    const done = new Set();
    for (const idx of indices) {
      if (done.has(idx)) continue;
      if (K.isLocked(cand[idx])) return null;
      const m = (symmetry && mirrorMap) ? mirrorMap[idx] : -1;
      if (symmetry && m >= 0 && K.isLocked(cand[m])) return null;
      done.add(idx);
      if (symmetry && m === idx) {
        cand[idx].cx = 0;
        cand[idx].cy += dy;
      } else {
        cand[idx].cx += dx;
        cand[idx].cy += dy;
        if (symmetry && m >= 0 && !done.has(m)) {
          done.add(m);
          cand[m].cx = -cand[idx].cx;
          cand[m].cy = cand[idx].cy;
        }
      }
    }
    return K.enforceFullLockedAnchors(cand, rMin, symmetry, mirrorMap);
  }

  /**
   * Build an incremental stiffness optimizer session that can be stepped asynchronously
   * (in a Web Worker OR chunked on main thread for file:// fallback) and cancelled anytime!
   */
  function createStiffnessOptimizer(state, opts) {
    const o = opts || {};
    const autoLayers = o.autoLayers !== false;
    const E = o.E || C.MATERIAL_DEFAULT.flexuralModulusMPa;
    const totalForceN = o.totalForceN || (C.ASSIGNMENT_LIMITS.loadForceKN * 1000);
    const dsPoly = G.buildDesignSpacePolygon(state.designSpace);
    const rMin = state.rMin;
    const lw = state.lw;
    const lh = state.lh;
    const symInfo = state.symmetry ? K.analyzeSymmetry(state.nodes) : { isSymmetric: false, mirrorMap: null };
    const useSym = !!(state.symmetry && symInfo.isSymmetric);
    const mirrorMap = useSym ? symInfo.mirrorMap : null;

    // Collect unlocked movable degrees of freedom
    const vars = [];
    const seen = new Set();
    for (let i = 0; i < state.nodes.length; i++) {
      if (seen.has(i)) continue;
      if (K.isLocked(state.nodes[i])) {
        seen.add(i);
        if (useSym && mirrorMap[i] >= 0) seen.add(mirrorMap[i]);
        continue;
      }
      if (useSym) {
        const m = mirrorMap[i];
        seen.add(i);
        if (m >= 0) seen.add(m);
        if (m === i) {
          vars.push({ idx: i, mir: i, isCenter: true });
        } else if (m >= 0 && !K.isLocked(state.nodes[m])) {
          const leftIdx = state.nodes[i].cx <= 0 ? i : m;
          vars.push({ idx: leftIdx, mir: leftIdx === i ? m : i, isCenter: false });
        }
      } else {
        seen.add(i);
        vars.push({ idx: i, mir: -1, isCenter: false });
      }
    }

    const clusters = detectWeldClusters(state.nodes, vars, rMin);

    const evaluateCandidate = (nodes, hGrid, strictAdj, continuousZ) => {
      const path = G.computeFilletedPath(nodes, rMin, { clampForRender: false, maxWrapDeg: state.maxWrapDeg });
      if (!path.valid) return { ok: false };
      if (G.hasCenterlineSelfIntersection(path)) return { ok: false };
      const box = G.checkPathInsideDesignSpace(path, dsPoly, lw, 0.04);
      if (!box.inside) return { ok: false };

      const tmpState = { ...state, nodes };
      if (autoLayers) {
        const optL = O.optimizeLayersForWeight(path, tmpState, state.maxMassKg);
        tmpState.numLayers = optL.numLayers;
        tmpState.exportThicknessMm = Number(optL.zHeightMm.toFixed(2));
      }

      const adj = K.analyzeBeadAdjacency(path, lw, rMin, state.stepoverFactor, { fast: !strictAdj });
      const metrics = O.computeMetrics(path, null, adj, box, tmpState);
      if (!metrics.checks.widthOk || !metrics.checks.massOk || !metrics.checks.rpmOk || !metrics.checks.adjacencyOk) {
        return { ok: false };
      }

      const contZ = autoLayers
        ? (state.maxMassKg / Math.max(1e-9, metrics.pathLengthMm * metrics.aBead * state.densityKgM3 * 1e-9)) * lh
        : metrics.actualZHeightMm;

      const fem = solveBridgeFEM(path, {
        lw,
        thicknessMm: continuousZ ? contZ : metrics.actualZHeightMm,
        E,
        nu: 0.35,
        totalForceN,
        designSpace: state.designSpace,
        h: hGrid,
        useHalfSymmetry: useSym,
        includeField: false,
        maxIter: 2200,
        tol: 1e-5,
      });
      if (!fem.ok || fem.supCount < (useSym ? 2 : 4)) return { ok: false };

      const actualDisp = continuousZ
        ? fem.topCenterDisp * (contZ / metrics.actualZHeightMm)
        : fem.topCenterDisp;

      return {
        ok: true,
        objDisp: fem.topCenterDisp,
        disp: actualDisp,
        vmBody: fem.maxVmBody,
        z: metrics.actualZHeightMm,
        numLayers: tmpState.numLayers,
        pathLengthMm: metrics.pathLengthMm,
        massKg: metrics.extrudedMassKg,
        rpmPct: metrics.extruderRpmPct,
        nodes,
      };
    };

    // Build optimization schedule:
    // Stage 1 (coarse continuous-Z): unlocks extra layers & major load-path improvements
    // Stage 2 (discrete polish at h=2.5mm -> h=2.0mm): tightens fused welds & exact discrete layer mass
    const stages = [
      ...(autoLayers ? [
        { name: 'Coarse Search (Auto-Z)', step: 8.0, h: 3.0, continuousZ: true, maxPasses: 2, diag: true },
        { name: 'Mid Search (Auto-Z)',    step: 4.0, h: 3.0, continuousZ: true, maxPasses: 2, diag: false },
      ] : [
        { name: 'Coarse Search', step: 8.0, h: 3.0, continuousZ: false, maxPasses: 2, diag: true },
        { name: 'Mid Search',    step: 4.0, h: 3.0, continuousZ: false, maxPasses: 2, diag: false },
      ]),
      { name: 'Fine Weld Polish',  step: 2.5, h: 2.5, continuousZ: false, maxPasses: 2, diag: false },
      { name: 'Final Precision',   step: 1.2, h: 2.0, continuousZ: false, maxPasses: 1, diag: false },
    ];

    let bestNodes = K.cloneNodes(state.nodes);
    const startEvalH2 = evaluateCandidate(bestNodes, 2.0, true, false);
    const startDisp = startEvalH2.ok ? startEvalH2.disp : null;

    // Flatten candidate move queue dynamically per stage/pass
    let stageIdx = 0;
    let passIdx = 0;
    let moveQueue = [];
    let moveCursor = 0;
    let passImproved = false;
    let stageBest = null;
    let totalEvals = 0;
    let totalImprovements = 0;
    let finished = false;

    const buildQueueForStage = (stCfg) => {
      const q = [];
      const s = stCfg.step;
      const dirs4 = [[s, 0], [-s, 0], [0, s], [0, -s]];
      const dirs8 = stCfg.diag
        ? [...dirs4, [s, s], [-s, s], [s, -s], [-s, -s]]
        : dirs4;
      for (const cl of clusters) {
        for (const [dx, dy] of dirs4) q.push({ idxs: cl, dx, dy });
      }
      for (const v of vars) {
        const dirs = v.isCenter ? [[0, s], [0, -s]] : dirs8;
        for (const [dx, dy] of dirs) q.push({ idxs: [v.idx], dx, dy });
      }
      return q;
    };

    const startStage = () => {
      if (stageIdx >= stages.length) { finished = true; return false; }
      const stCfg = stages[stageIdx];
      stageBest = evaluateCandidate(bestNodes, stCfg.h, false, stCfg.continuousZ);
      if (!stageBest.ok) { finished = true; return false; }
      passIdx = 0;
      passImproved = false;
      moveQueue = buildQueueForStage(stCfg);
      moveCursor = 0;
      return true;
    };

    if (vars.length === 0 || !startStage()) {
      finished = true;
    }

    return {
      isFinished: () => finished,
      getStartDisp: () => startDisp,
      getBestNodes: () => K.cloneNodes(bestNodes),
      getBestSummary: () => stageBest,

      /**
       * Execute up to `batchSize` candidate FEM evaluations and return live progress.
       */
      stepBatch(batchSize) {
        const limit = batchSize || 4;
        let improvedNow = false;
        let count = 0;

        while (!finished && count < limit) {
          const stCfg = stages[stageIdx];
          if (moveCursor >= moveQueue.length) {
            passIdx++;
            if (passImproved && passIdx < stCfg.maxPasses) {
              passImproved = false;
              moveCursor = 0;
            } else {
              stageIdx++;
              if (!startStage()) break;
            }
            continue;
          }

          const mv = moveQueue[moveCursor++];
          count++;
          totalEvals++;

          const cand = applySafeClusterMove(bestNodes, mv.idxs, mirrorMap, useSym, rMin, mv.dx, mv.dy);
          if (!cand) continue;

          const res = evaluateCandidate(cand, stCfg.h, false, stCfg.continuousZ);
          if (res.ok && res.objDisp < stageBest.objDisp - 0.003) {
            // Confirm with strict non-fast adjacency before accepting!
            const strictCheck = evaluateCandidate(cand, stCfg.h, true, stCfg.continuousZ);
            if (strictCheck.ok && strictCheck.objDisp < stageBest.objDisp - 0.003) {
              bestNodes = cand;
              stageBest = strictCheck;
              passImproved = true;
              improvedNow = true;
              totalImprovements++;
            }
          }
        }

        const totalStages = stages.length;
        const stageFrac = moveQueue.length > 0 ? (moveCursor / moveQueue.length) : 1;
        const progress = finished ? 1.0 : G.clamp((stageIdx + stageFrac * 0.9) / totalStages, 0.02, 0.99);

        return {
          done: finished,
          improved: improvedNow,
          progress,
          stageName: !finished && stages[stageIdx] ? stages[stageIdx].name : 'Complete',
          totalEvals,
          totalImprovements,
          startDisp,
          currentDisp: stageBest ? stageBest.disp : startDisp,
          vmBody: stageBest ? stageBest.vmBody : null,
          numLayers: stageBest ? stageBest.numLayers : state.numLayers,
          zHeightMm: stageBest ? stageBest.z : state.exportThicknessMm,
          massKg: stageBest ? stageBest.massKg : null,
          nodes: improvedNow || finished ? K.cloneNodes(bestNodes) : null,
        };
      },

      /**
       * Final high-res FEM evaluation (with full stress heatmap field!) of the best design found.
       */
      finalize(finalH) {
        const path = G.computeFilletedPath(bestNodes, rMin, { clampForRender: false, maxWrapDeg: state.maxWrapDeg });
        const finalState = { ...state, nodes: K.cloneNodes(bestNodes) };
        if (autoLayers) {
          const optL = O.optimizeLayersForWeight(path, finalState, state.maxMassKg);
          finalState.numLayers = optL.numLayers;
          finalState.exportThicknessMm = Number(optL.zHeightMm.toFixed(2));
        }
        const fem = solveBridgeFEM(path, {
          lw,
          thicknessMm: finalState.numLayers * lh,
          E,
          nu: 0.35,
          totalForceN,
          designSpace: state.designSpace,
          h: finalH || 2.0,
          useHalfSymmetry: useSym,
          includeField: true,
        });
        return {
          nodes: finalState.nodes,
          numLayers: finalState.numLayers,
          exportThicknessMm: finalState.exportThicknessMm,
          startDisp,
          fem,
          totalEvals,
          totalImprovements,
        };
      },
    };
  }

  // =========================================================================
  // 4. COMSOL-STYLE TURBO / JET COLORMAP FOR VON MISES STRESS
  // =========================================================================

  /**
   * Map normalized value t in [0, 1] to crisp RGB [r, g, b] matching COMSOL's Rainbow/Jet scale
   * (deep blue -> cyan -> green -> yellow -> orange -> dark red).
   */
  function stressColorRGB(t) {
    const x = G.clamp(t, 0, 1);
    const r = G.clamp(1.5 - Math.abs(4 * x - 3), 0, 1);
    const g = G.clamp(1.5 - Math.abs(4 * x - 2), 0, 1);
    const b = G.clamp(1.5 - Math.abs(4 * x - 1), 0, 1);
    return [Math.round(r * 255), Math.round(g * 255), Math.round(b * 255)];
  }

  /**
   * Diverging signed-shear colormap for tau_xy:
   * t = 0.0 (-max): vivid cyan/blue | t = 0.5 (0 MPa): neutral slate | t = 1.0 (+max): vivid orange/red.
   */
  function shearDivergingColorRGB(t) {
    const x = G.clamp(t, 0, 1);
    const stops = [
      [0.00, [ 14, 165, 233]], // bright cyan-blue (-max)
      [0.25, [ 37,  99, 235]], // deep blue (-half)
      [0.50, [ 30,  41,  59]], // neutral dark slate (0 MPa)
      [0.75, [234,  88,  12]], // orange (+half)
      [1.00, [239,  68,  68]], // bright red (+max)
    ];
    for (let i = 0; i < stops.length - 1; i++) {
      const [t0, c0] = stops[i];
      const [t1, c1] = stops[i + 1];
      if (x <= t1 || i === stops.length - 2) {
        const f = G.clamp((x - t0) / Math.max(1e-6, t1 - t0), 0, 1);
        return [
          Math.round(c0[0] + f * (c1[0] - c0[0])),
          Math.round(c0[1] + f * (c1[1] - c0[1])),
          Math.round(c0[2] + f * (c1[2] - c0[2])),
        ];
      }
    }
    return [30, 41, 59];
  }

  /**
   * Sample FEM element stress & displacement at world coordinates (wx, wy).
   * Returns null if outside the meshed solid footprint.
   */
  function sampleFemAtPoint(fem, wx, wy, defScale) {
    if (!fem || !fem.ok || !fem.elemCx || !fem.elemVm) return null;
    const ds = Number.isFinite(defScale) ? defScale : 0;
    const halfH = fem.h * 0.65;
    const n = fem.elemCx.length;
    let bestIdx = -1;
    let bestD2 = halfH * halfH * 2;
    for (let i = 0; i < n; i++) {
      const ex = fem.elemCx[i] + ds * fem.elemUx[i];
      const ey = fem.elemCy[i] + ds * fem.elemUy[i];
      const dx = wx - ex;
      const dy = wy - ey;
      if (Math.abs(dx) <= halfH && Math.abs(dy) <= halfH) {
        const d2 = dx * dx + dy * dy;
        if (d2 < bestD2) {
          bestD2 = d2;
          bestIdx = i;
        }
      }
    }
    if (bestIdx < 0) return null;
    return {
      cx: fem.elemCx[bestIdx],
      cy: fem.elemCy[bestIdx],
      ux: fem.elemUx[bestIdx],
      uy: fem.elemUy[bestIdx],
      vm: fem.elemVm[bestIdx],
      txy: fem.elemTxy ? fem.elemTxy[bestIdx] : 0,
      tauMax: fem.elemTauMax ? fem.elemTauMax[bestIdx] : 0,
    };
  }

  const exportsObj = {
    solveBridgeFEM,
    createStiffnessOptimizer,
    stressColorRGB,
    shearDivergingColorRGB,
    sampleFemAtPoint,
  };

  if (typeof module !== 'undefined' && module.exports) {
    module.exports = exportsObj;
  } else {
    root.BridgeCAD = root.BridgeCAD || {};
    root.BridgeCAD.FEM = exportsObj;
  }
})(typeof self !== 'undefined' ? self : (typeof window !== 'undefined' ? window : globalThis));
