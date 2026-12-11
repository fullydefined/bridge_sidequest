/**
 * Interactive HiDPI CAD Canvas Renderer & Pointer/Keyboard Controller:
 * - Three Corner Drag Handle Modes: 'curve' (On-Curve), 'center' (Arc Center), 'virtual' (Virtual Sharp Corner)
 * - Two Lock Modes: 'center' (Lock Arc Center) & 'full' (Lock Corner Position Fully)
 * - Smooth 0° -> negative bend crossing (zero 334° pretzels!), 220° max wrap cap
 * - 3px click deadzone (zero accidental nudges), Hold Alt to temporarily disable snapping
 * - 60+ FPS live drag (native bead stroke during drag, exact DCEL solid union on release)
 */
(function (root) {
  'use strict';

  const G = root.BridgeCAD.Geometry;
  const K = root.BridgeCAD.Constraints;
  const C = root.BridgeCAD.Constants;
  const FEM = root.BridgeCAD.FEM;

  // 64-bin COMSOL-style rainbow/jet + diverging signed-shear lookup tables for ultra-fast batched heatmap rendering
  const FEM_COLOR_BINS = 64;
  const FEM_COLOR_LUT = (() => {
    const arr = new Array(FEM_COLOR_BINS);
    for (let i = 0; i < FEM_COLOR_BINS; i++) {
      const rgb = FEM ? FEM.stressColorRGB(i / (FEM_COLOR_BINS - 1)) : [56, 189, 248];
      arr[i] = `rgba(${rgb[0]},${rgb[1]},${rgb[2]},0.86)`;
    }
    return arr;
  })();
  const FEM_SHEAR_LUT = (() => {
    const arr = new Array(FEM_COLOR_BINS);
    for (let i = 0; i < FEM_COLOR_BINS; i++) {
      const rgb = (FEM && FEM.shearDivergingColorRGB)
        ? FEM.shearDivergingColorRGB(i / (FEM_COLOR_BINS - 1))
        : [56, 189, 248];
      arr[i] = `rgba(${rgb[0]},${rgb[1]},${rgb[2]},0.88)`;
    }
    return arr;
  })();

  class BridgeCanvas {
    constructor(canvasEl, app) {
      this.canvas = canvasEl;
      this.ctx = canvasEl.getContext('2d');
      this.app = app;

      this.scale = 1.4;
      this.offsetX = 0;
      this.offsetY = 0;
      this.dpr = window.devicePixelRatio || 1;

      this.hover = null; // { type: 'node'|'radius'|'edge', index }
      this.drag = null;
      this.isPanning = false;
      this.spaceDown = false;
      this.altDown = false;
      this.panStart = null;
      this.cursorWorld = { x: 0, y: 0 };

      this.activeSnap = null;
      this.deadStopFeedback = null;
      this.drawPoints = [];
      this.freehandPoints = [];

      this._bindEvents();
      this.resize();
      this.fitView();
    }

    worldToScreen(wx, wy) {
      const w = this.canvas.width / this.dpr;
      const h = this.canvas.height / this.dpr;
      return {
        x: w * 0.5 + this.offsetX + wx * this.scale,
        y: h * 0.5 + this.offsetY - wy * this.scale,
      };
    }

    screenToWorld(sx, sy) {
      const w = this.canvas.width / this.dpr;
      const h = this.canvas.height / this.dpr;
      return {
        x: (sx - w * 0.5 - this.offsetX) / this.scale,
        y: -(sy - h * 0.5 - this.offsetY) / this.scale,
      };
    }

    resize() {
      const rect = this.canvas.parentElement.getBoundingClientRect();
      this.dpr = window.devicePixelRatio || 1;
      this.canvas.width = Math.max(1, Math.floor(rect.width * this.dpr));
      this.canvas.height = Math.max(1, Math.floor(rect.height * this.dpr));
      this.canvas.style.width = `${rect.width}px`;
      this.canvas.style.height = `${rect.height}px`;
      this.render();
    }

    fitView() {
      const poly = this.app.computed.designSpacePoly;
      if (!poly || poly.length === 0) return;
      const b = G.getDesignSpaceBounds(poly);
      const w = this.canvas.width / this.dpr;
      const h = this.canvas.height / this.dpr;
      const scaleX = (w - 220) / Math.max(100, b.width);
      const scaleY = (h - 240) / Math.max(100, b.height + 60);
      this.scale = G.clamp(Math.min(scaleX, scaleY), 0.25, 12);
      this.offsetX = -((b.minX + b.maxX) * 0.5) * this.scale;
      this.offsetY = ((b.minY + b.maxY) * 0.5 + 8) * this.scale;
      this.render();
    }

    /**
     * Render a crisp high-resolution PNG screenshot of the bridge design fitted cleanly
     * inside a 1600x900 engineering frame with a summary title/metrics footer.
     * Returns a `data:image/png;base64,...` string.
     */
    exportScreenshotPNG(width, height) {
      const w = width || 1600;
      const h = height || 900;
      const footerH = 56;
      const off = document.createElement('canvas');
      off.width = w;
      off.height = h;
      const offCtx = off.getContext('2d');

      const saved = {
        canvas: this.canvas,
        ctx: this.ctx,
        dpr: this.dpr,
        scale: this.scale,
        offsetX: this.offsetX,
        offsetY: this.offsetY,
        hover: this.hover,
        activeSnap: this.activeSnap,
        deadStopFeedback: this.deadStopFeedback,
        drag: this.drag,
        selectedNode: this.app.state.selectedNode,
      };

      try {
        this.canvas = off;
        this.ctx = offCtx;
        this.dpr = 1;
        this.hover = null;
        this.activeSnap = null;
        this.deadStopFeedback = null;
        this.drag = null;
        this.app.state.selectedNode = null;

        const poly = this.app.computed.designSpacePoly;
        if (poly && poly.length > 0) {
          const b = G.getDesignSpaceBounds(poly);
          const scaleX = (w - 180) / Math.max(100, b.width);
          const scaleY = (h - footerH - 180) / Math.max(100, b.height + 60);
          this.scale = G.clamp(Math.min(scaleX, scaleY), 0.25, 12);
          this.offsetX = -((b.minX + b.maxX) * 0.5) * this.scale;
          this.offsetY = ((b.minY + b.maxY) * 0.5 + 10) * this.scale - footerH * 0.5;
        }

        this.render();

        // Crisp engineering title & metrics footer bar
        const st = this.app.state;
        const m = this.app.computed.metrics || {};
        offCtx.save();
        offCtx.setTransform(1, 0, 0, 1, 0, 0);
        offCtx.fillStyle = '#111827';
        offCtx.fillRect(0, h - footerH, w, footerH);
        offCtx.strokeStyle = '#334155';
        offCtx.lineWidth = 1.5;
        offCtx.beginPath();
        offCtx.moveTo(0, h - footerH);
        offCtx.lineTo(w, h - footerH);
        offCtx.stroke();

        offCtx.fillStyle = '#f8fafc';
        offCtx.font = '700 18px Inter, system-ui, sans-serif';
        offCtx.textAlign = 'left';
        offCtx.textBaseline = 'middle';
        const titleStr = (st.projectName && st.projectName.trim())
          ? `TPAC bridge sidequest — ${st.projectName.trim()}`
          : 'TPAC bridge sidequest';
        offCtx.fillText(titleStr, 24, h - footerH * 0.5 - 8);

        offCtx.fillStyle = '#94a3b8';
        offCtx.font = '12px "JetBrains Mono", Consolas, monospace';
        const ts = new Date().toISOString().replace('T', ' ').slice(0, 16) + ' UTC';
        offCtx.fillText(`2.5D LFAM r-PP 30GF · ${ts}`, 24, h - footerH * 0.5 + 12);

        const massStr = Number.isFinite(m.massKg) ? `${m.massKg.toFixed(3)} / ${st.maxMassKg.toFixed(1)} kg` : '—';
        const zStr = Number.isFinite(m.actualZHeightMm) ? `${m.actualZHeightMm.toFixed(2)} mm (${st.numLayers} layers)` : '—';
        const lenStr = Number.isFinite(m.pathLengthMm) ? `${m.pathLengthMm.toFixed(0)} mm` : '—';
        const rpmStr = Number.isFinite(m.rpmPct) ? `${m.rpmPct.toFixed(1)}% RPM` : '—';
        const femRes = this.app.computed.fem;
        const femStr = (femRes && femRes.ok && !this.app.computed.femStale)
          ? ` · FEM δ ${femRes.topCenterDisp.toFixed(2)} mm / σ ${femRes.maxVmBody.toFixed(1)} / τ ${femRes.maxTauMaxBody.toFixed(1)} MPa`
          : '';
        const specLine = `Nozzle Ø${st.nozzleDiameter} mm · Lw ${st.lw.toFixed(2)} / Lh ${st.lh.toFixed(2)} mm · Z ${zStr} · Path ${lenStr} · Mass ${massStr} · ${rpmStr}${femStr}`;

        offCtx.fillStyle = '#e2e8f0';
        offCtx.font = '600 13px "JetBrains Mono", Consolas, monospace';
        offCtx.textAlign = 'right';
        offCtx.fillText(specLine, w - 24, h - footerH * 0.5 - 6);

        const okAll = !!(m.allOk);
        offCtx.fillStyle = okAll ? '#4ade80' : '#fbbf24';
        offCtx.font = '700 12px Inter, system-ui, sans-serif';
        offCtx.fillText(okAll ? '✓ ALL REQUIREMENTS PASS' : '⚠ CHECK CONSTRAINTS', w - 24, h - footerH * 0.5 + 13);
        offCtx.restore();

        return off.toDataURL('image/png');
      } finally {
        this.canvas = saved.canvas;
        this.ctx = saved.ctx;
        this.dpr = saved.dpr;
        this.scale = saved.scale;
        this.offsetX = saved.offsetX;
        this.offsetY = saved.offsetY;
        this.hover = saved.hover;
        this.activeSnap = saved.activeSnap;
        this.deadStopFeedback = saved.deadStopFeedback;
        this.drag = saved.drag;
        this.app.state.selectedNode = saved.selectedNode;
      }
    }

    /**
     * Get the active draggable handle position for corner `i` based on `state.handleMode`:
     * - 'curve'   : on-curve arc midpoint `corner.curvePt`
     * - 'center'  : arc center `(cx, cy)`
     * - 'virtual' : virtual sharp tangent intersection `corner.virtualPt`
     */
    getCornerHandlePoint(i) {
      const mode = this.app.state.handleMode || 'curve';
      const path = this.app.computed.path;
      const nd = this.app.state.nodes[i];
      if (!nd) return { x: 0, y: 0 };
      if (mode === 'center') return { x: nd.cx, y: nd.cy };
      if (path && path.corners && path.corners[i]) {
        if (mode === 'virtual' && path.corners[i].virtualPt) return path.corners[i].virtualPt;
        if (path.corners[i].curvePt) return path.corners[i].curvePt;
      }
      return { x: nd.cx, y: nd.cy };
    }

    /**
     * Position of the orange Radius Drag Handle for selected unlocked corner `i`.
     * Placed on arc center for 'curve'/'virtual' modes, and on `curvePt` for 'center' mode (never overlaps!).
     */
    getRadiusHandlePoint(i) {
      const mode = this.app.state.handleMode || 'curve';
      const path = this.app.computed.path;
      const cor = path && path.corners && path.corners[i];
      if (!cor || cor.degenerate || cor.isStraight || !cor.center) return null;
      return mode === 'center' ? cor.curvePt : cor.center;
    }

    hitTest(sx, sy) {
      const st = this.app.state;
      const nodes = st.nodes;
      const path = this.app.computed.path;
      const nodeHitPx = 13;
      const edgeHitPx = 9;

      // 0. Selected unlocked corner's Radius Drag Handle
      if (st.selectedNode !== null && nodes[st.selectedNode] && !K.isLocked(nodes[st.selectedNode])) {
        const rPt = this.getRadiusHandlePoint(st.selectedNode);
        if (rPt) {
          const rp = this.worldToScreen(rPt.x, rPt.y);
          if (Math.hypot(rp.x - sx, rp.y - sy) < 11) {
            return { type: 'radius', index: st.selectedNode };
          }
        }
      }

      // 1. Active corner handles (On-Curve, Arc Center, or Virtual Corner)
      let bestNode = -1, bestNodeD = nodeHitPx;
      for (let i = 0; i < nodes.length; i++) {
        const hp = this.getCornerHandlePoint(i);
        const p = this.worldToScreen(hp.x, hp.y);
        const d = Math.hypot(p.x - sx, p.y - sy);
        if (d < bestNodeD) { bestNodeD = d; bestNode = i; }
      }
      if (bestNode !== -1) return { type: 'node', index: bestNode };

      // 2. Clicking directly on any rounded corner arc
      const wPt = this.screenToWorld(sx, sy);
      const tolWorld = Math.max(edgeHitPx / this.scale, st.lw * 0.55);
      if (path && path.primitives) {
        let bestC = -1, bestCD = tolWorld;
        for (const prim of path.primitives) {
          if (prim.type === 'arc' && prim.isCornerArc) {
            const d = G.distPointToArc(wPt, prim);
            if (d < bestCD) { bestCD = d; bestC = prim.nodeIndex; }
          }
        }
        if (bestC !== -1) return { type: 'node', index: bestC };
      }

      // 3. Straight bitangent segments
      if (path && path.primitives) {
        let bestEdge = -1, bestEdgeD = tolWorld;
        for (const prim of path.primitives) {
          if (prim.type === 'line') {
            const cp = G.closestPointOnSegment(wPt, prim.a, prim.b);
            if (cp.dist < bestEdgeD) { bestEdgeD = cp.dist; bestEdge = prim.edgeIndex; }
          }
        }
        if (bestEdge !== -1) return { type: 'edge', index: bestEdge, worldPt: wPt };
      }

      return null;
    }

    _bindEvents() {
      const el = this.canvas;
      const getPos = (e) => {
        const r = el.getBoundingClientRect();
        return { x: e.clientX - r.left, y: e.clientY - r.top };
      };

      el.addEventListener('pointerdown', (e) => {
        el.setPointerCapture(e.pointerId);
        this.altDown = e.altKey;
        const sp = getPos(e);
        const wp = this.screenToWorld(sp.x, sp.y);
        this.cursorWorld = wp;

        if (e.button === 1 || this.spaceDown || this.app.state.tool === 'pan') {
          this.isPanning = true;
          this.panStart = { sx: sp.x, sy: sp.y, ox: this.offsetX, oy: this.offsetY };
          el.style.cursor = 'grabbing';
          return;
        }

        if (e.button === 2) {
          const hit = this.hitTest(sp.x, sp.y);
          if (hit && hit.type === 'node') {
            if (e.shiftKey) this.app.cycleLockNode(hit.index);
            else this.app.deleteNode(hit.index);
          }
          return;
        }

        if (e.button !== 0) return;

        if (this.app.state.tool === 'freehand') {
          this.freehandPoints = [wp];
          this.drag = { type: 'freehand' };
          el.style.cursor = 'crosshair';
          this.render();
          return;
        }

        if (this.app.state.tool === 'draw') {
          this._handleDrawClick(wp, sp);
          return;
        }

        if (this.app.state.tool === 'add') {
          const hit = this.hitTest(sp.x, sp.y);
          if (hit && hit.type === 'edge') this.app.insertNodeOnEdge(hit.index, wp);
          else this.app.insertNodeClosest(wp);
          return;
        }

        // Edit / Select tool
        const hit = this.hitTest(sp.x, sp.y);
        if (hit && hit.type === 'radius') {
          this.drag = {
            type: 'radius',
            index: hit.index,
            startScreen: sp,
            activated: false,
            origNodes: K.cloneNodes(this.app.state.nodes),
            mirrorMap: this.app.state.symmetry ? K.analyzeSymmetry(this.app.state.nodes).mirrorMap : null,
            moved: false,
          };
          el.style.cursor = 'ew-resize';
        } else if (hit && hit.type === 'node') {
          this.app.selectNode(hit.index);
          const nd = this.app.state.nodes[hit.index];
          const handlePt = this.getCornerHandlePoint(hit.index);
          this.drag = {
            type: 'node',
            index: hit.index,
            startScreen: sp,
            startWorld: wp,
            handleOffset: G.sub(handlePt, wp),
            origCenter: { x: nd.cx, y: nd.cy },
            activated: false,
            origNodes: K.cloneNodes(this.app.state.nodes),
            mirrorMap: this.app.state.symmetry ? K.analyzeSymmetry(this.app.state.nodes).mirrorMap : null,
            moved: false,
          };
          el.style.cursor = K.isLocked(nd) ? 'not-allowed' : 'grabbing';
        } else if (hit && hit.type === 'edge') {
          this.app.selectNode(null);
          this.drag = {
            type: 'edge',
            index: hit.index,
            startScreen: sp,
            startWorld: wp,
            activated: false,
            origNodes: K.cloneNodes(this.app.state.nodes),
            mirrorMap: this.app.state.symmetry ? K.analyzeSymmetry(this.app.state.nodes).mirrorMap : null,
            moved: false,
          };
          el.style.cursor = 'move';
        } else {
          this.app.selectNode(null);
          this.isPanning = true;
          this.panStart = { sx: sp.x, sy: sp.y, ox: this.offsetX, oy: this.offsetY };
          el.style.cursor = 'grabbing';
        }
        this.render();
      });

      el.addEventListener('pointermove', (e) => {
        this.altDown = e.altKey;
        const sp = getPos(e);
        const wp = this.screenToWorld(sp.x, sp.y);
        this.cursorWorld = wp;
        this.app.updateCursorReadout(wp);

        if (this.isPanning && this.panStart) {
          this.offsetX = this.panStart.ox + (sp.x - this.panStart.sx);
          this.offsetY = this.panStart.oy + (sp.y - this.panStart.sy);
          this.render();
          return;
        }

        if (this.drag) {
          if (this.drag.type === 'freehand') {
            const last = this.freehandPoints[this.freehandPoints.length - 1];
            if (!last || G.dist(last, wp) >= 2.5) {
              this.freehandPoints.push(wp);
              this.render();
            }
            return;
          }

          // 3-pixel click deadzone: clicking a corner cleanly selects it without accidental movement!
          if (!this.drag.activated) {
            if (Math.hypot(sp.x - this.drag.startScreen.x, sp.y - this.drag.startScreen.y) < 3) return;
            this.drag.activated = true;
          }

          if (this.drag.type === 'radius') {
            this._handleRadiusDrag(wp);
            return;
          }
          this._handleDragMove(wp);
          return;
        }

        if (this.app.state.tool === 'draw' || this.app.state.tool === 'freehand') {
          el.style.cursor = 'crosshair';
          this.render();
          return;
        }

        if (this.app.state.tool === 'add') {
          this.hover = this.hitTest(sp.x, sp.y);
          el.style.cursor = 'copy';
          this.render();
          return;
        }

        if (this.app.state.tool === 'pan' || this.spaceDown) {
          el.style.cursor = 'grab';
          return;
        }

        const hit = this.hitTest(sp.x, sp.y);
        this.hover = hit;
        el.style.cursor = hit
          ? (hit.type === 'radius' ? 'ew-resize' : hit.type === 'node' ? 'pointer' : 'move')
          : 'default';
        this.render();
      });

      el.addEventListener('pointerup', (e) => {
        if (el.hasPointerCapture(e.pointerId)) el.releasePointerCapture(e.pointerId);
        if (this.isPanning) {
          this.isPanning = false;
          this.panStart = null;
          el.style.cursor = this.spaceDown ? 'grab' : 'default';
        }
        if (this.drag) {
          if (this.drag.type === 'freehand') {
            const pts = this.freehandPoints.slice();
            this.freehandPoints = [];
            this.drag = null;
            this.app.applyFreehandSketch(pts);
            this.render();
            return;
          }
          const wasMoved = this.drag.moved;
          const wasRadius = this.drag.type === 'radius';
          this.drag = null;
          this.activeSnap = null;
          this.deadStopFeedback = null;
          el.style.cursor = 'default';
          if (wasMoved) {
            this.app.recomputeAll(true);
            this.app.commitHistory(wasRadius ? 'Drag corner radius' : 'Move corner');
          }
          this.render();
        }
      });

      el.addEventListener('dblclick', (e) => {
        const sp = getPos(e);
        const wp = this.screenToWorld(sp.x, sp.y);
        if (this.app.state.tool === 'draw') {
          this.finishDrawingLoop();
          return;
        }
        const hit = this.hitTest(sp.x, sp.y);
        if (hit && hit.type === 'edge') this.app.insertNodeOnEdge(hit.index, wp);
      });

      el.addEventListener('contextmenu', (e) => e.preventDefault());

      el.addEventListener('wheel', (e) => {
        e.preventDefault();
        const sp = getPos(e);
        const before = this.screenToWorld(sp.x, sp.y);
        const factor = e.deltaY < 0 ? 1.12 : 1 / 1.12;
        this.scale = G.clamp(this.scale * factor, 0.2, 25);
        const after = this.screenToWorld(sp.x, sp.y);
        this.offsetX += (after.x - before.x) * this.scale;
        this.offsetY -= (after.y - before.y) * this.scale;
        this.render();
      }, { passive: false });

      window.addEventListener('keydown', (e) => {
        if (e.key === 'Alt') this.altDown = true;
        if (e.target && (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT' || e.target.tagName === 'TEXTAREA')) return;
        if (e.code === 'Space') {
          this.spaceDown = true;
          el.style.cursor = 'grab';
        } else if (e.key === 'f' || e.key === 'F') {
          this.fitView();
        } else if ((e.key === 'l' || e.key === 'L') && this.app.state.selectedNode !== null) {
          this.app.cycleLockNode(this.app.state.selectedNode);
        } else if (e.key === 'Escape') {
          if (this.app.state.tool === 'draw' || this.app.state.tool === 'freehand') {
            this.drawPoints = [];
            this.freehandPoints = [];
            this.app.setTool('select');
          } else {
            this.app.selectNode(null);
          }
          this.render();
        } else if (e.key === 'Enter' && this.app.state.tool === 'draw') {
          this.finishDrawingLoop();
        } else if ((e.key === 'Delete' || e.key === 'Backspace') && this.app.state.selectedNode !== null) {
          e.preventDefault();
          this.app.deleteNode(this.app.state.selectedNode);
        } else if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'z') {
          e.preventDefault();
          if (e.shiftKey) this.app.redo();
          else this.app.undo();
        } else if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === 'y') {
          e.preventDefault();
          this.app.redo();
        } else if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(e.key) && this.app.state.selectedNode !== null) {
          e.preventDefault();
          const step = e.shiftKey ? 5.0 : 0.5;
          const dx = e.key === 'ArrowRight' ? step : e.key === 'ArrowLeft' ? -step : 0;
          const dy = e.key === 'ArrowUp' ? step : e.key === 'ArrowDown' ? -step : 0;
          this.app.nudgeSelectedNode(dx, dy);
        }
      });

      window.addEventListener('keyup', (e) => {
        if (e.key === 'Alt') this.altDown = false;
        if (e.code === 'Space') { this.spaceDown = false; el.style.cursor = 'default'; }
      });

      window.addEventListener('resize', () => this.resize());
    }

    _buildConstraintContext() {
      const st = this.app.state;
      return {
        lw: st.lw,
        rMin: st.rMin,
        stepoverFactor: st.stepoverFactor,
        symmetry: st.symmetry,
        handleMode: st.handleMode || 'curve',
        maxWrapDeg: st.maxWrapDeg || 220,
        deadStopRadius: st.deadStopRadius,
        deadStopBox: st.deadStopBox,
        deadStopSelfCross: st.deadStopRadius || st.deadStopBox,
        disableAllSnaps: this.altDown,
        snapBox: st.snapBox,
        snapStepover: st.snapStepover,
        snapAlign: st.snapAlign,
        snapGrid: st.snapGrid,
        gridStepMm: st.gridStepMm,
        freehandEpsilonMm: st.freehandEpsilonMm,
        snapThresholdMm: G.clamp(12 / this.scale, 3.0, 16.0),
        designSpacePoly: this.app.computed.designSpacePoly,
        designSpaceEdges: this.app.computed.designSpaceEdges,
      };
    }

    _handleRadiusDrag(wp) {
      const idx = this.drag.index;
      const st = this.app.state;
      const path = this.app.computed.path;
      const corner = path && path.corners && path.corners[idx];
      if (!corner || corner.degenerate) return;

      const mode = st.handleMode || 'curve';
      let newR, newCenter;
      if (mode === 'center') {
        // Radius handle is on the curve; keep center FIXED and drag radius directly!
        newR = Math.max(st.rMin, Math.min(180, G.dist(wp, corner.center)));
        newCenter = corner.center;
      } else {
        // Radius handle is at center; keep on-curve apex FIXED while changing radius!
        const curvePt = corner.curvePt;
        newR = Math.max(st.rMin, Math.min(180, G.dist(wp, curvePt)));
        const dirToC = G.normalize(G.sub(corner.center, curvePt));
        newCenter = G.add(curvePt, G.scale(dirToC, newR));
      }

      let cand = K.cloneNodes(this.app.state.nodes);
      cand[idx].radius = Number(newR.toFixed(1));
      cand[idx].cx = newCenter.x;
      cand[idx].cy = newCenter.y;
      if (st.symmetry && this.drag.mirrorMap) {
        const m = this.drag.mirrorMap[idx];
        if (m === idx) cand[idx].cx = 0;
        else if (m >= 0 && !K.isLocked(cand[m])) {
          cand[m].radius = cand[idx].radius;
          cand[m].cx = -newCenter.x;
          cand[m].cy = newCenter.y;
        }
      }
      cand = K.enforceFullLockedAnchors(cand, st.rMin, st.symmetry, this.drag.mirrorMap);

      const ctx = this._buildConstraintContext();
      if (K.evaluateHardConstraints(cand, ctx).valid) {
        this.drag.moved = true;
        this.app.setNodesLive(cand);
        this.render();
      }
    }

    _handleDragMove(wp) {
      const ctx = this._buildConstraintContext();
      const currNodes = this.app.state.nodes;
      let res;

      if (this.drag.type === 'node') {
        const mode = this.app.state.handleMode || 'curve';
        let targetPt;
        if (mode === 'center') {
          targetPt = {
            x: this.drag.origCenter.x + (wp.x - this.drag.startWorld.x),
            y: this.drag.origCenter.y + (wp.y - this.drag.startWorld.y),
          };
        } else {
          // On-Curve or Virtual Corner mode: target handle point directly under cursor!
          targetPt = G.add(wp, this.drag.handleOffset);
        }
        res = K.solveVertexDrag(currNodes, this.drag.index, targetPt, ctx, this.drag.mirrorMap);

        // If corner flipped cleanly across 0° into negative bend, update center drag anchor to prevent rubber-band!
        if (res.didFlip) {
          this.drag.startWorld = wp;
          this.drag.origCenter = { x: res.nodes[this.drag.index].cx, y: res.nodes[this.drag.index].cy };
          this.drag.handleOffset = { x: 0, y: 0 };
        }
      } else {
        const origA = this.drag.origNodes[this.drag.index];
        const currA = currNodes[this.drag.index];
        const targetA = {
          x: origA.cx + (wp.x - this.drag.startWorld.x),
          y: origA.cy + (wp.y - this.drag.startWorld.y),
        };
        const incDelta = { x: targetA.x - currA.cx, y: targetA.y - currA.cy };
        res = K.solveSegmentDrag(currNodes, this.drag.index, incDelta, ctx, this.drag.mirrorMap);
      }

      if (res.stopReason !== 'locked') this.drag.moved = true;
      this.activeSnap = res.snapInfo;
      const fbPos = this.getCornerHandlePoint(this.drag.index);
      this.deadStopFeedback = res.hitStop ? {
        reason: res.stopReason, detail: res.stopDetail, pos: fbPos,
      } : null;

      this.app.setNodesLive(res.nodes);
      this.render();
    }

    _handleDrawClick(wp, sp) {
      let pt = { x: wp.x, y: wp.y };
      const st = this.app.state;
      const snapMm = G.clamp(12 / this.scale, 3, 14);
      if (Math.abs(pt.x) <= snapMm) pt.x = 0;
      else if (st.snapGrid && st.gridStepMm > 0) {
        pt.x = Math.round(pt.x / st.gridStepMm) * st.gridStepMm;
        pt.y = Math.round(pt.y / st.gridStepMm) * st.gridStepMm;
      }

      if (this.drawPoints.length >= 3) {
        const p0s = this.worldToScreen(this.drawPoints[0].x, this.drawPoints[0].y);
        if (Math.hypot(p0s.x - sp.x, p0s.y - sp.y) < 16) {
          this.finishDrawingLoop();
          return;
        }
      }

      // Guard accidental double-click duplicate point
      const prev = this.drawPoints[this.drawPoints.length - 1];
      if (!prev || G.dist(prev, pt) > 2.0) {
        this.drawPoints.push(pt);
      }
      this.render();
    }

    finishDrawingLoop() {
      if (this.drawPoints.length < 3) {
        this.drawPoints = [];
        this.app.setTool('select');
        this.render();
        return;
      }
      let pts = this.drawPoints.slice();
      if (this.app.state.symmetry) {
        const allLeft = pts.every(p => p.x <= 1.0);
        const allRight = pts.every(p => p.x >= -1.0);
        if (allLeft || allRight) {
          const mirrored = [];
          for (const p of pts) mirrored.push({ x: p.x, y: p.y });
          for (let i = pts.length - 1; i >= 0; i--) {
            if (Math.abs(pts[i].x) > 0.5) mirrored.push({ x: -pts[i].x, y: pts[i].y });
          }
          pts = mirrored;
        }
      }
      // Untangle any accidental crossing in clicked loop before creating corners
      pts = K.untanglePolygonPoints(pts);
      let cNodes = G.polygonToCircleNodes(pts, this.app.state.rMin);
      if (this.app.state.symmetry) cNodes = K.enforceXSymmetry(cNodes, 'left', this.app.state.rMin);
      this.drawPoints = [];
      this.app.replaceAllNodes(cNodes, 'Draw new closed loop');
      this.app.setTool('select');
      this.render();
    }

    // =========================================================================
    // RENDER PIPELINE
    // =========================================================================

    render() {
      const ctx = this.ctx;
      const w = this.canvas.width / this.dpr;
      const h = this.canvas.height / this.dpr;

      ctx.save();
      ctx.setTransform(this.dpr, 0, 0, this.dpr, 0, 0);

      ctx.fillStyle = '#0d1117';
      ctx.fillRect(0, 0, w, h);

      this._drawGrid(ctx, w, h);
      if (this.app.state.symmetry) this._drawSymmetryAxis(ctx, w, h);
      this._drawDesignSpace(ctx);
      if (this.app.state.showRig) this._drawTestingRig(ctx);
      this._drawBridge(ctx);
      if (this.app.state.showAdjacencyWarnings) this._drawAdjacencyWarnings(ctx);

      if (this.app.state.tool === 'draw' && this.drawPoints.length > 0) this._drawActiveDrawing(ctx);
      if (this.freehandPoints.length > 1) this._drawFreehandStroke(ctx);

      if (this.activeSnap && this.app.state.showSnapBadges) this._drawSnapGuides(ctx, this.activeSnap);
      if (this.deadStopFeedback && this.app.state.showSnapBadges) this._drawDeadStopBadge(ctx, this.deadStopFeedback);

      if (this.app.state.showFemHeatmap && this.app.computed.fem && this.app.computed.fem.ok && !this.drag) {
        this._drawFemColorbar(ctx, w, h);
      }

      ctx.restore();
    }

    _drawGrid(ctx, w, h) {
      const topLeft = this.screenToWorld(0, 0);
      const botRight = this.screenToWorld(w, h);
      const minX = Math.min(topLeft.x, botRight.x), maxX = Math.max(topLeft.x, botRight.x);
      const minY = Math.min(topLeft.y, botRight.y), maxY = Math.max(topLeft.y, botRight.y);

      const rawMm = 45 / this.scale;
      const steps = [1, 2, 5, 10, 25, 50, 100, 200];
      let major = steps[steps.length - 1];
      for (const s of steps) { if (s >= rawMm) { major = s; break; } }
      const minor = major / 5;

      if (minor * this.scale >= 7) {
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.055)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        for (let x = Math.floor(minX / minor) * minor; x <= maxX; x += minor) {
          const sx = this.worldToScreen(x, 0).x; ctx.moveTo(sx, 0); ctx.lineTo(sx, h);
        }
        for (let y = Math.floor(minY / minor) * minor; y <= maxY; y += minor) {
          const sy = this.worldToScreen(0, y).y; ctx.moveTo(0, sy); ctx.lineTo(w, sy);
        }
        ctx.stroke();
      }

      ctx.strokeStyle = 'rgba(148, 163, 184, 0.13)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let x = Math.floor(minX / major) * major; x <= maxX; x += major) {
        const sx = this.worldToScreen(x, 0).x; ctx.moveTo(sx, 0); ctx.lineTo(sx, h);
      }
      for (let y = Math.floor(minY / major) * major; y <= maxY; y += major) {
        const sy = this.worldToScreen(0, y).y; ctx.moveTo(0, sy); ctx.lineTo(w, sy);
      }
      ctx.stroke();

      const o = this.worldToScreen(0, 0);
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.25)';
      ctx.beginPath();
      ctx.moveTo(0, o.y); ctx.lineTo(w, o.y);
      ctx.moveTo(o.x, 0); ctx.lineTo(o.x, h);
      ctx.stroke();

      const barPx = major * this.scale;
      const bx = 20, by = h - 24;
      ctx.strokeStyle = 'rgba(203, 213, 225, 0.65)';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(bx, by - 4); ctx.lineTo(bx, by); ctx.lineTo(bx + barPx, by); ctx.lineTo(bx + barPx, by - 4);
      ctx.stroke();
      ctx.fillStyle = 'rgba(203, 213, 225, 0.75)';
      ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
      ctx.textAlign = 'center';
      ctx.fillText(`${major} mm`, bx + barPx * 0.5, by - 7);
    }

    _drawSymmetryAxis(ctx, w, h) {
      const o = this.worldToScreen(0, 0);
      ctx.save();
      ctx.strokeStyle = 'rgba(168, 85, 247, 0.55)';
      ctx.lineWidth = 1.25;
      ctx.setLineDash([8, 5, 2, 5]);
      ctx.beginPath(); ctx.moveTo(o.x, 0); ctx.lineTo(o.x, h); ctx.stroke();
      ctx.fillStyle = 'rgba(192, 132, 252, 0.85)';
      ctx.font = '600 10px system-ui, sans-serif';
      ctx.textAlign = 'left';
      ctx.fillText('SYM X=0', o.x + 6, 22);
      ctx.restore();
    }

    _drawDesignSpace(ctx) {
      const poly = this.app.computed.designSpacePoly;
      const ds = this.app.state.designSpace;
      if (!poly || poly.length < 3) return;
      const boxCheck = this.app.computed.boxCheck;
      const violated = boxCheck && !boxCheck.inside;

      ctx.save();
      ctx.beginPath();
      poly.forEach((p, idx) => {
        const s = this.worldToScreen(p.x, p.y);
        if (idx === 0) ctx.moveTo(s.x, s.y); else ctx.lineTo(s.x, s.y);
      });
      ctx.closePath();
      ctx.fillStyle = violated ? 'rgba(239, 68, 68, 0.08)' : 'rgba(239, 68, 68, 0.035)';
      ctx.fill();
      ctx.strokeStyle = violated ? '#ff4d4f' : '#ef4444';
      ctx.lineWidth = violated ? 2.4 : 1.8;
      ctx.stroke();

      if (this.app.state.showDimensions) {
        const hw = ds.width / 2;
        ctx.fillStyle = 'rgba(248, 113, 113, 0.85)';
        ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.textAlign = 'center';
        const topMid = this.worldToScreen(0, ds.topHeight);
        ctx.fillText(`${ds.width.toFixed(0)} mm`, topMid.x + 65, topMid.y - 10);

        const leftMid = this.worldToScreen(-hw, ds.topHeight * 0.5);
        ctx.save();
        ctx.translate(leftMid.x - 16, leftMid.y);
        ctx.rotate(-Math.PI / 2);
        ctx.fillText(`${ds.topHeight.toFixed(0)} mm`, 0, 0);
        ctx.restore();

        if (ds.hasTrapezoid && ds.bottomDepth > 0) {
          const botSpan = ds.width - 2 * (ds.shelfWidth + ds.slopeRun);
          const botMid = this.worldToScreen(0, -ds.bottomDepth);
          ctx.fillText(`${botSpan.toFixed(0)} mm (depth ${ds.bottomDepth.toFixed(0)} mm)`, botMid.x, botMid.y + 18);
          const shelfMid = this.worldToScreen(-hw + ds.shelfWidth * 0.5, 0);
          ctx.fillText(`${ds.shelfWidth.toFixed(0)}`, shelfMid.x, shelfMid.y + 14);
        }
      }
      ctx.restore();
    }

    _drawTestingRig(ctx) {
      const ds = this.app.state.designSpace;
      const hw = ds.width / 2;
      const loadD = C.ASSIGNMENT_LIMITS.loadRollerDiameterMm;
      const loadR = loadD / 2;

      ctx.save();
      const rollerCenter = this.worldToScreen(0, ds.topHeight + loadR);
      const rPx = loadR * this.scale;
      ctx.fillStyle = 'rgba(251, 146, 60, 0.16)';
      ctx.strokeStyle = '#fb923c';
      ctx.lineWidth = 1.6;
      ctx.beginPath(); ctx.arc(rollerCenter.x, rollerCenter.y, rPx, 0, Math.PI * 2); ctx.fill(); ctx.stroke();

      ctx.beginPath();
      ctx.moveTo(rollerCenter.x - 4, rollerCenter.y); ctx.lineTo(rollerCenter.x + 4, rollerCenter.y);
      ctx.moveTo(rollerCenter.x, rollerCenter.y - 4); ctx.lineTo(rollerCenter.x, rollerCenter.y + 4);
      ctx.stroke();

      const arrowTopY = rollerCenter.y - rPx - 36;
      const arrowTipY = rollerCenter.y - rPx - 3;
      ctx.strokeStyle = '#f97316';
      ctx.fillStyle = '#f97316';
      ctx.lineWidth = 2.5;
      ctx.beginPath(); ctx.moveTo(rollerCenter.x, arrowTopY); ctx.lineTo(rollerCenter.x, arrowTipY); ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(rollerCenter.x, arrowTipY + 2);
      ctx.lineTo(rollerCenter.x - 6, arrowTipY - 9);
      ctx.lineTo(rollerCenter.x + 6, arrowTipY - 9);
      ctx.closePath(); ctx.fill();

      ctx.font = '600 11px system-ui, sans-serif';
      ctx.textAlign = 'left';
      ctx.fillText(`F = 15 kN (Ø${loadD} mm)`, rollerCenter.x + 10, arrowTopY + 14);

      const supSpan = (typeof ds.supportSpanMm === 'number' && ds.supportSpanMm > 20)
        ? ds.supportSpanMm
        : C.DEFAULT_DESIGN_SPACE.supportSpanMm;
      const supOffset = supSpan * 0.5;
      for (const sx of [-supOffset, supOffset]) {
        const sc = this.worldToScreen(sx, -loadR);
        ctx.fillStyle = 'rgba(56, 189, 248, 0.14)';
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.5;
        ctx.beginPath(); ctx.arc(sc.x, sc.y, rPx, 0, Math.PI * 2); ctx.fill(); ctx.stroke();

        // Center crosshair + top contact tick at y = 0
        ctx.beginPath();
        ctx.moveTo(sc.x - 3.5, sc.y); ctx.lineTo(sc.x + 3.5, sc.y);
        ctx.moveTo(sc.x, sc.y - 3.5); ctx.lineTo(sc.x, sc.y + 3.5);
        ctx.stroke();

        const ty = sc.y + rPx;
        ctx.beginPath();
        ctx.moveTo(sc.x, ty); ctx.lineTo(sc.x - 9, ty + 13); ctx.lineTo(sc.x + 9, ty + 13);
        ctx.closePath(); ctx.stroke();
      }

      if (this.app.state.showDimensions) {
        const sL = this.worldToScreen(-supOffset, -loadR);
        const sR = this.worldToScreen(supOffset, -loadR);
        const dimY = Math.max(sL.y + rPx + 24, this.worldToScreen(0, ds.hasTrapezoid ? -ds.bottomDepth : 0).y + 30);
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.55)';
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        ctx.moveTo(sL.x, sL.y + rPx + 14); ctx.lineTo(sL.x, dimY + 4);
        ctx.moveTo(sR.x, sR.y + rPx + 14); ctx.lineTo(sR.x, dimY + 4);
        ctx.moveTo(sL.x, dimY); ctx.lineTo(sR.x, dimY);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = '#7dd3fc';
        ctx.font = '600 10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.textAlign = 'center';
        ctx.fillText(`Support Span: ${supSpan.toFixed(0)} mm (±${supOffset.toFixed(1)})`, (sL.x + sR.x) * 0.5, dimY + 13);
      }
      ctx.restore();
    }

    _drawBridge(ctx) {
      const st = this.app.state;
      const path = this.app.computed.path;
      const union = this.app.computed.union;
      const nodes = st.nodes;
      if (!path || !path.primitives || path.primitives.length === 0) return;

      // 1. Merged 2D Solid Footprint (DCEL when idle; silky-fast native stroke during active drag!)
      if (st.showSolidBead && union && union.bodies && union.bodies.length > 0 && !this.drag) {
        ctx.save();
        ctx.beginPath();
        for (const body of union.bodies) {
          this._tracePoly(ctx, body.outer);
          for (const hole of body.holes) this._tracePoly(ctx, hole);
        }
        ctx.fillStyle = 'rgba(56, 189, 248, 0.28)';
        ctx.fill('evenodd');
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.5;
        ctx.stroke();
        ctx.restore();
      } else if (st.showSolidBead) {
        ctx.save();
        this._traceCenterline(ctx, path);
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.34)';
        ctx.lineWidth = st.lw * this.scale;
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.stroke();
        ctx.restore();
      }

      // 1b. COMSOL-style 2D Plane-Stress von Mises Heatmap (batched 64-bin fill, <2 ms!)
      if (st.showFemHeatmap && this.app.computed.fem && this.app.computed.fem.ok && !this.drag) {
        this._drawFemHeatmap(ctx, this.app.computed.fem);
      }

      // 2. Box violation highlight
      const boxCheck = this.app.computed.boxCheck;
      if (boxCheck && !boxCheck.inside && boxCheck.violatingPrimitives) {
        ctx.save();
        ctx.strokeStyle = 'rgba(239, 68, 68, 0.55)';
        ctx.lineWidth = st.lw * this.scale;
        ctx.lineCap = 'round';
        for (const v of boxCheck.violatingPrimitives) {
          ctx.beginPath(); this._traceSinglePrimitive(ctx, v.prim); ctx.stroke();
        }
        ctx.restore();
      }

      // 3. Exact Centerline Path
      if (st.showCenterline) {
        ctx.save();
        this._traceCenterline(ctx, path);
        ctx.strokeStyle = '#34d399';
        ctx.lineWidth = 1.8;
        ctx.stroke();

        if (this.hover && this.hover.type === 'edge') {
          ctx.strokeStyle = '#facc15';
          ctx.lineWidth = 3.2;
          for (const prim of path.primitives) {
            if (prim.type === 'line' && prim.edgeIndex === this.hover.index) {
              ctx.beginPath(); this._traceSinglePrimitive(ctx, prim); ctx.stroke();
            }
          }
        } else if (this.hover && this.hover.type === 'node') {
          ctx.strokeStyle = '#facc15';
          ctx.lineWidth = 3.0;
          for (const prim of path.primitives) {
            if (prim.type === 'arc' && prim.nodeIndex === this.hover.index) {
              ctx.beginPath(); this._traceSinglePrimitive(ctx, prim); ctx.stroke();
            }
          }
        }
        ctx.restore();
      }

      // 4. Optional Virtual Corner Construction Lines (in 'virtual' mode)
      if (st.showControlCage && st.handleMode === 'virtual' && path.corners && path.corners.length >= 3) {
        ctx.save();
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.32)';
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        for (const c of path.corners) {
          if (!c.virtualPt || !c.tIn || !c.tOut) continue;
          const v = this.worldToScreen(c.virtualPt.x, c.virtualPt.y);
          const ti = this.worldToScreen(c.tIn.x, c.tIn.y);
          const to = this.worldToScreen(c.tOut.x, c.tOut.y);
          ctx.beginPath(); ctx.moveTo(ti.x, ti.y); ctx.lineTo(v.x, v.y); ctx.lineTo(to.x, to.y); ctx.stroke();
        }
        ctx.restore();
      }

      // 5. Center of Mass Crosshair
      if (st.showCentroid && union && union.totalAreaMm2 > 1) {
        const cm = this.worldToScreen(union.centroid.x, union.centroid.y);
        ctx.save();
        ctx.strokeStyle = 'rgba(250, 204, 21, 0.7)';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.arc(cm.x, cm.y, 4.5, 0, Math.PI * 2);
        ctx.moveTo(cm.x - 8, cm.y); ctx.lineTo(cm.x + 8, cm.y);
        ctx.moveTo(cm.x, cm.y - 8); ctx.lineTo(cm.x, cm.y + 8);
        ctx.stroke();
        ctx.restore();
      }

      // 6. Corner Handles (On-Curve / Arc Center / Virtual Corner) + Distinct Dual-Lock Badges!
      if (st.showControlCage) {
        const selIdx = st.selectedNode;
        const symMap = st.symmetry ? K.analyzeSymmetry(nodes).mirrorMap : null;
        const mirOfSel = (selIdx !== null && symMap) ? symMap[selIdx] : -1;
        const mode = st.handleMode || 'curve';

        for (let i = 0; i < nodes.length; i++) {
          const cor = path.corners[i];
          const hp = this.getCornerHandlePoint(i);
          const p = this.worldToScreen(hp.x, hp.y);
          const lockMode = K.getLockMode(nodes[i]);
          const isSel = (i === selIdx);
          const isMirSel = (i === mirOfSel && i !== selIdx);
          const isHov = (this.hover && this.hover.type === 'node' && this.hover.index === i);
          const rad = isSel ? 6.5 : isHov ? 6 : 4.8;

          ctx.save();

          // In 'center' mode, draw subtle radial dashed link from center handle to curve
          if (mode === 'center' && cor && cor.curvePt) {
            const cp = this.worldToScreen(cor.curvePt.x, cor.curvePt.y);
            ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
            ctx.lineWidth = 1;
            ctx.setLineDash([3, 3]);
            ctx.beginPath(); ctx.moveTo(p.x, p.y); ctx.lineTo(cp.x, cp.y); ctx.stroke();
            ctx.setLineDash([]);
          }

          // Distinct visual rings for Lock Center (amber) vs Lock Full (rose-red diamond/ring!)
          if (lockMode === 'center') {
            ctx.beginPath();
            ctx.arc(p.x, p.y, rad + 4, 0, Math.PI * 2);
            ctx.strokeStyle = '#f59e0b';
            ctx.lineWidth = 2;
            ctx.stroke();
            // Also mark fixed arc center with a small amber pin if handle isn't on center
            if (mode !== 'center' && cor && cor.center) {
              const cc = this.worldToScreen(cor.center.x, cor.center.y);
              ctx.strokeStyle = 'rgba(245, 158, 11, 0.5)';
              ctx.setLineDash([2, 2]);
              ctx.beginPath(); ctx.moveTo(p.x, p.y); ctx.lineTo(cc.x, cc.y); ctx.stroke();
              ctx.setLineDash([]);
              ctx.fillStyle = '#f59e0b';
              ctx.beginPath(); ctx.arc(cc.x, cc.y, 3, 0, Math.PI * 2); ctx.fill();
            }
          } else if (lockMode === 'full') {
            // Double crimson lock ring + square anchor frame
            ctx.strokeStyle = '#f43f5e';
            ctx.lineWidth = 2;
            ctx.strokeRect(p.x - (rad + 3.5), p.y - (rad + 3.5), (rad + 3.5) * 2, (rad + 3.5) * 2);
          }

          ctx.beginPath();
          ctx.arc(p.x, p.y, rad, 0, Math.PI * 2);
          ctx.fillStyle = lockMode === 'full' ? '#f43f5e'
            : lockMode === 'center' ? '#f59e0b'
            : isSel ? '#facc15'
            : isMirSel ? '#c084fc'
            : isHov ? '#38bdf8'
            : mode === 'center' ? '#0ea5e9'
            : mode === 'virtual' ? '#334155'
            : '#0f172a';
          ctx.fill();
          ctx.lineWidth = isSel || isHov ? 2.2 : 1.7;
          ctx.strokeStyle = lockMode === 'full' ? '#ffe4e6'
            : lockMode === 'center' ? '#fef3c7'
            : isSel ? '#fef08a' : isMirSel ? '#e9d5ff' : '#e2e8f0';
          ctx.stroke();

          // Draggable Corner Radius Handle for selected unlocked corner
          if (isSel && lockMode === 'none') {
            const rPt = this.getRadiusHandlePoint(i);
            if (rPt) {
              const rs = this.worldToScreen(rPt.x, rPt.y);
              ctx.strokeStyle = 'rgba(251, 146, 60, 0.75)';
              ctx.lineWidth = 1.4;
              ctx.setLineDash([3, 3]);
              ctx.beginPath(); ctx.moveTo(p.x, p.y); ctx.lineTo(rs.x, rs.y); ctx.stroke();
              ctx.setLineDash([]);

              const isRHov = this.hover && this.hover.type === 'radius';
              ctx.fillStyle = isRHov ? '#fde047' : '#f97316';
              ctx.strokeStyle = '#ffffff';
              ctx.lineWidth = 1.6;
              ctx.beginPath(); ctx.arc(rs.x, rs.y, isRHov ? 6 : 5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
            }
          }

          if (st.showCornerLabels && (isSel || isHov) && cor && !cor.degenerate) {
            const deg = (cor.sweepDeg || 0).toFixed(0);
            const lkTag = lockMode === 'full' ? '🔐 ' : lockMode === 'center' ? '🔒 ' : '';
            const label = `${lkTag}C${i} ${deg}° R=${cor.actualR.toFixed(1)}`;
            ctx.font = '600 10px ui-monospace, SFMono-Regular, Menlo, monospace';
            const tw = ctx.measureText(label).width;
            ctx.fillStyle = 'rgba(15, 23, 42, 0.9)';
            ctx.fillRect(p.x + 10, p.y - 16, tw + 8, 16);
            ctx.fillStyle = lockMode === 'full' ? '#fda4af' : lockMode === 'center' ? '#fde68a' : '#e2e8f0';
            ctx.textAlign = 'left';
            ctx.fillText(label, p.x + 14, p.y - 4);
          }

          ctx.restore();
        }
      }
    }

    _getFemFieldMeta(fem) {
      const mode = (this.app.state && this.app.state.femFieldMode) || 'vm';
      if (mode === 'tau_xy' && fem.elemTxy) {
        const peakAbs = Math.max(fem.maxTxyBody || 0, 1);
        const maxScaleMpa = Math.max(10, Math.min(80, Math.ceil((peakAbs * 1.15) / 5) * 5));
        return {
          mode: 'tau_xy',
          title: 'Shear τ_xy',
          signed: true,
          values: fem.elemTxy,
          lut: FEM_SHEAR_LUT,
          maxScaleMpa,
          peakVal: fem.maxTxySigned !== undefined ? fem.maxTxySigned : fem.maxTxyBody,
          peakAbs: fem.maxTxyBody || 0,
          peakPt: fem.maxTxyPt,
          peakLabel: `Peak τ_xy ${(fem.maxTxySigned >= 0 ? '+' : '')}${(fem.maxTxySigned || 0).toFixed(1)} MPa`,
        };
      }
      if (mode === 'tau_max' && fem.elemTauMax) {
        const peak = Math.max(fem.maxTauMaxBody || 0, 1);
        const maxScaleMpa = Math.max(15, Math.min(80, Math.ceil((Math.max(peak * 1.15, 30)) / 5) * 5));
        return {
          mode: 'tau_max',
          title: 'Max Shear',
          signed: false,
          values: fem.elemTauMax,
          lut: FEM_COLOR_LUT,
          maxScaleMpa,
          peakVal: fem.maxTauMaxBody || 0,
          peakAbs: fem.maxTauMaxBody || 0,
          peakPt: fem.maxTauMaxPt,
          peakLabel: `Peak τ_max ${(fem.maxTauMaxBody || 0).toFixed(1)} MPa`,
        };
      }
      const maxScaleMpa = Math.max(20, Math.min(120, Math.ceil(Math.max(fem.maxVmBody * 1.15, 60) / 10) * 10));
      return {
        mode: 'vm',
        title: 'von Mises',
        signed: false,
        values: fem.elemVm,
        lut: FEM_COLOR_LUT,
        maxScaleMpa,
        peakVal: fem.maxVmBody || 0,
        peakAbs: fem.maxVmBody || 0,
        peakPt: fem.maxVmPt,
        peakLabel: `Peak σ_vm ${fem.maxVmBody.toFixed(1)} MPa`,
      };
    }

    _drawFemHeatmap(ctx, fem) {
      if (!fem || !fem.elemCx || !fem.elemVm) return;
      const st = this.app.state;
      const stale = !!this.app.computed.femStale;
      const defScale = Number.isFinite(st.femDeformScale) ? st.femDeformScale : 1;
      const meta = this._getFemFieldMeta(fem);
      const values = meta.values;
      if (!values) return;
      const n = fem.elemCx.length;
      const halfPx = (fem.h * this.scale) * 0.5 + 0.35;
      const sizePx = fem.h * this.scale + 0.7;

      const buckets = new Array(FEM_COLOR_BINS);
      for (let b = 0; b < FEM_COLOR_BINS; b++) buckets[b] = [];

      if (meta.signed) {
        const invRange = 0.5 / meta.maxScaleMpa;
        for (let i = 0; i < n; i++) {
          const t = 0.5 + values[i] * invRange;
          let bin = Math.floor(t * (FEM_COLOR_BINS - 1));
          if (bin < 0) bin = 0;
          else if (bin >= FEM_COLOR_BINS) bin = FEM_COLOR_BINS - 1;
          buckets[bin].push(i);
        }
      } else {
        const invMax = (FEM_COLOR_BINS - 1) / meta.maxScaleMpa;
        for (let i = 0; i < n; i++) {
          let bin = Math.floor(values[i] * invMax);
          if (bin < 0) bin = 0;
          else if (bin >= FEM_COLOR_BINS) bin = FEM_COLOR_BINS - 1;
          buckets[bin].push(i);
        }
      }

      ctx.save();
      if (stale) ctx.globalAlpha = 0.45;
      const wHalf = (this.canvas.width / this.dpr) * 0.5 + this.offsetX;
      const hHalf = (this.canvas.height / this.dpr) * 0.5 + this.offsetY;
      const sc = this.scale;

      for (let b = 0; b < FEM_COLOR_BINS; b++) {
        const idxs = buckets[b];
        if (idxs.length === 0) continue;
        ctx.fillStyle = meta.lut[b];
        ctx.beginPath();
        for (let k = 0; k < idxs.length; k++) {
          const i = idxs[k];
          const wx = fem.elemCx[i] + defScale * fem.elemUx[i];
          const wy = fem.elemCy[i] + defScale * fem.elemUy[i];
          const sx = wHalf + wx * sc;
          const sy = hHalf - wy * sc;
          ctx.rect(sx - halfPx, sy - halfPx, sizePx, sizePx);
        }
        ctx.fill();
      }

      // Peak body stress marker for active field
      if (meta.peakPt) {
        const pm = this.worldToScreen(meta.peakPt.x, meta.peakPt.y);
        ctx.globalAlpha = stale ? 0.55 : 0.95;
        ctx.strokeStyle = '#fef08a';
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.arc(pm.x, pm.y, 6, 0, Math.PI * 2);
        ctx.stroke();
        ctx.fillStyle = 'rgba(15, 23, 42, 0.88)';
        const lbl = meta.peakLabel;
        ctx.font = '600 10.5px "JetBrains Mono", Consolas, monospace';
        const tw = ctx.measureText(lbl).width + 10;
        const boxX = (pm.x + 9 + tw > (this.canvas.width / this.dpr) - 82) ? (pm.x - 9 - tw) : (pm.x + 9);
        ctx.fillRect(boxX, pm.y - 10, tw, 18);
        ctx.strokeStyle = 'rgba(250, 204, 21, 0.7)';
        ctx.lineWidth = 1;
        ctx.strokeRect(boxX, pm.y - 10, tw, 18);
        ctx.fillStyle = '#fef08a';
        ctx.textAlign = 'left';
        ctx.textBaseline = 'middle';
        ctx.fillText(lbl, boxX + 5, pm.y - 1);
      }

      // Midspan deflection vertical indicator
      const topPt = this.worldToScreen(0, fem.topY - defScale * fem.topCenterDisp);
      const topRef = this.worldToScreen(0, fem.topY);
      if (defScale > 0) {
        ctx.strokeStyle = '#f87171';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.moveTo(topRef.x, topRef.y);
        ctx.lineTo(topPt.x, topPt.y);
        ctx.stroke();
      }
      ctx.restore();
    }

    _drawFemColorbar(ctx, w, h) {
      const fem = this.app.computed.fem;
      if (!fem || !fem.ok) return;
      const stale = !!this.app.computed.femStale;
      const meta = this._getFemFieldMeta(fem);
      const maxScaleMpa = meta.maxScaleMpa;

      const barW = 14;
      const barH = Math.min(200, Math.max(110, h * 0.34));
      const padR = 16;
      const x = w - padR - 50;
      const y = Math.max(66, (h - barH) * 0.5 - 14);

      ctx.save();
      ctx.fillStyle = 'rgba(15, 23, 42, 0.86)';
      ctx.strokeStyle = stale ? 'rgba(245, 158, 11, 0.65)' : 'rgba(51, 65, 85, 0.85)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      if (typeof ctx.roundRect === 'function') ctx.roundRect(x - 10, y - 30, 74, barH + 54, 7);
      else ctx.rect(x - 10, y - 30, 74, barH + 54);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = '#e2e8f0';
      ctx.font = '700 10px Inter, system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.fillText(meta.title, x + 27, y - 16);
      ctx.fillStyle = '#94a3b8';
      ctx.font = '10px "JetBrains Mono", Consolas, monospace';
      ctx.fillText('(MPa)', x + 27, y - 5);

      const grad = ctx.createLinearGradient(0, y + barH, 0, y);
      for (let i = 0; i <= 10; i++) {
        const t = i / 10;
        const rgb = meta.signed
          ? ((FEM && FEM.shearDivergingColorRGB) ? FEM.shearDivergingColorRGB(t) : [56, 189, 248])
          : (FEM ? FEM.stressColorRGB(t) : [56, 189, 248]);
        grad.addColorStop(t, `rgb(${rgb[0]},${rgb[1]},${rgb[2]})`);
      }
      ctx.fillStyle = grad;
      ctx.fillRect(x, y, barW, barH);
      ctx.strokeStyle = '#64748b';
      ctx.strokeRect(x, y, barW, barH);

      ctx.fillStyle = '#cbd5e1';
      ctx.font = '10px "JetBrains Mono", Consolas, monospace';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      const ticks = 4;
      for (let i = 0; i <= ticks; i++) {
        const frac = i / ticks;
        const ty = y + barH * (1 - frac);
        if (meta.signed) {
          const val = Math.round(maxScaleMpa * (2 * frac - 1));
          const sign = val > 0 ? '+' : '';
          ctx.fillText(`${sign}${val}`, x + barW + 4, ty);
        } else {
          const val = Math.round(maxScaleMpa * frac);
          ctx.fillText(String(val), x + barW + 5, ty);
        }
      }

      ctx.textAlign = 'center';
      ctx.font = '700 10px "JetBrains Mono", Consolas, monospace';
      ctx.fillStyle = stale ? '#fbbf24' : '#38bdf8';
      ctx.fillText(stale ? 'OUTDATED' : `δ ${fem.topCenterDisp.toFixed(2)}mm`, x + 27, y + barH + 14);
      ctx.restore();
    }

    _tracePoly(ctx, pts) {
      if (!pts || pts.length < 3) return;
      for (let i = 0; i < pts.length; i++) {
        const s = this.worldToScreen(pts[i].x, pts[i].y);
        if (i === 0) ctx.moveTo(s.x, s.y); else ctx.lineTo(s.x, s.y);
      }
      ctx.closePath();
    }

    _traceCenterline(ctx, path) {
      ctx.beginPath();
      for (let i = 0; i < path.primitives.length; i++) {
        const prim = path.primitives[i];
        if (prim.type === 'line') {
          const a = this.worldToScreen(prim.a.x, prim.a.y);
          const b = this.worldToScreen(prim.b.x, prim.b.y);
          if (i === 0) ctx.moveTo(a.x, a.y);
          ctx.lineTo(b.x, b.y);
        } else {
          const c = this.worldToScreen(prim.center.x, prim.center.y);
          ctx.arc(c.x, c.y, prim.radius * this.scale, -prim.startAngle, -(prim.startAngle + prim.sweep), prim.sweep > 0);
        }
      }
      ctx.closePath();
    }

    _traceSinglePrimitive(ctx, prim) {
      if (prim.type === 'line') {
        const a = this.worldToScreen(prim.a.x, prim.a.y);
        const b = this.worldToScreen(prim.b.x, prim.b.y);
        ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y);
      } else {
        const c = this.worldToScreen(prim.center.x, prim.center.y);
        ctx.arc(c.x, c.y, prim.radius * this.scale, -prim.startAngle, -(prim.startAngle + prim.sweep), prim.sweep > 0);
      }
    }

    _drawAdjacencyWarnings(ctx) {
      const adj = this.app.computed.adjacency;
      if (!adj) return;
      for (const hs of adj.hotspots) {
        const s = this.worldToScreen(hs.x, hs.y);
        const rPx = Math.max(12, this.app.state.lw * this.scale * 0.9);
        ctx.save();
        ctx.fillStyle = 'rgba(239, 68, 68, 0.28)';
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(s.x, s.y, rPx, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        this._drawPill(ctx, s.x, s.y - rPx - 10, `${hs.strandCount} LINES HOTSPOT`, '#dc2626', '#ffffff');
        ctx.restore();
      }
      for (const ov of adj.overlaps) {
        const s = this.worldToScreen(ov.x, ov.y);
        const rPx = Math.max(10, this.app.state.lw * this.scale * 0.7);
        ctx.save();
        ctx.fillStyle = 'rgba(245, 158, 11, 0.25)';
        ctx.strokeStyle = '#f59e0b';
        ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(s.x, s.y, rPx, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        this._drawPill(ctx, s.x, s.y - rPx - 10, `OVERLAP ${(ov.ratio * 100).toFixed(0)}%`, '#d97706', '#ffffff');
        ctx.restore();
      }
    }

    _drawFreehandStroke(ctx) {
      const pts = this.freehandPoints;
      ctx.save();
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = Math.max(2.5, this.app.state.lw * this.scale * 0.35);
      ctx.lineCap = 'round';
      ctx.lineJoin = 'round';
      ctx.beginPath();
      pts.forEach((p, idx) => {
        const s = this.worldToScreen(p.x, p.y);
        if (idx === 0) ctx.moveTo(s.x, s.y); else ctx.lineTo(s.x, s.y);
      });
      ctx.stroke();

      if (this.app.state.symmetry) {
        ctx.strokeStyle = 'rgba(192, 132, 252, 0.65)';
        ctx.setLineDash([6, 4]);
        ctx.beginPath();
        pts.forEach((p, idx) => {
          const s = this.worldToScreen(-p.x, p.y);
          if (idx === 0) ctx.moveTo(s.x, s.y); else ctx.lineTo(s.x, s.y);
        });
        ctx.stroke();
      }
      ctx.restore();
    }

    _drawActiveDrawing(ctx) {
      const pts = this.drawPoints.concat([this.cursorWorld]);
      ctx.save();
      ctx.strokeStyle = '#38bdf8';
      ctx.lineWidth = 2;
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      pts.forEach((p, idx) => {
        const s = this.worldToScreen(p.x, p.y);
        if (idx === 0) ctx.moveTo(s.x, s.y); else ctx.lineTo(s.x, s.y);
      });
      ctx.stroke();

      if (this.app.state.symmetry) {
        ctx.strokeStyle = 'rgba(192, 132, 252, 0.65)';
        ctx.beginPath();
        pts.forEach((p, idx) => {
          const s = this.worldToScreen(-p.x, p.y);
          if (idx === 0) ctx.moveTo(s.x, s.y); else ctx.lineTo(s.x, s.y);
        });
        ctx.stroke();
      }

      ctx.setLineDash([]);
      this.drawPoints.forEach((p, idx) => {
        const s = this.worldToScreen(p.x, p.y);
        ctx.beginPath();
        ctx.arc(s.x, s.y, idx === 0 ? 7 : 4.5, 0, Math.PI * 2);
        ctx.fillStyle = idx === 0 ? '#22c55e' : '#38bdf8';
        ctx.fill();
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 1.5;
        ctx.stroke();
      });
      ctx.restore();
    }

    _drawSnapGuides(ctx, snap) {
      ctx.save();
      if (snap.contacts && snap.contacts.length > 0) {
        for (const c of snap.contacts) {
          const s = this.worldToScreen(c.x, c.y);
          ctx.fillStyle = '#e879f9';
          ctx.strokeStyle = '#ffffff';
          ctx.lineWidth = 2;
          ctx.beginPath(); ctx.arc(s.x, s.y, 5.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        }
        const first = this.worldToScreen(snap.contacts[0].x, snap.contacts[0].y);
        this._drawPill(ctx, first.x, first.y - 18, snap.label || 'FLUSH TO BOX', '#a21caf', '#ffffff');
      }

      if (snap.guide) {
        const a = this.worldToScreen(snap.guide.from.x, snap.guide.from.y);
        const b = this.worldToScreen(snap.guide.to.x, snap.guide.to.y);
        ctx.strokeStyle = '#22d3ee';
        ctx.lineWidth = 2.2;
        ctx.setLineDash([4, 3]);
        ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
        ctx.setLineDash([]);
        for (const pt of [a, b]) {
          ctx.fillStyle = '#22d3ee';
          ctx.beginPath(); ctx.arc(pt.x, pt.y, 4, 0, Math.PI * 2); ctx.fill();
        }
        this._drawPill(ctx, (a.x + b.x) * 0.5, (a.y + b.y) * 0.5 - 16, snap.label || 'STEPOVER', '#0e7490', '#ffffff');
      }

      if (snap.guides) {
        ctx.strokeStyle = 'rgba(250, 204, 21, 0.7)';
        ctx.lineWidth = 1.2;
        ctx.setLineDash([4, 4]);
        for (const g of snap.guides) {
          const a = this.worldToScreen(g.a.x, g.a.y);
          const b = this.worldToScreen(g.b.x, g.b.y);
          ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
        }
      }
      ctx.restore();
    }

    _drawDeadStopBadge(ctx, fb) {
      if (!fb || !fb.pos) return;
      const s = this.worldToScreen(fb.pos.x, fb.pos.y);
      const label = fb.reason === 'locked'
        ? 'LOCKED CORNER (PRESS L TO CYCLE)'
        : fb.reason === 'max_bend'
        ? `MAX BEND LIMIT (${this.app.state.maxWrapDeg || 220}°)`
        : fb.reason === 'min_radius'
        ? 'LIMIT: MIN RADIUS'
        : fb.reason === 'design_space'
        ? 'LIMIT: DESIGN SPACE EDGE'
        : 'LIMIT: SELF-CROSS';
      this._drawPill(ctx, s.x, s.y + 22, label, '#b45309', '#fef3c7');
    }

    _drawPill(ctx, x, y, text, bg, fg) {
      ctx.save();
      ctx.font = '700 10px ui-monospace, SFMono-Regular, Menlo, monospace';
      const padX = 7;
      const tw = ctx.measureText(text).width;
      const bw = tw + padX * 2, bh = 18;
      const rx = x - bw * 0.5, ry = y - bh * 0.5;
      ctx.fillStyle = bg;
      ctx.beginPath();
      ctx.roundRect ? ctx.roundRect(rx, ry, bw, bh, 5) : ctx.rect(rx, ry, bw, bh);
      ctx.fill();
      ctx.fillStyle = fg;
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(text, x, y + 0.5);
      ctx.restore();
    }
  }

  root.BridgeCAD = root.BridgeCAD || {};
  root.BridgeCAD.BridgeCanvas = BridgeCanvas;
})(typeof window !== 'undefined' ? window : globalThis);
