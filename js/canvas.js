/**
 * Interactive HiDPI CAD Canvas Renderer & Pointer/Keyboard Controller:
 * - On-curve draggable corner handles (sitting directly ON the rounded centerline curve!)
 * - Direct rounded-corner arc dragging + interactive corner-radius handle dragging
 * - Freehand Sketch to Closest Fit mode (with live X-symmetry mirror preview!)
 * - Dead Stop / Auto-Curve / Loose constraint modes with live visual badges
 * - Merged 2D solid footprint (DCEL exact union — hollow cavities never fill!),
 *   centerline, 3-point bending rig overlay, snap guides, and 3+ hotspot halos!
 */
(function (root) {
  'use strict';

  const G = root.BridgeCAD.Geometry;
  const K = root.BridgeCAD.Constraints;
  const C = root.BridgeCAD.Constants;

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
      this.panStart = null;
      this.cursorWorld = { x: 0, y: 0 };

      this.activeSnap = null;
      this.deadStopFeedback = null;
      this.autoCurveFeedback = null;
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
      const padX = 110;
      const padY = 120;
      const scaleX = (w - padX * 2) / Math.max(100, b.width);
      const scaleY = (h - padY * 2) / Math.max(100, b.height + 60);
      this.scale = G.clamp(Math.min(scaleX, scaleY), 0.25, 12);
      const cx = (b.minX + b.maxX) * 0.5;
      const cy = (b.minY + b.maxY) * 0.5 + 8;
      this.offsetX = -cx * this.scale;
      this.offsetY = cy * this.scale;
      this.render();
    }

    /**
     * Get the displayed handle point for node `i`:
     * On-curve apex `corner.curvePt` when `onCurveHandles` is ON, else virtual vertex `nodes[i]`.
     */
    getNodeHandlePoint(i) {
      const st = this.app.state;
      const path = this.app.computed.path;
      if (st.onCurveHandles && path && path.corners && path.corners[i] && path.corners[i].curvePt) {
        return path.corners[i].curvePt;
      }
      return st.nodes[i];
    }

    hitTest(sx, sy) {
      const st = this.app.state;
      const nodes = st.nodes;
      const path = this.app.computed.path;
      const nodeHitPx = 13;
      const edgeHitPx = 9;

      // 0. Check selected node's Corner Radius Drag Handle (at arc center!)
      if (st.selectedNode !== null && path && path.corners && path.corners[st.selectedNode]) {
        const sc = path.corners[st.selectedNode];
        if (!sc.degenerate && !sc.isStraight && sc.center) {
          const cp = this.worldToScreen(sc.center.x, sc.center.y);
          if (Math.hypot(cp.x - sx, cp.y - sy) < 11) {
            return { type: 'radius', index: st.selectedNode };
          }
        }
      }

      // 1. Check corner handles (ON-CURVE apex or virtual vertex depending on mode)
      let bestNode = -1;
      let bestNodeD = nodeHitPx;
      for (let i = 0; i < nodes.length; i++) {
        const hp = this.getNodeHandlePoint(i);
        const p = this.worldToScreen(hp.x, hp.y);
        const d = Math.hypot(p.x - sx, p.y - sy);
        if (d < bestNodeD) { bestNodeD = d; bestNode = i; }
      }
      if (bestNode !== -1) return { type: 'node', index: bestNode };

      // 2. Check clicking directly on any rounded corner arc (drag corners directly!)
      const wPt = this.screenToWorld(sx, sy);
      const tolWorld = Math.max(edgeHitPx / this.scale, st.lw * 0.55);
      if (path && path.primitives) {
        let bestCorner = -1, bestCornerD = tolWorld;
        for (const prim of path.primitives) {
          if (prim.type === 'arc' && prim.isCornerArc) {
            const d = G.distPointToArc(wPt, prim);
            if (d < bestCornerD) { bestCornerD = d; bestCorner = prim.nodeIndex; }
          }
        }
        if (bestCorner !== -1) return { type: 'node', index: bestCorner };
      }

      // 3. Check straight or curved edge primitives
      if (path && path.primitives) {
        let bestEdge = -1, bestEdgeD = tolWorld;
        for (const prim of path.primitives) {
          if (prim.type === 'line') {
            const cp = G.closestPointOnSegment(wPt, prim.a, prim.b);
            if (cp.dist < bestEdgeD) { bestEdgeD = cp.dist; bestEdge = prim.edgeIndex; }
          } else if (prim.type === 'arc' && prim.isEdgeArc) {
            const d = G.distPointToArc(wPt, prim);
            if (d < bestEdgeD) { bestEdgeD = d; bestEdge = prim.edgeIndex; }
          }
        }
        if (bestEdge !== -1) return { type: 'edge', index: bestEdge, worldPt: wPt };
      }

      // 4. Fallback control polygon edges
      if (nodes.length >= 3) {
        const rawTol = edgeHitPx / this.scale;
        for (let i = 0; i < nodes.length; i++) {
          const cp = G.closestPointOnSegment(wPt, nodes[i], nodes[(i + 1) % nodes.length]);
          if (cp.dist < rawTol) return { type: 'edge', index: i, worldPt: wPt };
        }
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
          if (hit && hit.type === 'node') this.app.deleteNode(hit.index);
          return;
        }

        if (e.button !== 0) return;

        // FREEHAND SKETCH MODE
        if (this.app.state.tool === 'freehand') {
          this.freehandPoints = [wp];
          this.drag = { type: 'freehand' };
          el.style.cursor = 'crosshair';
          this.render();
          return;
        }

        // DRAW LOOP MODE (looser constraints while drawing!)
        if (this.app.state.tool === 'draw') {
          this._handleDrawClick(wp, sp);
          return;
        }

        // ADD NODE MODE
        if (this.app.state.tool === 'add') {
          const hit = this.hitTest(sp.x, sp.y);
          if (hit && hit.type === 'edge') this.app.insertNodeOnEdge(hit.index, wp);
          else this.app.insertNodeClosest(wp);
          return;
        }

        // SELECT / EDIT MODE
        const hit = this.hitTest(sp.x, sp.y);
        if (hit && hit.type === 'radius') {
          this.drag = {
            type: 'radius',
            index: hit.index,
            origNodes: K.cloneNodes(this.app.state.nodes),
            mirrorMap: this.app.state.symmetry ? K.analyzeSymmetry(this.app.state.nodes).mirrorMap : null,
            moved: false,
          };
          el.style.cursor = 'ew-resize';
        } else if (hit && hit.type === 'node') {
          this.app.selectNode(hit.index);
          this.drag = {
            type: 'node',
            index: hit.index,
            startWorld: wp,
            origNodes: K.cloneNodes(this.app.state.nodes),
            mirrorMap: this.app.state.symmetry ? K.analyzeSymmetry(this.app.state.nodes).mirrorMap : null,
            moved: false,
          };
          el.style.cursor = 'grabbing';
        } else if (hit && hit.type === 'edge') {
          this.app.selectNode(null);
          this.drag = {
            type: 'edge',
            index: hit.index,
            startWorld: wp,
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
          if (this.drag.moved) {
            this.app.commitHistory(this.drag.type === 'radius' ? 'Drag corner radius' : 'Drag geometry');
          }
          this.drag = null;
          this.activeSnap = null;
          this.deadStopFeedback = null;
          this.autoCurveFeedback = null;
          el.style.cursor = 'default';
          this.app.recomputeAll(true);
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
        if (e.target && (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT' || e.target.tagName === 'TEXTAREA')) return;
        if (e.code === 'Space') {
          this.spaceDown = true;
          el.style.cursor = 'grab';
        } else if (e.key === 'f' || e.key === 'F') {
          this.fitView();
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
        constraintMode: st.constraintMode,
        autoCurveEdges: st.autoCurveEdges,
        onCurveHandles: st.onCurveHandles,
        deadStopRadius: st.constraintMode !== 'loose' && st.deadStopRadius,
        deadStopBox: st.constraintMode !== 'loose' && st.deadStopBox,
        deadStopSelfCross: st.constraintMode !== 'loose',
        snapBox: st.snapBox,
        snapStepover: st.snapStepover,
        snapAlign: st.snapAlign,
        snapGrid: st.snapGrid,
        gridStepMm: st.gridStepMm,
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
      if (!corner || corner.isStraight || !corner.bisector) return;

      // Project cursor onto angle bisector from virtual vertex -> desired radius = d * sin(theta/2)
      const v = this.app.state.nodes[idx];
      const proj = Math.max(0, G.dot(G.sub(wp, v), corner.bisector));
      const newR = Math.max(st.rMin, Math.min(180, proj * corner.sinHalf));

      const cand = K.cloneNodes(this.app.state.nodes);
      cand[idx].radius = Number(newR.toFixed(1));
      if (st.symmetry && this.drag.mirrorMap) {
        const m = this.drag.mirrorMap[idx];
        if (m >= 0) cand[m].radius = cand[idx].radius;
      }

      const ctx = this._buildConstraintContext();
      if (st.constraintMode === 'loose' || K.evaluateHardConstraints(cand, ctx).valid) {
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
        res = K.solveVertexDrag(currNodes, this.drag.index, wp, ctx, this.drag.mirrorMap);
      } else {
        const origA = this.drag.origNodes[this.drag.index];
        const currA = currNodes[this.drag.index];
        const targetA = {
          x: origA.x + (wp.x - this.drag.startWorld.x),
          y: origA.y + (wp.y - this.drag.startWorld.y),
        };
        const incDelta = { x: targetA.x - currA.x, y: targetA.y - currA.y };
        res = K.solveSegmentDrag(currNodes, this.drag.index, incDelta, ctx, this.drag.mirrorMap);
      }

      this.drag.moved = true;
      this.activeSnap = res.snapInfo;
      const handlePt = res.path && res.path.corners && res.path.corners[this.drag.index]
        ? (this.app.state.onCurveHandles ? res.path.corners[this.drag.index].curvePt : res.nodes[this.drag.index])
        : res.nodes[this.drag.index];

      this.deadStopFeedback = res.hitStop ? {
        reason: res.stopReason, detail: res.stopDetail, pos: handlePt,
      } : null;

      this.autoCurveFeedback = res.autoCurved ? { pos: handlePt } : null;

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

      this.drawPoints.push(pt);
      this.render();
    }

    finishDrawingLoop() {
      if (this.drawPoints.length < 3) {
        this.drawPoints = [];
        this.app.setTool('select');
        this.render();
        return;
      }
      let finalNodes = this.drawPoints.slice();
      if (this.app.state.symmetry) {
        const allLeft = finalNodes.every(p => p.x <= 1.0);
        const allRight = finalNodes.every(p => p.x >= -1.0);
        if (allLeft || allRight) {
          const mirrored = [];
          for (const p of finalNodes) mirrored.push({ x: p.x, y: p.y });
          for (let i = finalNodes.length - 1; i >= 0; i--) {
            if (Math.abs(finalNodes[i].x) > 0.5) mirrored.push({ x: -finalNodes[i].x, y: finalNodes[i].y });
          }
          finalNodes = mirrored;
        } else {
          finalNodes = K.enforceXSymmetry(finalNodes, 'left');
        }
      }
      this.drawPoints = [];
      this.app.replaceAllNodes(finalNodes, 'Draw new closed loop');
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
      this._drawAdjacencyWarnings(ctx);

      if (this.app.state.tool === 'draw' && this.drawPoints.length > 0) this._drawActiveDrawing(ctx);
      if (this.freehandPoints.length > 1) this._drawFreehandStroke(ctx);

      if (this.activeSnap) this._drawSnapGuides(ctx, this.activeSnap);
      if (this.autoCurveFeedback) {
        const s = this.worldToScreen(this.autoCurveFeedback.pos.x, this.autoCurveFeedback.pos.y);
        this._drawPill(ctx, s.x, s.y - 24, 'AUTO-CURVED', '#0369a1', '#e0f2fe');
      }
      if (this.deadStopFeedback) this._drawDeadStopBadge(ctx, this.deadStopFeedback);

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
      ctx.beginPath();
      ctx.moveTo(o.x, 0); ctx.lineTo(o.x, h);
      ctx.stroke();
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
      ctx.beginPath();
      ctx.arc(rollerCenter.x, rollerCenter.y, rPx, 0, Math.PI * 2);
      ctx.fill(); ctx.stroke();

      ctx.beginPath();
      ctx.moveTo(rollerCenter.x - 4, rollerCenter.y); ctx.lineTo(rollerCenter.x + 4, rollerCenter.y);
      ctx.moveTo(rollerCenter.x, rollerCenter.y - 4); ctx.lineTo(rollerCenter.x, rollerCenter.y + 4);
      ctx.stroke();

      const arrowTopY = rollerCenter.y - rPx - 36;
      const arrowTipY = rollerCenter.y - rPx - 3;
      ctx.strokeStyle = '#f97316';
      ctx.fillStyle = '#f97316';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(rollerCenter.x, arrowTopY); ctx.lineTo(rollerCenter.x, arrowTipY);
      ctx.stroke();
      ctx.beginPath();
      ctx.moveTo(rollerCenter.x, arrowTipY + 2);
      ctx.lineTo(rollerCenter.x - 6, arrowTipY - 9);
      ctx.lineTo(rollerCenter.x + 6, arrowTipY - 9);
      ctx.closePath();
      ctx.fill();

      ctx.font = '600 11px system-ui, sans-serif';
      ctx.textAlign = 'left';
      ctx.fillText(`F = 15 kN (Ø${loadD} mm)`, rollerCenter.x + 10, arrowTopY + 14);

      const supOffset = ds.hasTrapezoid ? (hw - ds.shelfWidth * 0.5) : (hw - 35);
      for (const sx of [-supOffset, supOffset]) {
        const sc = this.worldToScreen(sx, -loadR);
        ctx.fillStyle = 'rgba(56, 189, 248, 0.14)';
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(sc.x, sc.y, rPx, 0, Math.PI * 2);
        ctx.fill(); ctx.stroke();

        const ty = sc.y + rPx;
        ctx.beginPath();
        ctx.moveTo(sc.x, ty); ctx.lineTo(sc.x - 9, ty + 13); ctx.lineTo(sc.x + 9, ty + 13);
        ctx.closePath();
        ctx.stroke();
      }
      ctx.restore();
    }

    _drawBridge(ctx) {
      const st = this.app.state;
      const path = this.app.computed.path;
      const union = this.app.computed.union;
      const nodes = st.nodes;
      if (!path || !path.primitives || path.primitives.length === 0) return;

      // 1. Merged 2D Solid Footprint (DCEL exact union — hollow cavities NEVER filled!)
      if (st.showSolidBead && union && union.bodies && union.bodies.length > 0) {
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
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.32)';
        ctx.lineWidth = st.lw * this.scale;
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.stroke();
        ctx.restore();
      }

      // 2. Box violation highlight
      const boxCheck = this.app.computed.boxCheck;
      if (boxCheck && !boxCheck.inside && boxCheck.violatingPrimitives) {
        ctx.save();
        ctx.strokeStyle = 'rgba(239, 68, 68, 0.6)';
        ctx.lineWidth = st.lw * this.scale;
        ctx.lineCap = 'round';
        for (const v of boxCheck.violatingPrimitives) {
          ctx.beginPath();
          this._traceSinglePrimitive(ctx, v.prim);
          ctx.stroke();
        }
        ctx.restore();
      }

      // 3. Exact Centerline Path (with curved-edge cyan accent when auto-curved!)
      if (st.showCenterline) {
        ctx.save();
        this._traceCenterline(ctx, path);
        ctx.strokeStyle = '#34d399';
        ctx.lineWidth = 1.8;
        ctx.stroke();

        // Highlight auto-curved arc edges distinctly in bright sky-blue!
        for (const prim of path.primitives) {
          if (prim.type === 'arc' && prim.isEdgeArc) {
            ctx.strokeStyle = '#38bdf8';
            ctx.lineWidth = 2.6;
            ctx.beginPath();
            this._traceSinglePrimitive(ctx, prim);
            ctx.stroke();
          }
        }

        // Highlight hovered segment or corner arc
        if (this.hover && this.hover.type === 'edge') {
          ctx.strokeStyle = '#facc15';
          ctx.lineWidth = 3.2;
          for (const prim of path.primitives) {
            if ((prim.type === 'line' || prim.isEdgeArc) && prim.edgeIndex === this.hover.index) {
              ctx.beginPath();
              this._traceSinglePrimitive(ctx, prim);
              ctx.stroke();
            }
          }
        } else if (this.hover && this.hover.type === 'node') {
          ctx.strokeStyle = '#facc15';
          ctx.lineWidth = 3.0;
          for (const prim of path.primitives) {
            if (prim.type === 'arc' && prim.isCornerArc && prim.nodeIndex === this.hover.index) {
              ctx.beginPath();
              this._traceSinglePrimitive(ctx, prim);
              ctx.stroke();
            }
          }
        }

        if (path.limitingEdges && path.limitingEdges.length > 0 && this.deadStopFeedback && this.deadStopFeedback.reason === 'min_radius') {
          ctx.strokeStyle = '#f59e0b';
          ctx.lineWidth = 3.5;
          for (const ei of path.limitingEdges) {
            for (const prim of path.primitives) {
              if (prim.type === 'arc' && prim.isCornerArc && (prim.nodeIndex === ei || prim.nodeIndex === (ei + 1) % nodes.length)) {
                ctx.beginPath();
                this._traceSinglePrimitive(ctx, prim);
                ctx.stroke();
              }
            }
          }
        }
        ctx.restore();
      }

      // 4. Optional virtual construction cage (only shown when virtual handles mode is chosen)
      if (st.showControlCage && !st.onCurveHandles && nodes.length >= 3) {
        ctx.save();
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.32)';
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        nodes.forEach((p, idx) => {
          const s = this.worldToScreen(p.x, p.y);
          if (idx === 0) ctx.moveTo(s.x, s.y); else ctx.lineTo(s.x, s.y);
        });
        ctx.closePath();
        ctx.stroke();
        ctx.restore();
      }

      // 5. Center of Mass Crosshair
      if (union && union.totalAreaMm2 > 1) {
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

      // 6. Interactive Corner Handles (ON THE CURVE by default!) + Selected Corner Radius Handle
      if (st.showControlCage) {
        const selIdx = st.selectedNode;
        const symMap = st.symmetry ? K.analyzeSymmetry(nodes).mirrorMap : null;
        const mirOfSel = (selIdx !== null && symMap) ? symMap[selIdx] : -1;

        for (let i = 0; i < nodes.length; i++) {
          const hp = this.getNodeHandlePoint(i);
          const p = this.worldToScreen(hp.x, hp.y);
          const isSel = (i === selIdx);
          const isMirSel = (i === mirOfSel && i !== selIdx);
          const isHov = (this.hover && this.hover.type === 'node' && this.hover.index === i);
          const hasCustomR = typeof nodes[i].radius === 'number' && nodes[i].radius > st.rMin + 0.05;
          const rad = isSel ? 6.5 : isHov ? 6 : 4.5;

          ctx.save();
          ctx.beginPath();
          ctx.arc(p.x, p.y, rad, 0, Math.PI * 2);
          ctx.fillStyle = isSel ? '#facc15'
            : isMirSel ? '#c084fc'
            : isHov ? '#38bdf8'
            : hasCustomR ? '#fb923c'
            : '#0f172a';
          ctx.fill();
          ctx.lineWidth = isSel || isHov ? 2.2 : 1.7;
          ctx.strokeStyle = isSel ? '#fef08a' : isMirSel ? '#e9d5ff' : '#e2e8f0';
          ctx.stroke();

          // Draw draggable Corner Radius Handle for selected corner!
          if (isSel && path.corners[i] && !path.corners[i].isStraight && path.corners[i].center) {
            const c = path.corners[i];
            const cs = this.worldToScreen(c.center.x, c.center.y);
            ctx.strokeStyle = 'rgba(251, 146, 60, 0.75)';
            ctx.lineWidth = 1.4;
            ctx.setLineDash([3, 3]);
            ctx.beginPath();
            ctx.moveTo(p.x, p.y); ctx.lineTo(cs.x, cs.y);
            ctx.stroke();
            ctx.setLineDash([]);

            const isRHov = this.hover && this.hover.type === 'radius';
            ctx.fillStyle = isRHov ? '#fde047' : '#f97316';
            ctx.strokeStyle = '#ffffff';
            ctx.lineWidth = 1.6;
            ctx.beginPath();
            ctx.arc(cs.x, cs.y, isRHov ? 6 : 5, 0, Math.PI * 2);
            ctx.fill(); ctx.stroke();

            ctx.fillStyle = 'rgba(15, 23, 42, 0.88)';
            const rLab = `Drag R=${c.actualR.toFixed(1)}`;
            ctx.font = '600 10px ui-monospace, SFMono-Regular, Menlo, monospace';
            const rtw = ctx.measureText(rLab).width;
            ctx.fillRect(cs.x + 8, cs.y - 8, rtw + 8, 16);
            ctx.fillStyle = '#fdba74';
            ctx.textAlign = 'left';
            ctx.fillText(rLab, cs.x + 12, cs.y + 3);
          }

          if ((isSel || isHov) && path.corners[i] && !path.corners[i].isStraight && path.corners[i].actualR > 0) {
            const c = path.corners[i];
            ctx.fillStyle = 'rgba(15, 23, 42, 0.88)';
            const label = `C${i} R=${c.actualR.toFixed(1)}`;
            ctx.font = '600 10px ui-monospace, SFMono-Regular, Menlo, monospace';
            const tw = ctx.measureText(label).width;
            ctx.fillRect(p.x + 9, p.y - 16, tw + 8, 16);
            ctx.fillStyle = '#e2e8f0';
            ctx.textAlign = 'left';
            ctx.fillText(label, p.x + 13, p.y - 4);
          }
          ctx.restore();
        }
      }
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
      const label = fb.reason === 'min_radius'
        ? 'DEAD STOP: MIN RADIUS'
        : fb.reason === 'design_space'
        ? 'DEAD STOP: BOX EDGE'
        : 'DEAD STOP: SELF-CROSS';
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
