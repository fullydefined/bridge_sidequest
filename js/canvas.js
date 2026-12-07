/**
 * Interactive HiDPI CAD Canvas Renderer & Pointer/Keyboard Controller:
 * - World coordinates in mm (+X right, +Y up, origin at center of support shelf line)
 * - Smooth cursor-centered zoom & pan
 * - Renders design space, 3-point bending rig rollers & 15 kN load arrow,
 *   inner Lw/2 clearance guide, merged 2D solid footprint, exact filleted centerline,
 *   control polygon & tangent extensions, live snap guides, dead-stop alerts, and 3+ hotspot halos!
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

      // View transform: screenX = cx + worldX * scale; screenY = cy - worldY * scale
      this.scale = 1.4;
      this.offsetX = 0;
      this.offsetY = 0;
      this.dpr = window.devicePixelRatio || 1;

      // Interaction state
      this.hover = null; // { type: 'node'|'edge', index }
      this.drag = null;  // active drag info
      this.isPanning = false;
      this.spaceDown = false;
      this.panStart = null;
      this.cursorWorld = { x: 0, y: 0 };

      // Live feedback overlays
      this.activeSnap = null;
      this.deadStopFeedback = null;
      this.drawPoints = []; // points being placed in 'draw' mode

      this._bindEvents();
      this.resize();
      this.fitView();
    }

    // --- Coordinate Transforms ---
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

    // --- Hit Testing ---
    hitTest(sx, sy) {
      const state = this.app.state;
      const nodes = state.nodes;
      const path = this.app.computed.path;
      const nodeHitPx = 12;
      const edgeHitPx = 9;

      // 1. Check control nodes first
      let bestNode = -1;
      let bestNodeD = nodeHitPx;
      for (let i = 0; i < nodes.length; i++) {
        const p = this.worldToScreen(nodes[i].x, nodes[i].y);
        const d = Math.hypot(p.x - sx, p.y - sy);
        if (d < bestNodeD) {
          bestNodeD = d;
          bestNode = i;
        }
      }
      if (bestNode !== -1) return { type: 'node', index: bestNode };

      // 2. Check straight primitives (or control edges)
      if (path && path.primitives) {
        const wPt = this.screenToWorld(sx, sy);
        const tolWorld = edgeHitPx / this.scale;
        let bestEdge = -1;
        let bestEdgeD = Math.max(tolWorld, state.lw * 0.55);
        for (const prim of path.primitives) {
          if (prim.type === 'line') {
            const cp = G.closestPointOnSegment(wPt, prim.a, prim.b);
            if (cp.dist < bestEdgeD) {
              bestEdgeD = cp.dist;
              bestEdge = prim.edgeIndex;
            }
          }
        }
        if (bestEdge !== -1) return { type: 'edge', index: bestEdge, worldPt: wPt };
      }

      // 3. Fallback: control polygon edges (useful if straight segment was reduced to 0 by fillets)
      if (nodes.length >= 3) {
        const wPt = this.screenToWorld(sx, sy);
        const tolWorld = edgeHitPx / this.scale;
        for (let i = 0; i < nodes.length; i++) {
          const cp = G.closestPointOnSegment(wPt, nodes[i], nodes[(i + 1) % nodes.length]);
          if (cp.dist < tolWorld) return { type: 'edge', index: i, worldPt: wPt };
        }
      }

      return null;
    }

    // --- Event Binding ---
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

        // Middle mouse, right-drag pan, Pan tool, or Space+drag
        if (e.button === 1 || this.spaceDown || this.app.state.tool === 'pan') {
          this.isPanning = true;
          this.panStart = { sx: sp.x, sy: sp.y, ox: this.offsetX, oy: this.offsetY };
          el.style.cursor = 'grabbing';
          return;
        }

        // Right-click on node: delete node
        if (e.button === 2) {
          const hit = this.hitTest(sp.x, sp.y);
          if (hit && hit.type === 'node') {
            this.app.deleteNode(hit.index);
          }
          return;
        }

        if (e.button !== 0) return;

        // Draw new loop mode
        if (this.app.state.tool === 'draw') {
          this._handleDrawClick(wp, sp);
          return;
        }

        // Add node mode
        if (this.app.state.tool === 'add') {
          const hit = this.hitTest(sp.x, sp.y);
          if (hit && hit.type === 'edge') {
            this.app.insertNodeOnEdge(hit.index, wp);
          } else {
            // Find closest edge overall
            this.app.insertNodeClosest(wp);
          }
          return;
        }

        // Select / Edit mode
        const hit = this.hitTest(sp.x, sp.y);
        if (hit && hit.type === 'node') {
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
          // Dragging empty background pans smoothly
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
          this._handleDragMove(wp);
          return;
        }

        if (this.app.state.tool === 'draw') {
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
          ? (hit.type === 'node' ? 'pointer' : 'move')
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
          if (this.drag.moved) {
            this.app.commitHistory('Drag geometry');
          }
          this.drag = null;
          this.activeSnap = null;
          this.deadStopFeedback = null;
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
        if (hit && hit.type === 'edge') {
          this.app.insertNodeOnEdge(hit.index, wp);
        }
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
        if (e.target && (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT' || e.target.tagName === 'TEXTAREA')) {
          return;
        }
        if (e.code === 'Space') {
          this.spaceDown = true;
          el.style.cursor = 'grab';
        } else if (e.key === 'f' || e.key === 'F') {
          this.fitView();
        } else if (e.key === 'Escape') {
          if (this.app.state.tool === 'draw') {
            this.drawPoints = [];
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
        if (e.code === 'Space') {
          this.spaceDown = false;
          el.style.cursor = 'default';
        }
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
        deadStopRadius: st.deadStopRadius,
        deadStopBox: st.deadStopBox,
        deadStopSelfCross: true,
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

    _handleDragMove(wp) {
      const ctx = this._buildConstraintContext();
      // Always solve incrementally from the CURRENT valid state so dead-stops never tunnel through thin walls!
      const currNodes = this.app.state.nodes;
      let res;

      if (this.drag.type === 'node') {
        res = K.solveVertexDrag(currNodes, this.drag.index, wp, ctx, this.drag.mirrorMap);
      } else {
        // For segment drag, compute delta from last frame or from start?
        // Incremental delta from current edge position prevents tunneling!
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
      this.deadStopFeedback = res.hitStop ? {
        reason: res.stopReason,
        detail: res.stopDetail,
        pos: res.nodes[this.drag.index],
      } : null;

      this.app.setNodesLive(res.nodes);
      this.render();
    }

    _handleDrawClick(wp, sp) {
      let pt = { x: wp.x, y: wp.y };
      const st = this.app.state;

      // Snap to X=0 axis if close
      const snapMm = G.clamp(12 / this.scale, 3, 14);
      if (Math.abs(pt.x) <= snapMm) pt.x = 0;
      else if (st.snapGrid && st.gridStepMm > 0) {
        pt.x = Math.round(pt.x / st.gridStepMm) * st.gridStepMm;
        pt.y = Math.round(pt.y / st.gridStepMm) * st.gridStepMm;
      }

      // Check close loop by clicking near first point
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
        // Mirror open chain if user drew on one side of x=0
        const allLeft = finalNodes.every(p => p.x <= 1.0);
        const allRight = finalNodes.every(p => p.x >= -1.0);
        if (allLeft || allRight) {
          const mirrored = [];
          for (const p of finalNodes) mirrored.push({ x: p.x, y: p.y });
          for (let i = finalNodes.length - 1; i >= 0; i--) {
            const p = finalNodes[i];
            if (Math.abs(p.x) > 0.5) {
              mirrored.push({ x: -p.x, y: p.y });
            }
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

      // 1. Background
      ctx.fillStyle = '#0d1117';
      ctx.fillRect(0, 0, w, h);

      // 2. Adaptive Millimeter Grid
      this._drawGrid(ctx, w, h);

      // 3. Symmetry Axis (x=0)
      if (this.app.state.symmetry) {
        this._drawSymmetryAxis(ctx, w, h);
      }

      // 4. Design Space Polygon + Inner Lw/2 Clearance Guide + Dimensions
      this._drawDesignSpace(ctx);

      // 5. Testing Rig Overlay (30mm top roller + 15kN arrow + support rollers)
      if (this.app.state.showRig) {
        this._drawTestingRig(ctx);
      }

      // 6. Bridge Geometry (Merged 2D Solid + Centerline + Control Polygon)
      this._drawBridge(ctx);

      // 7. 3+ Adjacent Lines Hotspots & Over-Overlap Warnings
      this._drawAdjacencyWarnings(ctx);

      // 8. Live Drawing Preview (when tool === 'draw')
      if (this.app.state.tool === 'draw' && this.drawPoints.length > 0) {
        this._drawActiveDrawing(ctx);
      }

      // 9. Live Snap Guides & Dead-Stop Feedback
      if (this.activeSnap) {
        this._drawSnapGuides(ctx, this.activeSnap);
      }
      if (this.deadStopFeedback) {
        this._drawDeadStopBadge(ctx, this.deadStopFeedback);
      }

      ctx.restore();
    }

    _drawGrid(ctx, w, h) {
      const topLeft = this.screenToWorld(0, 0);
      const botRight = this.screenToWorld(w, h);
      const minX = Math.min(topLeft.x, botRight.x);
      const maxX = Math.max(topLeft.x, botRight.x);
      const minY = Math.min(topLeft.y, botRight.y);
      const maxY = Math.max(topLeft.y, botRight.y);

      // Pick crisp power-of-10 / 5 spacing based on zoom
      const targetPx = 45;
      const rawMm = targetPx / this.scale;
      const steps = [1, 2, 5, 10, 25, 50, 100, 200];
      let major = steps[steps.length - 1];
      for (const s of steps) {
        if (s >= rawMm) { major = s; break; }
      }
      const minor = major / 5;

      // Minor lines
      if (minor * this.scale >= 7) {
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.055)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        for (let x = Math.floor(minX / minor) * minor; x <= maxX; x += minor) {
          const sx = this.worldToScreen(x, 0).x;
          ctx.moveTo(sx, 0); ctx.lineTo(sx, h);
        }
        for (let y = Math.floor(minY / minor) * minor; y <= maxY; y += minor) {
          const sy = this.worldToScreen(0, y).y;
          ctx.moveTo(0, sy); ctx.lineTo(w, sy);
        }
        ctx.stroke();
      }

      // Major lines
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.13)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      for (let x = Math.floor(minX / major) * major; x <= maxX; x += major) {
        const sx = this.worldToScreen(x, 0).x;
        ctx.moveTo(sx, 0); ctx.lineTo(sx, h);
      }
      for (let y = Math.floor(minY / major) * major; y <= maxY; y += major) {
        const sy = this.worldToScreen(0, y).y;
        ctx.moveTo(0, sy); ctx.lineTo(w, sy);
      }
      ctx.stroke();

      // Origin axes (subtle)
      const o = this.worldToScreen(0, 0);
      ctx.strokeStyle = 'rgba(148, 163, 184, 0.25)';
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(0, o.y); ctx.lineTo(w, o.y);
      ctx.moveTo(o.x, 0); ctx.lineTo(o.x, h);
      ctx.stroke();

      // Scale bar bottom-left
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
      ctx.moveTo(o.x, 0);
      ctx.lineTo(o.x, h);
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
        if (idx === 0) ctx.moveTo(s.x, s.y);
        else ctx.lineTo(s.x, s.y);
      });
      ctx.closePath();

      // Subtle shaded design space interior
      ctx.fillStyle = violated ? 'rgba(239, 68, 68, 0.08)' : 'rgba(239, 68, 68, 0.035)';
      ctx.fill();

      // Crisp red SolidWorks-style design space outline
      ctx.strokeStyle = violated ? '#ff4d4f' : '#ef4444';
      ctx.lineWidth = violated ? 2.4 : 1.8;
      ctx.setLineDash([]);
      ctx.stroke();

      // Optional dimension callouts
      if (this.app.state.showDimensions) {
        const hw = ds.width / 2;
        ctx.fillStyle = 'rgba(248, 113, 113, 0.85)';
        ctx.font = '11px ui-monospace, SFMono-Regular, Menlo, monospace';
        ctx.textAlign = 'center';

        // Top width
        const topMid = this.worldToScreen(0, ds.topHeight);
        ctx.fillText(`${ds.width.toFixed(0)} mm`, topMid.x + 65, topMid.y - 10);

        // Left height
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

      // 1. Top midpoint 30mm loading roller sitting tangent to y = topHeight
      const rollerCenter = this.worldToScreen(0, ds.topHeight + loadR);
      const rPx = loadR * this.scale;
      ctx.fillStyle = 'rgba(251, 146, 60, 0.16)';
      ctx.strokeStyle = '#fb923c';
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.arc(rollerCenter.x, rollerCenter.y, rPx, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      // Crosshair inside roller
      ctx.beginPath();
      ctx.moveTo(rollerCenter.x - 4, rollerCenter.y);
      ctx.lineTo(rollerCenter.x + 4, rollerCenter.y);
      ctx.moveTo(rollerCenter.x, rollerCenter.y - 4);
      ctx.lineTo(rollerCenter.x, rollerCenter.y + 4);
      ctx.stroke();

      // Downward 15 kN load force arrow
      const arrowTopY = rollerCenter.y - rPx - 36;
      const arrowTipY = rollerCenter.y - rPx - 3;
      ctx.strokeStyle = '#f97316';
      ctx.fillStyle = '#f97316';
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.moveTo(rollerCenter.x, arrowTopY);
      ctx.lineTo(rollerCenter.x, arrowTipY);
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

      // 2. Left & Right support rollers under the 75mm support shelves (at y = 0)
      const supOffset = ds.hasTrapezoid ? (hw - ds.shelfWidth * 0.5) : (hw - 35);
      for (const sx of [-supOffset, supOffset]) {
        const sc = this.worldToScreen(sx, -loadR);
        ctx.fillStyle = 'rgba(56, 189, 248, 0.14)';
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.arc(sc.x, sc.y, rPx, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        // Support triangle underneath
        const ty = sc.y + rPx;
        ctx.beginPath();
        ctx.moveTo(sc.x, ty);
        ctx.lineTo(sc.x - 9, ty + 13);
        ctx.lineTo(sc.x + 9, ty + 13);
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

      // 1. Merged 2D Solid Footprint (exact boolean union with clean holes!)
      if (st.showSolidBead && union && union.bodies && union.bodies.length > 0) {
        ctx.save();
        ctx.beginPath();
        for (const body of union.bodies) {
          this._tracePoly(ctx, body.outer);
          for (const hole of body.holes) {
            this._tracePoly(ctx, hole);
          }
        }
        ctx.fillStyle = 'rgba(56, 189, 248, 0.28)';
        ctx.fill('evenodd');
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.5;
        ctx.stroke();
        ctx.restore();
      } else if (st.showSolidBead) {
        // Fallback translucent stroke if union empty
        ctx.save();
        this._traceCenterline(ctx, path);
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.32)';
        ctx.lineWidth = st.lw * this.scale;
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.stroke();
        ctx.restore();
      }

      // 2. Highlight any edge/arc violating box containment or min radius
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

      // 3. Exact Centerline Path (lines + circular fillet arcs)
      if (st.showCenterline) {
        ctx.save();
        this._traceCenterline(ctx, path);
        ctx.strokeStyle = '#34d399';
        ctx.lineWidth = 1.8;
        ctx.stroke();

        // Highlight hovered segment
        if (this.hover && this.hover.type === 'edge') {
          ctx.strokeStyle = '#facc15';
          ctx.lineWidth = 3.2;
          for (const prim of path.primitives) {
            if (prim.type === 'line' && prim.edgeIndex === this.hover.index) {
              ctx.beginPath();
              this._traceSinglePrimitive(ctx, prim);
              ctx.stroke();
            }
          }
        }

        // Highlight limiting edges (at r_min dead-stop threshold)
        if (path.limitingEdges && path.limitingEdges.length > 0 && this.deadStopFeedback && this.deadStopFeedback.reason === 'min_radius') {
          ctx.strokeStyle = '#f59e0b';
          ctx.lineWidth = 3.5;
          for (const ei of path.limitingEdges) {
            for (const prim of path.primitives) {
              if (prim.type === 'arc' && (prim.nodeIndex === ei || prim.nodeIndex === (ei + 1) % nodes.length)) {
                ctx.beginPath();
                this._traceSinglePrimitive(ctx, prim);
                ctx.stroke();
              }
            }
          }
        }
        ctx.restore();
      }

      // 4. Control Polygon Cage (dashed construction lines showing virtual sharp corners!)
      if (st.showControlCage && nodes.length >= 3) {
        ctx.save();
        ctx.strokeStyle = 'rgba(148, 163, 184, 0.35)';
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        nodes.forEach((p, idx) => {
          const s = this.worldToScreen(p.x, p.y);
          if (idx === 0) ctx.moveTo(s.x, s.y);
          else ctx.lineTo(s.x, s.y);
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

      // 6. Control Nodes (interactive handles)
      if (st.showControlCage) {
        const selIdx = st.selectedNode;
        const symMap = st.symmetry ? K.analyzeSymmetry(nodes).mirrorMap : null;
        const mirOfSel = (selIdx !== null && symMap) ? symMap[selIdx] : -1;

        for (let i = 0; i < nodes.length; i++) {
          const p = this.worldToScreen(nodes[i].x, nodes[i].y);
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
          ctx.lineWidth = isSel || isHov ? 2.2 : 1.6;
          ctx.strokeStyle = isSel ? '#fef08a' : isMirSel ? '#e9d5ff' : '#e2e8f0';
          ctx.stroke();

          // Show radius tag for selected or hovered node
          if ((isSel || isHov) && path.corners[i] && !path.corners[i].isStraight && path.corners[i].actualR > 0) {
            const c = path.corners[i];
            ctx.fillStyle = 'rgba(15, 23, 42, 0.85)';
            const label = `N${i} R=${c.actualR.toFixed(1)}`;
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
        if (i === 0) ctx.moveTo(s.x, s.y);
        else ctx.lineTo(s.x, s.y);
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
          // Canvas Y is flipped, so math angle `a` maps to canvas angle `-a`
          // and math CCW (sweep > 0) maps to canvas anticlockwise = true!
          const startC = -prim.startAngle;
          const endC = -(prim.startAngle + prim.sweep);
          const anticlockwise = prim.sweep > 0;
          ctx.arc(c.x, c.y, prim.radius * this.scale, startC, endC, anticlockwise);
        }
      }
      ctx.closePath();
    }

    _traceSinglePrimitive(ctx, prim) {
      if (prim.type === 'line') {
        const a = this.worldToScreen(prim.a.x, prim.a.y);
        const b = this.worldToScreen(prim.b.x, prim.b.y);
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
      } else {
        const c = this.worldToScreen(prim.center.x, prim.center.y);
        ctx.arc(c.x, c.y, prim.radius * this.scale, -prim.startAngle, -(prim.startAngle + prim.sweep), prim.sweep > 0);
      }
    }

    _drawAdjacencyWarnings(ctx) {
      const adj = this.app.computed.adjacency;
      if (!adj) return;

      // 3+ Adjacent Lines Hotspots (bright orange-red thermal halo!)
      for (const hs of adj.hotspots) {
        const s = this.worldToScreen(hs.x, hs.y);
        const rPx = Math.max(12, this.app.state.lw * this.scale * 0.9);
        ctx.save();
        ctx.fillStyle = 'rgba(239, 68, 68, 0.28)';
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(s.x, s.y, rPx, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        this._drawPill(ctx, s.x, s.y - rPx - 10, `${hs.strandCount} LINES HOTSPOT`, '#dc2626', '#ffffff');
        ctx.restore();
      }

      // Excessive Over-Overlap
      for (const ov of adj.overlaps) {
        const s = this.worldToScreen(ov.x, ov.y);
        const rPx = Math.max(10, this.app.state.lw * this.scale * 0.7);
        ctx.save();
        ctx.fillStyle = 'rgba(245, 158, 11, 0.25)';
        ctx.strokeStyle = '#f59e0b';
        ctx.lineWidth = 2;
        ctx.beginPath();
        ctx.arc(s.x, s.y, rPx, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        this._drawPill(ctx, s.x, s.y - rPx - 10, `OVERLAP ${(ov.ratio * 100).toFixed(0)}%`, '#d97706', '#ffffff');
        ctx.restore();
      }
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
        if (idx === 0) ctx.moveTo(s.x, s.y);
        else ctx.lineTo(s.x, s.y);
      });
      ctx.stroke();

      // Mirror preview if X-symmetry is ON
      if (this.app.state.symmetry) {
        ctx.strokeStyle = 'rgba(192, 132, 252, 0.65)';
        ctx.beginPath();
        pts.forEach((p, idx) => {
          const s = this.worldToScreen(-p.x, p.y);
          if (idx === 0) ctx.moveTo(s.x, s.y);
          else ctx.lineTo(s.x, s.y);
        });
        ctx.stroke();
      }

      // Draw placed vertices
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
          ctx.beginPath();
          ctx.arc(s.x, s.y, 5.5, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();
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
        ctx.beginPath();
        ctx.moveTo(a.x, a.y);
        ctx.lineTo(b.x, b.y);
        ctx.stroke();
        ctx.setLineDash([]);
        for (const pt of [a, b]) {
          ctx.fillStyle = '#22d3ee';
          ctx.beginPath();
          ctx.arc(pt.x, pt.y, 4, 0, Math.PI * 2);
          ctx.fill();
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
          ctx.beginPath();
          ctx.moveTo(a.x, a.y);
          ctx.lineTo(b.x, b.y);
          ctx.stroke();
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
      const bw = tw + padX * 2;
      const bh = 18;
      const rx = x - bw * 0.5;
      const ry = y - bh * 0.5;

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
