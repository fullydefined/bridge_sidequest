/**
 * Main Application Controller for LFAM Bridge CAD Workbench:
 * - Circle-Tangent corners (>180° bends, sticky on-curve handles, individual node locking)
 * - Freehand Sketch to Closest Fit + Looser Drawing + Fit to Rules (auto-added nodes & lines)
 * - DCEL cavity-safe solid union, TPAC telemetry, optimizers & CAD exports
 */
(function (root) {
  'use strict';

  const C = root.BridgeCAD.Constants;
  const G = root.BridgeCAD.Geometry;
  const K = root.BridgeCAD.Constraints;
  const BU = root.BridgeCAD.BooleanUnion;
  const E = root.BridgeCAD.Exporters;
  const O = root.BridgeCAD.Optimizer;
  const BridgeCanvas = root.BridgeCAD.BridgeCanvas;

  class BridgeCADApp {
    constructor() {
      const defaultNozzle = 6;
      const spec = C.getNozzleSpec(defaultNozzle);
      const bead = C.computeBeadFromNozzle(defaultNozzle, spec.ratio, 0.8, 'rounded');
      const initLayers = Math.ceil(C.ASSIGNMENT_LIMITS.minWidthMm / bead.lh);

      this.state = {
        tool: 'select', // 'select' | 'add' | 'draw' | 'freehand' | 'pan'
        selectedNode: null,

        designSpace: { ...C.DEFAULT_DESIGN_SPACE },

        nozzleDiameter: defaultNozzle,
        crossSectionType: 'rounded',
        lw: Number(bead.lw.toFixed(2)),
        lh: Number(bead.lh.toFixed(2)),
        layerTimeSec: spec.layerTime,

        rMinMultiplier: 1.0,
        rMin: Number(bead.lw.toFixed(2)),
        stepoverFactor: C.ASSIGNMENT_LIMITS.stepoverDefault,
        symmetry: true,
        deadStopRadius: true,
        deadStopBox: true,

        snapBox: true,
        snapStepover: true,
        snapAlign: true,
        snapGrid: false,
        gridStepMm: 5.0,
        freehandResolution: 5, // 1 (coarse) .. 10 (fine)
        freehandEpsilonMm: 7.5,
        showSolidBead: true,
        showCenterline: true,
        showControlCage: true,
        showRig: true,
        showDimensions: true,
        showAdjacencyWarnings: true,
        showSnapBadges: true,
        showCornerLabels: true,
        showCentroid: true,

        densityKgM3: C.MATERIAL_DEFAULT.densityKgM3,
        maxMassKg: C.ASSIGNMENT_LIMITS.maxMassKg,
        numLayers: initLayers,
        exportThicknessMm: Number((initLayers * bead.lh).toFixed(2)),

        // Circle-tangent nodes: [{ cx, cy, turn: +1|-1, radius?, locked? }, ...]
        nodes: [],
      };

      this.computed = {
        designSpacePoly: [],
        designSpaceEdges: [],
        path: null,
        boxCheck: null,
        adjacency: null,
        union: null,
        metrics: null,
      };

      this.history = [];
      this.historyIndex = -1;
      this._toastTimer = null;

      this.computed.designSpacePoly = G.buildDesignSpacePolygon(this.state.designSpace);
      this.computed.designSpaceEdges = G.buildDesignSpaceEdges(this.computed.designSpacePoly);
      const rawTpl = C.TEMPLATES.warrenTruss.build(
        this.state.designSpace, this.state.lw, this.state.rMin, this.state.stepoverFactor
      );
      this.state.nodes = G.polygonToCircleNodes(rawTpl, this.state.rMin);

      this.recomputeAll(true);
      this.commitHistory('Initial Warren Truss Arch');

      const canvasEl = document.getElementById('cad-canvas');
      this.canvas = new BridgeCanvas(canvasEl, this);
      this._bindUI();
      this._syncInputsFromState();
      this._updateUI();
    }

    recomputeAll(includeHeavy) {
      const st = this.state;
      const dsPoly = G.buildDesignSpacePolygon(st.designSpace);
      const dsEdges = G.buildDesignSpaceEdges(dsPoly);
      const path = G.computeFilletedPath(st.nodes, st.rMin, { clampForRender: true });
      const boxCheck = G.checkPathInsideDesignSpace(path, dsPoly, st.lw, 0.04);
      const union = BU.computeSolidUnion(path, st.lw, { maxArcDeg: includeHeavy ? 8.0 : 12.0 });
      const adjacency = K.analyzeBeadAdjacency(path, st.lw, st.rMin, st.stepoverFactor);
      const metrics = O.computeMetrics(path, union, adjacency, boxCheck, st);

      this.computed = {
        designSpacePoly: dsPoly,
        designSpaceEdges: dsEdges,
        path,
        boxCheck,
        adjacency,
        union,
        metrics,
      };
    }

    setNodesLive(nodes) {
      this.state.nodes = nodes;
      this.recomputeAll(false);
      this._updateUI();
    }

    replaceAllNodes(nodes, label) {
      this.state.nodes = K.cloneNodes(G.normalizeToCircleNodes(nodes, this.state.rMin));
      this.state.selectedNode = null;
      this.recomputeAll(true);
      this.commitHistory(label || 'Replace bridge');
      this._updateUI();
      if (this.canvas) this.canvas.render();
    }

    // =========================================================================
    // HISTORY (UNDO / REDO)
    // =========================================================================

    commitHistory(label) {
      const snap = JSON.stringify({
        nodes: this.state.nodes,
        lw: this.state.lw,
        lh: this.state.lh,
        rMin: this.state.rMin,
        rMinMultiplier: this.state.rMinMultiplier,
        numLayers: this.state.numLayers,
        nozzleDiameter: this.state.nozzleDiameter,
        symmetry: this.state.symmetry,
        designSpace: this.state.designSpace,
      });
      if (this.historyIndex >= 0 && this.history[this.historyIndex].snap === snap) return;
      this.history = this.history.slice(0, this.historyIndex + 1);
      this.history.push({ label, snap });
      if (this.history.length > 60) this.history.shift();
      this.historyIndex = this.history.length - 1;
      this._updateUndoButtons();
    }

    undo() {
      if (this.historyIndex <= 0) return;
      this.historyIndex--;
      this._restoreHistoryEntry(this.history[this.historyIndex]);
      this.showToast(`Undo: ${this.history[this.historyIndex].label}`);
    }

    redo() {
      if (this.historyIndex >= this.history.length - 1) return;
      this.historyIndex++;
      this._restoreHistoryEntry(this.history[this.historyIndex]);
      this.showToast(`Redo: ${this.history[this.historyIndex].label}`);
    }

    _restoreHistoryEntry(entry) {
      const data = JSON.parse(entry.snap);
      Object.assign(this.state, data);
      this.state.nodes = G.normalizeToCircleNodes(this.state.nodes, this.state.rMin);
      this.state.exportThicknessMm = Number((this.state.numLayers * this.state.lh).toFixed(2));
      this.state.selectedNode = null;
      this.recomputeAll(true);
      this._syncInputsFromState();
      this._updateUI();
      this._updateUndoButtons();
      this.canvas.render();
    }

    _updateUndoButtons() {
      const u = document.getElementById('btn-undo');
      const r = document.getElementById('btn-redo');
      if (u) u.disabled = this.historyIndex <= 0;
      if (r) r.disabled = this.historyIndex >= this.history.length - 1;
    }

    // =========================================================================
    // TOOLS, FREEHAND SKETCH & FIT-TO-RULES
    // =========================================================================

    setTool(tool) {
      this.state.tool = tool;
      ['select', 'add', 'draw', 'freehand', 'pan'].forEach(t => {
        const btn = document.getElementById(`tool-${t}`);
        if (btn) btn.classList.toggle('active', t === tool);
      });
      const drawBanner = document.getElementById('draw-banner');
      const bannerText = document.getElementById('draw-banner-text');
      const finishBtn = document.getElementById('btn-finish-draw');
      const fhResWrap = document.getElementById('freehand-res-wrap');
      if (drawBanner) {
        if (tool === 'draw') {
          drawBanner.classList.remove('hidden');
          if (bannerText) bannerText.innerHTML = '<strong>Draw Loop (Loose):</strong> Click points freely; click green start point or press <kbd>Enter</kbd> to close, then click <em>Fit to Rules</em> if needed.';
          if (finishBtn) finishBtn.classList.remove('hidden');
          if (fhResWrap) fhResWrap.classList.add('hidden');
        } else if (tool === 'freehand') {
          drawBanner.classList.remove('hidden');
          if (bannerText) bannerText.innerHTML = '<strong>Freehand Sketch:</strong> Drag inside the red box (auto-mirrors if Sym X is ON) — release to fit!';
          if (finishBtn) finishBtn.classList.add('hidden');
          if (fhResWrap) fhResWrap.classList.remove('hidden');
        } else {
          drawBanner.classList.add('hidden');
        }
      }
      if (tool !== 'draw' && this.canvas) this.canvas.drawPoints = [];
      if (tool !== 'freehand' && this.canvas) this.canvas.freehandPoints = [];
      if (this.canvas) this.canvas.render();
    }

    applyFreehandSketch(rawPts) {
      if (!rawPts || rawPts.length < 4) {
        this.showToast('Sketch a longer stroke to create a closed bridge loop');
        return;
      }
      const ctx = this.canvas._buildConstraintContext();
      const res = K.fitFreehandToClosestDesign(rawPts, ctx);
      if (!res || !res.nodes || res.nodes.length < 3) {
        this.showToast('Could not form a closed loop from that sketch — try drawing a larger loop');
        return;
      }
      this.replaceAllNodes(res.nodes, 'Freehand sketch to closest fit');
      this.setTool('select');
      const details = [];
      if (res.nodesAdded > 0) details.push(`+${res.nodesAdded} helper corner(s)`);
      if (res.snappedCorners > 0) details.push(`${res.snappedCorners} flush to box`);
      this.showToast(`Fitted freehand sketch (${res.nodes.length} corners${details.length ? ': ' + details.join(', ') : ''})`);
    }

    runFitToRequirements() {
      const ctx = this.canvas._buildConstraintContext();
      const res = K.fitDesignToRequirements(this.state.nodes, ctx);
      this.replaceAllNodes(res.nodes, 'Fit design to requirements');
      const parts = [];
      if (res.nodesAdded > 0) parts.push(`added ${res.nodesAdded} helper node(s)`);
      if (res.movedCount > 0) parts.push(`adjusted ${res.movedCount} unlocked node(s)`);
      if (res.snappedCorners > 0) parts.push(`snapped ${res.snappedCorners} flush`);
      this.showToast(res.valid
        ? `Fitted to nearest valid design${parts.length ? ' (' + parts.join(', ') + ')' : ''}!`
        : `Adjusted toward requirements (${parts.join(', ') || 'unlock constrained nodes if needed'})`);
    }

    // =========================================================================
    // CORNER SELECTION, LOCKING, FLIPPING & EDITING
    // =========================================================================

    selectNode(index) {
      this.state.selectedNode = (index !== null && index >= 0 && index < this.state.nodes.length) ? index : null;
      this._updateNodeInspector();
      if (this.canvas) this.canvas.render();
    }

    toggleLockNode(index) {
      if (index === null || index < 0 || index >= this.state.nodes.length) return;
      const nodes = K.cloneNodes(this.state.nodes);
      const nextLocked = !nodes[index].locked;
      if (nextLocked) nodes[index].locked = true;
      else delete nodes[index].locked;

      if (this.state.symmetry) {
        const m = K.analyzeSymmetry(nodes).mirrorMap[index];
        if (m >= 0 && m !== index) {
          if (nextLocked) nodes[m].locked = true;
          else delete nodes[m].locked;
        }
      }
      this.state.nodes = nodes;
      this.recomputeAll(true);
      this.commitHistory(nextLocked ? `Lock corner ${index}` : `Unlock corner ${index}`);
      this._updateUI();
      this.canvas.render();
      this.showToast(nextLocked ? `Locked corner ${index} in place` : `Unlocked corner ${index}`);
    }

    unlockAllNodes() {
      const nodes = K.cloneNodes(this.state.nodes);
      let count = 0;
      for (const nd of nodes) {
        if (nd.locked) { delete nd.locked; count++; }
      }
      if (count === 0) { this.showToast('No corners are currently locked'); return; }
      this.state.nodes = nodes;
      this.recomputeAll(true);
      this.commitHistory('Unlock all corners');
      this._updateUI();
      this.canvas.render();
      this.showToast(`Unlocked ${count} corner(s)`);
    }

    flipBendSelectedNode() {
      const idx = this.state.selectedNode;
      if (idx === null) return;
      const nodes = K.cloneNodes(this.state.nodes);
      nodes[idx].turn = nodes[idx].turn === 1 ? -1 : 1;
      if (this.state.symmetry) {
        const m = K.analyzeSymmetry(nodes).mirrorMap[idx];
        if (m >= 0 && m !== idx) nodes[m].turn = nodes[idx].turn;
      }
      this.state.nodes = nodes;
      this.recomputeAll(true);
      this.commitHistory('Flip corner bend direction');
      this._updateUI();
      this.canvas.render();
    }

    nudgeSelectedNode(dx, dy) {
      const idx = this.state.selectedNode;
      if (idx === null) return;
      if (this.state.nodes[idx].locked) { this.showToast('Corner is locked (press L to unlock)'); return; }
      const cur = this.state.nodes[idx];
      const target = { x: cur.cx + dx, y: cur.cy + dy };
      const ctx = this.canvas._buildConstraintContext();
      ctx.snapBox = false; ctx.snapStepover = false; ctx.snapAlign = false; ctx.snapGrid = false;
      const mirrorMap = this.state.symmetry ? K.analyzeSymmetry(this.state.nodes).mirrorMap : null;
      const res = K.solveVertexDrag(this.state.nodes, idx, target, ctx, mirrorMap);
      this.state.nodes = res.nodes;
      this.recomputeAll(true);
      this.commitHistory('Nudge corner');
      this._updateUI();
      this.canvas.render();
    }

    insertNodeOnEdge(edgeIndex, worldPt) {
      const nodes = K.cloneNodes(this.state.nodes);
      const n = nodes.length;
      if (n < 3) return;
      const path = this.computed.path;
      const seg = path && path.primitives.find(p => p.type === 'line' && p.edgeIndex === edgeIndex);
      const a = seg ? seg.a : { x: nodes[edgeIndex].cx, y: nodes[edgeIndex].cy };
      const b = seg ? seg.b : { x: nodes[(edgeIndex + 1) % n].cx, y: nodes[(edgeIndex + 1) % n].cy };
      const cp = G.closestPointOnSegment(worldPt, a, b);
      const dir = G.normalize(G.sub(b, a));
      const turn = nodes[edgeIndex].turn || -1;
      // Place circle center inset by rMin on the turn side so newly inserted corner sits cleanly ON the clicked edge!
      const nSide = turn > 0 ? { x: -dir.y, y: dir.x } : { x: dir.y, y: -dir.x };
      const newNode = {
        cx: cp.x + nSide.x * this.state.rMin,
        cy: cp.y + nSide.y * this.state.rMin,
        turn,
      };

      if (!this.state.symmetry) {
        nodes.splice(edgeIndex + 1, 0, newNode);
        this.state.nodes = nodes;
        this.selectNode(edgeIndex + 1);
      } else {
        const sym = K.analyzeSymmetry(nodes);
        const mA = sym.mirrorMap[edgeIndex];
        const mB = sym.mirrorMap[(edgeIndex + 1) % n];
        if (mA === (edgeIndex + 1) % n && mB === edgeIndex) {
          if (Math.abs(newNode.cx) < 12) {
            nodes.splice(edgeIndex + 1, 0, { cx: 0, cy: newNode.cy, turn });
            this.state.nodes = nodes;
            this.selectNode(edgeIndex + 1);
          } else {
            const dirX = Math.sign(b.x - a.x) || 1;
            const xAbs = Math.abs(newNode.cx);
            nodes.splice(edgeIndex + 1, 0, { cx: -dirX * xAbs, cy: newNode.cy, turn }, { cx: dirX * xAbs, cy: newNode.cy, turn });
            this.state.nodes = nodes;
            this.selectNode(edgeIndex + 1);
          }
        } else {
          const mirEdge = K.findMirroredEdgeIndex(edgeIndex, n, sym.mirrorMap);
          const mirNode = { cx: -newNode.cx, cy: newNode.cy, turn };
          if (mirEdge !== -1 && mirEdge !== edgeIndex) {
            if (mirEdge > edgeIndex) {
              nodes.splice(mirEdge + 1, 0, mirNode);
              nodes.splice(edgeIndex + 1, 0, newNode);
              this.state.nodes = nodes;
              this.selectNode(edgeIndex + 1);
            } else {
              nodes.splice(edgeIndex + 1, 0, newNode);
              nodes.splice(mirEdge + 1, 0, mirNode);
              this.state.nodes = nodes;
              this.selectNode(edgeIndex + 2);
            }
          } else {
            nodes.splice(edgeIndex + 1, 0, newNode);
            this.state.nodes = K.enforceXSymmetry(nodes, newNode.cx <= 0 ? 'left' : 'right', this.state.rMin);
            this.selectNode(null);
          }
        }
      }

      this.recomputeAll(true);
      this.commitHistory('Insert corner');
      this._updateUI();
      this.canvas.render();
      this.showToast('Added corner on segment');
    }

    insertNodeClosest(worldPt) {
      const path = this.computed.path;
      let bestEdge = 0, bestD = Infinity;
      if (path && path.primitives) {
        for (const prim of path.primitives) {
          if (prim.type === 'line') {
            const d = G.distPointToSegment(worldPt, prim.a, prim.b);
            if (d < bestD) { bestD = d; bestEdge = prim.edgeIndex; }
          }
        }
      }
      this.insertNodeOnEdge(bestEdge, worldPt);
    }

    deleteNode(index) {
      const nodes = K.cloneNodes(this.state.nodes);
      if (nodes[index] && nodes[index].locked) {
        this.showToast('Unlock corner first (press L) before deleting');
        return;
      }
      const n = nodes.length;
      const toRemove = new Set([index]);
      if (this.state.symmetry) {
        const mir = K.analyzeSymmetry(nodes).mirrorMap[index];
        if (mir >= 0) {
          if (nodes[mir].locked) { this.showToast('Mirrored corner is locked'); return; }
          toRemove.add(mir);
        }
      }
      if (n - toRemove.size < 3) {
        this.showToast('Closed loop requires at least 3 corners');
        return;
      }
      this.state.nodes = nodes.filter((_, i) => !toRemove.has(i));
      this.state.selectedNode = null;
      this.recomputeAll(true);
      this.commitHistory('Delete corner');
      this._updateUI();
      this.canvas.render();
    }

    snapSelectedNodeFlushToBox() {
      const idx = this.state.selectedNode;
      if (idx === null) return;
      if (this.state.nodes[idx].locked) { this.showToast('Corner is locked'); return; }
      const ctx = this.canvas._buildConstraintContext();
      ctx.snapBox = true; ctx.snapStepover = false; ctx.snapAlign = false; ctx.snapGrid = false;
      ctx.snapThresholdMm = Math.max(40, this.state.lw * 4);
      const mirrorMap = this.state.symmetry ? K.analyzeSymmetry(this.state.nodes).mirrorMap : null;
      const cur = this.state.nodes[idx];
      const snap = K.computeCircleSnap(this.state.nodes, idx, { x: cur.cx, y: cur.cy }, ctx, mirrorMap);
      if (snap.snapInfo && (snap.snapInfo.type === 'box-corner' || snap.snapInfo.type === 'box-edge')) {
        const cand = K.applyCircleMove(this.state.nodes, idx, snap.center, this.state.symmetry, mirrorMap, this.state.rMin);
        if (cand && (ctx.looseMode || K.evaluateHardConstraints(cand, ctx).valid)) {
          this.state.nodes = cand;
          this.recomputeAll(true);
          this.commitHistory('Snap corner flush to box');
          this._updateUI();
          this.canvas.render();
          this.showToast('Snapped rounded corner outer bead flush to design space!');
          return;
        }
      }
      this.showToast('Move corner closer to a design space wall to snap flush');
    }

    // =========================================================================
    // NOZZLE, OPTIMIZER & EXPORTS
    // =========================================================================

    applyNozzlePreset(diameter, autoOptimizeLayers) {
      const spec = C.getNozzleSpec(diameter);
      const bead = C.computeBeadFromNozzle(diameter, spec.ratio, 0.8, this.state.crossSectionType);
      this.state.nozzleDiameter = diameter;
      this.state.lw = Number(bead.lw.toFixed(2));
      this.state.lh = Number(bead.lh.toFixed(2));
      this.state.layerTimeSec = spec.layerTime;
      this.state.rMin = Number((this.state.lw * this.state.rMinMultiplier).toFixed(2));

      if (autoOptimizeLayers) {
        const tempPath = G.computeFilletedPath(this.state.nodes, this.state.rMin, { clampForRender: true });
        const opt = O.optimizeLayersForWeight(tempPath, this.state, this.state.maxMassKg);
        this.state.numLayers = opt.numLayers;
      } else {
        const targetZ = Math.max(C.ASSIGNMENT_LIMITS.minWidthMm, this.state.exportThicknessMm);
        this.state.numLayers = Math.max(1, Math.ceil(targetZ / this.state.lh));
      }
      this.state.exportThicknessMm = Number((this.state.numLayers * this.state.lh).toFixed(2));

      this.recomputeAll(true);
      this.commitHistory(`Select ${diameter} mm nozzle`);
      this._syncInputsFromState();
      this._updateUI();
      this.canvas.render();
    }

    runOptimizeLayers() {
      const opt = O.optimizeLayersForWeight(this.computed.path, this.state, this.state.maxMassKg);
      this.state.numLayers = opt.numLayers;
      this.state.exportThicknessMm = Number(opt.zHeightMm.toFixed(2));
      this.recomputeAll(true);
      this.commitHistory('Maximize layers for weight');
      this._syncInputsFromState();
      this._updateUI();
      this.canvas.render();

      const box = document.getElementById('opt-result');
      box.classList.remove('hidden');
      box.innerHTML = opt.meetsMinWidth
        ? `<strong>Optimized Layers:</strong> <b>${opt.numLayers} layers</b> → Z = <b>${opt.zHeightMm.toFixed(2)} mm</b>, Extruded Mass = <b>${opt.massKg.toFixed(3)} kg</b> (≤ ${this.state.maxMassKg} kg).`
        : `<strong>Warning:</strong> Max layers within ${this.state.maxMassKg} kg is <b>${opt.numLayers}</b> (Z = ${opt.zHeightMm.toFixed(1)} mm &lt; 50 mm min). Shorten path length or choose a smaller nozzle!`;
    }

    runOptimizeLineWidth() {
      const basis = document.getElementById('inp-opt-basis').value;
      const res = O.optimizeLineWidthForWeight(
        this.state.nodes,
        this.computed.designSpacePoly,
        this.state,
        { targetMassKg: this.state.maxMassKg * 0.995, massBasis: basis }
      );
      this.state.lw = Number(res.lw.toFixed(2));
      this.state.lh = Number(res.lh.toFixed(2));
      this.state.numLayers = res.numLayers;
      this.state.exportThicknessMm = Number((res.numLayers * this.state.lh).toFixed(2));
      this.state.rMin = Number((this.state.lw * this.state.rMinMultiplier).toFixed(2));
      this.recomputeAll(true);
      this.commitHistory('Optimize Lw/Lh at fixed k=0.8');
      this._syncInputsFromState();
      this._updateUI();
      this.canvas.render();

      const box = document.getElementById('opt-result');
      box.classList.remove('hidden');
      box.innerHTML = `<strong>Optimized at k = 0.800 (Ø${res.nozzleDiameter} mm):</strong> L<sub>w</sub> = <b>${res.lw.toFixed(2)} mm</b>, L<sub>h</sub> = <b>${res.lh.toFixed(2)} mm</b> (${res.aspectRatio.toFixed(1)}:1)<br>` +
        `${res.numLayers} layers → Z = <b>${res.zHeightMm.toFixed(1)} mm</b>, Mass = <b>${res.massKg.toFixed(3)} kg</b>.` +
        (res.hitBound ? `<br><span style="color:#fbbf24">Reached printable Lw/Lh limit for Ø${res.nozzleDiameter} mm — try Compare All 5 Nozzles or Maximize Layers.</span>` : '') +
        (res.fitsConstraints ? '' : `<br><span style="color:#fbbf24">Note: Thicker bead hits box/radius limit — click "Fit to Rules" or adjust corners.</span>`);
    }

    openNozzleComparisonModal() {
      const rows = O.compareNozzles(this.state.nodes, this.computed.designSpacePoly, this.state);
      const tbody = document.getElementById('nozzle-compare-tbody');
      tbody.innerHTML = '';
      for (const r of rows) {
        const tr = document.createElement('tr');
        if (r.diameter === this.state.nozzleDiameter) tr.classList.add('selected-nozzle');
        const statusHtml = r.overallOk
          ? `<span class="badge-ok">✓ Valid</span>`
          : !r.geomOk ? `<span class="badge-bad">✕ Path tight</span>`
          : !r.widthOk ? `<span class="badge-bad">✕ Z &lt; 50mm</span>`
          : `<span class="badge-warn">✕ RPM &gt; 60%</span>`;
        tr.innerHTML = `
          <td><strong>Ø ${r.diameter} mm</strong></td>
          <td>${r.lw.toFixed(2)} / ${r.lh.toFixed(2)}</td>
          <td>${r.rMin.toFixed(1)}</td>
          <td>${r.maxLayers}</td>
          <td class="${r.widthOk ? '' : 'badge-bad'}">${r.zHeightMm.toFixed(1)} mm</td>
          <td>${r.massKg.toFixed(3)} kg</td>
          <td>${r.speedMmS.toFixed(1)} mm/s</td>
          <td class="${r.rpmOk ? '' : 'badge-bad'}">${r.rpmPct.toFixed(1)}%</td>
          <td>${statusHtml}</td>
        `;
        tr.addEventListener('click', () => {
          this.applyNozzlePreset(r.diameter, true);
          document.getElementById('modal-nozzles').classList.add('hidden');
          this.showToast(`Switched to Ø${r.diameter} mm nozzle (${r.maxLayers} layers, Z = ${r.zHeightMm.toFixed(1)} mm)`);
        });
        tbody.appendChild(tr);
      }
      document.getElementById('modal-nozzles').classList.remove('hidden');
    }

    _downloadText(filename, content, mime) {
      const blob = new Blob([content], { type: mime || 'text/plain;charset=utf-8' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url; a.download = filename;
      document.body.appendChild(a);
      a.click();
      document.body.removeChild(a);
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    }

    exportFile(kind) {
      if (kind !== 'json-load' && kind !== 'json-save' && kind !== 'sldmat' && (!this.state.nodes || this.state.nodes.length < 3)) {
        this.showToast('Draw a closed bridge loop before exporting');
        return;
      }
      const st = this.state;
      const m = this.computed.metrics;
      const stamp = `bridge_N${st.nozzleDiameter}mm_Z${Math.round(m.actualZHeightMm)}mm`;
      try {
        if (kind === 'sldmat') {
          const sldmat = E.exportSLDMAT(st);
          this._downloadText('Transmare_rPP_30GF.sldmat', sldmat, 'application/xml');
          this.showToast('Exported SolidWorks Material Library (.sldmat) — add via File Locations → Material Databases');
          return;
        }
        if (kind === 'step') {
          const stepText = E.exportSTEP(this.computed.path, st.lw, m.actualZHeightMm, { name: stamp, maxArcDeg: 8.0 });
          const check = E.verifyStepManifold(stepText);
          this.showToast(check.ok
            ? `Exported watertight 3D STEP (${check.faceCount} faces, Z=${m.actualZHeightMm.toFixed(1)} mm)`
            : `STEP check warning: ${check.error}`);
          this._downloadText(`${stamp}.step`, stepText, 'application/step');
        } else if (kind === 'dxf-centerline') {
          this._downloadText(`${stamp}_centerline.dxf`, E.exportCenterlineDXF(this.computed.path, this.computed.designSpacePoly), 'application/dxf');
          this.showToast('Exported 2D Centerline DXF (exact LINE + ARC for SolidWorks)');
        } else if (kind === 'dxf-solid') {
          this._downloadText(`${stamp}_solid_outline.dxf`, E.exportSolidOutlineDXF(this.computed.path, st.lw, this.computed.designSpacePoly), 'application/dxf');
          this.showToast('Exported 2D Merged Solid Outline DXF');
        } else if (kind === 'svg') {
          this._downloadText(`${stamp}.svg`, E.exportSVG(this.computed.path, st.lw, this.computed.designSpacePoly), 'image/svg+xml');
          this.showToast('Exported 1:1 mm SVG');
        } else if (kind === 'csv-settings') {
          this._downloadText(`${stamp}_printing_settings.csv`, E.exportPrintingSettingsCSV(m, st), 'text/csv');
          this.showToast('Exported TPAC Printing Settings CSV');
        } else if (kind === 'json-save') {
          this._downloadText(`${stamp}.json`, JSON.stringify({ version: 2, state: st }, null, 2), 'application/json');
          this.showToast('Saved project JSON');
        } else if (kind === 'json-load') {
          document.getElementById('input-load-json').click();
        }
      } catch (err) {
        console.error(err);
        this.showToast(`Export failed: ${err.message}`);
      }
    }

    // =========================================================================
    // UI SYNC & BINDINGS
    // =========================================================================

    updateCursorReadout(wp) {
      const el = document.getElementById('cursor-coords');
      if (el) el.innerHTML = `X: ${wp.x.toFixed(1)} mm &nbsp; Y: ${wp.y.toFixed(1)} mm`;
    }

    showToast(msg) {
      const el = document.getElementById('toast');
      if (!el) return;
      el.textContent = msg;
      el.classList.remove('hidden');
      clearTimeout(this._toastTimer);
      this._toastTimer = setTimeout(() => el.classList.add('hidden'), 3600);
    }

    _syncInputsFromState() {
      const st = this.state;
      const setVal = (id, v) => { const el = document.getElementById(id); if (el) el.value = v; };
      const setChk = (id, v) => { const el = document.getElementById(id); if (el) el.checked = v; };

      document.querySelectorAll('#nozzle-pills button').forEach(btn => {
        btn.classList.toggle('active', Number(btn.dataset.nozzle) === st.nozzleDiameter);
      });

      setVal('inp-xsec', st.crossSectionType);
      setVal('inp-lw', st.lw.toFixed(2));
      setVal('inp-lh', st.lh.toFixed(2));
      setVal('inp-rmin', st.rMin.toFixed(2));
      setVal('inp-so-slider', st.stepoverFactor.toFixed(2));
      setVal('inp-layers', st.numLayers);
      setVal('inp-thickness', (st.numLayers * st.lh).toFixed(2));
      setVal('inp-density', st.densityKgM3);
      setVal('inp-max-mass', st.maxMassKg);
      setVal('inp-layer-time', st.layerTimeSec);

      setVal('ds-width', st.designSpace.width);
      setVal('ds-top-height', st.designSpace.topHeight);
      setChk('ds-has-trapezoid', st.designSpace.hasTrapezoid);
      setVal('ds-shelf', st.designSpace.shelfWidth);
      setVal('ds-slope-run', st.designSpace.slopeRun);
      setVal('ds-bot-depth', st.designSpace.bottomDepth);
      document.getElementById('trapezoid-fields').classList.toggle('hidden', !st.designSpace.hasTrapezoid);

      setChk('opt-snap-box', st.snapBox);
      setChk('opt-snap-so', st.snapStepover);
      setChk('opt-snap-align', st.snapAlign);
      setChk('opt-snap-grid', st.snapGrid);
      setChk('opt-deadstop-r', st.deadStopRadius);
      setChk('opt-deadstop-box', st.deadStopBox);
      setChk('opt-show-solid', st.showSolidBead);
      setChk('opt-show-cl', st.showCenterline);
      setChk('opt-show-cage', st.showControlCage);
      setChk('opt-show-rig', st.showRig);
      setChk('opt-show-dims', st.showDimensions);
      setChk('opt-show-adj', st.showAdjacencyWarnings);
      setChk('opt-show-snap-badges', st.showSnapBadges);
      setChk('opt-show-corner-labels', st.showCornerLabels);
      setChk('opt-show-centroid', st.showCentroid);

      setVal('inp-freehand-res', st.freehandResolution);
      setVal('inp-freehand-res-side', st.freehandResolution);
      const fhLabel = document.getElementById('val-freehand-res');
      if (fhLabel) fhLabel.textContent = `${st.freehandResolution} / 10`;
      const fhSide = document.getElementById('val-freehand-res-side');
      if (fhSide) fhSide.textContent = `${st.freehandResolution} / 10 (${st.freehandEpsilonMm.toFixed(1)} mm)`;

      document.getElementById('btn-symmetry').classList.toggle('active', st.symmetry);
      document.getElementById('btn-deadstop').classList.toggle('active', st.deadStopRadius || st.deadStopBox);

      document.querySelectorAll('#so-presets button').forEach(btn => {
        btn.classList.toggle('active', Math.abs(Number(btn.dataset.so) - st.stepoverFactor) < 0.005);
      });
      document.querySelectorAll('#rmin-presets button').forEach(btn => {
        const ratio = st.rMin / Math.max(0.1, st.lw);
        btn.classList.toggle('active', Math.abs(Number(btn.dataset.rmult) - ratio) < 0.05);
      });
    }

    _updateNodeInspector() {
      const bar = document.getElementById('node-inspector');
      const idx = this.state.selectedNode;
      if (idx === null || idx >= this.state.nodes.length) {
        bar.classList.add('hidden');
        return;
      }
      bar.classList.remove('hidden');
      const node = this.state.nodes[idx];
      const corner = this.computed.path && this.computed.path.corners[idx];
      const pt = (corner && corner.curvePt) ? corner.curvePt : { x: node.cx, y: node.cy };
      const effR = K.effRadius(node, this.state.rMin);
      const deg = corner && corner.sweepDeg ? `${corner.sweepDeg.toFixed(0)}°` : '';

      document.getElementById('node-title').textContent = `C${idx}${deg ? ' · ' + deg : ''}`;
      const lockBtn = document.getElementById('btn-node-lock');
      if (lockBtn) {
        lockBtn.textContent = node.locked ? '🔒 Locked' : '🔓 Lock';
        lockBtn.classList.toggle('locked', !!node.locked);
      }

      const xIn = document.getElementById('node-x');
      const yIn = document.getElementById('node-y');
      const rIn = document.getElementById('node-r');
      if (document.activeElement !== xIn) xIn.value = pt.x.toFixed(1);
      if (document.activeElement !== yIn) yIn.value = pt.y.toFixed(1);
      if (document.activeElement !== rIn) rIn.value = (corner && corner.actualR > 0 ? corner.actualR : effR).toFixed(1);
      rIn.min = this.state.rMin.toFixed(1);
    }

    _updateUI() {
      const st = this.state;
      const m = this.computed.metrics;
      if (!m) return;

      document.getElementById('val-ext-mass').textContent = m.extrudedMassKg.toFixed(3);
      document.getElementById('val-max-mass').textContent = st.maxMassKg.toFixed(2);
      document.getElementById('val-solid-mass').textContent = m.solidMassKg.toFixed(3);

      const pct = Math.min(100, (m.extrudedMassKg / Math.max(0.01, st.maxMassKg)) * 100);
      const bar = document.getElementById('mass-bar');
      bar.style.width = `${pct.toFixed(1)}%`;
      bar.classList.toggle('over', !m.checks.massOk);
      bar.classList.toggle('warn', m.checks.massOk && pct > 92);

      document.getElementById('val-path-len').textContent = `${m.pathLengthMm.toFixed(0)} mm`;
      document.getElementById('val-solid-area').textContent = `${m.solidAreaMm2.toFixed(0)} mm²`;

      const zEl = document.getElementById('val-z-width');
      zEl.textContent = `${m.actualZHeightMm.toFixed(1)} mm (${m.numLayers}L)`;
      zEl.className = `stat-v ${m.checks.widthOk ? 'good' : 'bad'}`;

      const rpmEl = document.getElementById('val-rpm');
      rpmEl.textContent = `${m.extruderRpmPct.toFixed(1)} %`;
      rpmEl.className = `stat-v ${m.checks.rpmOk ? 'good' : 'bad'}`;

      document.getElementById('val-speed').textContent = `${m.robotSpeedMmS.toFixed(1)} mm/s`;

      const minREl = document.getElementById('val-min-r');
      minREl.textContent = `${m.minActualRadiusMm.toFixed(1)} mm`;
      minREl.className = `stat-v ${m.checks.minRadiusOk ? 'good' : 'bad'}`;

      const kEl = document.getElementById('val-k-ratio');
      kEl.textContent = `${m.kRatio.toFixed(3)} (Fixed)`;
      kEl.classList.remove('warn');

      const rMult = st.rMin / Math.max(0.1, st.lw);
      document.getElementById('val-rmin-readout').innerHTML = `${st.rMin.toFixed(2)} mm (${rMult.toFixed(2)}× L<sub>w</sub>)`;
      const overlapPct = Math.round((1 - st.stepoverFactor) * 100);
      document.getElementById('val-so-readout').textContent =
        `${st.stepoverFactor.toFixed(2)}× → ${m.stepoverMm.toFixed(2)} mm (${overlapPct}% overlap)`;

      document.getElementById('hi-nozzle').textContent = `${st.nozzleDiameter} mm`;
      document.getElementById('hi-lh').textContent = `${st.lh.toFixed(2)} mm`;
      document.getElementById('hi-layers').textContent = `${m.numLayers} (Z = ${m.actualZHeightMm.toFixed(1)} mm)`;
      document.getElementById('hi-speed').textContent = `${m.robotSpeedMmS.toFixed(2)} mm/s`;
      document.getElementById('hi-rpm').textContent = `${m.extruderRpmPct.toFixed(1)} %`;

      const setPill = (id, ok) => {
        const el = document.getElementById(id);
        if (el) el.classList.toggle('fail', !ok);
      };
      setPill('chk-loop', m.checks.closedLoop);
      setPill('chk-box', m.checks.insideDesignSpace);
      setPill('chk-radius', m.checks.minRadiusOk);
      setPill('chk-adj', m.checks.adjacencyOk);
      setPill('chk-width', m.checks.widthOk);
      setPill('chk-mass', m.checks.massOk);
      setPill('chk-rpm', m.checks.rpmOk);

      this._updateNodeInspector();
    }

    _bindUI() {
      const on = (id, ev, fn) => {
        const el = document.getElementById(id);
        if (el) el.addEventListener(ev, fn);
      };

      on('tool-select', 'click', () => this.setTool('select'));
      on('tool-add', 'click', () => this.setTool('add'));
      on('tool-draw', 'click', () => { this.setTool('draw'); this.canvas.drawPoints = []; });
      on('tool-freehand', 'click', () => { this.setTool('freehand'); this.canvas.freehandPoints = []; });
      on('tool-pan', 'click', () => this.setTool('pan'));
      on('btn-finish-draw', 'click', () => this.canvas.finishDrawingLoop());
      on('btn-cancel-draw', 'click', () => this.setTool('select'));

      on('btn-symmetry', 'click', () => {
        this.state.symmetry = !this.state.symmetry;
        if (this.state.symmetry && this.state.nodes.length >= 3) {
          this.state.nodes = K.enforceXSymmetry(this.state.nodes, 'left', this.state.rMin);
          this.recomputeAll(true);
          this.commitHistory('Enable X-Symmetry');
          this.showToast('X-Symmetry ON');
        } else {
          this.showToast('X-Symmetry OFF');
        }
        this._syncInputsFromState();
        this._updateUI();
        this.canvas.render();
      });

      on('btn-deadstop', 'click', () => {
        const next = !(this.state.deadStopRadius || this.state.deadStopBox);
        this.state.deadStopRadius = next;
        this.state.deadStopBox = next;
        this._syncInputsFromState();
        this.showToast(next ? 'Dead Stop ON (hard stops at r_min & box)' : 'Dead Stop OFF (loose editing — use Fit to Rules anytime)');
      });

      on('btn-undo', 'click', () => this.undo());
      on('btn-redo', 'click', () => this.redo());
      on('btn-fit', 'click', () => this.canvas.fitView());
      on('btn-fit-rules', 'click', () => this.runFitToRequirements());
      on('btn-unlock-all', 'click', () => this.unlockAllNodes());

      on('select-template', 'change', (e) => {
        const key = e.target.value;
        if (!key || !C.TEMPLATES[key]) return;
        const pts = C.TEMPLATES[key].build(this.state.designSpace, this.state.lw, this.state.rMin, this.state.stepoverFactor);
        this.replaceAllNodes(G.polygonToCircleNodes(pts, this.state.rMin), `Load ${C.TEMPLATES[key].name}`);
        this.canvas.fitView();
        e.target.value = '';
        this.showToast(`Loaded template: ${C.TEMPLATES[key].name}`);
      });

      on('btn-autosnap', 'click', () => {
        const ctx = this.canvas._buildConstraintContext();
        const res = K.autoSnapNodesToDesignSpace(this.state.nodes, ctx);
        this.state.nodes = res.nodes;
        this.recomputeAll(true);
        this.commitHistory('Auto-snap corners flush to box');
        this._updateUI();
        this.canvas.render();
        this.showToast(res.snappedCount > 0
          ? `Snapped ${res.snappedCount} unlocked outer corner(s) flush to design space!`
          : 'Outer corners are already flush with design space');
      });

      on('btn-clear-all', 'click', () => {
        if (this.state.nodes.length === 0) {
          this.showToast('Workspace is already empty');
          return;
        }
        this.state.nodes = [];
        this.state.selectedNode = null;
        this.recomputeAll(true);
        this.commitHistory('Delete all nodes');
        this._updateUI();
        this.canvas.render();
        this.showToast('Cleared workspace (use Freehand, Draw, Templates, or Ctrl+Z to undo)');
      });

      on('btn-export-step', 'click', () => this.exportFile('step'));
      const exportMenu = document.getElementById('export-menu');
      const exportMoreBtn = document.getElementById('btn-export-more');
      on('btn-export-more', 'click', (e) => {
        e.stopPropagation();
        const willOpen = exportMenu.classList.contains('hidden');
        if (willOpen && exportMoreBtn) {
          const rect = exportMoreBtn.getBoundingClientRect();
          exportMenu.style.top = `${Math.round(rect.bottom + 6)}px`;
          exportMenu.style.right = `${Math.max(8, Math.round(window.innerWidth - rect.right))}px`;
        }
        exportMenu.classList.toggle('hidden');
      });
      document.addEventListener('click', () => exportMenu.classList.add('hidden'));
      exportMenu.querySelectorAll('button[data-export]').forEach(btn => {
        btn.addEventListener('click', () => { exportMenu.classList.add('hidden'); this.exportFile(btn.dataset.export); });
      });

      on('input-load-json', 'change', (e) => {
        const file = e.target.files && e.target.files[0];
        if (!file) return;
        const reader = new FileReader();
        reader.onload = () => {
          try {
            const parsed = JSON.parse(reader.result);
            const loaded = parsed.state || parsed;
            if (!Array.isArray(loaded.nodes) || loaded.nodes.length < 3) throw new Error('Invalid project file');
            Object.assign(this.state, loaded);
            this.state.nodes = G.normalizeToCircleNodes(this.state.nodes, this.state.rMin);
            this.state.selectedNode = null;
            this.recomputeAll(true);
            this.commitHistory('Load project JSON');
            this._syncInputsFromState();
            this._updateUI();
            this.canvas.fitView();
            this.showToast(`Loaded project: ${file.name}`);
          } catch (err) {
            this.showToast(`Failed to load JSON: ${err.message}`);
          }
        };
        reader.readAsText(file);
        e.target.value = '';
      });

      // Selected Corner Inspector (edits shift the circle center by delta of on-curve point!)
      const updateSelectedCoord = () => {
        const idx = this.state.selectedNode;
        if (idx === null) return;
        if (this.state.nodes[idx].locked) { this.showToast('Corner is locked'); this._updateNodeInspector(); return; }
        const nx = parseFloat(document.getElementById('node-x').value);
        const ny = parseFloat(document.getElementById('node-y').value);
        if (!Number.isFinite(nx) || !Number.isFinite(ny)) return;
        const curCurve = this.canvas.getOnCurveHandlePoint(idx);
        const curNode = this.state.nodes[idx];
        const newCenter = { x: curNode.cx + (nx - curCurve.x), y: curNode.cy + (ny - curCurve.y) };
        const mirrorMap = this.state.symmetry ? K.analyzeSymmetry(this.state.nodes).mirrorMap : null;
        const moved = K.applyCircleMove(this.state.nodes, idx, newCenter, this.state.symmetry, mirrorMap, this.state.rMin);
        if (moved) {
          this.state.nodes = moved;
          this.recomputeAll(true);
          this.commitHistory('Edit corner coordinates');
          this._updateUI();
          this.canvas.render();
        }
      };
      on('node-x', 'change', updateSelectedCoord);
      on('node-y', 'change', updateSelectedCoord);
      on('node-r', 'change', (e) => {
        const idx = this.state.selectedNode;
        if (idx === null) return;
        if (this.state.nodes[idx].locked) { this.showToast('Corner is locked'); this._updateNodeInspector(); return; }
        const rVal = Math.max(this.state.rMin, parseFloat(e.target.value) || this.state.rMin);
        const nodes = K.cloneNodes(this.state.nodes);
        nodes[idx].radius = rVal;
        if (this.state.symmetry) {
          const m = K.analyzeSymmetry(nodes).mirrorMap[idx];
          if (m >= 0) nodes[m].radius = rVal;
        }
        const ctx = this.canvas._buildConstraintContext();
        if (!ctx.looseMode && ctx.deadStopRadius && !K.evaluateHardConstraints(nodes, ctx).valid) {
          this.showToast('Radius too large for neighboring corners');
          this._updateNodeInspector();
          return;
        }
        this.state.nodes = nodes;
        this.recomputeAll(true);
        this.commitHistory('Edit corner radius');
        this._updateUI();
        this.canvas.render();
      });
      on('btn-node-lock', 'click', () => {
        if (this.state.selectedNode !== null) this.toggleLockNode(this.state.selectedNode);
      });
      on('btn-node-flip', 'click', () => this.flipBendSelectedNode());
      on('btn-node-snap-box', 'click', () => this.snapSelectedNodeFlushToBox());
      on('btn-node-reset-r', 'click', () => {
        const idx = this.state.selectedNode;
        if (idx === null) return;
        const nodes = K.cloneNodes(this.state.nodes);
        delete nodes[idx].radius;
        if (this.state.symmetry) {
          const m = K.analyzeSymmetry(nodes).mirrorMap[idx];
          if (m >= 0) delete nodes[m].radius;
        }
        this.state.nodes = nodes;
        this.recomputeAll(true);
        this.commitHistory('Reset corner radius');
        this._updateUI();
        this.canvas.render();
      });
      on('btn-node-delete', 'click', () => {
        if (this.state.selectedNode !== null) this.deleteNode(this.state.selectedNode);
      });

      document.querySelectorAll('#nozzle-pills button').forEach(btn => {
        btn.addEventListener('click', () => this.applyNozzlePreset(Number(btn.dataset.nozzle), false));
      });
      on('inp-xsec', 'change', (e) => {
        this.state.crossSectionType = e.target.value;
        this.applyNozzlePreset(this.state.nozzleDiameter, false);
      });
      on('inp-lw', 'change', (e) => {
        const raw = G.clamp(parseFloat(e.target.value) || 6, 1, 50);
        // Keep k = A_bead / A_nozzle strictly locked at 0.800 by solving coupled Lh!
        const solved = C.solveLhFromLwFixedK(this.state.nozzleDiameter, raw, this.state.crossSectionType);
        this.state.lw = Number(solved.lw.toFixed(2));
        this.state.lh = Number(solved.lh.toFixed(2));
        this.state.exportThicknessMm = Number((this.state.numLayers * this.state.lh).toFixed(2));
        this.state.rMin = Number((this.state.lw * this.state.rMinMultiplier).toFixed(2));
        this.recomputeAll(true);
        this.commitHistory('Change line width (k=0.8 locked)');
        this._syncInputsFromState();
        this._updateUI();
        this.canvas.render();
      });
      on('inp-lh', 'change', (e) => {
        const raw = G.clamp(parseFloat(e.target.value) || 2, 0.2, 20);
        // Keep k = A_bead / A_nozzle strictly locked at 0.800 by solving coupled Lw!
        const solved = C.solveLwFromLhFixedK(this.state.nozzleDiameter, raw, this.state.crossSectionType);
        this.state.lw = Number(solved.lw.toFixed(2));
        this.state.lh = Number(solved.lh.toFixed(2));
        this.state.exportThicknessMm = Number((this.state.numLayers * this.state.lh).toFixed(2));
        this.state.rMin = Number((this.state.lw * this.state.rMinMultiplier).toFixed(2));
        this.recomputeAll(true);
        this.commitHistory('Change layer height (k=0.8 locked)');
        this._syncInputsFromState();
        this._updateUI();
        this.canvas.render();
      });

      document.querySelectorAll('#rmin-presets button').forEach(btn => {
        btn.addEventListener('click', () => {
          this.state.rMinMultiplier = Number(btn.dataset.rmult);
          this.state.rMin = Number((this.state.lw * this.state.rMinMultiplier).toFixed(2));
          this.recomputeAll(true);
          this.commitHistory('Change min radius');
          this._syncInputsFromState();
          this._updateUI();
          this.canvas.render();
        });
      });
      on('inp-rmin', 'change', (e) => {
        const v = G.clamp(parseFloat(e.target.value) || this.state.lw, 1, 150);
        this.state.rMin = v;
        this.state.rMinMultiplier = v / Math.max(0.1, this.state.lw);
        this.recomputeAll(true);
        this.commitHistory('Change min radius');
        this._syncInputsFromState();
        this._updateUI();
        this.canvas.render();
      });

      const setStepover = (val) => {
        this.state.stepoverFactor = G.clamp(val, 0.65, 1.0);
        this.recomputeAll(true);
        this._syncInputsFromState();
        this._updateUI();
        this.canvas.render();
      };
      on('inp-so-slider', 'input', (e) => setStepover(parseFloat(e.target.value)));
      document.querySelectorAll('#so-presets button').forEach(btn => {
        btn.addEventListener('click', () => setStepover(Number(btn.dataset.so)));
      });

      on('inp-layers', 'change', (e) => {
        const n = G.clamp(Math.round(parseFloat(e.target.value) || 1), 1, 400);
        this.state.numLayers = n;
        this.state.exportThicknessMm = Number((n * this.state.lh).toFixed(2));
        this.recomputeAll(true);
        this.commitHistory('Change layer count');
        this._syncInputsFromState();
        this._updateUI();
      });
      on('inp-thickness', 'change', (e) => {
        const z = G.clamp(parseFloat(e.target.value) || 50, 5, 400);
        this.state.numLayers = Math.max(1, Math.round(z / this.state.lh));
        this.state.exportThicknessMm = Number((this.state.numLayers * this.state.lh).toFixed(2));
        this.recomputeAll(true);
        this.commitHistory('Change export thickness');
        this._syncInputsFromState();
        this._updateUI();
      });
      on('inp-density', 'change', (e) => {
        this.state.densityKgM3 = G.clamp(parseFloat(e.target.value) || 1128, 100, 20000);
        this.recomputeAll(true);
        this._updateUI();
      });
      on('inp-max-mass', 'change', (e) => {
        this.state.maxMassKg = G.clamp(parseFloat(e.target.value) || 2.0, 0.1, 100);
        this.recomputeAll(true);
        this._updateUI();
      });
      on('inp-layer-time', 'change', (e) => {
        this.state.layerTimeSec = G.clamp(parseFloat(e.target.value) || 120, 5, 1000);
        this.recomputeAll(true);
        this._updateUI();
      });

      on('btn-opt-layers', 'click', () => this.runOptimizeLayers());
      on('btn-opt-lw', 'click', () => this.runOptimizeLineWidth());
      on('btn-compare-nozzles', 'click', () => this.openNozzleComparisonModal());
      on('btn-close-nozzle-modal', 'click', () => document.getElementById('modal-nozzles').classList.add('hidden'));
      on('modal-nozzles', 'click', (e) => { if (e.target.id === 'modal-nozzles') e.target.classList.add('hidden'); });

      const updateDS = () => {
        this.state.designSpace = {
          width: G.clamp(parseFloat(document.getElementById('ds-width').value) || 685, 100, 2000),
          topHeight: G.clamp(parseFloat(document.getElementById('ds-top-height').value) || 150, 20, 1000),
          hasTrapezoid: document.getElementById('ds-has-trapezoid').checked,
          shelfWidth: G.clamp(parseFloat(document.getElementById('ds-shelf').value) || 0, 0, 400),
          slopeRun: G.clamp(parseFloat(document.getElementById('ds-slope-run').value) || 0, 0, 400),
          bottomDepth: G.clamp(parseFloat(document.getElementById('ds-bot-depth').value) || 0, 0, 400),
        };
        document.getElementById('trapezoid-fields').classList.toggle('hidden', !this.state.designSpace.hasTrapezoid);
        this.recomputeAll(true);
        this.commitHistory('Update design space');
        this._updateUI();
        this.canvas.render();
      };
      ['ds-width', 'ds-top-height', 'ds-has-trapezoid', 'ds-shelf', 'ds-slope-run', 'ds-bot-depth'].forEach(id => on(id, 'change', updateDS));
      on('btn-ds-reset', 'click', () => {
        this.state.designSpace = { ...C.DEFAULT_DESIGN_SPACE };
        this._syncInputsFromState();
        this.recomputeAll(true);
        this.commitHistory('Reset design space');
        this._updateUI();
        this.canvas.fitView();
      });

      const bindToggle = (id, key, rerender) => {
        on(id, 'change', (e) => {
          this.state[key] = e.target.checked;
          if (key === 'deadStopRadius' || key === 'deadStopBox') {
            document.getElementById('btn-deadstop').classList.toggle('active', this.state.deadStopRadius || this.state.deadStopBox);
          }
          if (rerender) this.canvas.render();
        });
      };
      bindToggle('opt-snap-box', 'snapBox', false);
      bindToggle('opt-snap-so', 'snapStepover', false);
      bindToggle('opt-snap-align', 'snapAlign', false);
      bindToggle('opt-snap-grid', 'snapGrid', false);
      bindToggle('opt-deadstop-r', 'deadStopRadius', false);
      bindToggle('opt-deadstop-box', 'deadStopBox', false);
      bindToggle('opt-show-solid', 'showSolidBead', true);
      bindToggle('opt-show-cl', 'showCenterline', true);
      bindToggle('opt-show-cage', 'showControlCage', true);
      bindToggle('opt-show-rig', 'showRig', true);
      bindToggle('opt-show-dims', 'showDimensions', true);
      bindToggle('opt-show-adj', 'showAdjacencyWarnings', true);
      bindToggle('opt-show-snap-badges', 'showSnapBadges', true);
      bindToggle('opt-show-corner-labels', 'showCornerLabels', true);
      bindToggle('opt-show-centroid', 'showCentroid', true);

      // Freehand node resolution sliders (synced between floating Freehand banner & sidebar)
      const setFreehandRes = (val) => {
        const res = G.clamp(Math.round(parseFloat(val) || 5), 1, 10);
        this.state.freehandResolution = res;
        // Map 1 (coarse -> 18mm) .. 10 (fine -> 2.2mm) smoothly
        this.state.freehandEpsilonMm = Number((20.0 - (res - 1) * 1.98).toFixed(1));
        this._syncInputsFromState();
      };
      on('inp-freehand-res', 'input', (e) => setFreehandRes(e.target.value));
      on('inp-freehand-res-side', 'input', (e) => setFreehandRes(e.target.value));
    }
  }

  window.addEventListener('DOMContentLoaded', () => {
    window.bridgeApp = new BridgeCADApp();
  });
})(window);
