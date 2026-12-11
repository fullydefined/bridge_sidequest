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
  const A1 = root.BridgeCAD.GcodeA1;
  const O = root.BridgeCAD.Optimizer;
  const FEM = root.BridgeCAD.FEM;
  const BridgeCanvas = root.BridgeCAD.BridgeCanvas;

  class BridgeCADApp {
    constructor() {
      const defaultNozzle = 6;
      const spec = C.getNozzleSpec(defaultNozzle);
      const bead = C.computeBeadFromNozzle(defaultNozzle, spec.ratio, 0.8, 'rectangular');
      const initLayers = Math.ceil(C.ASSIGNMENT_LIMITS.minWidthMm / bead.lh);

      this.state = {
        tool: 'select', // 'select' | 'add' | 'draw' | 'freehand' | 'pan'
        selectedNode: null,
        projectName: '',

        designSpace: { ...C.DEFAULT_DESIGN_SPACE },

        nozzleDiameter: defaultNozzle,
        crossSectionType: 'rectangular',
        lw: Number(bead.lw.toFixed(2)),
        lh: Number(bead.lh.toFixed(2)),
        layerTimeSec: spec.layerTime,

        rMinMultiplier: 1.0,
        rMin: Number(bead.lw.toFixed(2)),
        stepoverFactor: C.ASSIGNMENT_LIMITS.stepoverDefault,
        symmetry: true,
        handleMode: 'curve', // 'curve' | 'center' | 'virtual'
        maxWrapDeg: 220,
        deadStopRadius: false,
        deadStopBox: false,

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

        showFemHeatmap: true,
        femFieldMode: 'vm', // 'vm' | 'tau_max' | 'tau_xy'
        femModulusMPa: C.MATERIAL_DEFAULT.flexuralModulusMPa, // 4953 MPa (COMSOL-calibrated)
        femMeshMm: 2.0,
        femLoadKN: C.ASSIGNMENT_LIMITS.loadForceKN,
        femDeformScale: 1,
        femAutoLayers: true,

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
        fem: null,
        femStale: false,
      };

      this._femWorker = null;
      this._femReqId = 0;
      this._femBusy = false;
      this._femOptRunning = false;
      this._femOptCancelFallback = false;
      this._femLastDisp = null;

      this.history = [];
      this.historyIndex = -1;
      this._toastTimer = null;
      this.templateCatalog = [];
      this.a1Settings = A1 ? { ...A1.DEFAULT_A1_SETTINGS } : {};
      this._a1ManualScale = false;

      this.computed.designSpacePoly = G.buildDesignSpacePolygon(this.state.designSpace);
      this.computed.designSpaceEdges = G.buildDesignSpaceEdges(this.computed.designSpacePoly);

      // Load initial template catalog from templates/manifest.js (instant) and refresh from templates/manifest.json on HTTP
      const preloaded = Array.isArray(window.BridgeCAD_TemplateCatalog) ? window.BridgeCAD_TemplateCatalog : [];
      this.templateCatalog = preloaded;
      const defEntry = preloaded.find(t => t.isDefault) || preloaded[0] || null;
      if (defEntry && defEntry.data) {
        this._applyLoadedProjectData(defEntry.data, { commit: false, fit: false, toast: false });
        this.commitHistory(`Initial template: ${defEntry.name}`);
      } else {
        this.recomputeAll(true);
        this.commitHistory('Empty workspace');
      }

      const canvasEl = document.getElementById('cad-canvas');
      this.canvas = new BridgeCanvas(canvasEl, this);
      this._bindUI();
      this._populateTemplateDropdown();
      this._syncInputsFromState();
      this._updateUI();
      this._refreshTemplatesFromServer();
    }

    _populateTemplateDropdown() {
      const sel = document.getElementById('select-template');
      if (!sel) return;
      sel.innerHTML = '';
      const ph = document.createElement('option');
      ph.value = '';
      ph.textContent = this.templateCatalog.length > 0 ? 'Templates…' : 'Templates (empty)';
      sel.appendChild(ph);
      for (const entry of this.templateCatalog) {
        const opt = document.createElement('option');
        opt.value = entry.id || entry.file;
        opt.textContent = entry.isDefault ? `★ ${entry.name} (default)` : entry.name;
        sel.appendChild(opt);
      }
    }

    async _refreshTemplatesFromServer() {
      if (typeof fetch !== 'function' || (window.location && window.location.protocol === 'file:')) return;
      try {
        const resp = await fetch(`templates/manifest.json?t=${Date.now()}`, { cache: 'no-store' });
        if (!resp.ok) return;
        const manifest = await resp.json();
        if (!manifest || !Array.isArray(manifest.templates)) return;

        const prevDefaultId = (this.templateCatalog.find(t => t.isDefault) || {}).id;
        // Preserve any embedded data by file name, but ONLY include files present in live manifest.json!
        const embeddedByFile = new Map(this.templateCatalog.map(t => [t.file, t.data]));
        this.templateCatalog = manifest.templates.map(t => ({
          id: t.id || t.file,
          file: t.file,
          name: t.name,
          isDefault: !!t.isDefault,
          data: embeddedByFile.get(t.file) || null,
        }));
        this._populateTemplateDropdown();

        // If the server manifest has a different (default) template and the user hasn't edited yet, load it!
        const liveDef = this.templateCatalog.find(t => t.isDefault) || this.templateCatalog[0] || null;
        if (liveDef && this.historyIndex <= 0 && (liveDef.id !== prevDefaultId || this.state.nodes.length === 0)) {
          await this.loadTemplateEntry(liveDef, { silentToast: true, isStartup: true });
        } else if (!liveDef && this.historyIndex <= 0 && this.state.nodes.length > 0) {
          this.state.nodes = [];
          this.recomputeAll(true);
          this._updateUI();
          if (this.canvas) this.canvas.render();
        }
      } catch (err) {
        // Offline or file:// — keep preloaded catalog silently
      }
    }

    _applyLoadedProjectData(parsed, opts) {
      const o = opts || {};
      const loaded = (parsed && parsed.state) ? parsed.state : parsed;
      if (!loaded || !Array.isArray(loaded.nodes) || loaded.nodes.length < 3) {
        throw new Error('Invalid bridge template / project file');
      }
      this.clearFemResult();
      const preserveDeform = this.state.femDeformScale;
      const preserveMesh = this.state.femMeshMm;
      Object.assign(this.state, loaded);
      this.state.designSpace = { ...C.DEFAULT_DESIGN_SPACE, ...(loaded.designSpace || {}) };
      if (loaded.femDeformScale === undefined) this.state.femDeformScale = preserveDeform;
      if (loaded.femMeshMm === undefined) this.state.femMeshMm = preserveMesh;
      this.state.nodes = G.normalizeToCircleNodes(this.state.nodes, this.state.rMin);
      this.state.selectedNode = null;
      this.recomputeAll(true);
      if (o.commit !== false) this.commitHistory(o.historyLabel || 'Load bridge template');
      if (this.canvas) {
        this._syncInputsFromState();
        this._updateUI();
        if (o.fit !== false) this.canvas.fitView();
        else this.canvas.render();
      }
      if (o.toast) this.showToast(o.toast);
    }

    async loadTemplateEntry(entry, opts) {
      if (!entry) return;
      const o = opts || {};
      let data = entry.data;
      if ((!data || (window.location && window.location.protocol !== 'file:')) && typeof fetch === 'function' && entry.file) {
        try {
          const resp = await fetch(`templates/${encodeURIComponent(entry.file)}?t=${Date.now()}`, { cache: 'no-store' });
          if (resp.ok) {
            data = await resp.json();
            entry.data = data;
          }
        } catch (err) {
          // Fall back to embedded data if available
        }
      }
      if (!data) {
        this.showToast(`Could not load template "${entry.name}"`);
        return;
      }
      this._applyLoadedProjectData(data, {
        commit: !o.isStartup,
        historyLabel: `Load template: ${entry.name}`,
        fit: true,
        toast: o.silentToast ? null : `Loaded template: ${entry.name}`,
      });
      if (o.isStartup) {
        this.history = [];
        this.historyIndex = -1;
        this.commitHistory(`Initial template: ${entry.name}`);
      }
    }

    recomputeAll(includeHeavy) {
      const st = this.state;
      const dsPoly = G.buildDesignSpacePolygon(st.designSpace);
      const dsEdges = G.buildDesignSpaceEdges(dsPoly);
      const path = G.computeFilletedPath(st.nodes, st.rMin, { clampForRender: true, maxWrapDeg: st.maxWrapDeg });
      const boxCheck = G.checkPathInsideDesignSpace(path, dsPoly, st.lw, 0.04);
      // During live drag (includeHeavy === false), skip heavy DCEL boolean union for silky 60+ FPS!
      const union = includeHeavy
        ? BU.computeSolidUnion(path, st.lw, { maxArcDeg: 8.0 })
        : this.computed.union;
      const adjacency = K.analyzeBeadAdjacency(path, st.lw, st.rMin, st.stepoverFactor, { fast: !includeHeavy });
      const metrics = O.computeMetrics(path, union, adjacency, boxCheck, st);

      const prevFem = this.computed ? this.computed.fem : null;
      this.computed = {
        designSpacePoly: dsPoly,
        designSpaceEdges: dsEdges,
        path,
        boxCheck,
        adjacency,
        union,
        metrics,
        fem: prevFem,
        femStale: prevFem ? true : false,
      };
      if (prevFem) this._updateFemUI();
    }

    setNodesLive(nodes) {
      this.state.nodes = nodes;
      this.recomputeAll(false);
      this._updateUI();
    }

    clearFemResult() {
      if (this._femOptRunning) {
        if (this._femWorker) this._femWorker.postMessage({ cmd: 'cancel' });
        this._femOptCancelFallback = true;
        this._femReqId++;
        this._setFemRunningState(false, false);
      }
      this.computed.fem = null;
      this.computed.femStale = false;
      this._femLastDisp = null;
      this._updateFemUI();
    }

    replaceAllNodes(nodes, label) {
      this.clearFemResult();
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

    setNodeLockMode(index, lockMode) {
      if (index === null || index < 0 || index >= this.state.nodes.length) return;
      const nodes = K.cloneNodes(this.state.nodes);
      const path = this.computed.path;
      const applyLock = (idx, mode) => {
        if (mode === 'none') {
          delete nodes[idx].lockMode;
          delete nodes[idx].locked;
          delete nodes[idx].lockedAnchor;
        } else {
          nodes[idx].lockMode = mode;
          nodes[idx].locked = true;
          if (mode === 'full') {
            const cor = path && path.corners && path.corners[idx];
            const pt = (cor && cor.curvePt) ? cor.curvePt : { x: nodes[idx].cx, y: nodes[idx].cy };
            nodes[idx].lockedAnchor = { x: pt.x, y: pt.y };
          } else {
            delete nodes[idx].lockedAnchor;
          }
        }
      };

      applyLock(index, lockMode);
      if (this.state.symmetry) {
        const m = K.analyzeSymmetry(nodes).mirrorMap[index];
        if (m >= 0 && m !== index) applyLock(m, lockMode);
      }

      this.state.nodes = nodes;
      this.recomputeAll(true);
      const labels = { none: 'Unlocked', center: 'Locked Arc Center', full: 'Locked Corner Fully' };
      this.commitHistory(`${labels[lockMode]} (C${index})`);
      this._updateUI();
      this.canvas.render();
      this.showToast(`${labels[lockMode]} on corner C${index}`);
    }

    cycleLockNode(index) {
      if (index === null || index < 0 || index >= this.state.nodes.length) return;
      const cur = K.getLockMode(this.state.nodes[index]);
      const next = cur === 'none' ? 'center' : cur === 'center' ? 'full' : 'none';
      this.setNodeLockMode(index, next);
    }

    unlockAllNodes() {
      const nodes = K.cloneNodes(this.state.nodes);
      let count = 0;
      for (const nd of nodes) {
        if (K.isLocked(nd)) {
          delete nd.lockMode;
          delete nd.locked;
          delete nd.lockedAnchor;
          count++;
        }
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
      if (K.isLocked(this.state.nodes[idx])) {
        this.showToast('Corner is locked (unlock first to flip bend)');
        return;
      }
      const nodes = K.cloneNodes(this.state.nodes);
      const path = this.computed.path;
      const reflectNode = (i) => {
        const cor = path && path.corners && path.corners[i];
        const pt = (cor && cor.curvePt) ? cor.curvePt : { x: nodes[i].cx, y: nodes[i].cy };
        nodes[i].cx = 2 * pt.x - nodes[i].cx;
        nodes[i].cy = 2 * pt.y - nodes[i].cy;
        nodes[i].turn = nodes[i].turn === 1 ? -1 : 1;
      };
      reflectNode(idx);
      const mirrorMap = this.state.symmetry ? K.analyzeSymmetry(nodes).mirrorMap : null;
      if (mirrorMap) {
        const m = mirrorMap[idx];
        if (m >= 0 && m !== idx && !K.isLocked(nodes[m])) {
          nodes[m].cx = -nodes[idx].cx;
          nodes[m].cy = nodes[idx].cy;
          nodes[m].turn = nodes[idx].turn;
        }
      }
      const synced = K.enforceFullLockedAnchors(nodes, this.state.rMin, this.state.symmetry, mirrorMap);
      this.state.nodes = synced;
      this.recomputeAll(true);
      this.commitHistory('Flip corner bend direction');
      this._updateUI();
      this.canvas.render();
    }

    nudgeSelectedNode(dx, dy) {
      const idx = this.state.selectedNode;
      if (idx === null) return;
      if (K.isLocked(this.state.nodes[idx])) { this.showToast('Corner is locked (press L to unlock)'); return; }
      const curHandle = this.canvas.getCornerHandlePoint(idx);
      const target = { x: curHandle.x + dx, y: curHandle.y + dy };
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
      const segLen = G.dist(a, b);
      // Keep inserted point cleanly away from tangent endpoints so newly added corner starts smooth (0°)!
      const dir = G.normalize(G.sub(b, a));
      const pad = segLen > this.state.rMin * 2.5 ? this.state.rMin * 0.8 : 0;
      const projT = G.clamp(G.dot(G.sub(cp, a), dir), pad, Math.max(pad, segLen - pad));
      const ptOnLine = G.add(a, G.scale(dir, projT));
      const turn = nodes[edgeIndex].turn || -1;
      const nSide = turn > 0 ? { x: -dir.y, y: dir.x } : { x: dir.y, y: -dir.x };
      const newNode = {
        cx: ptOnLine.x + nSide.x * this.state.rMin,
        cy: ptOnLine.y + nSide.y * this.state.rMin,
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
        const candRaw = K.applyCircleMove(this.state.nodes, idx, snap.center, this.state.symmetry, mirrorMap, this.state.rMin);
        if (candRaw) {
          const cand = K.enforceFullLockedAnchors(candRaw, this.state.rMin, this.state.symmetry, mirrorMap);
          if (ctx.looseMode || K.evaluateHardConstraints(cand, ctx).valid) {
            this.state.nodes = cand;
            this.recomputeAll(true);
            this.commitHistory('Snap corner flush to box');
            this._updateUI();
            this.canvas.render();
            this.showToast('Snapped rounded corner outer bead flush to design space!');
            return;
          }
        }
      }
      this.showToast('Move corner closer to a design space wall to snap flush');
    }

    // =========================================================================
    // 2D PLANE-STRESS FEM SIMULATION & LIVE STIFFNESS OPTIMIZATION
    // =========================================================================

    _getFemWorker() {
      if (this._femWorker) return this._femWorker;
      // Use dedicated Web Worker on http(s):// (GitHub Pages / localhost) for 60 FPS UI;
      // on local file://, browsers restrict Worker scripts, so fall back seamlessly to main thread!
      if (typeof Worker === 'undefined' || (window.location && window.location.protocol === 'file:')) {
        return null;
      }
      try {
        this._femWorker = new Worker('js/femWorker.js?v=22');
        this._femWorker.onmessage = (e) => this._onFemWorkerMessage(e.data);
        this._femWorker.onerror = (err) => {
          console.warn('FEM Worker fallback:', err.message);
          this._femWorker = null;
          this._setFemRunningState(false, false);
        };
        return this._femWorker;
      } catch (err) {
        return null;
      }
    }

    _getFemOptions() {
      return {
        E: this.state.femModulusMPa || 4953,
        nu: 0.35,
        h: this.state.femMeshMm || 2.0,
        totalForceN: (this.state.femLoadKN || 15) * 1000,
        autoLayers: this.state.femAutoLayers !== false,
        finalH: this.state.femMeshMm || 2.0,
      };
    }

    _setFemRunningState(solving, optimizing) {
      this._femBusy = solving;
      this._femOptRunning = optimizing;
      const runBtn = document.getElementById('btn-fem-run');
      const optBtn = document.getElementById('btn-fem-opt');
      const progWrap = document.getElementById('fem-progress-wrap');
      if (runBtn) {
        runBtn.disabled = solving || optimizing;
        runBtn.textContent = solving ? 'Solving…' : 'Simulate FEM';
      }
      if (optBtn) {
        optBtn.disabled = solving;
        optBtn.textContent = optimizing ? 'Stop & Keep Best' : 'Auto-Optimize';
        optBtn.classList.toggle('btn-danger', optimizing);
        optBtn.classList.toggle('btn-accent', !optimizing);
      }
      if (progWrap) {
        progWrap.classList.toggle('hidden', !optimizing);
      }
    }

    _updateFemProgress(prog) {
      const txt = document.getElementById('fem-progress-text');
      const pctEl = document.getElementById('fem-progress-pct');
      const bar = document.getElementById('fem-progress-bar');
      const pct = Math.round((prog.progress || 0) * 100);
      if (pctEl) pctEl.textContent = `${pct}%`;
      if (bar) bar.style.width = `${pct}%`;
      if (txt) {
        const curStr = Number.isFinite(prog.currentDisp) ? `${prog.currentDisp.toFixed(2)} mm` : '—';
        const deltaStr = (Number.isFinite(prog.startDisp) && Number.isFinite(prog.currentDisp) && prog.startDisp > 0)
          ? ` (${((prog.currentDisp / prog.startDisp - 1) * 100).toFixed(1)}%)`
          : '';
        txt.textContent = `${prog.stageName} · ${curStr}${deltaStr} · ${prog.numLayers}L`;
      }
    }

    _updateFemUI() {
      const dispEl = document.getElementById('val-fem-disp');
      const dispSub = document.getElementById('val-fem-disp-sub');
      const stressEl = document.getElementById('val-fem-stress');
      const sfEl = document.getElementById('val-fem-sf');
      const shearEl = document.getElementById('val-fem-shear');
      const shearSub = document.getElementById('val-fem-shear-sub');
      const stiffEl = document.getElementById('val-fem-stiff');
      const metaEl = document.getElementById('val-fem-meta');
      if (!dispEl) return;

      const fem = this.computed.fem;
      if (!fem || !fem.ok) {
        dispEl.textContent = '—';
        if (dispSub) { dispSub.textContent = fem && fem.error ? 'Check geometry' : 'Click Simulate'; dispSub.className = 'fem-sub'; }
        if (stressEl) stressEl.textContent = '—';
        if (sfEl) { sfEl.textContent = 'SF vs 98.9 MPa'; sfEl.className = 'fem-sub'; }
        if (shearEl) shearEl.textContent = '—';
        if (shearSub) { shearSub.textContent = 'SF vs 38.9 MPa'; shearSub.className = 'fem-sub'; }
        if (stiffEl) stiffEl.textContent = '—';
        if (metaEl) metaEl.textContent = '2D Plane Stress';
        return;
      }

      dispEl.textContent = `${fem.topCenterDisp.toFixed(2)} mm`;
      if (dispSub) {
        if (this.computed.femStale) {
          dispSub.textContent = 'Outdated · re-run';
          dispSub.className = 'fem-sub warn';
        } else if (Number.isFinite(this._femLastDisp) && Math.abs(this._femLastDisp - fem.topCenterDisp) > 0.005) {
          const pct = ((fem.topCenterDisp - this._femLastDisp) / this._femLastDisp) * 100;
          dispSub.textContent = `${pct <= 0 ? '' : '+'}${pct.toFixed(1)}% vs prev`;
          dispSub.className = `fem-sub ${pct <= 0 ? 'good' : 'warn'}`;
        } else {
          dispSub.textContent = `${fem.solveMs} ms (${fem.useHalf ? 'half' : 'full'})`;
          dispSub.className = 'fem-sub good';
        }
      }

      if (stressEl) stressEl.textContent = `${fem.maxVmBody.toFixed(1)} MPa`;
      if (sfEl) {
        sfEl.textContent = `SF ${fem.safetyFactor.toFixed(2)}× (flex)`;
        sfEl.className = `fem-sub ${fem.safetyFactor >= 1.25 ? 'good' : fem.safetyFactor >= 1.0 ? 'warn' : 'bad'}`;
      }
      if (shearEl) {
        const mode = this.state.femFieldMode || 'vm';
        if (mode === 'tau_xy' && Number.isFinite(fem.maxTxyBody)) {
          shearEl.textContent = `${fem.maxTxyBody.toFixed(1)} MPa`;
        } else if (Number.isFinite(fem.maxTauMaxBody)) {
          shearEl.textContent = `${fem.maxTauMaxBody.toFixed(1)} MPa`;
        } else {
          shearEl.textContent = '—';
        }
      }
      if (shearSub && Number.isFinite(fem.shearSafetyFactor)) {
        const mode = this.state.femFieldMode || 'vm';
        if (mode === 'tau_xy') {
          const sfXY = fem.xyShearSafetyFactor || fem.shearSafetyFactor;
          shearSub.textContent = `|τ_xy| · SF ${sfXY.toFixed(2)}×`;
          shearSub.className = `fem-sub ${sfXY >= 1.25 ? 'good' : sfXY >= 1.0 ? 'warn' : 'bad'}`;
        } else {
          const xyStr = Number.isFinite(fem.maxTxyBody) ? `τ_xy ${fem.maxTxyBody.toFixed(1)} · ` : '';
          shearSub.textContent = `${xyStr}SF ${fem.shearSafetyFactor.toFixed(2)}×`;
          shearSub.className = `fem-sub ${fem.shearSafetyFactor >= 1.25 ? 'good' : fem.shearSafetyFactor >= 1.0 ? 'warn' : 'bad'}`;
        }
      }
      if (stiffEl) stiffEl.textContent = `${fem.stiffnessKnPerMm.toFixed(2)} kN/mm`;
      if (metaEl) metaEl.textContent = `${fem.nElems} Q4 · h=${fem.h}mm`;
    }

    _applyFemResult(fem, silentToast) {
      if (!fem || !fem.ok) {
        this.computed.fem = fem || null;
        this.computed.femStale = false;
        this._updateFemUI();
        this.showToast(`FEM failed: ${(fem && fem.error) || 'Invalid bridge geometry'}`);
        return;
      }
      if (this.computed.fem && this.computed.fem.ok && !this.computed.femStale) {
        this._femLastDisp = this.computed.fem.topCenterDisp;
      }
      this.computed.fem = fem;
      this.computed.femStale = false;
      this.state.showFemHeatmap = true;
      const hmChk = document.getElementById('opt-fem-heatmap');
      if (hmChk) hmChk.checked = true;
      this._updateFemUI();
      if (this.canvas) this.canvas.render();
      if (!silentToast) {
        this.showToast(`FEM complete: δ = ${fem.topCenterDisp.toFixed(2)} mm · σ_vm = ${fem.maxVmBody.toFixed(1)} MPa · τ_max = ${fem.maxTauMaxBody.toFixed(1)} MPa · |τ_xy| = ${fem.maxTxyBody.toFixed(1)} MPa (${fem.solveMs} ms)`);
      }
    }

    _onFemWorkerMessage(msg) {
      if (!msg || msg.id !== this._femReqId) return;
      if (msg.type === 'solved') {
        this._setFemRunningState(false, false);
        this._applyFemResult(msg.result, false);
      } else if (msg.type === 'opt-progress') {
        const prog = msg.progress;
        this._updateFemProgress(prog);
        if (prog.improved && prog.nodes) {
          this.state.nodes = prog.nodes;
          this.state.numLayers = prog.numLayers;
          this.state.exportThicknessMm = Number((prog.numLayers * this.state.lh).toFixed(2));
          this.recomputeAll(false);
          this._syncInputsFromState();
          this._updateUI();
          if (this.canvas) this.canvas.render();
        }
      } else if (msg.type === 'opt-done') {
        this._finishOptimization(msg.result, msg.cancelled);
      } else if (msg.type === 'opt-error') {
        this._setFemRunningState(false, false);
        this.showToast(`Optimizer error: ${msg.error}`);
      }
    }

    _finishOptimization(res, cancelled) {
      this._setFemRunningState(false, false);
      if (!res || !res.nodes) {
        this.showToast('Optimization stopped — no valid improvement found');
        return;
      }
      this._femLastDisp = res.startDisp;
      this.state.nodes = res.nodes;
      this.state.numLayers = res.numLayers;
      this.state.exportThicknessMm = res.exportThicknessMm;
      this.state.selectedNode = null;
      this.recomputeAll(true);
      this.commitHistory(cancelled ? 'Auto-optimize stiffness (partial)' : 'Auto-optimize bridge stiffness');
      this._syncInputsFromState();
      this._updateUI();
      this._applyFemResult(res.fem, true);

      if (res.fem && res.fem.ok && Number.isFinite(res.startDisp)) {
        const pct = ((res.fem.topCenterDisp - res.startDisp) / res.startDisp) * 100;
        this.showToast(
          `${cancelled ? 'Stopped & kept best' : 'Optimized'}: δ ${res.startDisp.toFixed(2)} → ${res.fem.topCenterDisp.toFixed(2)} mm (${pct.toFixed(1)}%, ${res.numLayers} layers)`
        );
      } else {
        this.showToast(`Optimization finished (${res.totalImprovements} improvements)`);
      }
    }

    runFemSimulation() {
      if (this._femBusy || this._femOptRunning) return;
      if (!this.state.nodes || this.state.nodes.length < 3) {
        this.showToast('Draw a closed bridge loop before running FEM');
        return;
      }
      const reqId = ++this._femReqId;
      const opts = this._getFemOptions();
      this._setFemRunningState(true, false);

      const worker = this._getFemWorker();
      if (worker) {
        worker.postMessage({ cmd: 'solve', id: reqId, state: JSON.parse(JSON.stringify(this.state)), options: opts });
      } else {
        // file:// fallback: yield 1 frame so button state updates, then solve cleanly
        setTimeout(() => {
          const path = G.computeFilletedPath(this.state.nodes, this.state.rMin, { clampForRender: true, maxWrapDeg: this.state.maxWrapDeg });
          const sym = this.state.symmetry ? K.analyzeSymmetry(this.state.nodes).isSymmetric : false;
          const res = FEM.solveBridgeFEM(path, {
            lw: this.state.lw,
            thicknessMm: this.state.numLayers * this.state.lh,
            E: opts.E,
            nu: opts.nu,
            totalForceN: opts.totalForceN,
            designSpace: this.state.designSpace,
            h: opts.h,
            useHalfSymmetry: sym,
            includeField: true,
          });
          this._setFemRunningState(false, false);
          this._applyFemResult(res, false);
        }, 25);
      }
    }

    toggleFemOptimization() {
      if (this._femOptRunning) {
        // Cancel gracefully & keep best found so far!
        if (this._femWorker) this._femWorker.postMessage({ cmd: 'cancel' });
        this._femOptCancelFallback = true;
        return;
      }
      if (this._femBusy) return;
      if (!this.state.nodes || this.state.nodes.length < 3) {
        this.showToast('Draw a closed bridge loop before optimizing');
        return;
      }
      const m = this.computed.metrics;
      if (!m || !m.checks.closedLoop || !m.checks.insideDesignSpace || !m.checks.minRadiusOk) {
        this.showToast('Ensure bridge is closed, inside the design space, and meets r_min before optimizing');
        return;
      }

      const reqId = ++this._femReqId;
      const opts = this._getFemOptions();
      this._femOptCancelFallback = false;
      this._setFemRunningState(false, true);
      this._updateFemProgress({ progress: 0.02, stageName: 'Starting', currentDisp: null, startDisp: null, numLayers: this.state.numLayers });

      const worker = this._getFemWorker();
      if (worker) {
        worker.postMessage({ cmd: 'optimize', id: reqId, state: JSON.parse(JSON.stringify(this.state)), options: opts });
      } else {
        // file:// async time-sliced fallback (keeps UI responsive!)
        const opt = FEM.createStiffnessOptimizer(JSON.parse(JSON.stringify(this.state)), opts);
        const tick = () => {
          if (reqId !== this._femReqId) return;
          if (this._femOptCancelFallback || opt.isFinished()) {
            const finalRes = opt.finalize(opts.finalH);
            this._finishOptimization(finalRes, this._femOptCancelFallback);
            return;
          }
          const prog = opt.stepBatch(3);
          this._updateFemProgress(prog);
          if (prog.improved && prog.nodes) {
            this.state.nodes = prog.nodes;
            this.state.numLayers = prog.numLayers;
            this.state.exportThicknessMm = Number((prog.numLayers * this.state.lh).toFixed(2));
            this.recomputeAll(false);
            this._syncInputsFromState();
            this._updateUI();
            if (this.canvas) this.canvas.render();
          }
          setTimeout(tick, 10);
        };
        setTimeout(tick, 20);
      }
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

    _downloadBlob(filename, blob) {
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url; a.download = filename;
      document.body.appendChild(a);
      a.click();
      document.body.removeChild(a);
      setTimeout(() => URL.revokeObjectURL(url), 1000);
    }

    _downloadText(filename, content, mime) {
      this._downloadBlob(filename, new Blob([content], { type: mime || 'text/plain;charset=utf-8' }));
    }

    getSelectedZipItems() {
      const items = [];
      document.querySelectorAll('#zip-menu input[data-zip-item]').forEach(cb => {
        if (cb.checked) items.push(cb.dataset.zipItem);
      });
      return items;
    }

    _updateZipButtonLabel() {
      const count = this.getSelectedZipItems().length;
      const btn = document.getElementById('btn-zip-download-menu');
      if (btn) {
        btn.textContent = count === 0 ? 'Select at least 1 file' : `Download ZIP (${count} ${count === 1 ? 'file' : 'files'})`;
        btn.disabled = count === 0;
      }
    }

    getExportStamp() {
      const st = this.state;
      const m = this.computed.metrics || {};
      const rawName = (st.projectName || '').trim();
      const safePrefix = rawName
        .replace(/\s+/g, '_')
        .replace(/[<>:"/\\|?*\x00-\x1f]/g, '')
        .replace(/^_+|_+$/g, '') || 'bridge';
      const zVal = Number.isFinite(m.actualZHeightMm) ? m.actualZHeightMm : (st.numLayers * st.lh);
      return `${safePrefix}_N${st.nozzleDiameter}mm_Z${zVal.toFixed(2)}mm`;
    }

    exportZipBundle() {
      const selected = this.getSelectedZipItems();
      if (selected.length === 0) {
        this.showToast('Select at least one file in the Export ZIP dropdown');
        return;
      }
      const needsGeom = selected.some(k => !['json-save', 'sldmat'].includes(k));
      if (needsGeom && (!this.state.nodes || this.state.nodes.length < 3)) {
        this.showToast('Draw a closed bridge loop before exporting ZIP');
        return;
      }

      const st = this.state;
      const m = this.computed.metrics;
      const stamp = this.getExportStamp();
      const entries = [];

      try {
        // Precompute merged solid union once if any solid/vector export is selected
        const needsUnion = selected.some(k => ['step', 'dxf-solid', 'dxf-solid-only', 'svg'].includes(k));
        const union = needsUnion
          ? BU.computeSolidUnion(this.computed.path, st.lw, { maxArcDeg: 8.0 })
          : null;

        if (selected.includes('step')) {
          entries.push({
            name: `${stamp}.step`,
            data: E.exportSTEP(this.computed.path, st.lw, m.actualZHeightMm, { name: stamp, union }),
          });
        }
        if (selected.includes('dxf-centerline')) {
          entries.push({
            name: `${stamp}_centerline.dxf`,
            data: E.exportCenterlineDXF(this.computed.path, this.computed.designSpacePoly),
          });
        }
        if (selected.includes('dxf-solid')) {
          entries.push({
            name: `${stamp}_solid_outline.dxf`,
            data: E.exportSolidOutlineDXF(this.computed.path, st.lw, this.computed.designSpacePoly, { union }),
          });
        }
        if (selected.includes('dxf-solid-only')) {
          entries.push({
            name: `${stamp}_solid_outline_only.dxf`,
            data: E.exportSolidOutlineDXF(this.computed.path, st.lw, null, { union, includeCenterline: false, includeDesignSpace: false }),
          });
        }
        if (selected.includes('svg')) {
          entries.push({
            name: `${stamp}.svg`,
            data: E.exportSVG(this.computed.path, st.lw, this.computed.designSpacePoly, { union }),
          });
        }
        if (selected.includes('sldmat')) {
          entries.push({
            name: `${stamp}_Transmare_rPP_30GF.sldmat`,
            data: E.exportSLDMAT(st),
          });
        }
        if (selected.includes('csv-settings')) {
          entries.push({
            name: `${stamp}_printing_settings.csv`,
            data: E.exportPrintingSettingsCSV(m, st),
          });
        }
        if (selected.includes('json-save')) {
          entries.push({
            name: `${stamp}.json`,
            data: JSON.stringify({ version: 2, state: st }, null, 2),
          });
        }
        if (selected.includes('gcode-a1') && A1) {
          const effA1 = this._getEffectiveA1Settings();
          const { gcode } = A1.generateA1Gcode(this.computed.path, st, effA1);
          entries.push({
            name: `${stamp}_BambuA1_PLA.gcode`,
            data: gcode,
          });
        }
        if (selected.includes('png')) {
          const dataUrl = this.canvas.exportScreenshotPNG(1600, 900);
          entries.push({
            name: `${stamp}_preview.png`,
            data: E.dataUrlToUint8Array(dataUrl),
          });
        }

        const zipBytes = E.buildZipBytes(entries);
        this._downloadBlob(`${stamp}_bundle.zip`, new Blob([zipBytes], { type: 'application/zip' }));
        this.showToast(`Exported ZIP bundle (${entries.length} ${entries.length === 1 ? 'file' : 'files'})`);
      } catch (err) {
        console.error(err);
        this.showToast(`ZIP export failed: ${err.message}`);
      }
    }

    exportFile(kind) {
      if (kind !== 'json-load' && kind !== 'json-save' && kind !== 'sldmat' && (!this.state.nodes || this.state.nodes.length < 3)) {
        this.showToast('Draw a closed bridge loop before exporting');
        return;
      }
      const st = this.state;
      const m = this.computed.metrics;
      const stamp = this.getExportStamp();
      try {
        if (kind === 'gcode-a1') {
          this.exportA1Gcode('gcode');
          return;
        }
        if (kind === 'gcode-a1-3mf') {
          this.exportA1Gcode('3mf');
          return;
        }
        if (kind === 'sldmat') {
          const sldmat = E.exportSLDMAT(st);
          this._downloadText(`${stamp}_Transmare_rPP_30GF.sldmat`, sldmat, 'application/xml');
          this.showToast('Exported SolidWorks Material Library (.sldmat) — add via File Locations → Material Databases');
          return;
        }
        if (kind === 'step') {
          const stepText = E.exportSTEP(this.computed.path, st.lw, m.actualZHeightMm, { name: stamp, maxArcDeg: 8.0 });
          const check = E.verifyStepManifold(stepText);
          this.showToast(check.ok
            ? `Exported watertight 3D STEP (${check.faceCount} faces, Z=${m.actualZHeightMm.toFixed(2)} mm)`
            : `STEP check warning: ${check.error}`);
          this._downloadText(`${stamp}.step`, stepText, 'application/step');
        } else if (kind === 'dxf-centerline') {
          this._downloadText(`${stamp}_centerline.dxf`, E.exportCenterlineDXF(this.computed.path, this.computed.designSpacePoly), 'application/dxf');
          this.showToast('Exported 2D Centerline DXF (exact LINE + ARC for SolidWorks)');
        } else if (kind === 'dxf-solid') {
          this._downloadText(`${stamp}_solid_outline.dxf`, E.exportSolidOutlineDXF(this.computed.path, st.lw, this.computed.designSpacePoly), 'application/dxf');
          this.showToast('Exported 2D Merged Solid Outline DXF');
        } else if (kind === 'dxf-solid-only') {
          this._downloadText(
            `${stamp}_solid_outline_only.dxf`,
            E.exportSolidOutlineDXF(this.computed.path, st.lw, null, { includeCenterline: false, includeDesignSpace: false }),
            'application/dxf'
          );
          this.showToast('Exported 2D Solid Outline Only DXF (no centerline or design space)');
        } else if (kind === 'svg') {
          this._downloadText(`${stamp}.svg`, E.exportSVG(this.computed.path, st.lw, this.computed.designSpacePoly), 'image/svg+xml');
          this.showToast('Exported 1:1 mm SVG');
        } else if (kind === 'png') {
          const dataUrl = this.canvas.exportScreenshotPNG(1600, 900);
          const pngBytes = E.dataUrlToUint8Array(dataUrl);
          this._downloadBlob(`${stamp}_preview.png`, new Blob([pngBytes], { type: 'image/png' }));
          this.showToast('Exported Bridge Screenshot PNG (1600×900)');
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

    _getEffectiveA1Settings() {
      if (!A1) return {};
      const opts = { ...this.a1Settings };
      const path = this.computed && this.computed.path;
      if (!this._a1ManualScale && path && path.primitives && path.primitives.length > 0) {
        const rec = A1.computeRecommendedScale(path, this.state, A1.DEFAULT_A1_SETTINGS.targetLineWidthMm);
        opts.targetLineWidthMm = Number(rec.lineWidthMm.toFixed(2));
        opts.scale = rec.scale;
      } else {
        const bridgeLw = Math.max(0.5, this.state.lw || 10.0);
        opts.scale = (opts.targetLineWidthMm || 2.0) / bridgeLw;
      }
      return opts;
    }

    _updateA1MenuUI() {
      if (!A1) return;
      const menu = document.getElementById('a1-menu');
      if (!menu || menu.classList.contains('hidden')) return;

      const setVal = (id, v) => {
        const el = document.getElementById(id);
        if (el && document.activeElement !== el) el.value = v;
      };
      const setText = (id, txt, cls) => {
        const el = document.getElementById(id);
        if (!el) return;
        el.textContent = txt;
        if (cls !== undefined) el.className = cls;
      };

      const eff = this._getEffectiveA1Settings();
      const path = this.computed && this.computed.path;
      const hasPath = !!(path && path.primitives && path.primitives.length >= 3);

      let plan = null;
      if (hasPath) {
        try {
          plan = A1.buildScaledLoopAndApproach(path, this.state, eff);
        } catch (err) {
          plan = null;
        }
      }

      const activeLw = plan ? plan.telemetry.lwPrintMm : (eff.targetLineWidthMm || A1.DEFAULT_A1_SETTINGS.targetLineWidthMm);
      const activeScalePct = plan ? (plan.telemetry.scale * 100) : ((eff.scale || 0.15) * 100);
      const activeLayers = plan ? plan.telemetry.numLayers : (eff.numLayersOverride || 19);

      setVal('a1-lw', activeLw.toFixed(2));
      setVal('a1-scale-pct', activeScalePct.toFixed(1));
      setVal('a1-lh', Number(eff.layerHeightMm || A1.DEFAULT_A1_SETTINGS.layerHeightMm).toFixed(2));
      const spdVal = Number(eff.printSpeedMmS || A1.DEFAULT_A1_SETTINGS.printSpeedMmS);
      setVal('a1-speed', Number.isInteger(spdVal) ? spdVal.toFixed(0) : spdVal.toFixed(1));
      setVal('a1-zmode', eff.zMode || 'spiral');
      const autoZEl = document.getElementById('a1-auto-z');
      const layersEl = document.getElementById('a1-layers');
      if (autoZEl) autoZEl.checked = eff.autoZScale !== false;
      if (layersEl) {
        layersEl.disabled = eff.autoZScale !== false;
        if (document.activeElement !== layersEl) layersEl.value = activeLayers;
      }
      setVal('a1-approach', Math.round(eff.approachLengthMm !== undefined ? eff.approachLengthMm : A1.DEFAULT_A1_SETTINGS.approachLengthMm));
      setVal('a1-flow', Number(eff.flowRatio || A1.DEFAULT_A1_SETTINGS.flowRatio).toFixed(2));
      setVal('a1-nozzle-temp', Math.round(eff.nozzleTempC || A1.DEFAULT_A1_SETTINGS.nozzleTempC));
      setVal('a1-bed-temp', Math.round(eff.bedTempC !== undefined ? eff.bedTempC : A1.DEFAULT_A1_SETTINGS.bedTempC));
      setVal('a1-fan-pct', Math.round(eff.fanPct !== undefined ? eff.fanPct : A1.DEFAULT_A1_SETTINGS.fanPct));
      setVal('a1-bed-type', eff.bedType || 'Textured PEI Plate');

      const banner = document.getElementById('a1-fit-banner');
      if (plan) {
        const t = plan.telemetry;
        setText('a1-val-dims', `${t.scaledSpanMm.toFixed(1)}×${t.scaledHeightMm.toFixed(1)} mm`, t.fitsBed ? 'good' : 'bad');
        setText('a1-val-z', `${t.actualZMm.toFixed(1)} mm (${t.numLayers}L)`, '');
        setText('a1-val-scale', `${(t.scale * 100).toFixed(1)}% (1:${t.scaleDenom.toFixed(1)})`, '');
        const flowCls = t.volumetricFlowMm3S > 18 ? 'bad' : (t.volumetricFlowMm3S > 12 ? 'warn' : 'good');
        setText('a1-val-flow', `${t.volumetricFlowMm3S.toFixed(1)} mm³/s`, flowCls);
        setText('a1-val-time', A1.formatDuration(t.totalEstimatedTimeSec), '');
        setText('a1-val-weight', `${t.totalWeightG.toFixed(1)} g (${(t.totalFilamentMm / 1000).toFixed(2)} m)`, '');

        if (banner) {
          if (!t.fitsBed) {
            banner.className = 'a1-fit-banner bad';
            banner.textContent = 'Exceeds A1 256×256 plate — click Auto-Fit or lower Lw';
          } else if (t.volumetricFlowMm3S > 18) {
            banner.className = 'a1-fit-banner warn';
            banner.textContent = `High flow (${t.volumetricFlowMm3S.toFixed(1)} mm³/s) — reduce speed for cleaner lines`;
          } else {
            banner.className = 'a1-fit-banner ok';
            banner.textContent = `Fits A1 256×256 plate · 0 retracts · ${t.approachLengthMm > 0 ? t.approachLengthMm.toFixed(0) + ' mm prime tail' : 'no prime tail'}`;
          }
        }
      } else {
        ['a1-val-dims', 'a1-val-z', 'a1-val-scale', 'a1-val-flow', 'a1-val-time', 'a1-val-weight'].forEach(id => setText(id, '—', ''));
        if (banner) {
          banner.className = 'a1-fit-banner warn';
          banner.textContent = 'Draw a closed bridge loop to preview on A1 plate';
        }
      }

      const prevCanvas = document.getElementById('a1-preview-canvas');
      if (prevCanvas) {
        const ctx = prevCanvas.getContext('2d');
        A1.drawBedPreview(ctx, prevCanvas.width, prevCanvas.height, plan);
      }
    }

    exportA1Gcode(format) {
      if (!A1) {
        this.showToast('Bambu A1 G-code module not loaded');
        return;
      }
      if (!this.state.nodes || this.state.nodes.length < 3 || !this.computed.path || !this.computed.path.primitives.length) {
        this.showToast('Draw a closed bridge loop before exporting Bambu A1 G-code');
        return;
      }
      try {
        const eff = this._getEffectiveA1Settings();
        const stamp = this.getExportStamp();
        const lwTag = `Lw${eff.targetLineWidthMm.toFixed(1)}mm`;
        const lhTag = `Lh${Number(eff.layerHeightMm || 0.4).toFixed(2)}mm`;

        if (format === '3mf') {
          const { bytes, plan } = A1.generateA1Gcode3MF(this.computed.path, this.state, { ...eff, name: stamp });
          const t = plan.telemetry;
          const fname = `${stamp}_BambuA1_${lwTag}_${lhTag}.gcode.3mf`;
          this._downloadBlob(fname, new Blob([bytes], { type: 'application/vnd.ms-package.3dmanufacturing-3dmodel+xml' }));
          this.showToast(`Exported Bambu A1 .gcode.3mf (${t.scaledSpanMm.toFixed(0)}×${t.scaledHeightMm.toFixed(0)}×${t.actualZMm.toFixed(1)} mm, ${t.numLayers}L, ~${A1.formatDuration(t.totalEstimatedTimeSec)})`);
        } else {
          const { gcode, plan } = A1.generateA1Gcode(this.computed.path, this.state, eff);
          const t = plan.telemetry;
          const fname = `${stamp}_BambuA1_${lwTag}_${lhTag}_PLA.gcode`;
          this._downloadText(fname, gcode, 'text/plain');
          this.showToast(`Exported Bambu A1 .gcode (${t.scaledSpanMm.toFixed(0)}×${t.scaledHeightMm.toFixed(0)}×${t.actualZMm.toFixed(1)} mm, ${t.numLayers}L, 0 retracts, ~${A1.formatDuration(t.totalEstimatedTimeSec)})`);
        }
      } catch (err) {
        console.error(err);
        this.showToast(`Bambu A1 export failed: ${err.message}`);
      }
    }

    // =========================================================================
    // UI SYNC & BINDINGS
    // =========================================================================

    updateCursorReadout(wp) {
      const el = document.getElementById('cursor-coords');
      if (!el) return;
      let html = `X: ${wp.x.toFixed(1)} mm &nbsp; Y: ${wp.y.toFixed(1)} mm`;
      const fem = this.computed && this.computed.fem;
      if (this.state.showFemHeatmap && fem && fem.ok && FEM && FEM.sampleFemAtPoint) {
        const defScale = Number.isFinite(this.state.femDeformScale) ? this.state.femDeformScale : 1;
        const probe = FEM.sampleFemAtPoint(fem, wp.x, wp.y, defScale);
        if (probe) {
          const sgn = probe.txy >= 0 ? '+' : '';
          html += ` &nbsp;|&nbsp; σ<sub>vm</sub>: ${probe.vm.toFixed(1)} &nbsp; τ<sub>max</sub>: ${probe.tauMax.toFixed(1)} &nbsp; τ<sub>xy</sub>: ${sgn}${probe.txy.toFixed(1)} MPa`;
        }
      }
      el.innerHTML = html;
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

      setVal('inp-project-name', st.projectName || '');
      document.querySelectorAll('#xsec-pills button').forEach(btn => {
        btn.classList.toggle('active', btn.dataset.xsec === (st.crossSectionType || 'rectangular'));
      });
      const lwEl = document.getElementById('val-lw-fixed');
      const lhEl = document.getElementById('val-lh-fixed');
      if (lwEl) lwEl.textContent = `${st.lw.toFixed(2)} mm`;
      if (lhEl) lhEl.textContent = `${st.lh.toFixed(2)} mm`;
      setVal('inp-rmin', st.rMin.toFixed(2));
      setVal('inp-so-slider', st.stepoverFactor.toFixed(2));
      setVal('inp-layers', st.numLayers);
      setVal('inp-thickness', (st.numLayers * st.lh).toFixed(2));
      setVal('inp-density', st.densityKgM3);
      setVal('inp-max-mass', st.maxMassKg);
      setVal('inp-layer-time', st.layerTimeSec);

      setVal('ds-width', st.designSpace.width);
      setVal('ds-top-height', st.designSpace.topHeight);
      setVal('ds-support-span', st.designSpace.supportSpanMm !== undefined ? st.designSpace.supportSpanMm : C.DEFAULT_DESIGN_SPACE.supportSpanMm);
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

      setVal('inp-fem-modulus', String(st.femModulusMPa || 4953));
      const meshMm = Number(st.femMeshMm || 2.0);
      setVal('inp-fem-mesh', meshMm);
      const meshLbl = document.getElementById('val-fem-mesh');
      if (meshLbl) meshLbl.textContent = `${meshMm.toFixed(2)} mm`;
      setVal('inp-fem-load', st.femLoadKN || 15);
      const defVal = st.femDeformScale !== undefined ? st.femDeformScale : 1;
      setVal('inp-fem-deform', defVal);
      const defLbl = document.getElementById('val-fem-deform');
      if (defLbl) defLbl.textContent = `${defVal}×`;
      setChk('opt-fem-heatmap', st.showFemHeatmap !== false);
      setChk('opt-fem-autolayers', st.femAutoLayers !== false);
      document.querySelectorAll('#fem-field-pills button').forEach(btn => {
        btn.classList.toggle('active', btn.dataset.femField === (st.femFieldMode || 'vm'));
      });

      setVal('inp-max-wrap-deg', st.maxWrapDeg || 220);
      setVal('inp-freehand-res', st.freehandResolution);
      setVal('inp-freehand-res-side', st.freehandResolution);
      const fhLabel = document.getElementById('val-freehand-res');
      if (fhLabel) fhLabel.textContent = `${st.freehandResolution} / 10`;
      const fhSide = document.getElementById('val-freehand-res-side');
      if (fhSide) fhSide.textContent = `${st.freehandResolution} / 10 (${st.freehandEpsilonMm.toFixed(1)} mm)`;

      document.getElementById('btn-symmetry').classList.toggle('active', st.symmetry);
      document.getElementById('btn-deadstop').classList.toggle('active', st.deadStopRadius || st.deadStopBox);

      document.querySelectorAll('#handle-mode-pills button').forEach(btn => {
        btn.classList.toggle('active', btn.dataset.hmode === (st.handleMode || 'curve'));
      });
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
      const pt = this.canvas ? this.canvas.getCornerHandlePoint(idx) : { x: node.cx, y: node.cy };
      const effR = K.effRadius(node, this.state.rMin);
      const deg = corner && corner.sweepDeg ? `${corner.sweepDeg.toFixed(0)}°` : '';
      const lm = K.getLockMode(node);

      document.getElementById('node-title').textContent = `C${idx}${deg ? ' · ' + deg : ''}`;
      document.getElementById('btn-lock-none').classList.toggle('active', lm === 'none');
      document.getElementById('btn-lock-center').classList.toggle('active', lm === 'center');
      document.getElementById('btn-lock-full').classList.toggle('active', lm === 'full');

      const xIn = document.getElementById('node-x');
      const yIn = document.getElementById('node-y');
      const rIn = document.getElementById('node-r');
      xIn.disabled = lm !== 'none';
      yIn.disabled = lm !== 'none';
      rIn.disabled = lm !== 'none';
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

      const spec = C.getNozzleSpec(st.nozzleDiameter);
      const kEl = document.getElementById('val-k-ratio');
      kEl.textContent = `${spec.ratio}:1 · k=${m.kRatio.toFixed(2)}`;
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
      this._updateA1MenuUI();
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
        this.showToast(next ? 'Constrain Drag ON (blocks dragging past r_min & design space)' : 'Constrain Drag OFF (free drag)');
      });

      on('btn-undo', 'click', () => this.undo());
      on('btn-redo', 'click', () => this.redo());
      on('btn-fit', 'click', () => this.canvas.fitView());
      on('btn-unlock-all', 'click', () => this.unlockAllNodes());

      on('select-template', 'change', (e) => {
        const key = e.target.value;
        if (!key) return;
        const entry = this.templateCatalog.find(t => (t.id || t.file) === key);
        e.target.value = '';
        if (entry) this.loadTemplateEntry(entry);
      });

      on('btn-clear-all', 'click', () => {
        if (this.state.nodes.length === 0) {
          this.showToast('Workspace is already empty');
          return;
        }
        this.clearFemResult();
        this.state.nodes = [];
        this.state.selectedNode = null;
        this.recomputeAll(true);
        this.commitHistory('Delete all nodes');
        this._updateUI();
        this.canvas.render();
        this.showToast('Cleared workspace (use Freehand, Draw, Templates, or Ctrl+Z to undo)');
      });

      on('inp-project-name', 'input', (e) => {
        this.state.projectName = e.target.value;
      });
      on('btn-export-zip', 'click', () => this.exportZipBundle());
      on('btn-export-a1', 'click', () => this.exportA1Gcode('gcode'));

      const exportMenu = document.getElementById('export-menu');
      const exportMoreBtn = document.getElementById('btn-export-more');
      const zipMenu = document.getElementById('zip-menu');
      const zipOptsBtn = document.getElementById('btn-zip-options');
      const a1Menu = document.getElementById('a1-menu');
      const a1OptsBtn = document.getElementById('btn-a1-options');

      const positionMenuUnder = (menu, anchorBtn) => {
        if (!menu || !anchorBtn) return;
        const rect = anchorBtn.getBoundingClientRect();
        const pad = 8;
        menu.style.right = 'auto';
        const menuW = menu.offsetWidth || 276;
        const menuH = menu.offsetHeight || 360;
        let left = rect.right - menuW;
        if (left < pad) left = rect.left;
        left = Math.max(pad, Math.min(left, window.innerWidth - menuW - pad));
        let top = rect.bottom + 6;
        if (top + menuH > window.innerHeight - pad) {
          top = Math.max(pad, window.innerHeight - menuH - pad);
        }
        menu.style.left = `${Math.round(left)}px`;
        menu.style.top = `${Math.round(top)}px`;
        menu.style.maxHeight = `${Math.max(180, window.innerHeight - top - pad)}px`;
      };

      on('btn-export-more', 'click', (e) => {
        e.stopPropagation();
        if (zipMenu) zipMenu.classList.add('hidden');
        if (a1Menu) a1Menu.classList.add('hidden');
        const willOpen = exportMenu.classList.contains('hidden');
        exportMenu.classList.toggle('hidden');
        if (willOpen) positionMenuUnder(exportMenu, exportMoreBtn);
      });

      on('btn-zip-options', 'click', (e) => {
        e.stopPropagation();
        exportMenu.classList.add('hidden');
        if (a1Menu) a1Menu.classList.add('hidden');
        const willOpen = zipMenu.classList.contains('hidden');
        zipMenu.classList.toggle('hidden');
        if (willOpen) {
          this._updateZipButtonLabel();
          positionMenuUnder(zipMenu, zipOptsBtn);
        }
      });

      on('btn-a1-options', 'click', (e) => {
        e.stopPropagation();
        exportMenu.classList.add('hidden');
        if (zipMenu) zipMenu.classList.add('hidden');
        if (!a1Menu) return;
        const willOpen = a1Menu.classList.contains('hidden');
        a1Menu.classList.toggle('hidden');
        if (willOpen) {
          this._updateA1MenuUI();
          positionMenuUnder(a1Menu, a1OptsBtn);
        }
      });

      if (a1Menu) {
        a1Menu.addEventListener('click', (e) => e.stopPropagation());
      }
      on('a1-lw', 'input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v) || v <= 0.2) return;
        this._a1ManualScale = true;
        this.a1Settings.targetLineWidthMm = G.clamp(v, 0.4, 5.0);
        this._updateA1MenuUI();
      });
      on('a1-scale-pct', 'input', (e) => {
        const pct = parseFloat(e.target.value);
        if (!Number.isFinite(pct) || pct <= 0.5) return;
        this._a1ManualScale = true;
        const bridgeLw = Math.max(0.5, this.state.lw || 10.0);
        this.a1Settings.targetLineWidthMm = G.clamp((pct / 100) * bridgeLw, 0.4, 5.0);
        this._updateA1MenuUI();
      });
      on('a1-lh', 'input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v) || v < 0.1) return;
        this.a1Settings.layerHeightMm = G.clamp(v, 0.12, 0.80);
        this._updateA1MenuUI();
      });
      on('a1-speed', 'input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v) || v < 0.5) return;
        this.a1Settings.printSpeedMmS = G.clamp(v, 1.0, 60);
        this._updateA1MenuUI();
      });
      on('a1-zmode', 'change', (e) => {
        this.a1Settings.zMode = e.target.value === 'planar' ? 'planar' : 'spiral';
        this._updateA1MenuUI();
      });
      on('a1-auto-z', 'change', (e) => {
        this.a1Settings.autoZScale = e.target.checked;
        if (!e.target.checked) {
          const layersEl = document.getElementById('a1-layers');
          if (layersEl) this.a1Settings.numLayersOverride = Math.max(1, Math.round(parseFloat(layersEl.value) || 18));
        }
        this._updateA1MenuUI();
      });
      on('a1-layers', 'input', (e) => {
        const v = Math.round(parseFloat(e.target.value));
        if (!Number.isFinite(v) || v < 1) return;
        this.a1Settings.autoZScale = false;
        this.a1Settings.numLayersOverride = G.clamp(v, 1, 500);
        this._updateA1MenuUI();
      });
      on('a1-approach', 'input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v) || v < 0) return;
        this.a1Settings.approachLengthMm = G.clamp(v, 0, 100);
        this._updateA1MenuUI();
      });
      on('a1-flow', 'input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v) || v < 0.4) return;
        this.a1Settings.flowRatio = G.clamp(v, 0.5, 1.6);
        this._updateA1MenuUI();
      });
      on('a1-nozzle-temp', 'input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v)) return;
        this.a1Settings.nozzleTempC = G.clamp(Math.round(v), 170, 300);
        this._updateA1MenuUI();
      });
      on('a1-bed-temp', 'input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v)) return;
        this.a1Settings.bedTempC = G.clamp(Math.round(v), 0, 100);
        this._updateA1MenuUI();
      });
      on('a1-fan-pct', 'input', (e) => {
        const v = parseFloat(e.target.value);
        if (!Number.isFinite(v)) return;
        this.a1Settings.fanPct = G.clamp(Math.round(v), 0, 100);
        this._updateA1MenuUI();
      });
      on('a1-bed-type', 'change', (e) => {
        this.a1Settings.bedType = e.target.value || 'Textured PEI Plate';
        this._updateA1MenuUI();
      });
      on('btn-a1-fit', 'click', () => {
        if (!A1 || !this.computed.path) return;
        const rec = A1.computeRecommendedScale(this.computed.path, this.state, A1.DEFAULT_A1_SETTINGS.targetLineWidthMm);
        this._a1ManualScale = false;
        this.a1Settings.targetLineWidthMm = Number(rec.lineWidthMm.toFixed(2));
        this._updateA1MenuUI();
        this.showToast(`Auto-fit for Bambu A1: Lw=${rec.lineWidthMm.toFixed(2)} mm (${(rec.scale * 100).toFixed(1)}% scale)`);
      });
      on('btn-a1-reset', 'click', () => {
        if (!A1) return;
        this.a1Settings = { ...A1.DEFAULT_A1_SETTINGS };
        this._a1ManualScale = false;
        this._updateA1MenuUI();
        this.showToast('Reset Bambu A1 FullControl settings to defaults');
      });
      on('btn-a1-dl-gcode', 'click', () => {
        if (a1Menu) a1Menu.classList.add('hidden');
        this.exportA1Gcode('gcode');
      });
      on('btn-a1-dl-3mf', 'click', () => {
        if (a1Menu) a1Menu.classList.add('hidden');
        this.exportA1Gcode('3mf');
      });

      if (zipMenu) {
        zipMenu.addEventListener('click', (e) => e.stopPropagation());
        zipMenu.querySelectorAll('input[data-zip-item]').forEach(cb => {
          cb.addEventListener('change', () => this._updateZipButtonLabel());
        });
      }
      on('btn-zip-all', 'click', () => {
        document.querySelectorAll('#zip-menu input[data-zip-item]').forEach(cb => { cb.checked = true; });
        this._updateZipButtonLabel();
      });
      on('btn-zip-none', 'click', () => {
        document.querySelectorAll('#zip-menu input[data-zip-item]').forEach(cb => { cb.checked = false; });
        this._updateZipButtonLabel();
      });
      on('btn-zip-download-menu', 'click', () => {
        if (zipMenu) zipMenu.classList.add('hidden');
        this.exportZipBundle();
      });

      document.addEventListener('click', () => {
        exportMenu.classList.add('hidden');
        if (zipMenu) zipMenu.classList.add('hidden');
        if (a1Menu) a1Menu.classList.add('hidden');
      });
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
            this.clearFemResult();
            Object.assign(this.state, loaded);
            this.state.designSpace = { ...C.DEFAULT_DESIGN_SPACE, ...(loaded.designSpace || {}) };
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

      // Selected Corner Inspector (moves active handle point to typed X, Y!)
      const updateSelectedCoord = () => {
        const idx = this.state.selectedNode;
        if (idx === null) return;
        if (K.isLocked(this.state.nodes[idx])) { this.showToast('Corner is locked'); this._updateNodeInspector(); return; }
        const nx = parseFloat(document.getElementById('node-x').value);
        const ny = parseFloat(document.getElementById('node-y').value);
        if (!Number.isFinite(nx) || !Number.isFinite(ny)) return;
        const ctx = this.canvas._buildConstraintContext();
        ctx.snapBox = false; ctx.snapStepover = false; ctx.snapAlign = false; ctx.snapGrid = false;
        const mirrorMap = this.state.symmetry ? K.analyzeSymmetry(this.state.nodes).mirrorMap : null;
        const res = K.solveVertexDrag(this.state.nodes, idx, { x: nx, y: ny }, ctx, mirrorMap);
        if (res && res.nodes) {
          this.state.nodes = res.nodes;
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
      on('btn-lock-none', 'click', () => { if (this.state.selectedNode !== null) this.setNodeLockMode(this.state.selectedNode, 'none'); });
      on('btn-lock-center', 'click', () => { if (this.state.selectedNode !== null) this.setNodeLockMode(this.state.selectedNode, 'center'); });
      on('btn-lock-full', 'click', () => { if (this.state.selectedNode !== null) this.setNodeLockMode(this.state.selectedNode, 'full'); });

      document.querySelectorAll('#handle-mode-pills button').forEach(btn => {
        btn.addEventListener('click', () => {
          this.state.handleMode = btn.dataset.hmode;
          this._syncInputsFromState();
          this._updateNodeInspector();
          this.canvas.render();
          const names = { curve: 'On-Curve handles', center: 'Arc Center handles', virtual: 'Virtual Corner handles' };
          this.showToast(`Drag mode: ${names[this.state.handleMode]}`);
        });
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
      document.querySelectorAll('#xsec-pills button').forEach(btn => {
        btn.addEventListener('click', () => {
          this.state.crossSectionType = btn.dataset.xsec;
          this.applyNozzlePreset(this.state.nozzleDiameter, false);
        });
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
      on('btn-fem-run', 'click', () => this.runFemSimulation());
      on('btn-fem-opt', 'click', () => this.toggleFemOptimization());
      on('inp-fem-modulus', 'change', (e) => {
        this.state.femModulusMPa = parseFloat(e.target.value) || 4953;
        if (this.computed.fem) { this.computed.femStale = true; this._updateFemUI(); this.canvas.render(); }
      });
      on('inp-fem-mesh', 'input', (e) => {
        const v = G.clamp(parseFloat(e.target.value) || 2.0, 0.5, 4.0);
        this.state.femMeshMm = v;
        const lbl = document.getElementById('val-fem-mesh');
        if (lbl) lbl.textContent = `${v.toFixed(2)} mm`;
        if (this.computed.fem) { this.computed.femStale = true; this._updateFemUI(); this.canvas.render(); }
      });
      on('inp-fem-load', 'change', (e) => {
        this.state.femLoadKN = G.clamp(parseFloat(e.target.value) || 15, 1, 100);
        if (this.computed.fem) { this.computed.femStale = true; this._updateFemUI(); this.canvas.render(); }
      });
      on('inp-fem-deform', 'input', (e) => {
        this.state.femDeformScale = G.clamp(parseFloat(e.target.value) || 0, 0, 25);
        const lbl = document.getElementById('val-fem-deform');
        if (lbl) lbl.textContent = `${this.state.femDeformScale}×`;
        this.canvas.render();
      });
      on('opt-fem-heatmap', 'change', (e) => {
        this.state.showFemHeatmap = e.target.checked;
        this.canvas.render();
      });
      document.querySelectorAll('#fem-field-pills button').forEach(btn => {
        btn.addEventListener('click', () => {
          this.state.femFieldMode = btn.dataset.femField || 'vm';
          document.querySelectorAll('#fem-field-pills button').forEach(b => {
            b.classList.toggle('active', b.dataset.femField === this.state.femFieldMode);
          });
          this._updateFemUI();
          this.canvas.render();
        });
      });
      on('opt-fem-autolayers', 'change', (e) => {
        this.state.femAutoLayers = e.target.checked;
      });
      on('btn-compare-nozzles', 'click', () => this.openNozzleComparisonModal());
      on('btn-close-nozzle-modal', 'click', () => document.getElementById('modal-nozzles').classList.add('hidden'));
      on('modal-nozzles', 'click', (e) => { if (e.target.id === 'modal-nozzles') e.target.classList.add('hidden'); });

      const updateDS = () => {
        const w = G.clamp(parseFloat(document.getElementById('ds-width').value) || 685, 100, 2000);
        const span = G.clamp(parseFloat(document.getElementById('ds-support-span').value) || C.DEFAULT_DESIGN_SPACE.supportSpanMm, 50, w);
        this.state.designSpace = {
          width: w,
          topHeight: G.clamp(parseFloat(document.getElementById('ds-top-height').value) || 150, 20, 1000),
          supportSpanMm: span,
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
      ['ds-width', 'ds-top-height', 'ds-support-span', 'ds-has-trapezoid', 'ds-shelf', 'ds-slope-run', 'ds-bot-depth'].forEach(id => on(id, 'change', updateDS));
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
      on('inp-max-wrap-deg', 'change', (e) => {
        this.state.maxWrapDeg = G.clamp(Math.round(parseFloat(e.target.value) || 220), 60, 355);
        this.recomputeAll(true);
        this._syncInputsFromState();
        this._updateUI();
        this.canvas.render();
      });
      on('inp-freehand-res', 'input', (e) => setFreehandRes(e.target.value));
      on('inp-freehand-res-side', 'input', (e) => setFreehandRes(e.target.value));
    }
  }

  window.addEventListener('DOMContentLoaded', () => {
    window.bridgeApp = new BridgeCADApp();
  });
})(window);
