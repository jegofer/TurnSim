/**
 * Motor de visualización tridimensional sincronizado (Three.js / WebGL)
 * Cumple los apartados 7.2, 9.2 y Fase 5 de PROMT_ORIGINAL.md.
 *
 * Correspondencia geométrica exacta con la planta 2D (sistema dextrógiro):
 *   X_3D = +x_2D  (Este / Derecha)
 *   Y_3D = +z_2D  (Cota / Elevación vertical)
 *   Z_3D = -y_2D  (Sur; de modo que +y_2D Norte apunta hacia -Z_3D y un giro a la izquierda +theta
 *                  gira a la izquierda del conductor tanto en 2D como en 3D).
 */

import { getObstacleVertices } from "../engine/collisions.js";
import { isObstacleOpenGeometry } from "../export/exporters.js";
import { computeWebMercatorTileGrid, buildXyzTileUrl } from "../view2d/viewer2d.js";
import earcut from "../vendor/earcut.js";

export class Viewer3D {
  constructor(container) {
    this.container = container;
    this.available =
      typeof window !== "undefined" &&
      Boolean(window.THREE) &&
      typeof window.THREE.OrbitControls === "function";

    this.layers = {
      grid: true,
      envelope: true,
      margin: true,
      refTraces: true,
      wheelTraces: true,
      obstacles: true,
      cadBackground: true,
      referenceAxes: true,
      dimensions: false,
      pnoa: false,
      xyz: false
    };

    this.currentStateIndex = 0;
    this.simResult = null;
    this.vehicle = null;
    this.obstacles = [];
    this.cadBackgroundEntities = [];
    this.referenceAxes = [];
    this.interferenceReport = null;
    this.pnoaConfig = { enabled: false, opacity: 0.8, centerLat: 40.3872, centerLon: -3.8785, anchorWorldX: 0, anchorWorldY: 0 };
    this.xyzConfig = { enabled: false, urlTemplate: "", token: "", opacity: 0.9, minZoom: 12, maxZoom: 22, scheme: "xyz", bounds: null, centerLat: null, centerLon: null };
    this.basemapTextureCache = new Map();
    this.followVehicle = false;
    this._lastFollowPos = null;
    this.theme = "dark";

    if (!this.available) {
      this._renderFallbackNotice();
      // Si THREE está pero OrbitControls se carga asíncronamente, reintentar cuando esté disponible
      if (typeof window !== "undefined" && window.THREE && !window.THREE.OrbitControls) {
        const pollTimer = setInterval(() => {
          if (window.THREE && typeof window.THREE.OrbitControls === "function") {
            clearInterval(pollTimer);
            this.initIfAvailable();
          }
        }, 80);
        setTimeout(() => clearInterval(pollTimer), 4000);
      }
      return;
    }

    try {
      this._initScene();
      window.addEventListener("resize", () => this.resize());
    } catch (err) {
      console.warn("Viewer3D: error durante inicialización Three.js / WebGL:", err);
      this.available = false;
      this._renderFallbackNotice();
    }
  }

  initIfAvailable() {
    if (this.available) return true;
    if (
      typeof window !== "undefined" &&
      Boolean(window.THREE) &&
      typeof window.THREE.OrbitControls === "function"
    ) {
      try {
        this.available = true;
        this.container.innerHTML = "";
        this._initScene();
        window.addEventListener("resize", () => this.resize());
        if (this.simResult) {
          this.setData({
            vehicle: this.vehicle,
            simResult: this.simResult,
            obstacles: this.obstacles,
            interferenceReport: this.interferenceReport,
            cadBackgroundEntities: this.cadBackgroundEntities
          });
        }
        return true;
      } catch (err) {
        console.warn("Viewer3D: error al inicializar escena Three.js:", err);
        this.available = false;
        this._renderFallbackNotice();
        return false;
      }
    }
    return false;
  }

  _renderFallbackNotice() {
    this.container.innerHTML = `
      <div style="display:flex;align-items:center;justify-content:center;height:100%;color:#94a3b8;padding:24px;text-align:center;">
        <div>
          <h3 style="color:#38bdf8;margin-bottom:8px;">Visor 3D (Three.js) no disponible sin conexión</h3>
          <p>El motor de cálculo y el visor técnico 2D en planta están 100 % operativos localmente.</p>
        </div>
      </div>`;
  }

  _initScene() {
    const THREE = window.THREE;
    const bgHex = this.theme === "light" ? 0xf1f5f9 : 0x0b1120;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(bgHex);
    this.scene.fog = new THREE.FogExp2(bgHex, 0.0018);

    const w = this.container.clientWidth || 800;
    const h = this.container.clientHeight || 600;

    this.camera = new THREE.PerspectiveCamera(45, w / h, 0.1, 1000);
    this.camera.position.set(14, 34, 32);

    this.renderer = new THREE.WebGLRenderer({ antialias: true, preserveDrawingBuffer: true });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.container.innerHTML = "";
    this.container.appendChild(this.renderer.domElement);

    this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
    this.controls.target.set(14, 0, -12);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.update();

    this.needsRender = true;
    this._dampingFrames = 10;
    this.controls.addEventListener("change", () => this.markDirty(20));
    this.renderer.domElement.addEventListener("pointerdown", () => this.markDirty(30), { passive: true });
    this.renderer.domElement.addEventListener("wheel", () => this.markDirty(30), { passive: true });

    // Iluminación
    const ambient = new THREE.AmbientLight(0xffffff, 0.55);
    this.scene.add(ambient);

    const hemi = new THREE.HemisphereLight(0xe0f2fe, 0x334155, 0.55);
    this.scene.add(hemi);

    const sun = new THREE.DirectionalLight(0xffffff, 0.9);
    sun.position.set(35, 60, 35);
    sun.castShadow = true;
    sun.shadow.mapSize.width = 2048;
    sun.shadow.mapSize.height = 2048;
    sun.shadow.camera.left = -70;
    sun.shadow.camera.right = 70;
    sun.shadow.camera.top = 70;
    sun.shadow.camera.bottom = -70;
    sun.shadow.camera.near = 1;
    sun.shadow.camera.far = 250;
    sun.shadow.bias = -0.0005;
    this.sunLight = sun;
    this.scene.add(sun);
    this.scene.add(sun.target);

    // Suelo receptor de sombras sobre ortofotos (transparente salvo en zonas en sombra)
    const shadowGroundGeom = new THREE.PlaneGeometry(400, 400);
    const shadowGroundMat = new THREE.ShadowMaterial({ opacity: 0.34 });
    this.shadowGroundMesh = new THREE.Mesh(shadowGroundGeom, shadowGroundMat);
    this.shadowGroundMesh.rotation.x = -Math.PI / 2;
    this.shadowGroundMesh.position.y = 0.002;
    this.shadowGroundMesh.receiveShadow = true;
    this.scene.add(this.shadowGroundMesh);

    // Rejilla de pavimento (120 x 120 m)
    this.gridHelper = new THREE.GridHelper(120, 120, 0x334155, 0x1e293b);
    this.gridHelper.position.y = 0.001;
    if (this.gridHelper.material) {
      this.gridHelper.material.transparent = true;
      this.gridHelper.material.opacity = 0.7;
    }
    this.scene.add(this.gridHelper);

    // Grupos dinámicos por capa
    this.pnoaGroup = new THREE.Group();
    this.xyzGroup = new THREE.Group();
    this.cadBackgroundGroup = new THREE.Group();
    this.referenceAxesGroup = new THREE.Group();
    this.envelopeGroup = new THREE.Group();
    this.marginGroup = new THREE.Group();
    this.refTracesGroup = new THREE.Group();
    this.wheelTracesGroup = new THREE.Group();
    this.obstaclesGroup = new THREE.Group();
    this.dimsGroup = new THREE.Group();
    this.vehicleGroup = new THREE.Group();

    this.scene.add(this.pnoaGroup);
    this.scene.add(this.xyzGroup);
    this.scene.add(this.cadBackgroundGroup);
    this.scene.add(this.referenceAxesGroup);
    this.scene.add(this.marginGroup);
    this.scene.add(this.envelopeGroup);
    this.scene.add(this.wheelTracesGroup);
    this.scene.add(this.refTracesGroup);
    this.scene.add(this.obstaclesGroup);
    this.scene.add(this.dimsGroup);
    this.scene.add(this.vehicleGroup);

    const animateLoop = () => {
      requestAnimationFrame(animateLoop);
      if (!this.container || this.container.classList.contains("hidden") || this.container.clientWidth === 0) {
        return;
      }
      if (this.needsRender || this._dampingFrames > 0) {
        if (this.controls) this.controls.update();
        if (this.renderer && this.scene && this.camera) {
          this.renderer.render(this.scene, this.camera);
        }
        this.needsRender = false;
        if (this._dampingFrames > 0) {
          this._dampingFrames--;
        }
      }
    };
    animateLoop();
  }

  setTheme(theme) {
    this.theme = theme === "light" ? "light" : "dark";
    if (!this.available || !this.scene || !window.THREE) return;
    const hex = this.theme === "light" ? 0xf1f5f9 : 0x0b1120;
    this.scene.background = new window.THREE.Color(hex);
    this.scene.fog = new window.THREE.FogExp2(hex, 0.0018);
    this.markDirty(2);
  }

  markDirty(dampingFrames = 2) {
    this.needsRender = true;
    if (dampingFrames > this._dampingFrames) {
      this._dampingFrames = dampingFrames;
    }
  }

  to3D(x2d, y2d, elevation = 0.02) {
    return new window.THREE.Vector3(x2d, elevation, -y2d);
  }

  resize() {
    if (!this.available || !this.renderer) return;
    const w = this.container.clientWidth || 800;
    const h = this.container.clientHeight || 600;
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
    this.markDirty(4);
  }

  fitToScene() {
    if (!this.available || !this.controls) return;
    let minX = +Infinity;
    let minY = +Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;

    const addPt = (x, y) => {
      if (!Number.isFinite(x) || !Number.isFinite(y)) return;
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
    };

    if (this.simResult && this.simResult.states && this.simResult.states.length) {
      for (const s of this.simResult.states) {
        addPt(s.x, s.y);
        if (s.tractorPolygon) {
          for (const p of s.tractorPolygon) addPt(p[0], p[1]);
        }
        if (Array.isArray(s.trailers) && s.trailers.length > 0) {
          for (const tr of s.trailers) {
            if (tr.polygon) {
              for (const p of tr.polygon) addPt(p[0], p[1]);
            }
          }
        } else if (s.trailerPolygon) {
          for (const p of s.trailerPolygon) addPt(p[0], p[1]);
        }
      }
    }
    if (this.simResult && Array.isArray(this.simResult.envelope)) {
      for (const p of this.simResult.envelope) {
        if (Array.isArray(p)) addPt(p[0], p[1]);
      }
    }
    for (const obs of this.obstacles || []) {
      if (obs.enabled === false) continue;
      for (const [x, y] of getObstacleVertices(obs)) {
        addPt(x, y);
      }
    }
    for (const ent of this.cadBackgroundEntities || []) {
      for (const [x, y] of ent.vertices || []) {
        addPt(x, y);
      }
    }
    for (const wp of this.waypoints || []) {
      const px = Array.isArray(wp) ? wp[0] : (wp?.x ?? NaN);
      const py = Array.isArray(wp) ? wp[1] : (wp?.y ?? NaN);
      addPt(px, py);
    }

    if (!Number.isFinite(minX)) {
      this.controls.target.set(0, 0, 0);
      this.camera.position.set(15, 30, 30);
      this.controls.update();
      this.markDirty(5);
      return;
    }

    const cx = 0.5 * (minX + maxX);
    const cy = 0.5 * (minY + maxY);
    const spanX = Math.max(12, maxX - minX + 6);
    const spanY = Math.max(12, maxY - minY + 6);
    const span = Math.max(18, Math.max(spanX, spanY));
    this.controls.target.set(cx, 0, -cy);
    this.camera.position.set(cx + span * 0.45, span * 0.75, -cy + span * 0.75);
    this.controls.update();
    this.markDirty(15);
  }

  fitToTrajectory() {
    if (!this.available) return false;
    let minX = +Infinity;
    let minY = +Infinity;
    let maxX = -Infinity;
    let maxY = -Infinity;

    const addPt = (x, y) => {
      if (!Number.isFinite(x) || !Number.isFinite(y)) return;
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
    };

    if (this.simResult) {
      if (Array.isArray(this.simResult.states) && this.simResult.states.length > 0) {
        for (const s of this.simResult.states) {
          if (s.tractorPolygon) {
            for (const p of s.tractorPolygon) addPt(p[0], p[1]);
          }
          if (Array.isArray(s.trailers) && s.trailers.length > 0) {
            for (const tr of s.trailers) {
              if (tr.polygon) {
                for (const p of tr.polygon) addPt(p[0], p[1]);
              }
            }
          } else if (s.trailerPolygon) {
            for (const p of s.trailerPolygon) addPt(p[0], p[1]);
          }
        }
      }
      const envIslands = Array.isArray(this.simResult.envelopePolygons) && this.simResult.envelopePolygons.length > 0
        ? this.simResult.envelopePolygons
        : (Array.isArray(this.simResult.envelope) && this.simResult.envelope.length >= 3 ? [this.simResult.envelope] : []);
      for (const isl of envIslands) {
        for (const p of isl || []) addPt(p[0], p[1]);
      }
      if (this.layers?.margin !== false) {
        const marginIslands = Array.isArray(this.simResult.marginEnvelopePolygons) && this.simResult.marginEnvelopePolygons.length > 0
          ? this.simResult.marginEnvelopePolygons
          : (Array.isArray(this.simResult.marginEnvelope) && this.simResult.marginEnvelope.length >= 3 ? [this.simResult.marginEnvelope] : []);
        for (const isl of marginIslands) {
          for (const p of isl || []) addPt(p[0], p[1]);
        }
      }
    }

    for (const wp of this.waypoints || []) {
      const px = Array.isArray(wp) ? wp[0] : (wp?.x ?? NaN);
      const py = Array.isArray(wp) ? wp[1] : (wp?.y ?? NaN);
      addPt(px, py);
    }

    if (!Number.isFinite(minX)) {
      return false;
    }

    const cx = 0.5 * (minX + maxX);
    const cy = 0.5 * (minY + maxY);
    const rawW = maxX - minX;
    const rawH = maxY - minY;
    const pad = Math.max(4, Math.max(rawW, rawH) * 0.14);
    const spanX = Math.max(12, rawW + pad * 2);
    const spanY = Math.max(12, rawH + pad * 2);
    const span = Math.max(16, Math.max(spanX, spanY));
    this.controls.target.set(cx, 0, -cy);
    this.camera.position.set(cx + span * 0.45, span * 0.75, -cy + span * 0.75);
    this.controls.update();
    this.markDirty(15);
    return true;
  }

  _clearGroup(group) {
    if (!group) return;
    group.traverse((obj) => {
      if (obj === group) return;
      if (obj.geometry) {
        obj.geometry.dispose();
      }
      if (obj.material) {
        const materials = Array.isArray(obj.material) ? obj.material : [obj.material];
        for (const mat of materials) {
          if (!mat) continue;
          if (mat.map) mat.map.dispose();
          if (mat.alphaMap) mat.alphaMap.dispose();
          mat.dispose();
        }
      }
    });
    while (group.children.length > 0) {
      group.remove(group.children[group.children.length - 1]);
    }
  }

  setData({ vehicle, simResult, obstacles, interferenceReport, cadBackgroundEntities, referenceAxes, waypoints }) {
    this.vehicle = vehicle;
    this.simResult = simResult;
    this.obstacles = obstacles || [];
    this.cadBackgroundEntities = cadBackgroundEntities || this.cadBackgroundEntities || [];
    if (Array.isArray(referenceAxes)) {
      this.referenceAxes = referenceAxes;
    }
    this.interferenceReport = interferenceReport || null;
    if (Array.isArray(waypoints)) {
      this.waypoints = waypoints;
    }

    if (!this.available) return;

    this._rebuildCadBackground();
    this._rebuildReferenceAxes();
    this._rebuildObstacles();

    if (!this.simResult || !this.simResult.states || !this.simResult.states.length) {
      this._clearGroup(this.envelopeGroup);
      this._clearGroup(this.marginGroup);
      this._clearGroup(this.refTracesGroup);
      this._clearGroup(this.wheelTracesGroup);
      this._clearGroup(this.dimsGroup);
      this._clearGroup(this.vehicleGroup);
      this._rebuildBasemaps3D();
      this.updateLayerVisibility();
      this.markDirty(4);
      return;
    }

    this._rebuildEnvelopeAndTraces();
    this._rebuildDimensions();
    this._rebuildVehicleMeshes();
    this._rebuildBasemaps3D();
    this.updateLayerVisibility();
    this.setFrameIndex(this.currentStateIndex);
    this.markDirty(6);
  }

  setBasemapConfig({ pnoaConfig, xyzConfig } = {}) {
    if (pnoaConfig && typeof pnoaConfig === "object") {
      this.pnoaConfig = { ...this.pnoaConfig, ...pnoaConfig };
      this.layers.pnoa = Boolean(this.pnoaConfig.enabled);
    }
    if (xyzConfig && typeof xyzConfig === "object") {
      this.xyzConfig = { ...this.xyzConfig, ...xyzConfig };
      this.layers.xyz = Boolean(this.xyzConfig.enabled && this.xyzConfig.urlTemplate);
    }
    if (!this.available) return;
    this._rebuildBasemaps3D();
    this.updateLayerVisibility();
    this.markDirty(4);
  }

  setFollowVehicle(enabled) {
    this.followVehicle = Boolean(enabled);
    this._lastFollowPos = null;
    if (this.followVehicle) {
      this.setFrameIndex(this.currentStateIndex);
    }
  }

  setCameraPreset(preset = "iso") {
    if (!this.available || !this.controls || !this.camera) return;
    const t = this.controls.target.clone();
    const dist = Math.max(18, Math.min(120, this.camera.position.distanceTo(t)));
    if (preset === "top") {
      this.camera.position.set(t.x, dist * 1.15, t.z + 0.01);
    } else {
      const d = dist * 0.65;
      this.camera.position.set(t.x + d, d * 0.85, t.z + d);
    }
    this.controls.update();
    this.markDirty(12);
  }

  _getBasemapWorldBounds2D() {
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    const expand = (x, y) => {
      if (!Number.isFinite(x) || !Number.isFinite(y)) return;
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    };

    if (this.simResult?.states?.length) {
      for (const s of this.simResult.states) expand(s.x, s.y);
    }
    for (const wp of this.waypoints || []) {
      const wx = Array.isArray(wp) ? wp[0] : wp.x;
      const wy = Array.isArray(wp) ? wp[1] : wp.y;
      expand(wx, wy);
    }
    for (const obs of this.obstacles || []) {
      const verts = getObstacleVertices(obs);
      if (verts) for (const [vx, vy] of verts) expand(vx, vy);
    }

    if (!Number.isFinite(minX)) {
      const cx = this.controls ? this.controls.target.x : 0;
      const cy = this.controls ? -this.controls.target.z : 0;
      return { minWx: cx - 75, maxWx: cx + 75, minWy: cy - 75, maxWy: cy + 75 };
    }
    const pad = 55;
    return { minWx: minX - pad, maxWx: maxX + pad, minWy: minY - pad, maxWy: maxY + pad };
  }

  _loadBasemapTexture(cacheKey, url, token = "") {
    if (this.basemapTextureCache.has(cacheKey)) {
      return this.basemapTextureCache.get(cacheKey);
    }
    if (this.basemapTextureCache.size > 256) {
      const firstKey = this.basemapTextureCache.keys().next().value;
      const oldTex = this.basemapTextureCache.get(firstKey);
      if (oldTex && typeof oldTex.dispose === "function") oldTex.dispose();
      this.basemapTextureCache.delete(firstKey);
    }

    const THREE = window.THREE;
    const tex = new THREE.Texture();
    tex.minFilter = THREE.LinearFilter;
    tex.magFilter = THREE.LinearFilter;
    if (this.renderer?.capabilities?.getMaxAnisotropy) {
      tex.anisotropy = Math.min(8, this.renderer.capabilities.getMaxAnisotropy());
    }
    if ("SRGBColorSpace" in THREE) {
      tex.colorSpace = THREE.SRGBColorSpace;
    }

    const assignImage = (img) => {
      tex.image = img;
      tex.needsUpdate = true;
      this.markDirty(4);
    };

    if (token) {
      fetch(url, { headers: { Authorization: `JWT ${token}` } })
        .then((r) => (r.ok ? r.blob() : Promise.reject(new Error(`HTTP ${r.status}`))))
        .then((blob) => {
          const objUrl = URL.createObjectURL(blob);
          const img = new Image();
          img.onload = () => {
            assignImage(img);
            try { URL.revokeObjectURL(objUrl); } catch (_) {}
          };
          img.src = objUrl;
        })
        .catch(() => {});
    } else {
      const img = new Image();
      img.crossOrigin = "anonymous";
      img.onload = () => assignImage(img);
      img.onerror = () => {
        if (!img._retriedNoCors) {
          const fb = new Image();
          fb._retriedNoCors = true;
          fb.onload = () => assignImage(fb);
          fb.src = url;
        }
      };
      img.src = url;
    }

    this.basemapTextureCache.set(cacheKey, tex);
    return tex;
  }

  _rebuildBasemaps3D() {
    if (!this.available) return;
    const bbox = this._getBasemapWorldBounds2D();
    const span = Math.max(40, bbox.maxWx - bbox.minWx, bbox.maxWy - bbox.minWy);
    // Escala equivalente (px/m) para elegir nivel de zoom óptimo en 3D
    const eqScale = Math.max(2, Math.min(28, 1200 / span));

    this._clearGroup(this.pnoaGroup);
    if (this.layers.pnoa && this.pnoaConfig?.enabled) {
      this._populateBasemapGroup3D(
        this.pnoaGroup,
        bbox,
        eqScale,
        {
          opacity: this.pnoaConfig.opacity ?? 0.85,
          minZoom: 4,
          maxZoom: 20,
          bounds: null,
          yElev: -0.02,
          prefix: "pnoa"
        },
        (z, col, row) =>
          `https://www.ign.es/wmts/pnoa-ma?request=GetTile&service=WMTS&version=1.0.0&layer=OI.OrthoimageCoverage&style=default&format=image/jpeg&TileMatrixSet=GoogleMapsCompatible&TileMatrix=${z}&TileRow=${row}&TileCol=${col}`
      );
    }

    this._clearGroup(this.xyzGroup);
    if (this.layers.xyz && this.xyzConfig?.enabled && this.xyzConfig.urlTemplate) {
      this._populateBasemapGroup3D(
        this.xyzGroup,
        bbox,
        eqScale,
        {
          opacity: this.xyzConfig.opacity ?? 0.92,
          minZoom: this.xyzConfig.minZoom ?? 12,
          maxZoom: this.xyzConfig.maxZoom ?? 22,
          bounds: this.xyzConfig.bounds || null,
          yElev: -0.01,
          prefix: `xyz_${this.xyzConfig.urlTemplate}`,
          token: this.xyzConfig.token || ""
        },
        (z, col, row) => buildXyzTileUrl(this.xyzConfig.urlTemplate, z, col, row, this.xyzConfig.scheme || "xyz")
      );
    }

    if (this.gridHelper && this.gridHelper.material) {
      const hasBasemap = (this.layers.pnoa && this.pnoaConfig?.enabled) || (this.layers.xyz && this.xyzConfig?.enabled);
      this.gridHelper.material.opacity = hasBasemap ? 0.18 : 0.7;
      this.gridHelper.material.needsUpdate = true;
    }
  }

  _populateBasemapGroup3D(group, bbox, eqScale, cfg, buildUrlFn) {
    const THREE = window.THREE;
    const lat0 = cfg?.centerLat ?? this.pnoaConfig?.centerLat ?? this.xyzConfig?.centerLat ?? 40.3872;
    const lon0 = cfg?.centerLon ?? this.pnoaConfig?.centerLon ?? this.xyzConfig?.centerLon ?? -3.8785;
    const anchorWx = cfg?.anchorWorldX ?? this.pnoaConfig?.anchorWorldX ?? 0.0;
    const anchorWy = cfg?.anchorWorldY ?? this.pnoaConfig?.anchorWorldY ?? 0.0;

    const grid = computeWebMercatorTileGrid({
      lat0,
      lon0,
      anchorWx,
      anchorWy,
      minWx: bbox.minWx,
      maxWx: bbox.maxWx,
      minWy: bbox.minWy,
      maxWy: bbox.maxWy,
      scale: eqScale,
      minZoom: cfg.minZoom,
      maxZoom: cfg.maxZoom,
      bounds: cfg.bounds
    });

    if (grid.empty) return;
    const opacity = Math.max(0.1, Math.min(1.0, cfg.opacity ?? 0.9));

    for (let col = grid.colMin; col <= grid.colMax; col++) {
      for (let row = grid.rowMin; row <= grid.rowMax; row++) {
        const tileMinX3857 = col * grid.tileRes3857 - grid.halfC;
        const tileMaxX3857 = (col + 1) * grid.tileRes3857 - grid.halfC;
        const tileMaxY3857 = grid.halfC - row * grid.tileRes3857;
        const tileMinY3857 = grid.halfC - (row + 1) * grid.tileRes3857;

        const tileMinWx = anchorWx + (tileMinX3857 - grid.anchorX3857) * grid.cosLat0;
        const tileMaxWx = anchorWx + (tileMaxX3857 - grid.anchorX3857) * grid.cosLat0;
        const tileMinWy = anchorWy + (tileMinY3857 - grid.anchorY3857) * grid.cosLat0;
        const tileMaxWy = anchorWy + (tileMaxY3857 - grid.anchorY3857) * grid.cosLat0;

        const tileW = Math.abs(tileMaxWx - tileMinWx);
        const tileH = Math.abs(tileMaxWy - tileMinWy);
        const cx = (tileMinWx + tileMaxWx) / 2;
        const cy = (tileMinWy + tileMaxWy) / 2;

        const url = buildUrlFn(grid.z, col, row);
        const tex = this._loadBasemapTexture(`${cfg.prefix}_${grid.z}/${col}/${row}`, url, cfg.token || "");
        const geom = new THREE.PlaneGeometry(tileW, tileH);
        const mat = new THREE.MeshBasicMaterial({
          map: tex,
          transparent: true,
          opacity,
          depthWrite: false
        });
        const mesh = new THREE.Mesh(geom, mat);
        mesh.rotation.x = -Math.PI / 2;
        mesh.position.set(cx, cfg.yElev, -cy);
        group.add(mesh);
      }
    }
  }

  _rebuildCadBackground() {
    this._clearGroup(this.cadBackgroundGroup);
    if (!this.cadBackgroundEntities || this.cadBackgroundEntities.length === 0) return;
    const THREE = window.THREE;
    for (const ent of this.cadBackgroundEntities) {
      if (!ent.vertices || ent.vertices.length < 2) continue;
      const layerName = String(ent.layer || "").toUpperCase();
      const isBuilding =
        layerName.includes("EDIFIC") ||
        layerName.includes("MURO") ||
        layerName.includes("NAVE") ||
        layerName.includes("OBSTAC") ||
        layerName.includes("BUILDING") ||
        layerName.includes("COLUM");
      if (ent.closed && isBuilding && ent.vertices.length >= 3) {
        // Extrusión volumétrica estándar de construcciones del plano CAD
        this._addExtrudedPolygon3D(this.cadBackgroundGroup, ent.vertices, 4.5, new THREE.Color(0x64748b), 0.75);
      } else if (ent.closed) {
        this._addPolyline3D(this.cadBackgroundGroup, [...ent.vertices, ent.vertices[0]], 0x64748b, 0.015, false);
      } else {
        this._addPolyline3D(this.cadBackgroundGroup, ent.vertices, 0x475569, 0.015, false);
      }
    }
  }

  _rebuildReferenceAxes() {
    if (!this.referenceAxesGroup) return;
    this._clearGroup(this.referenceAxesGroup);
    if (!this.referenceAxes || this.referenceAxes.length === 0) return;
    for (const ax of this.referenceAxes) {
      if (!ax.vertices || ax.vertices.length < 2) continue;
      this._addPolyline3D(this.referenceAxesGroup, ax.vertices, 0x06b6d4, 0.025, true);
    }
  }

  updateObstaclesAndInterferences(obstacles, interferenceReport) {
    this.obstacles = obstacles || [];
    this.interferenceReport = interferenceReport || null;
    if (!this.available || !this.simResult) return;
    this._rebuildObstacles();
    this._rebuildDimensions();
    this.markDirty(2);
  }

  updateLayerVisibility() {
    if (!this.available || !this.scene) return;
    if (this.gridHelper) {
      this.gridHelper.visible = Boolean(this.layers.grid);
    }
    if (this.pnoaGroup) {
      this.pnoaGroup.visible = Boolean(this.layers.pnoa);
    }
    if (this.xyzGroup) {
      this.xyzGroup.visible = Boolean(this.layers.xyz);
    }
    if (this.cadBackgroundGroup) {
      this.cadBackgroundGroup.visible = Boolean(this.layers.cadBackground);
    }
    if (this.referenceAxesGroup) {
      this.referenceAxesGroup.visible = Boolean(this.layers.referenceAxes);
    }
    if (this.envelopeGroup) this.envelopeGroup.visible = Boolean(this.layers.envelope);
    if (this.marginGroup) this.marginGroup.visible = Boolean(this.layers.margin);
    if (this.refTracesGroup) this.refTracesGroup.visible = Boolean(this.layers.refTraces);
    if (this.wheelTracesGroup) this.wheelTracesGroup.visible = Boolean(this.layers.wheelTraces);
    if (this.obstaclesGroup) this.obstaclesGroup.visible = Boolean(this.layers.obstacles);
    if (this.dimsGroup) this.dimsGroup.visible = Boolean(this.layers.dimensions);
    this.markDirty(2);
  }

  setFrameIndex(stateIdx) {
    if (!this.available || !this.simResult || !this.simResult.states.length) return;
    this.currentStateIndex = Math.max(0, Math.min(this.simResult.states.length - 1, Math.floor(stateIdx)));
    const s = this.simResult.states[this.currentStateIndex];
    if (!s || !this.tractorMeshGroup) return;

    this.tractorMeshGroup.position.set(s.x, 0, -s.y);
    this.tractorMeshGroup.rotation.y = s.heading;

    if (this.frontWheelLeft && this.frontWheelRight) {
      this.frontWheelLeft.rotation.y = s.steerAngleRad || 0;
      this.frontWheelRight.rotation.y = s.steerAngleRad || 0;
    }

    if (Array.isArray(this.trailerMeshGroups) && this.trailerMeshGroups.length > 0 && Array.isArray(s.trailers)) {
      for (let j = 0; j < this.trailerMeshGroups.length; j++) {
        const grp = this.trailerMeshGroups[j];
        const trState = s.trailers[j];
        if (grp && trState && trState.tx !== null) {
          grp.position.set(trState.tx, 0, -trState.ty);
          grp.rotation.y = trState.theading;
        }
      }
    } else if (this.trailerMeshGroup && s.tx !== null) {
      this.trailerMeshGroup.position.set(s.tx, 0, -s.ty);
      this.trailerMeshGroup.rotation.y = s.theading;
    }

    if (this.shadowGroundMesh) {
      this.shadowGroundMesh.position.set(s.x, 0.002, -s.y);
    }
    if (this.sunLight && this.sunLight.target) {
      this.sunLight.position.set(s.x + 35, 60, -s.y + 35);
      this.sunLight.target.position.set(s.x, 0, -s.y);
      this.sunLight.target.updateMatrixWorld();
    }

    if (this.followVehicle && this.controls && this.camera) {
      if (this._lastFollowPos) {
        const dx = s.x - this._lastFollowPos.x;
        const dz = -s.y - this._lastFollowPos.z;
        this.controls.target.x += dx;
        this.controls.target.z += dz;
        this.camera.position.x += dx;
        this.camera.position.z += dz;
      } else {
        this.controls.target.set(s.x, 0.8, -s.y);
      }
      this._lastFollowPos = { x: s.x, z: -s.y };
      this.controls.update();
    }
    this.markDirty(2);
  }

  _addPolyline3D(group, pts2D, colorHex, elevation = 0.03, dashed = false) {
    if (!pts2D || pts2D.length < 2) return;
    const THREE = window.THREE;
    const pts = pts2D.map(([x, y]) => this.to3D(x, y, elevation));
    const geom = new THREE.BufferGeometry().setFromPoints(pts);
    const mat = dashed
      ? new THREE.LineDashedMaterial({ color: colorHex, dashSize: 0.7, gapSize: 0.35 })
      : new THREE.LineBasicMaterial({ color: colorHex });
    const line = new THREE.Line(geom, mat);
    if (dashed) line.computeLineDistances();
    group.add(line);
  }

  _buildPolygonMesh3D(group, outerPts, holes, colorHex, opacity, elevation) {
    const THREE = window.THREE;
    const earcutFn = typeof earcut !== "undefined" ? earcut : (window.earcut || (typeof globalThis !== "undefined" ? globalThis.earcut : null));
    if (!THREE || !earcutFn || !outerPts || outerPts.length < 3) return;

    const cleanOuter = (outerPts.length > 1 &&
      Math.hypot(outerPts[0][0] - outerPts[outerPts.length - 1][0], outerPts[0][1] - outerPts[outerPts.length - 1][1]) < 1e-4)
      ? outerPts.slice(0, -1)
      : outerPts;

    const flatCoords = [];
    for (let i = 0; i < cleanOuter.length; i++) {
      flatCoords.push(cleanOuter[i][0], cleanOuter[i][1]);
    }

    const holeIndices = [];
    if (holes && holes.length > 0) {
      for (const hole of holes) {
        if (!hole || hole.length < 3) continue;
        const cleanHole = (hole.length > 1 &&
          Math.hypot(hole[0][0] - hole[hole.length - 1][0], hole[0][1] - hole[hole.length - 1][1]) < 1e-4)
          ? hole.slice(0, -1)
          : hole;
        holeIndices.push(flatCoords.length / 2);
        for (let j = 0; j < cleanHole.length; j++) {
          flatCoords.push(cleanHole[j][0], cleanHole[j][1]);
        }
      }
    }

    const indices = earcutFn(flatCoords, holeIndices.length > 0 ? holeIndices : null, 2);
    if (!indices || indices.length === 0) return;

    const positions = [];
    for (let i = 0; i < indices.length; i++) {
      const idx = indices[i];
      const wx = flatCoords[idx * 2];
      const wy = flatCoords[idx * 2 + 1];
      positions.push(wx, elevation, -wy);
    }

    const geom = new THREE.BufferGeometry();
    geom.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geom.computeVertexNormals();

    const mat = new THREE.MeshBasicMaterial({
      color: colorHex,
      transparent: true,
      opacity,
      side: THREE.DoubleSide,
      depthWrite: false
    });
    group.add(new THREE.Mesh(geom, mat));
  }

  _addExtrudedPolygon3D(group, verts, height = 3.5, color = 0x64748b, opacity = 0.82) {
    const THREE = window.THREE;
    const earcutFn = typeof earcut !== "undefined" ? earcut : (window.earcut || (typeof globalThis !== "undefined" ? globalThis.earcut : null));
    if (!THREE || !verts || verts.length < 3) return;

    const clean = (verts.length > 1 && Math.hypot(verts[0][0] - verts[verts.length - 1][0], verts[0][1] - verts[verts.length - 1][1]) < 1e-4)
      ? verts.slice(0, -1)
      : verts;
    const n = clean.length;
    if (n < 3) return;

    const positions = [];
    const H = Math.max(0.1, Number(height || 3.5));

    // 1. Paredes verticales laterales (quads con dos triángulos cada uno)
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      const x1 = clean[i][0];
      const z1 = -clean[i][1];
      const x2 = clean[j][0];
      const z2 = -clean[j][1];

      // Triángulo 1
      positions.push(x1, 0, z1);
      positions.push(x2, 0, z2);
      positions.push(x2, H, z2);

      // Triángulo 2
      positions.push(x1, 0, z1);
      positions.push(x2, H, z2);
      positions.push(x1, H, z1);
    }

    // 2. Cubierta / Techo superior triangulado con earcut
    if (earcutFn) {
      const flatCoords = [];
      for (let i = 0; i < n; i++) {
        flatCoords.push(clean[i][0], clean[i][1]);
      }
      const indices = earcutFn(flatCoords, null, 2);
      if (indices && indices.length > 0) {
        for (let i = 0; i < indices.length; i += 3) {
          const i1 = indices[i];
          const i2 = indices[i + 1];
          const i3 = indices[i + 2];
          // Normal orientada hacia +Y
          positions.push(clean[i1][0], H, -clean[i1][1]);
          positions.push(clean[i3][0], H, -clean[i3][1]);
          positions.push(clean[i2][0], H, -clean[i2][1]);
        }
      }
    }

    const geom = new THREE.BufferGeometry();
    geom.setAttribute("position", new THREE.Float32BufferAttribute(positions, 3));
    geom.computeVertexNormals();

    const threeColor = color instanceof THREE.Color ? color : new THREE.Color(color);
    const mat = new THREE.MeshStandardMaterial({
      color: threeColor,
      roughness: 0.65,
      metalness: 0.1,
      transparent: opacity < 1.0,
      opacity: opacity,
      side: THREE.DoubleSide
    });

    const mesh = new THREE.Mesh(geom, mat);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    group.add(mesh);

    // Delineación superior para acabado arquitectónico CAD limpio
    this._addPolyline3D(group, [...clean, clean[0]], threeColor.clone().offsetHSL(0, 0, -0.2).getHex(), H, false);
  }

  _buildCorridorMesh(group, leftPts, rightPts, colorHex, opacity, elevation) {
    const THREE = window.THREE;
    const n = Math.min(leftPts.length, rightPts.length);
    if (n < 2) return;

    const vertices = [];
    for (let i = 0; i < n - 1; i++) {
      const l0 = leftPts[i];
      const r0 = rightPts[i];
      const l1 = leftPts[i + 1];
      const r1 = rightPts[i + 1];

      // Dos triángulos entre [l0, r0] y [l1, r1]
      vertices.push(
        l0[0], elevation, -l0[1],
        r0[0], elevation, -r0[1],
        l1[0], elevation, -l1[1],
        r0[0], elevation, -r0[1],
        r1[0], elevation, -r1[1],
        l1[0], elevation, -l1[1]
      );
    }

    const geom = new THREE.BufferGeometry();
    geom.setAttribute("position", new THREE.Float32BufferAttribute(vertices, 3));
    const mat = new THREE.MeshBasicMaterial({
      color: colorHex,
      transparent: true,
      opacity,
      side: THREE.DoubleSide,
      depthWrite: false
    });
    group.add(new THREE.Mesh(geom, mat));
  }

  _rebuildEnvelopeAndTraces() {
    this._clearGroup(this.envelopeGroup);
    this._clearGroup(this.marginGroup);
    this._clearGroup(this.refTracesGroup);
    this._clearGroup(this.wheelTracesGroup);

    // Envolvente principal completa 3D (GEOM-02, soporte multi-isla C-10)
    const envIslands3D = Array.isArray(this.simResult.envelopePolygons) && this.simResult.envelopePolygons.length > 0
      ? this.simResult.envelopePolygons
      : (this.simResult.envelope && this.simResult.envelope.length >= 3 ? [this.simResult.envelope] : []);
    if (envIslands3D.length > 0) {
      for (let k = 0; k < envIslands3D.length; k++) {
        const isl = envIslands3D[k];
        if (!isl || isl.length < 3) continue;
        this._buildPolygonMesh3D(
          this.envelopeGroup,
          isl,
          k === 0 ? this.simResult.envelopeHoles : [],
          0xef4444,
          0.26,
          0.015
        );
        this._addPolyline3D(this.envelopeGroup, isl, 0xdc2626, 0.025, false);
      }
      if (this.simResult.envelopeHoles && this.simResult.envelopeHoles.length > 0) {
        for (const hole of this.simResult.envelopeHoles) {
          this._addPolyline3D(this.envelopeGroup, hole, 0xdc2626, 0.02, false);
        }
      }
    } else if (this.simResult.leftBoundary && this.simResult.rightBoundary) {
      this._buildCorridorMesh(
        this.envelopeGroup,
        this.simResult.leftBoundary,
        this.simResult.rightBoundary,
        0xef4444,
        0.26,
        0.015
      );
      this._addPolyline3D(this.envelopeGroup, this.simResult.leftBoundary, 0xdc2626, 0.025, false);
      this._addPolyline3D(this.envelopeGroup, this.simResult.rightBoundary, 0xdc2626, 0.025, false);
    }

    // Envolvente de margen de seguridad 3D (GEOM-02, soporte multi-isla C-10)
    const marginIslands3D = Array.isArray(this.simResult.marginEnvelopePolygons) && this.simResult.marginEnvelopePolygons.length > 0
      ? this.simResult.marginEnvelopePolygons
      : (this.simResult.marginEnvelope && this.simResult.marginEnvelope.length >= 3 ? [this.simResult.marginEnvelope] : []);
    if (marginIslands3D.length > 0) {
      for (let k = 0; k < marginIslands3D.length; k++) {
        const isl = marginIslands3D[k];
        if (!isl || isl.length < 3) continue;
        this._buildPolygonMesh3D(
          this.marginGroup,
          isl,
          k === 0 ? this.simResult.marginEnvelopeHoles : [],
          0xeab308,
          0.12,
          0.01
        );
        this._addPolyline3D(this.marginGroup, isl, 0xeab308, 0.02, true);
      }
      if (this.simResult.marginEnvelopeHoles && this.simResult.marginEnvelopeHoles.length > 0) {
        for (const hole of this.simResult.marginEnvelopeHoles) {
          this._addPolyline3D(this.marginGroup, hole, 0xeab308, 0.018, true);
        }
      }
    } else if (this.simResult.marginLeftBoundary && this.simResult.marginRightBoundary) {
      this._buildCorridorMesh(
        this.marginGroup,
        this.simResult.marginLeftBoundary,
        this.simResult.marginRightBoundary,
        0xeab308,
        0.12,
        0.01
      );
      this._addPolyline3D(this.marginGroup, this.simResult.marginLeftBoundary, 0xeab308, 0.02, true);
      this._addPolyline3D(this.marginGroup, this.simResult.marginRightBoundary, 0xeab308, 0.02, true);
    }

    // Trazas de referencia
    const t = this.simResult.traces;
    if (t) {
      this._addPolyline3D(this.refTracesGroup, t.tractor_front, 0x38bdf8, 0.03, false);
      this._addPolyline3D(this.refTracesGroup, t.tractor_rear, 0x22c55e, 0.035, true);
      this._addPolyline3D(this.refTracesGroup, t.hitch, 0xeab308, 0.04, false);
      this._addPolyline3D(this.refTracesGroup, t.trailer_rear, 0xa855f7, 0.045, false);

      if (t.wheels) {
        this._addPolyline3D(this.wheelTracesGroup, t.wheels.tractor_front_left, 0x94a3b8, 0.022, true);
        this._addPolyline3D(this.wheelTracesGroup, t.wheels.tractor_front_right, 0x94a3b8, 0.022, true);
        this._addPolyline3D(this.wheelTracesGroup, t.wheels.tractor_rear_left, 0x94a3b8, 0.020, true);
        this._addPolyline3D(this.wheelTracesGroup, t.wheels.tractor_rear_right, 0x94a3b8, 0.020, true);
        this._addPolyline3D(this.wheelTracesGroup, t.wheels.trailer_tridem_left, 0xc084fc, 0.024, true);
        this._addPolyline3D(this.wheelTracesGroup, t.wheels.trailer_tridem_right, 0xc084fc, 0.024, true);
        if (t.wheels.secondary_left && t.wheels.secondary_left.length > 1) {
          this._addPolyline3D(this.wheelTracesGroup, t.wheels.secondary_left, 0xc084fc, 0.024, true);
        }
        if (t.wheels.secondary_right && t.wheels.secondary_right.length > 1) {
          this._addPolyline3D(this.wheelTracesGroup, t.wheels.secondary_right, 0xc084fc, 0.024, true);
        }
      }
    }
  }

  _rebuildObstacles() {
    this._clearGroup(this.obstaclesGroup);
    const THREE = window.THREE;

    for (const obs of this.obstacles || []) {
      if (obs.enabled === false) continue;
      const verts = getObstacleVertices(obs);
      const isOpen = isObstacleOpenGeometry(obs);
      const height = Number(obs.heightM || (obs.type === "building" ? 6.0 : 0.25));
      const color = new THREE.Color(obs.color || "#ef4444");

      if (isOpen) {
        this._addPolyline3D(this.obstaclesGroup, verts, color.getHex(), 0.12, false);
      } else if (obs.shape === "circle") {
        const geom = new THREE.CylinderGeometry(obs.radius, obs.radius, height, 32);
        const mat = new THREE.MeshStandardMaterial({
          color,
          roughness: 0.7,
          transparent: true,
          opacity: 0.75
        });
        const mesh = new THREE.Mesh(geom, mat);
        mesh.position.set(obs.x, height / 2, -obs.y);
        this.obstaclesGroup.add(mesh);
      } else if (obs.shape === "rect" || !obs.vertices) {
        const geom = new THREE.BoxGeometry(obs.length || 4, height, obs.width || 2);
        const mat = new THREE.MeshStandardMaterial({
          color,
          roughness: 0.65,
          transparent: true,
          opacity: obs.type === "restricted_zone" ? 0.38 : 0.78
        });
        const mesh = new THREE.Mesh(geom, mat);
        mesh.position.set(obs.x || 0, height / 2, -(obs.y || 0));
        mesh.rotation.y = ((obs.headingDeg || 0) * Math.PI) / 180;
        this.obstaclesGroup.add(mesh);
      } else {
        // Polígono cerrado (construcción / edificio / nave / obstáculo): extrusión volumétrica estándar
        const polyHeight = Number(
          obs.heightM ||
          (obs.type === "building" ||
           String(obs.name || "").toLowerCase().includes("edific") ||
           String(obs.name || "").toLowerCase().includes("nave") ||
           String(obs.name || "").toLowerCase().includes("muro") ||
           String(obs.name || "").toLowerCase().includes("almacen")
            ? 4.5
            : (obs.type === "restricted_zone" ? 0.15 : 3.5))
        );
        const opacity = obs.type === "restricted_zone" ? 0.38 : 0.82;
        this._addExtrudedPolygon3D(this.obstaclesGroup, verts, polyHeight, color, opacity);
      }
    }
  }

  _makeTextSprite(message, color = "#fbbf24", bgColor = "rgba(15, 23, 42, 0.88)") {
    const THREE = window.THREE;
    const canvas = document.createElement("canvas");
    canvas.width = 512;
    canvas.height = 128;
    const ctx = canvas.getContext("2d");

    ctx.fillStyle = bgColor;
    ctx.beginPath();
    ctx.roundRect(10, 15, 492, 98, 20);
    ctx.fill();
    ctx.lineWidth = 4;
    ctx.strokeStyle = color;
    ctx.stroke();

    ctx.font = "bold 40px sans-serif";
    ctx.fillStyle = color;
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText(message, 256, 64);

    const texture = new THREE.CanvasTexture(canvas);
    texture.minFilter = THREE.LinearFilter;
    const spriteMat = new THREE.SpriteMaterial({ map: texture, depthTest: false });
    const sprite = new THREE.Sprite(spriteMat);
    sprite.scale.set(4.6, 1.15, 1);
    return sprite;
  }

  _rebuildDimensions() {
    this._clearGroup(this.dimsGroup);
    const THREE = window.THREE;

    for (const dim of this.simResult.dimensions || []) {
      const p1 = this.to3D(dim.p1[0], dim.p1[1], 0.07);
      const p2 = this.to3D(dim.p2[0], dim.p2[1], 0.07);

      const lineGeom = new THREE.BufferGeometry().setFromPoints([p1, p2]);
      const lineMat = new THREE.LineBasicMaterial({ color: 0xfbbf24 });
      this.dimsGroup.add(new THREE.Line(lineGeom, lineMat));

      const midPoint = new THREE.Vector3().addVectors(p1, p2).multiplyScalar(0.5);
      midPoint.y = 1.65;
      const sprite = this._makeTextSprite(`${dim.title}: ${dim.val}`);
      sprite.position.copy(midPoint);
      this.dimsGroup.add(sprite);
    }
  }

  _rebuildVehicleMeshes() {
    this._clearGroup(this.vehicleGroup);
    const THREE = window.THREE;
    const tv = this.vehicle.tractor;
    const tr = this.vehicle.trailer;

    const cabColor = this.vehicle.colorCab || 0x0284c7;
    const stripeColor = this.vehicle.colorStripe || 0x0284c7;

    // 1. Cabeza tractora
    this.tractorMeshGroup = new THREE.Group();

    const chassisLen = tv.wheelbase + tv.frontOverhang + tv.rearOverhang;
    const chassisCenterRelX = (tv.wheelbase + tv.frontOverhang - tv.rearOverhang) / 2;
    const chassis = new THREE.Mesh(
      new THREE.BoxGeometry(chassisLen, 0.35, 1.15),
      new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.8 })
    );
    chassis.position.set(chassisCenterRelX, 0.55, 0);
    chassis.castShadow = true;
    this.tractorMeshGroup.add(chassis);

    const cabLen = Math.min(2.35, tv.frontOverhang + 1.0);
    const cab = new THREE.Mesh(
      new THREE.BoxGeometry(cabLen, 2.7, tv.width - 0.08),
      new THREE.MeshStandardMaterial({ color: cabColor, roughness: 0.3, metalness: 0.2 })
    );
    cab.position.set(tv.wheelbase + tv.frontOverhang - cabLen / 2 - 0.05, 2.1, 0);
    cab.castShadow = true;
    this.tractorMeshGroup.add(cab);

    const windshield = new THREE.Mesh(
      new THREE.BoxGeometry(0.15, 1.1, tv.width - 0.25),
      new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.1, metalness: 0.8 })
    );
    windshield.position.set(tv.wheelbase + tv.frontOverhang - 0.06, 2.6, 0);
    this.tractorMeshGroup.add(windshield);

    if (this.vehicle.hasTrailer !== false && !this.vehicle.isRigid && tv.hitchOffset >= -0.2) {
      const fifthWheel = new THREE.Mesh(
        new THREE.CylinderGeometry(0.48, 0.48, 0.12, 18),
        new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.7 })
      );
      fifthWheel.position.set(tv.hitchOffset, 0.86, 0);
      this.tractorMeshGroup.add(fifthWheel);
    }

    const wheelGeom = new THREE.CylinderGeometry(0.52, 0.52, 0.34, 16);
    wheelGeom.rotateX(Math.PI / 2);
    const tireMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.9 });

    // Ruedas delanteras con pivote de dirección
    const halfTrackF = (tv.trackWidthFront || tv.width - 0.35) / 2;
    this.frontWheelLeft = new THREE.Mesh(wheelGeom, tireMat);
    this.frontWheelLeft.position.set(tv.wheelbase, 0.52, -halfTrackF);
    this.frontWheelRight = new THREE.Mesh(wheelGeom, tireMat);
    this.frontWheelRight.position.set(tv.wheelbase, 0.52, +halfTrackF);
    this.tractorMeshGroup.add(this.frontWheelLeft);
    this.tractorMeshGroup.add(this.frontWheelRight);

    // Ruedas traseras motrices según trackWidthRear del vehículo
    const halfTrackR = (tv.trackWidthRear || tv.width - 0.35) / 2;
    [-halfTrackR - 0.10, -halfTrackR + 0.10, halfTrackR - 0.10, halfTrackR + 0.10].forEach((zPos) => {
      const w = new THREE.Mesh(wheelGeom, tireMat);
      w.position.set(0, 0.52, zPos);
      this.tractorMeshGroup.add(w);
    });

    this.vehicleGroup.add(this.tractorMeshGroup);

    // 2. Unidades remolcadas (soporte completo multicuerpo trailers[])
    this.trailerMeshGroups = [];
    this.trailerMeshGroup = null;
    const trailersDefs =
      Array.isArray(this.vehicle.trailers) && this.vehicle.trailers.length > 0
        ? this.vehicle.trailers
        : tr
          ? [tr]
          : [];

    for (let j = 0; j < trailersDefs.length; j++) {
      const tDef = trailersDefs[j];
      const grp = new THREE.Group();
      const isDolly = Boolean(tDef.id && tDef.id.includes("dolly"));
      const trailerTotalLen = tDef.wheelbase + tDef.frontOverhang + tDef.rearOverhang;
      const reeferDepth = tDef.isReefer && !isDolly ? 0.45 : 0;
      const bodyLen = Math.max(0.5, trailerTotalLen - reeferDepth);
      const bodyCenterRelX = (tDef.wheelbase + tDef.frontOverhang - reeferDepth - tDef.rearOverhang) / 2;

      const box = new THREE.Mesh(
        new THREE.BoxGeometry(bodyLen, isDolly ? 0.35 : 2.75, tDef.width),
        new THREE.MeshStandardMaterial({ color: isDolly ? 0x475569 : 0xf1f5f9, roughness: 0.35 })
      );
      box.position.set(bodyCenterRelX, isDolly ? 0.65 : 2.45, 0);
      box.castShadow = true;
      grp.add(box);

      if (!isDolly) {
        const stripe = new THREE.Mesh(
          new THREE.BoxGeometry(bodyLen - 0.15, 0.42, tDef.width + 0.02),
          new THREE.MeshStandardMaterial({ color: tDef.color || stripeColor })
        );
        stripe.position.set(bodyCenterRelX, 2.25, 0);
        grp.add(stripe);
      }

      if (tDef.isReefer && !isDolly) {
        const reefer = new THREE.Mesh(
          new THREE.BoxGeometry(reeferDepth, 1.35, 1.75),
          new THREE.MeshStandardMaterial({ color: 0x334155 })
        );
        // Enrasado dentro de frontOverhang para coincidir con el polígono 2D de colisión (C-16)
        reefer.position.set(tDef.wheelbase + tDef.frontOverhang - reeferDepth / 2, 2.8, 0);
        grp.add(reefer);
      }

      const spacing = tDef.axleSpacing || 1.31;
      const axleOffsets =
        tDef.axleCount === 3
          ? [-spacing, 0, spacing]
          : tDef.axleCount === 2
            ? [-spacing / 2, spacing / 2]
            : [0];
      const trHalfTrack = (tDef.trackWidth || tDef.width - 0.35) / 2;
      axleOffsets.forEach((dx) => {
        [-trHalfTrack, trHalfTrack].forEach((zPos) => {
          const tw = new THREE.Mesh(wheelGeom, tireMat);
          tw.position.set(dx, 0.52, zPos);
          grp.add(tw);
        });
      });

      this.trailerMeshGroups.push(grp);
      if (j === 0) this.trailerMeshGroup = grp;
      this.vehicleGroup.add(grp);
    }
  }
}
