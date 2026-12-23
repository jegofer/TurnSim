/**
 * Empaquetador autónomo (sin dependencias externas) para generar los puntos de entrada HTML
 * (`web/index.html`, `web/simulacion_threejs.html` y `simulacion_threejs.html`) a partir de los
 * módulos ES6 en `web/js/` y `web/css/styles.css`.
 *
 * Garantiza que la aplicación funcione al 100 % tanto al abrirse directamente con doble clic
 * mediante el protocolo `file://` (sin errores CORS) como servida por HTTP.
 */

import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const ROOT_DIR = path.resolve(__dirname, "..");
const WEB_DIR = path.join(ROOT_DIR, "web");

function stripImportsAndExports(code) {
  return code
    // Eliminar sentencias import ... from "..."; (incluyendo multilínea)
    .replace(/import\s+[\s\S]*?from\s+["'][^"']+["']\s*;?/g, "")
    // Convertir export default function / class
    .replace(/export\s+default\s+function\s+/g, "function ")
    .replace(/export\s+default\s+class\s+/g, "class ")
    .replace(/export\s+default\s+[^;]+;?/g, "")
    // Convertir export class / export function / export const / export let en declaraciones estándar
    .replace(/export\s+(class|function|const|let|var)\s+/g, "$1 ")
    // Eliminar export { ... };
    .replace(/export\s*\{[^}]*\}\s*;?/g, "")
    .trim();
}

// 1. Generación de web/js/engine/worker_source.js con las funciones puras del motor (PERF-06)
const clipperRaw = fs.readFileSync(path.join(WEB_DIR, "js/vendor/clipper.js"), "utf8");
const vehRaw = fs.readFileSync(path.join(WEB_DIR, "js/models/vehicles.js"), "utf8");
const kinRaw = fs.readFileSync(path.join(WEB_DIR, "js/engine/kinematics.js"), "utf8");
const envRaw = fs.readFileSync(path.join(WEB_DIR, "js/engine/envelope.js"), "utf8");
const colRaw = fs.readFileSync(path.join(WEB_DIR, "js/engine/collisions.js"), "utf8");

const workerMessageHandler = `
self.onmessage = function(e) {
  var data = e.data || {};
  var id = data.id;
  var action = data.action;
  var payload = data.payload || {};
  if (action === "RECOMPUTE_ALL") {
    try {
      var simResult = buildCompleteSimulationResult(payload.vehicle, payload.maneuver, payload.options);
      var interferenceReport = evaluateObstacleInterferences(simResult, payload.obstacles, {
        safetyMargin: payload.safetyMarginM,
        enableCCD: !(payload.options && payload.options.previewMode)
      });
      self.postMessage({ id: id, success: true, simResult: simResult, interferenceReport: interferenceReport });
    } catch (err) {
      self.postMessage({ id: id, success: false, error: err ? err.message : "Error" });
    }
  } else if (action === "RECOMPUTE_INTERFERENCES") {
    try {
      var interferenceReport = evaluateObstacleInterferences(payload.simResult, payload.obstacles, {
        safetyMargin: payload.safetyMarginM,
        vehicle: payload.vehicle
      });
      self.postMessage({ id: id, success: true, interferenceReport: interferenceReport });
    } catch (err) {
      self.postMessage({ id: id, success: false, error: err ? err.message : "Error" });
    }
  }
};
`;

const workerFullSource = `${stripImportsAndExports(clipperRaw)}\n\n${stripImportsAndExports(vehRaw)}\n\n${stripImportsAndExports(kinRaw)}\n\n${stripImportsAndExports(envRaw)}\n\n${stripImportsAndExports(colRaw)}\n\n${workerMessageHandler}`;
fs.writeFileSync(
  path.join(WEB_DIR, "js/engine/worker_source.js"),
  `export const INLINE_WORKER_SOURCE = ${JSON.stringify(workerFullSource)};\n`,
  "utf8"
);

const MODULE_ORDER = [
  "js/vendor/clipper.js",
  "js/vendor/earcut.js",
  "js/i18n/locales.js",
  "js/models/vehicles.js",
  "js/engine/kinematics.js",
  "js/engine/envelope.js",
  "js/engine/collisions.js",
  "js/engine/worker_source.js",
  "js/engine/worker_client.js",
  "js/export/exporters.js",
  "js/export/dxf_importer.js",
  "js/export/geojson_importer.js",
  "js/view2d/viewer2d.js",
  "js/view3d/viewer3d.js",
  "js/app.js"
];

const cssContent = fs.readFileSync(path.join(WEB_DIR, "css/styles.css"), "utf8");

const bundledJsParts = [];
for (const relMod of MODULE_ORDER) {
  const fullPath = path.join(WEB_DIR, relMod);
  const raw = fs.readFileSync(fullPath, "utf8");
  bundledJsParts.push(
    `/* === MÓDULO: ${relMod} === */\n` + stripImportsAndExports(raw)
  );
}
const bundledJs = `(function() {\n"use strict";\n\n${bundledJsParts.join("\n\n")}\n\n})();`;

const htmlDocument = `<!DOCTYPE html>
<html lang="es">
<head>
  <meta charset="UTF-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1.0" />
  <title>TurnSim (OSPA) — Simulador de trayectorias de barrido de vehículos pesados (Swept Path Analysis)</title>
  <meta name="description" content="Aplicación web técnica para el análisis cinemático y geométrico de trayectorias de barrido (Swept Path Analysis) de camiones articulados y vehículos pesados. Visualización 2D/3D, importación/exportación CAD DXF, detección de colisiones e informes PDF." />
  <meta name="keywords" content="swept path analysis, trayectoria de barrido, giro de camiones, vehículos articulados, tractriz, ingeniería civil, diseño viario, seguridad vial, logística industrial, CAD DXF, Directiva 96/53/CE" />
  <meta name="author" content="TurnSim / Open Swept Path Analyzer (OSPA)" />
  <meta name="robots" content="index, follow" />
  <link rel="canonical" href="https://ospa-turnsim.github.io/" />
  <link rel="alternate" hreflang="es" href="https://ospa-turnsim.github.io/" />
  <link rel="alternate" hreflang="en" href="https://ospa-turnsim.github.io/?lang=en" />
  <link rel="manifest" href="manifest.json" />
  <meta name="theme-color" content="#0f172a" />

  <!-- Open Graph / Social Sharing -->
  <meta property="og:type" content="website" />
  <meta property="og:locale" content="es_ES" />
  <meta property="og:site_name" content="TurnSim / OSPA" />
  <meta property="og:title" content="TurnSim (OSPA) — Simulador de trayectorias de barrido de vehículos pesados" />
  <meta property="og:description" content="Simulador cinemático y geométrico en navegador para maniobras de vehículos articulados con soporte CAD DXF, visor 2D/3D sincronizado y control de colisiones." />

  <!-- Twitter Cards -->
  <meta name="twitter:card" content="summary_large_image" />
  <meta name="twitter:title" content="TurnSim (OSPA) — Swept Path Analysis Web App" />
  <meta name="twitter:description" content="Análisis de envolventes de barrido, radios de giro e interferencias con obstáculos para vehículos pesados directamente en el navegador." />

  <!-- Favicon vectorial inline (0 peticiones de red adicionales, compatible con file://) -->
  <link rel="icon" type="image/svg+xml" href="data:image/svg+xml,%3Csvg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 64 64'%3E%3Crect width='64' height='64' rx='12' fill='%230f172a'/%3E%3Cpath d='M12 48 C12 26 26 14 52 14' stroke='%23ef4444' stroke-width='5' fill='none' stroke-dasharray='6 4'/%3E%3Cpath d='M22 52 C22 34 32 24 52 24' stroke='%2338bdf8' stroke-width='4' fill='none'/%3E%3Crect x='34' y='16' width='16' height='9' rx='2' fill='%230284c7'/%3E%3C/svg%3E" />

  <!-- Datos estructurados Schema.org JSON-LD -->
  <script type="application/ld+json">
  {
    "@context": "https://schema.org",
    "@type": "WebApplication",
    "name": "TurnSim — Open Swept Path Analyzer (OSPA)",
    "alternateName": ["TurnSim", "OSPA"],
    "description": "Simulador web de trayectorias de barrido (Swept Path Analysis) y verificación de gálibos horizontales para conjuntos articulados tractora-semirremolque.",
    "applicationCategory": "EngineeringApplication",
    "applicationSubCategory": "Civil Engineering & Transportation CAD",
    "operatingSystem": "All (Web Browser, HTML5 Canvas, WebGL)",
    "inLanguage": "es-ES",
    "isAccessibleForFree": true,
    "offers": {
      "@type": "Offer",
      "price": "0",
      "priceCurrency": "EUR"
    },
    "featureList": [
      "Integración cinemática RK4 de tractora y semirremolque",
      "Cálculo exacto de envolvente de barrido y margen de seguridad",
      "Detección de colisiones e interferencias con obstáculos",
      "Importación y detección automática de capas CAD DXF",
      "Visualización 2D técnica y 3D interactiva sincronizada",
      "Exportación a DXF, SVG e informe técnico PDF"
    ]
  }
  </script>

  <!-- Three.js y OrbitControls para el visor 3D (con degradación elegante sin red) -->
  <script src="https://cdnjs.cloudflare.com/ajax/libs/three.js/r128/three.min.js"></script>
  <script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
  <style>
${cssContent}
  </style>
</head>
<body>
  <div class="fusion-app-shell">
    <!-- 1. CABECERA HÍBRIDA (TOP NAVBAR + STEPPER + ACCIONES RÁPIDAS) -->
    <header class="top-navbar">
      <div class="brand-group">
        <div class="brand-badge">T</div>
        <div class="brand-title">TurnSim</div>
        <div class="project-pill" title="Título del proyecto o expediente de simulación">
          <input type="text" id="inp-project-name" value="Estudio de seguridad vial: simulación de barrido" class="project-name-input" />
        </div>
      </div>

      <!-- STEPPER COMPACTO DE 6 ETAPAS -->
      <nav class="header-stepper" aria-label="Etapas del flujo de trabajo">
        <button type="button" class="stepper-pill active" data-stage="1" id="step-node-1" aria-current="step" title="1. Escenario y entorno CAD / GIS">
          <span class="step-dot">1</span>
          <span data-i18n="step_1">Escenario</span>
        </button>
        <span class="stepper-sep" aria-hidden="true">▶</span>
        <button type="button" class="stepper-pill" data-stage="2" id="step-node-2" title="2. Selección y cotas de vehículo">
          <span class="step-dot">2</span>
          <span data-i18n="step_2">Vehículo</span>
        </button>
        <span class="stepper-sep" aria-hidden="true">▶</span>
        <button type="button" class="stepper-pill" data-stage="3" id="step-node-3" title="3. Trazado y tramos de maniobra">
          <span class="step-dot">3</span>
          <span data-i18n="step_3">Maniobra</span>
        </button>
        <span class="stepper-sep" aria-hidden="true">▶</span>
        <button type="button" class="stepper-pill" data-stage="4" id="step-node-4" title="4. Simulación cinemática y capas">
          <span class="step-dot">4</span>
          <span data-i18n="step_4">Simulación</span>
        </button>
        <span class="stepper-sep" aria-hidden="true">▶</span>
        <button type="button" class="stepper-pill" data-stage="5" id="step-node-5" title="5. Análisis de resguardo y obstáculos">
          <span class="step-dot">5</span>
          <span data-i18n="step_5">Análisis</span>
        </button>
        <span class="stepper-sep" aria-hidden="true">▶</span>
        <button type="button" class="stepper-pill" data-stage="6" id="step-node-6" title="6. Informes técnicos y exportación">
          <span class="step-dot">6</span>
          <span data-i18n="step_6">Exportar</span>
        </button>
      </nav>

      <!-- ACCIONES RÁPIDAS DE CABECERA -->
      <div class="header-actions">
        <button type="button" id="btn-jump-critical-pk" class="status-alert-badge" title="Situar la simulación en el punto de máxima proximidad u obstáculo crítico">
          <span>⚠️</span>
          <span id="btn-jump-critical-text">PK crítico</span>
        </button>
        <span id="global-interference-badge" class="status-banner-pill status-CLEAR">SIN SIMULACIÓN</span>
        <button type="button" id="btn-undo" class="hdr-btn" title="Deshacer última acción (Ctrl+Z)" disabled>↩️</button>
        <button type="button" id="btn-redo" class="hdr-btn" title="Rehacer última acción (Ctrl+Y)" disabled>↪️</button>
        <button type="button" id="btn-save-project-top" class="hdr-btn" title="Guardar proyecto (.turnsim.json)">💾</button>
        <button type="button" id="btn-load-project-top" class="hdr-btn" title="Cargar proyecto (.turnsim.json)">📂</button>
        <button type="button" id="btn-lang-toggle" class="hdr-btn" title="Cambiar idioma / Switch language">🌐 EN</button>
        <button type="button" id="btn-theme-toggle" class="hdr-btn" title="Cambiar a modo claro">☀️</button>
        <button type="button" id="btn-shortcuts-help" class="hdr-btn" title="Atajos de teclado (?)">?</button>
        <button type="button" id="btn-open-methodology" class="hdr-btn" title="Consultar guía técnica, formulación cinemática RK4 y normativa">📘</button>
      </div>
    </header>

    <!-- Popover de atajos de teclado (EV-5) -->
    <div id="shortcuts-popover" class="shortcuts-popover" style="display:none;" role="dialog" aria-label="Atajos de teclado">
      <div class="shortcuts-popover-header">
        <span data-i18n="shortcuts_title">⌨️ Atajos de teclado</span>
        <button type="button" id="btn-close-shortcuts" class="drawer-close-btn" aria-label="Cerrar">✕</button>
      </div>
      <div id="shortcuts-popover-body" class="shortcuts-popover-body">
        <div class="shortcut-row"><kbd>Espacio</kbd><span>Reproducir / Pausar simulación</span></div>
        <div class="shortcut-row"><kbd>R</kbd><span>Alternar Avance / Marcha atrás al trazar</span></div>
        <div class="shortcut-row"><kbd>Ctrl+Z</kbd> / <kbd>Ctrl+Y</kbd><span>Deshacer / Rehacer</span></div>
        <div class="shortcut-row"><kbd>Ctrl+B</kbd><span>Plegar / desplegar panel lateral</span></div>
        <div class="shortcut-row"><kbd>Shift</kbd> + <span>Arrastrar</span><span>Mover obstáculo en vista 2D</span></div>
        <div class="shortcut-row"><kbd>Alt</kbd> + <span>Arrastrar</span><span>Desactivar snap temporalmente</span></div>
        <div class="shortcut-row"><kbd>Esc</kbd><span>Cancelar herramienta o cerrar</span></div>
      </div>
    </div>

    <!-- Banner flotante de recuperación de guardado automático (UX-07) -->
    <div id="autosave-banner" class="autosave-banner" style="display:none;">
      <span class="autosave-text" data-i18n="autosave_banner_text">💾 Sesión previa guardada detectada. ¿Desea recuperarla?</span>
      <button type="button" id="btn-restore-autosave" class="btn btn-primary btn-sm" data-i18n="btn_restore_autosave">Restaurar</button>
      <button type="button" id="btn-dismiss-autosave" class="btn btn-outline btn-sm">✕</button>
    </div>

    <!-- 2. CONTENIDO PRINCIPAL: BARRA DE ACTIVIDAD + GAVETA + ESPACIO CENTRAL -->
    <div class="app-layout">
      <!-- BARRA DE ACTIVIDAD VERTICAL (52 px) -->
      <aside class="activity-bar">
        <button type="button" class="act-btn active" data-stage="1" id="act-btn-1" title="1. Escenario y mapa base">📁</button>
        <button type="button" class="act-btn" data-stage="2" id="act-btn-2" title="2. Vehículo de diseño">🚛</button>
        <button type="button" class="act-btn" data-stage="3" id="act-btn-3" title="3. Maniobra y trazado">✏️</button>
        <button type="button" class="act-btn" data-stage="4" id="act-btn-4" title="4. Simulación cinemática y capas">⏱️</button>
        <button type="button" class="act-btn" data-stage="5" id="act-btn-5" title="5. Análisis de resguardo y obstáculos">⚠️</button>
        <button type="button" class="act-btn" data-stage="6" id="act-btn-6" title="6. Informes técnicos y exportación">📄</button>
        <div class="act-spacer"></div>
        <button type="button" class="act-btn" id="btn-toggle-sidebar" title="Plegar / desplegar panel lateral (Ctrl+B)">◀</button>
      </aside>

      <!-- GAVETA LATERAL RETRÁCTIL (DRAWER) -->
      <aside class="left-sidebar drawer-panel" id="left-sidebar">
        <div class="drawer-header">
          <span class="drawer-title" id="drawer-active-title">1. Escenario y mapa base</span>
          <button type="button" id="btn-close-drawer" class="drawer-close-btn" title="Plegar panel (Ctrl+B)">✕</button>
        </div>

        <div class="sidebar-scroll">
          <!-- ETAPA 1: ESCENARIO Y MAPA BASE -->
          <div class="stage-section-block" id="stage-block-1">
            <div style="background:rgba(14,165,233,0.08);border:1px solid rgba(56,189,248,0.28);border-radius:6px;padding:10px;margin-bottom:10px;">
              <div style="font-size:11.5px;font-weight:700;color:#38bdf8;margin-bottom:4px;" data-i18n="opt1_title">🛰️ Opción 1: Usar solo mapa base (sin plano CAD)</div>
              <div style="font-size:11px;color:var(--text-secondary);line-height:1.4;margin-bottom:8px;" data-i18n="opt1_desc">
                Si no dispones de archivo DXF o GeoJSON, activa una ortofoto aérea para trazar directamente encima:
              </div>
              <div class="stage1-basemap-row">
                <div class="basemap-group" title="Ortofotografía oficial PNOA (IGN)">
                  <button type="button" id="btn-toggle-pnoa" class="btn btn-sm" title="Mostrar u ocultar la ortofoto PNOA en el visor" data-i18n="btn_toggle_pnoa">🛰️ PNOA</button>
                  <button type="button" id="btn-config-pnoa" class="btn btn-sm basemap-gear-btn" title="Configurar ubicación y opacidad de PNOA">⚙️</button>
                </div>
                <div class="basemap-group" title="Ortoimagen externa por Servicio XYZ / TMS">
                  <button type="button" id="btn-toggle-xyz" class="btn btn-sm" title="Mostrar u ocultar la ortoimagen del Servicio XYZ en el visor" data-i18n="btn_toggle_xyz">🛰️ Servicio XYZ</button>
                  <button type="button" id="btn-config-xyz" class="btn btn-sm basemap-gear-btn" title="Configurar URL, token y parámetros del Servicio XYZ">⚙️</button>
                </div>
              </div>
              <div class="toponym-search-container stage1-toponym-search" id="toponym-search-container">
                <input type="text" id="inp-viewer-toponym" class="toponym-input" placeholder="🔍 Buscar lugar en España (OSM)..." title="Buscar municipios, calles, glorietas o carreteras en España (OpenStreetMap) y centrar el visor" data-i18n-placeholder="placeholder_toponym_search" data-i18n-title="toponym_search_title" autocomplete="off" spellcheck="false" />
                <button type="button" id="btn-clear-toponym" class="btn-clear-toponym" title="Limpiar búsqueda" style="display:none;">✕</button>
                <div id="toponym-dropdown-results" class="toponym-dropdown"></div>
              </div>
            </div>

            <div style="font-size:11px;font-weight:700;color:#94a3b8;margin-bottom:5px;" data-i18n="opt2_title">📂 Opción 2: Cargar plano CAD o GIS (opcional)</div>
            <!-- Zona de Carga de archivo CAD DXF / GIS GeoJSON -->
            <div id="dxf-drop-zone" class="dxf-drop-zone" title="Arrastre aquí un archivo .dxf o uno o varios archivos .geojson, o haga clic para seleccionarlos">
              <div class="dxf-drop-title" data-i18n="dxf_drop_title">📂 Cargar plano CAD o GIS (.DXF, .GeoJSON)</div>
              <div class="dxf-drop-hint" data-i18n="dxf_drop_hint">Arrastre un DXF multicapa o 1 o varios GeoJSON (ejes + obstáculos), o haga clic para examinar</div>
              <input type="file" id="inp-dxf-file" accept=".dxf,.geojson,.json" multiple style="display:none;" />
            </div>

            <!-- Gestor de capas CAD / GeoJSON cargadas (Etapa 1) -->
            <div id="imported-layers-panel-stage1" class="imported-layers-panel">
              <div class="imported-layers-header">
                <span class="imported-layers-title" data-i18n="imported_layers_title">🗂️ Capas CAD / GeoJSON cargadas</span>
                <span id="imported-layers-count-stage1" class="imported-layers-badge">0</span>
              </div>
              <div id="imported-layers-list-stage1" class="imported-layers-list"></div>
            </div>

            <div class="form-group" style="margin-top:10px;">
              <label class="form-label" for="select-scenario" data-i18n="lbl_scenario">🧪 Opción 3: Escenario de ejemplo preconfigurado</label>
              <select id="select-scenario"></select>
            </div>

            <div class="nav-step-buttons">
              <button type="button" class="btn btn-primary btn-sm btn-block btn-goto-stage" data-target="2" data-i18n="btn_next_vehicle">Avanzar a 2. Vehículo ▶</button>
            </div>
          </div>

          <!-- ETAPA 2: VEHÍCULO DE DISEÑO -->
          <div class="stage-section-block" id="stage-block-2" style="display:none;">
            <!-- SECCIÓN A: SELECCIÓN DE VEHÍCULO -->
            <details class="panel-section" open>
              <summary><h2 data-i18n="section_a_title">A. Selección de vehículo de diseño</h2></summary>
              <div class="section-body">
                <div class="form-group">
                  <label class="form-label" for="select-vehicle" data-i18n="lbl_vehicle_preset">Vehículo preconfigurado</label>
                  <select id="select-vehicle"></select>
                </div>

                <div class="subtitle-divider" style="margin-top:10px;" data-i18n="lbl_independent_select">Selección independiente y combinaciones</div>
                <div class="form-group">
                  <label class="form-label" for="select-tractor" data-i18n="lbl_tractor_select">Cabeza tractora (4x2)</label>
                  <select id="select-tractor"></select>
                </div>
                <div class="form-group">
                  <label class="form-label" for="select-trailer" data-i18n="lbl_trailer_select">Semirremolque (3 ejes)</label>
                  <select id="select-trailer"></select>
                </div>

                <div style="margin-bottom:5px;">
                  <span id="vehicle-verification-badge" class="badge badge-verified">Verificado</span>
                </div>
                <div id="vehicle-summary-box" class="vehicle-summary-box"></div>
                <div id="vehicle-validation-messages"></div>
              </div>
            </details>

            <!-- SECCIÓN B: PERSONALIZACIÓN GEOMÉTRICA -->
            <details class="panel-section">
              <summary><h2 data-i18n="section_b_title">B. Personalización geométrica</h2></summary>
              <div class="section-body">
                <div id="vehicle-diagram-box" class="vehicle-diagram-box">
                  <svg id="vehicle-diagram-svg" viewBox="0 0 300 84" class="vehicle-diagram-svg" aria-hidden="true">
                    <!-- Suelo -->
                    <line x1="8" y1="64" x2="292" y2="64" stroke="var(--border-color)" stroke-width="1" />
                    <!-- Semirremolque (izquierda) -->
                    <rect x="26" y="16" width="166" height="36" rx="2" fill="rgba(56,189,248,0.08)" stroke="var(--text-secondary)" stroke-width="1.2" />
                    <!-- Tractora (derecha) -->
                    <path d="M188,52 L188,44 L220,44 L220,18 L254,18 L268,36 L268,52 Z" fill="rgba(2,132,199,0.16)" stroke="var(--accent-cyan)" stroke-width="1.3" />
                    <!-- Ruedas remolque (trídem) -->
                    <circle cx="58" cy="58" r="6" fill="var(--bg-card)" stroke="var(--text-secondary)" stroke-width="1.4" />
                    <circle cx="74" cy="58" r="6" fill="var(--bg-card)" stroke="var(--text-secondary)" stroke-width="1.4" />
                    <circle cx="90" cy="58" r="6" fill="var(--bg-card)" stroke="var(--text-secondary)" stroke-width="1.4" />
                    <!-- Ruedas tractora -->
                    <circle cx="192" cy="58" r="6" fill="var(--bg-card)" stroke="var(--accent-cyan)" stroke-width="1.4" />
                    <circle cx="250" cy="58" r="6" fill="var(--bg-card)" stroke="var(--accent-cyan)" stroke-width="1.4" />
                    <!-- Kingpin -->
                    <circle cx="184" cy="48" r="3" fill="#f59e0b" />
                    <!-- Cotas interactivas -->
                    <g class="vdim" data-dim="inp-tr-wb"><line x1="192" y1="73" x2="250" y2="73" /><line x1="192" y1="66" x2="192" y2="77" /><line x1="250" y1="66" x2="250" y2="77" /><text x="221" y="82">Lwb</text></g>
                    <g class="vdim" data-dim="inp-tr-fo"><line x1="250" y1="73" x2="268" y2="73" /><line x1="268" y1="54" x2="268" y2="77" /><text x="259" y="82">Fo</text></g>
                    <g class="vdim" data-dim="inp-tr-ro"><line x1="176" y1="73" x2="192" y2="73" /><line x1="176" y1="54" x2="176" y2="77" /><text x="184" y="82">Ro</text></g>
                    <g class="vdim" data-dim="inp-tr-hitch"><circle cx="184" cy="48" r="6" fill="none" /><text x="184" y="40">h</text></g>
                    <g class="vdim" data-dim="inp-tr-steer"><path d="M250,58 L263,52" /><text x="276" y="54">δ</text></g>
                    <g class="vdim" data-dim="inp-tr-w"><rect x="220" y="18" width="48" height="34" fill="none" /><text x="242" y="13">W</text></g>
                    <g class="vdim" data-dim="inp-tl-wb"><line x1="74" y1="10" x2="184" y2="10" /><line x1="74" y1="7" x2="74" y2="16" /><line x1="184" y1="7" x2="184" y2="44" /><text x="129" y="8">Lt</text></g>
                    <g class="vdim" data-dim="inp-tl-fo"><line x1="184" y1="10" x2="192" y2="10" /><line x1="192" y1="7" x2="192" y2="16" /><text x="188" y="8">Fot</text></g>
                    <g class="vdim" data-dim="inp-tl-ro"><line x1="26" y1="10" x2="74" y2="10" /><line x1="26" y1="7" x2="26" y2="16" /><text x="50" y="8">Rot</text></g>
                    <g class="vdim" data-dim="inp-tl-w"><rect x="26" y="16" width="166" height="36" fill="none" /><text x="109" y="38">Wt</text></g>
                    <g class="vdim" data-dim="inp-tl-spacing"><line x1="58" y1="73" x2="90" y2="73" /><text x="74" y="82">e</text></g>
                    <g class="vdim" data-dim="inp-lim-artic"><path d="M174,34 A14,14 0 0,1 196,34" fill="none" /><text x="184" y="29">γmáx</text></g>
                  </svg>
                  <div id="vehicle-diagram-caption" class="vehicle-diagram-caption" data-i18n="vehicle_diagram_hint">Seleccione un campo inferior para resaltar su cota en el esquema.</div>
                </div>
                <div id="vehicle-inline-validation"></div>
                <div class="subtitle-divider" data-i18n="sub_tractor_params">Cabeza tractora (4x2)</div>
                <div class="form-row">
                  <div>
                    <label class="form-label" for="inp-tr-wb" data-i18n="lbl_tr_wb">Batalla L<sub>wb</sub> (m)</label>
                    <input type="number" id="inp-tr-wb" step="0.05" min="2.0" max="6.5" />
                  </div>
                  <div>
                    <label class="form-label" for="inp-tr-w" data-i18n="lbl_tr_w">Anchura W (m)</label>
                    <input type="number" id="inp-tr-w" step="0.02" min="1.8" max="3.2" />
                  </div>
                </div>
                <div class="form-row-3">
                  <div>
                    <label class="form-label" for="inp-tr-fo" data-i18n="lbl_tr_fo">Vol. del. (m)</label>
                    <input type="number" id="inp-tr-fo" step="0.02" min="0.5" max="2.5" />
                  </div>
                  <div>
                    <label class="form-label" for="inp-tr-ro" data-i18n="lbl_tr_ro">Vol. tras. (m)</label>
                    <input type="number" id="inp-tr-ro" step="0.02" min="0.3" max="2.5" />
                  </div>
                  <div>
                    <label class="form-label" for="inp-tr-track" data-i18n="lbl_tr_track">Vía ejes (m)</label>
                    <input type="number" id="inp-tr-track" step="0.02" min="1.6" max="2.4" />
                  </div>
                </div>
                <div class="form-row">
                  <div>
                    <label class="form-label" for="inp-tr-hitch" title="Positivo = por delante del eje motriz trasero" data-i18n="lbl_tr_hitch">Avance 5.ª rueda h (m)</label>
                    <input type="number" id="inp-tr-hitch" step="0.02" min="-1.5" max="2.0" />
                  </div>
                  <div>
                    <label class="form-label" for="inp-tr-steer" data-i18n="lbl_tr_steer">Ángulo máx. dir. δ (°)</label>
                    <input type="number" id="inp-tr-steer" step="0.5" min="15" max="60" />
                  </div>
                </div>

                <div id="badge-rigid-vehicle" class="badge-rigid-pill" style="display:none;" data-i18n="badge_rigid">Vehículo rígido sin semirremolque (Cuerpo único)</div>
                <div id="group-trailer-params">
                  <div class="subtitle-divider" data-i18n="sub_trailer_params">Semirremolque (3 ejes trídem)</div>
                  <div class="form-row">
                    <div>
                      <label class="form-label" for="inp-tl-wb" data-i18n="lbl_tl_wb">Kingpin a trídem L<sub>t</sub> (m)</label>
                      <input type="number" id="inp-tl-wb" step="0.05" min="3.0" max="12.0" />
                    </div>
                    <div>
                      <label class="form-label" for="inp-tl-w" data-i18n="lbl_tl_w">Anchura W<sub>t</sub> (m)</label>
                      <input type="number" id="inp-tl-w" step="0.02" min="1.8" max="3.2" />
                    </div>
                  </div>
                  <div class="form-row-3">
                    <div>
                      <label class="form-label" for="inp-tl-fo" data-i18n="lbl_tl_fo">Vol. del. (m)</label>
                      <input type="number" id="inp-tl-fo" step="0.05" min="0.5" max="3.0" />
                    </div>
                    <div>
                      <label class="form-label" for="inp-tl-ro" data-i18n="lbl_tl_ro">Vol. tras. (m)</label>
                      <input type="number" id="inp-tl-ro" step="0.05" min="0.5" max="6.0" />
                    </div>
                    <div>
                      <label class="form-label" for="inp-tl-spacing" data-i18n="lbl_tl_spacing">Sep. ejes (m)</label>
                      <input type="number" id="inp-tl-spacing" step="0.02" min="1.0" max="2.0" />
                    </div>
                  </div>
                  <div class="form-row">
                    <div>
                      <label class="form-label" for="inp-lim-artic" data-i18n="lbl_lim_artic">Límite tijera γ<sub>máx</sub> (°)</label>
                      <input type="number" id="inp-lim-artic" step="1" min="45" max="110" />
                    </div>
                    <div style="display:flex;align-items:flex-end;">
                      <button type="button" id="btn-reset-vehicle" class="btn btn-outline btn-block" style="margin:0;" data-i18n="btn_reset_vehicle">Restaurar original</button>
                    </div>
                  </div>
                </div>
              </div>
            </details>

            <div class="nav-step-buttons form-row">
              <button type="button" class="btn btn-outline btn-sm btn-goto-stage" data-target="1" data-i18n="btn_prev_scenario">◀ Escenario</button>
              <button type="button" class="btn btn-primary btn-sm btn-goto-stage" data-target="3" data-i18n="btn_next_maneuver">3. Maniobra ▶</button>
            </div>
          </div>

          <!-- ETAPA 3: MANIOBRA Y TRAZADO -->
          <div class="stage-section-block" id="stage-block-3" style="display:none;">
            <!-- SECCIÓN C: CONFIGURACIÓN DE LA MANIOBRA -->
            <details class="panel-section" open>
              <summary><h2 data-i18n="section_c_title">C. Configuración de la maniobra</h2></summary>
              <div class="section-body">
                <div class="subtitle-divider" data-i18n="sub_initial_pose">Posición y orientación inicial</div>
                <div class="form-row-3">
                  <div>
                    <label class="form-label" for="inp-pose-x" data-i18n="lbl_pose_x">X<sub>0</sub> (m)</label>
                    <input type="number" id="inp-pose-x" step="0.5" />
                  </div>
                  <div>
                    <label class="form-label" for="inp-pose-y" data-i18n="lbl_pose_y">Y<sub>0</sub> (m)</label>
                    <input type="number" id="inp-pose-y" step="0.5" />
                  </div>
                  <div>
                    <label class="form-label" for="inp-pose-heading" data-i18n="lbl_pose_heading">Azimut θ<sub>0</sub> (°)</label>
                    <input type="number" id="inp-pose-heading" step="5" />
                  </div>
                </div>
                <div class="form-group">
                  <label class="form-label" for="inp-pose-artic" data-i18n="lbl_pose_artic">Articulación inicial tractora-remolque γ<sub>0</sub> (°)</label>
                  <input type="number" id="inp-pose-artic" step="2" min="-75" max="75" value="0" />
                </div>

                <div class="subtitle-divider" data-i18n="sub_interactive_trace">Trazado interactivo y tramos de maniobra</div>
                <div class="form-row" style="margin-bottom:8px;">
                  <button type="button" id="btn-draw-waypoints-sidebar" class="btn btn-primary btn-sm" style="flex:1;" title="Activar trazado / edición interactiva en el visor 2D (clic en plano para añadir o arrastrar puntos)" data-i18n="btn_draw_waypoints_sidebar">✏️ Trazar ruta 2D</button>
                  <button type="button" id="btn-clear-path-sidebar" class="btn btn-outline btn-sm" style="color:#f87171;border-color:#ef4444;" title="Borrar el trazado del vehículo y reiniciar la maniobra para empezar de nuevo" data-i18n="btn_clear_path">🗑️ Borrar trazado</button>
                </div>
                <div id="segments-list" class="segment-list"></div>
                <div class="form-row">
                  <button type="button" id="btn-add-straight" class="btn btn-outline btn-sm" data-i18n="btn_add_straight">+ Añadir recta</button>
                  <button type="button" id="btn-add-arc" class="btn btn-outline btn-sm" data-i18n="btn_add_arc">+ Añadir curva</button>
                </div>

                <details style="margin-top:8px;background:var(--bg-input);padding:6px 8px;border-radius:5px;border:1px solid var(--border-color);">
                  <summary style="cursor:pointer;font-size:11.5px;font-weight:600;color:var(--accent-cyan);" data-i18n="lbl_waypoints_collapsible">Generar por puntos de paso (Waypoints X, Y)</summary>
                  <div style="margin-top:6px;">
                    <label class="form-label" for="inp-waypoints-text" data-i18n="lbl_waypoints_text">Lista de coordenadas X, Y [D|R] (una por línea)</label>
                    <textarea id="inp-waypoints-text" rows="3" style="width:100%;background:var(--bg-input);color:var(--text-main);border:1px solid var(--border-color);border-radius:4px;font-family:monospace;font-size:11px;padding:5px;">0, 0
20, 0
20, 20</textarea>
                    <div style="margin-top:5px;display:flex;align-items:center;gap:6px;font-size:11px;color:var(--text-secondary);">
                      <input type="checkbox" id="chk-auto-cusps" checked style="width:auto;margin:0;" />
                      <label for="chk-auto-cusps" style="margin:0;cursor:pointer;" data-i18n="lbl_auto_cusps">Detectar cúspides marcha atrás automáticamente (&gt; 125°)</label>
                    </div>
                    <div class="form-row-3" style="margin-top:5px;">
                      <div>
                        <label class="form-label" for="sel-waypoints-mode" data-i18n="lbl_waypoints_method">Método trazado</label>
                        <select id="sel-waypoints-mode">
                          <option value="spline" selected>⚡ Spline CAD (Continuo)</option>
                          <option value="fillet">📐 Polilínea + Arcos R</option>
                        </select>
                      </div>
                      <div id="col-waypoints-radius" style="display:none;">
                        <label class="form-label" for="inp-waypoints-radius" data-i18n="lbl_waypoints_radius">Radio acuerdo (m)</label>
                        <input type="number" id="inp-waypoints-radius" value="12.5" step="0.5" min="5" />
                      </div>
                      <div>
                        <label class="form-label" for="sel-waypoints-dir" data-i18n="lbl_waypoints_dir">Sentido</label>
                        <select id="sel-waypoints-dir">
                          <option value="1" data-i18n="opt_dir_forward">Avance</option>
                          <option value="-1" data-i18n="opt_dir_reverse">Marcha atrás</option>
                        </select>
                      </div>
                    </div>
                    <button type="button" id="btn-apply-waypoints" class="btn btn-primary btn-sm btn-block" data-i18n="btn_apply_waypoints">Generar tramos desde puntos</button>
                  </div>
                </details>

                <div class="subtitle-divider" data-i18n="sub_integration_step">Paso de integración numérica</div>
                <div class="form-row">
                  <div>
                    <label class="form-label" for="inp-step-straight" data-i18n="lbl_step_straight">Paso recta Δs (m)</label>
                    <input type="number" id="inp-step-straight" value="0.15" step="0.05" min="0.05" max="0.50" />
                  </div>
                  <div>
                    <label class="form-label" for="inp-step-arc" data-i18n="lbl_step_arc">Paso curva Δθ (°)</label>
                    <input type="number" id="inp-step-arc" value="1.0" step="0.25" min="0.25" max="3.0" />
                  </div>
                </div>
              </div>
            </details>

            <div class="nav-step-buttons form-row">
              <button type="button" class="btn btn-outline btn-sm btn-goto-stage" data-target="2" data-i18n="btn_prev_vehicle">◀ Vehículo</button>
              <button type="button" class="btn btn-primary btn-sm btn-goto-stage" data-target="4" data-i18n="btn_next_sim">4. Simulación ▶</button>
            </div>
          </div>

          <!-- ETAPA 4: SIMULACIÓN Y CAPAS -->
          <div class="stage-section-block" id="stage-block-4" style="display:none;">
            <!-- SECCIÓN D1: CAPAS Y VISUALIZACIÓN -->
            <details class="panel-section" open>
              <summary><h2 data-i18n="section_layers_title">D. Capas técnicas visibles</h2></summary>
              <div class="section-body">
                <div class="subtitle-divider" style="margin-top:0;" data-i18n="sub_visible_layers">Capas técnicas visibles</div>
                <div class="layer-presets-row" role="group" aria-label="Presets de capas">
                  <button type="button" class="btn btn-outline btn-sm btn-layer-preset" data-preset="envelope" data-i18n="preset_envelope">🎯 Envolvente</button>
                  <button type="button" class="btn btn-outline btn-sm btn-layer-preset" data-preset="audit" data-i18n="preset_audit">🔍 Auditoría</button>
                  <button type="button" class="btn btn-outline btn-sm btn-layer-preset" data-preset="clean" data-i18n="preset_clean">🖼️ Vista limpia</button>
                </div>
                <div class="layers-grid">
                  <label class="layer-check"><input type="checkbox" id="chk-layer-envelope" checked /> <span data-i18n="chk_envelope">Envolvente física</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-margin" checked /> <span data-i18n="chk_margin">Margen seguridad</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-wheels" checked /> <span data-i18n="chk_wheels">Huellas de ruedas</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-refs" checked /> <span data-i18n="chk_refs">Trazas ejes ref.</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-ghosts" checked /> <span data-i18n="chk_ghosts">Siluetas paso</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-obstacles" checked /> <span data-i18n="chk_obstacles">Obstáculos viarios</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-ref-axes" checked /> <span data-i18n="chk_ref_axes">Ejes viales de referencia</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-cad-bg" checked /> <span data-i18n="chk_cad_bg">Plano fondo CAD</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-dims" /> <span data-i18n="chk_dims">Cotas y holguras</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-axles" checked /> <span data-i18n="chk_axles">Ruedas y kingpin</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-layer-grid" checked /> <span data-i18n="chk_grid">Cuadrícula métrica</span></label>
                  <div class="layer-check-with-cfg">
                    <label class="layer-check"><input type="checkbox" id="chk-layer-pnoa" /> <span data-i18n="chk_pnoa">🛰️ Ortofoto PNOA (IGN)</span></label>
                    <button type="button" id="btn-stage4-config-pnoa" class="layer-cfg-btn" title="Configurar ubicación y opacidad de PNOA">⚙️</button>
                  </div>
                  <div class="layer-check-with-cfg">
                    <label class="layer-check"><input type="checkbox" id="chk-layer-xyz" /> <span data-i18n="chk_xyz">🛰️ Servicio XYZ</span></label>
                    <button type="button" id="btn-stage4-config-xyz" class="layer-cfg-btn" title="Configurar URL, token y parámetros del Servicio XYZ">⚙️</button>
                  </div>
                </div>

                <!-- Gestor de capas CAD / GeoJSON cargadas (Etapa 4) -->
                <div id="imported-layers-panel-stage4" class="imported-layers-panel" style="margin-top:10px;">
                  <div class="imported-layers-header">
                    <span class="imported-layers-title" data-i18n="imported_layers_title">🗂️ Capas CAD / GeoJSON cargadas</span>
                    <span id="imported-layers-count-stage4" class="imported-layers-badge">0</span>
                  </div>
                  <div id="imported-layers-list-stage4" class="imported-layers-list"></div>
                </div>
              </div>
            </details>

            <div class="nav-step-buttons form-row">
              <button type="button" class="btn btn-outline btn-sm btn-goto-stage" data-target="3" data-i18n="btn_prev_maneuver">◀ Maniobra</button>
              <button type="button" class="btn btn-primary btn-sm btn-goto-stage" data-target="5" data-i18n="btn_next_analysis">5. Análisis ▶</button>
            </div>
          </div>

          <!-- ETAPA 5: ANÁLISIS Y COLISIONES -->
          <div class="stage-section-block" id="stage-block-5" style="display:none;">
            <!-- TARJETA RESUMEN DE RESULTADOS Y DICTAMEN (C1) -->
            <details class="panel-section" open>
              <summary><h2 data-i18n="section_analysis_summary_title">Resumen de resultados y dictamen</h2></summary>
              <div class="section-body">
                <div id="analysis-summary-card" class="analysis-summary-card"></div>
              </div>
            </details>

            <!-- COMPARACIÓN VISUAL A/B DE SIMULACIONES (EV-1) -->
            <details class="panel-section">
              <summary><h2 data-i18n="section_ab_title">Comparación visual A/B (Referencia)</h2></summary>
              <div class="section-body">
                <div style="display:flex;gap:6px;margin-bottom:6px;">
                  <button type="button" id="btn-ab-save-ref" class="btn btn-outline btn-sm" style="flex:1;" data-i18n="btn_ab_save_ref">📌 Fijar referencia (A)</button>
                  <button type="button" id="btn-ab-clear-ref" class="btn btn-outline btn-sm" disabled title="Eliminar envolvente de referencia (A)" data-i18n="btn_ab_clear_ref">🗑️ Limpiar</button>
                </div>
                <label class="layer-check" style="margin-bottom:6px;">
                  <input type="checkbox" id="chk-ab-visible" checked />
                  <span data-i18n="chk_ab_visible">Mostrar envolvente de referencia (A)</span>
                </label>
                <div id="ab-comparison-status" style="font-size:11px;color:var(--text-muted);"></div>
              </div>
            </details>

            <!-- SECCIÓN D2: MARGEN Y OBSTÁCULOS -->
            <details class="panel-section" open>
              <summary><h2 data-i18n="section_d_title">E. Margen y obstáculos viarios</h2></summary>
              <div class="section-body">
                <div class="subtitle-divider" data-i18n="sub_safety_and_obs">Margen de seguridad y obstáculos</div>
                <div class="form-row">
                  <div>
                    <label class="form-label" for="inp-safety-margin" data-i18n="lbl_safety_margin">Margen lateral d<sub>seg</sub> (m)</label>
                    <input type="number" id="inp-safety-margin" value="0.30" step="0.05" min="0.0" max="2.0" />
                  </div>
                  <div style="display:flex;align-items:flex-end;">
                    <button type="button" id="btn-add-obstacle" class="btn btn-outline btn-block" style="margin:0;" data-i18n="btn_add_obstacle">+ Añadir obstáculo</button>
                  </div>
                </div>
                <div style="font-size:10.5px;color:#94a3b8;margin-bottom:5px;" data-i18n="obs_hint">
                  💡 En la vista 2D puede mover un obstáculo manteniendo pulsado Shift + arrastrar.
                </div>
                <div id="obstacles-list" class="obstacle-list"></div>
              </div>
            </details>

            <div class="nav-step-buttons form-row">
              <button type="button" class="btn btn-outline btn-sm btn-goto-stage" data-target="4" data-i18n="btn_prev_sim">◀ Simulación</button>
              <button type="button" class="btn btn-primary btn-sm btn-goto-stage" data-target="6" data-i18n="btn_next_export">6. Exportar ▶</button>
            </div>
          </div>

          <!-- ETAPA 6: INFORMES Y EXPORTACIÓN -->
          <div class="stage-section-block" id="stage-block-6" style="display:none;">
            <!-- SECCIÓN E: INFORMES Y EXPORTACIÓN -->
            <details class="panel-section" open>
              <summary><h2 data-i18n="section_e_title">F. Informes técnicos y exportación CAD</h2></summary>
              <div class="section-body">
                <div class="subsection-title" style="margin-top:0;" data-i18n="diligence_section_title">Diligencia técnica del proyecto</div>
                <div class="form-group">
                  <label class="form-label" for="inp-diligence-author" data-i18n="lbl_diligence_author">Autor del estudio</label>
                  <input type="text" id="inp-diligence-author" placeholder="Nombre y apellidos del técnico" />
                </div>
                <div class="form-row">
                  <div class="form-group">
                    <label class="form-label" for="inp-diligence-collegiate" data-i18n="lbl_diligence_collegiate">Colegiado n.º</label>
                    <input type="text" id="inp-diligence-collegiate" placeholder="N.º colegiado" />
                  </div>
                  <div class="form-group">
                    <label class="form-label" for="inp-diligence-date" data-i18n="lbl_diligence_date">Fecha</label>
                    <input type="text" id="inp-diligence-date" placeholder="Ej. 23/11/2026" />
                  </div>
                </div>
                <div class="form-group" style="margin-bottom:10px;">
                  <label class="form-label" for="inp-diligence-organization" data-i18n="lbl_diligence_organization">Organismo o consultora</label>
                  <input type="text" id="inp-diligence-organization" placeholder="Empresa, consultora u organismo" />
                </div>

                <div style="background:var(--bg-input);border:1px solid var(--border-color);border-radius:6px;padding:7px 9px;margin-bottom:10px;display:flex;flex-direction:column;gap:4px;">
                  <label class="layer-check"><input type="checkbox" id="chk-rep-include-curves" checked /> <span data-i18n="chk_rep_curves">Incluir curvas de telemetría PK</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-rep-include-orthophoto" checked /> <span data-i18n="chk_rep_orthophoto">Incluir lámina con ortofoto (si está activa)</span></label>
                  <label class="layer-check"><input type="checkbox" id="chk-rep-include-normative" checked /> <span data-i18n="chk_rep_normative">Incluir anexo normativo detallado</span></label>
                </div>

                <button type="button" id="btn-export-report-pdf" class="btn btn-primary btn-block" data-i18n="btn_export_pdf">
                  📄 1. Generar informe técnico PDF estructurado
                </button>
                <button type="button" id="btn-export-snapshot" class="btn btn-outline btn-block" data-i18n="btn_export_snapshot">
                  🖼️ 2. Exportación gráfica del visor (PDF / PNG)
                </button>
                <button type="button" id="btn-export-report-md" class="btn btn-outline btn-block" data-i18n="btn_export_md">
                  📝 3. Descargar informe en Markdown (.md)
                </button>
                <div class="form-row" style="margin-top:4px;">
                  <button type="button" id="btn-export-dxf" class="btn btn-outline btn-sm" data-i18n="btn_export_dxf">📐 Descargar DXF (CAD)</button>
                  <button type="button" id="btn-export-svg" class="btn btn-outline btn-sm" data-i18n="btn_export_svg">📏 Descargar SVG a escala</button>
                </div>
                <div class="form-row" style="margin-top:6px;">
                  <button type="button" id="btn-export-session" class="btn btn-outline btn-sm" data-i18n="btn_export_session">💾 Guardar proyecto</button>
                  <button type="button" id="btn-import-session" class="btn btn-outline btn-sm" data-i18n="btn_import_session">📂 Cargar proyecto</button>
                  <input type="file" id="inp-session-file" accept=".json,.turnsim.json" style="display:none;" />
                </div>
              </div>
            </details>

            <div class="nav-step-buttons form-row">
              <button type="button" class="btn btn-outline btn-sm btn-goto-stage" data-target="5" data-i18n="btn_prev_analysis">◀ Análisis</button>
              <button type="button" class="btn btn-primary btn-sm btn-goto-stage" data-target="4" data-i18n="btn_back_viewer">✓ Volver al visor</button>
            </div>
          </div>
        </div>
      </aside>

      <!-- 3. ÁREA CENTRAL DE VISUALIZACIÓN Y TELEMETRÍA -->
      <main class="workspace-main">
        <!-- HUD SUPERIOR FLOTANTE DE VISTAS (EN CABECERA DEL VISOR) -->
        <div class="floating-view-hud">
          <div class="view-mode-tabs">
            <button type="button" class="view-mode-btn active" data-mode="2d" data-i18n="btn_view_2d">Planta 2D</button>
            <button type="button" class="view-mode-btn" data-mode="3d" data-i18n="btn_view_3d">Visor 3D</button>
            <button type="button" class="view-mode-btn" data-mode="split" data-i18n="btn_view_split">Dividida 2D+3D</button>
          </div>
        </div>

        <!-- Contenedor de visores 2D / 3D / Split -->
        <div id="viewports-grid" class="viewports-grid mode-2d" style="position:relative;">
          <!-- Indicador flotante de cálculo cinemático en progreso (UX / anti-incertidumbre) -->
          <div id="calculating-indicator" class="calculating-pill" style="display:none;">
            <span class="calc-spinner"></span>
            <span id="calc-indicator-text" data-i18n="calc_indicator_text">Calculando trayectoria y envolventes de barrido...</span>
          </div>

          <!-- Superposición visual al arrastrar archivos sobre el visor (2D / 3D / Split) -->
          <div id="viewport-drop-overlay" class="viewport-drop-overlay" style="display:none;" aria-hidden="true">
            <div class="viewport-drop-card">
              <div class="viewport-drop-icon">📂</div>
              <div class="viewport-drop-title" data-i18n="viewport_drop_title">Suelte aquí para abrir en TurnSim</div>
              <div class="viewport-drop-hint" data-i18n="viewport_drop_hint">Proyecto de simulación (.turnsim.json), GeoJSON (.geojson) o plano CAD (.dxf)</div>
            </div>
          </div>

          <!-- Panel 2D (Planta técnica principal) -->
          <div id="pane-2d" class="viewport-pane">
            <div class="pane-badge" data-i18n="badge_pane_2d">PLANTA TÉCNICA 2D (MÉTRICA CAD/GIS)</div>
            <div class="pane-toolbar-stack">
              <div class="pane-toolbar">
                <button type="button" id="btn-draw-waypoints" class="btn btn-sm btn-outline" style="background:rgba(15,23,42,0.85);color:#38bdf8;border-color:#0284c7;font-weight:600;" title="Activar trazado / edición interactiva de ruta por puntos de paso (clic en plano para añadir o mover waypoints)" data-i18n="btn_draw_route">✏️ Trazar/Editar ruta</button>
                <button type="button" id="btn-toggle-draw-dir" class="btn btn-sm btn-outline" style="display:none;background:rgba(15,23,42,0.85);color:#38bdf8;border-color:#0284c7;font-weight:600;" title="Alternar sentido de trazado desde el último vértice (Atajo: tecla R)">▶ Avance (D)</button>
                <button type="button" id="btn-toggle-spline-mode" class="btn btn-sm btn-outline" style="background:rgba(15,23,42,0.85);font-size:11px;color:#38bdf8;border-color:#0284c7;" title="Alternar entre Spline CAD continua (sin quiebros en vértices) y Polilínea tradicional con acuerdos fijos">⚡ Spline CAD</button>
                <button type="button" id="btn-clear-path" class="btn btn-sm btn-outline" style="background:rgba(15,23,42,0.85);color:#f87171;border-color:#ef4444;" title="Borrar el trazado del vehículo y reiniciar la maniobra para empezar de nuevo" data-i18n="btn_clear_path">🗑️ Borrar trazado</button>
                <button type="button" id="btn-measure-tool" class="btn btn-sm btn-outline" style="background:rgba(15,23,42,0.85);" title="Activar herramienta para medir distancias métricas en planta (clic en P1 y clic en P2, con snap automático)" data-i18n="btn_measure">📏 Medir distancia</button>
                <button type="button" id="btn-clear-measure" class="btn btn-sm btn-outline" style="background:rgba(15,23,42,0.85);display:none;" title="Borrar cota medida (Esc)">✕</button>
                <button type="button" id="btn-fit-2d" class="btn btn-sm btn-outline" style="background:rgba(15,23,42,0.85);" data-i18n="btn_fit_2d">⊡ Encuadrar 2D</button>
                <button type="button" id="btn-fit-traj-2d" class="btn btn-sm btn-outline" style="background:rgba(15,23,42,0.85);" title="Hacer zoom extensión a las capas de trayectoria y envolvente del vehículo" data-i18n="btn_fit_traj_2d" data-i18n-title="btn_fit_traj_title">🎯 Encuadrar trayectoria</button>
              </div>
              <span id="measure-result-pill" class="measure-result-floating" style="display:none;"></span>
            </div>

            <canvas id="canvas-2d"></canvas>
            <div id="wp-context-menu" class="wp-context-menu" style="display:none;"></div>
          </div>

          <!-- Panel 3D (Three.js complementario) -->
          <div id="pane-3d" class="viewport-pane">
            <div class="pane-badge" data-i18n="badge_pane_3d">PERSPECTIVA 3D SINCRONIZADA (THREE.JS)</div>
            <div class="pane-toolbar-stack">
              <div class="pane-toolbar">
                <button type="button" id="btn-follow-3d" class="btn btn-sm btn-outline" style="background:var(--bg-overlay);" title="Seguir suavemente al vehículo durante la simulación" data-i18n="btn_follow_3d">🎥 Seguir vehículo</button>
                <button type="button" id="btn-iso-3d" class="btn btn-sm btn-outline" style="background:var(--bg-overlay);" title="Vista isométrica oblicua 3D" data-i18n="btn_iso_3d">📐 Isométrica</button>
                <button type="button" id="btn-top-3d" class="btn btn-sm btn-outline" style="background:var(--bg-overlay);" title="Vista cenital ortogonal 3D" data-i18n="btn_top_3d">🛰️ Cenital</button>
                <button type="button" id="btn-fit-3d" class="btn btn-sm btn-outline" style="background:var(--bg-overlay);" data-i18n="btn_fit_3d">⊡ Encuadrar 3D</button>
                <button type="button" id="btn-fit-traj-3d" class="btn btn-sm btn-outline" style="background:var(--bg-overlay);" title="Hacer zoom extensión a las capas de trayectoria y envolvente del vehículo" data-i18n="btn_fit_traj_3d" data-i18n-title="btn_fit_traj_title">🎯 Encuadrar trayectoria</button>
              </div>
            </div>
            <div id="container-3d" style="width:100%;height:100%;"></div>
          </div>

          <!-- Leyenda interactiva superpuesta en el visor -->
          <details class="viewport-legend">
            <summary data-i18n="legend_title">📋 Leyenda de líneas y barrido</summary>
            <div class="legend-body">
              <div class="legend-section-title">Áreas y contornos de barrido</div>
              <div class="legend-item">
                <span class="legend-swatch swatch-envelope"></span>
                <span><strong>Envolvente física de barrido:</strong> área máxima ocupada por la carrocería (tractora + semirremolque).</span>
              </div>
              <div class="legend-item">
                <span class="legend-swatch swatch-margin"></span>
                <span><strong>Margen de seguridad (d<sub>seg</sub>):</strong> banda perimetral de resguardo lateral alrededor de la envolvente.</span>
              </div>
              <div class="legend-item">
                <span class="legend-swatch swatch-ghost"></span>
                <span><strong>Siluetas de paso:</strong> contornos del vehículo muestreados a intervalos a lo largo de la maniobra.</span>
              </div>

              <div class="legend-section-title">Trayectorias de ejes y articulación</div>
              <div class="legend-item">
                <span class="legend-swatch"><span class="swatch-line swatch-front-axle"></span></span>
                <span><strong>Eje directriz delantero:</strong> centro del eje delantero direccionable de la tractora.</span>
              </div>
              <div class="legend-item">
                <span class="legend-swatch"><span class="swatch-line swatch-rear-axle"></span></span>
                <span><strong>Eje motriz de referencia (P<sub>ref</sub>):</strong> centro del eje trasero motriz de la tractora.</span>
              </div>
              <div class="legend-item">
                <span class="legend-swatch"><span class="swatch-line swatch-hitch"></span></span>
                <span><strong>Quinta rueda (Kingpin):</strong> trayectoria del pivote de acoplamiento tractora-semirremolque.</span>
              </div>
              <div class="legend-item">
                <span class="legend-swatch"><span class="swatch-line swatch-trailer-axle"></span></span>
                <span><strong>Centro del trídem del semirremolque:</strong> trayectoria tractriz del eje central trasero (arrastre interior).</span>
              </div>

              <div class="legend-section-title">Huellas de neumáticos y acotaciones</div>
              <div class="legend-item">
                <span class="legend-swatch"><span class="swatch-line swatch-wheel-tractor"></span></span>
                <span><strong>Huellas de ruedas (tractora):</strong> rodadura individual izquierda y derecha de los ejes de la tractora.</span>
              </div>
              <div class="legend-item">
                <span class="legend-swatch"><span class="swatch-line swatch-wheel-trailer"></span></span>
                <span><strong>Huellas de ruedas (semirremolque):</strong> rodadura exterior izquierda y derecha del grupo trídem.</span>
              </div>
              <div class="legend-item">
                <span class="legend-swatch"><span class="swatch-line swatch-dim"></span></span>
                <span><strong>Cotas de anchura barrida:</strong> secciones transversales de ancho de barrido en curva.</span>
              </div>
              <div class="legend-item">
                <span class="legend-swatch"><span class="swatch-line swatch-clearance"></span></span>
                <span><strong>Vector de holgura mínima:</strong> distancia libre crítica entre vehículo y obstáculo viario.</span>
              </div>
            </div>
          </details>
        </div>

        <!-- Panel de Curvas de Telemetría a lo largo del recorrido PK (UX-09) -->
        <div id="panel-pk-curves" class="panel-pk-curves collapsed">
          <div class="pk-curves-header">
            <div class="pk-curves-title">
              <span data-i18n="curves_panel_title">📈 Curvas de telemetría a lo largo del recorrido (PK)</span>
            </div>
            <div class="pk-curves-legend">
              <div class="pk-legend-item">
                <span class="pk-legend-line pk-legend-steer"></span>
                <span data-i18n="curves_steer_label">Ángulo de dirección δ(s)</span>
              </div>
              <div id="pk-legend-artic-item" class="pk-legend-item">
                <span class="pk-legend-line pk-legend-artic"></span>
                <span data-i18n="curves_artic_label">Ángulo de articulación γ(s)</span>
              </div>
              <div id="pk-legend-alerts-item" class="pk-legend-item" style="display:none;">
                <span class="pk-legend-alert-dot"></span>
                <span data-i18n="curves_alerts_label">Alertas</span>
              </div>
              <button type="button" id="btn-close-curves" class="btn btn-sm btn-outline" style="padding:1px 6px;margin-left:8px;" title="Cerrar panel de curvas de telemetría">✕</button>
            </div>
          </div>
          <div id="pk-curves-svg-container" class="pk-curves-svg-container" title="Haga clic en cualquier punto de la curva para situar la simulación en ese PK"></div>
        </div>

        <!-- CÁPSULA FLOTANTE DE SIMULACIÓN Y TELEMETRÍA (BARRA INFERIOR) -->
        <footer class="bottom-timeline-bar simulation-capsule">
          <button type="button" id="btn-play-toggle" class="btn btn-primary btn-sm btn-play-capsule" data-i18n="btn_play">▶ Reproducir</button>
          <button type="button" id="btn-play-reset" class="btn btn-outline btn-sm" data-i18n="btn_reset_timeline">⏮ Inicio</button>
          <button type="button" id="btn-toggle-curves" class="btn btn-outline btn-sm" title="Mostrar u ocultar curvas de telemetría a lo largo del recorrido (PK)" data-i18n="btn_toggle_curves">📈 Curvas de telemetría</button>
          <select id="sel-play-speed" style="width:74px;" title="Velocidad de reproducción">
            <option value="0.5">0.5x</option>
            <option value="1" selected>1.0x</option>
            <option value="2">2.0x</option>
            <option value="4">4.0x</option>
          </select>
          <div class="capsule-slider-wrap">
            <input type="range" id="slider-timeline" class="timeline-slider capsule-track" min="0" max="100" value="0" />
            <div id="timeline-interference-markers" class="timeline-interference-markers" aria-label="Marcadores de interferencias"></div>
          </div>
          <div id="timeline-readout" class="timeline-readout-capsule">
            PK 0.00 m
          </div>
          <span id="timeline-live-alert" class="timeline-live-alert" style="display:none;"></span>

          <!-- Microindicadores de telemetría en vivo -->
          <div class="capsule-kpis">
            <div class="kpi-micro"><span data-i18n="kpi_short_swept" style="color:inherit;font-weight:inherit;">Barrido:</span> <span id="kpi-swept-width">—</span></div>
            <div class="kpi-micro" style="display:none;"><span data-i18n="kpi_short_dist" style="color:inherit;font-weight:inherit;">Recorrido:</span> <span id="kpi-total-dist">—</span></div>
            <div class="kpi-micro">δ: <span id="kpi-max-steer">—</span></div>
            <div class="kpi-micro">γ: <span id="kpi-max-artic">—</span></div>
            <div class="kpi-micro warn"><span data-i18n="kpi_short_clearance" style="color:inherit;font-weight:inherit;">Holgura:</span> <span id="kpi-min-clearance">—</span></div>
          </div>
        </footer>

        <!-- BARRA DE ESTADO CAD INFERIOR -->
        <footer class="cad-statusbar">
          <div id="cad-cursor-coords" class="cad-coords">COORD: X = 0.00 m | Y = 0.00 m | Z = 0.00 m</div>
          <div class="cad-flags">
            <button type="button" id="cad-flag-snap" class="cad-flag-pill cad-flag-btn on" title="Activar o desactivar ajuste magnético (snap) a vértices y ejes">🧲 SNAP [ON]</button>
            <button type="button" id="cad-flag-grid" class="cad-flag-pill cad-flag-btn on" title="Mostrar u ocultar cuadrícula métrica">▦ REJILLA [5m]</button>
            <span id="cad-flag-scale" class="cad-flag-pill" title="Escala aproximada actual del visor 2D (96 DPI)">ESCALA 1:210</span>
            <span id="cad-flag-norm" class="cad-flag-pill ok" title="Cumplimiento de gálibos y maniobra (Directiva 96/53/CE / RD 2822/1998)">✓ DIRECTIVA 96/53/CE</span>
          </div>
        </footer>
      </main>
    </div>
  </div>

  <!-- Modal de Configuración y Búsqueda de Ortofotografía Aérea PNOA (IGN) -->
  <dialog id="modal-pnoa-config" class="modal-dialog-large" style="display:none;position:fixed;inset:0;margin:auto;max-width:620px;max-height:85vh;overflow-y:auto;background:var(--bg-panel);color:var(--text-main);border:1px solid var(--border-color);border-radius:8px;padding:22px;box-shadow:var(--shadow-panel);z-index:9999;">
    <div style="display:flex;justify-content:space-between;align-items:center;border-bottom:1px solid var(--border-color);padding-bottom:12px;margin-bottom:14px;">
      <h2 style="margin:0;font-size:16px;color:var(--accent-cyan);font-weight:700;" data-i18n="dialog_pnoa_title">🛰️ Capa de ortofotografías aéreas PNOA (IGN)</h2>
      <button type="button" id="btn-close-pnoa-modal" class="btn btn-sm btn-outline" aria-label="Cerrar modal">✕</button>
    </div>
    <div style="line-height:1.5;font-size:12px;color:var(--text-secondary);">
      <p style="margin-top:0;margin-bottom:12px;">
        Visualice ortofotografías aéreas de alta resolución del <strong>Plan Nacional de Ortofotografía Aérea (PNOA)</strong> provistas por el Instituto Geográfico Nacional (IGN) y dibuje la ruta del vehículo pesado directamente sobre la infraestructura real.
      </p>

      <!-- Activar / Desactivar y Opacidad -->
      <div style="background:var(--bg-card);border:1px solid var(--border-color);border-radius:6px;padding:10px 14px;margin-bottom:12px;display:flex;flex-direction:column;gap:8px;">
        <label style="display:flex;align-items:center;gap:8px;cursor:pointer;font-weight:600;color:var(--text-main);">
          <input type="checkbox" id="modal-chk-pnoa-active" />
          <span>Activar capa de ortofotografía PNOA</span>
        </label>
        <div>
          <label class="form-label" for="slider-pnoa-opacity" style="display:flex;justify-content:space-between;">
            <span>Opacidad de la imagen aérea:</span>
            <strong id="lbl-pnoa-opacity-val" style="color:#38bdf8;">80%</strong>
          </label>
          <input type="range" id="slider-pnoa-opacity" min="10" max="100" step="5" value="80" style="width:100%;accent-color:#0284c7;" />
        </div>
      </div>

      <!-- Buscador Geográfico -->
      <div style="background:var(--bg-card);border:1px solid var(--border-color);border-radius:6px;padding:10px 14px;margin-bottom:12px;">
        <label class="form-label" for="inp-pnoa-search">Buscar municipio, glorieta o polígono industrial en España:</label>
        <div style="display:flex;gap:6px;margin-top:4px;">
          <input type="text" id="inp-pnoa-search" placeholder="Ej. Alcalá de Henares, M-40, Mercamadrid, Plaza Zaragoza..." style="flex:1;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:5px 8px;color:var(--text-main);font-size:11.5px;" />
          <button type="button" id="btn-pnoa-search" class="btn btn-primary btn-sm">🔍 Buscar</button>
        </div>
        <div id="pnoa-search-status" style="font-size:11px;min-height:16px;margin-top:5px;"></div>
      </div>

      <!-- Ubicaciones de prueba rápida -->
      <div style="background:var(--bg-card);border:1px solid var(--border-color);border-radius:6px;padding:10px 14px;margin-bottom:12px;">
        <div class="form-label">Ubicaciones de prueba rápida en España (1 clic):</div>
        <div style="display:flex;flex-wrap:wrap;gap:6px;margin-top:6px;">
          <button type="button" class="btn btn-outline btn-sm btn-pnoa-preset" data-lat="40.3872" data-lon="-3.8785" data-zone="30" data-x="425420" data-y="4471080" data-name="Madrid — Glorieta M-501 (Boadilla)">🔘 Madrid (Glorieta M-501)</button>
          <button type="button" class="btn btn-outline btn-sm btn-pnoa-preset" data-lat="41.6455" data-lon="-1.0028" data-zone="30" data-x="666270" data-y="4612340" data-name="Zaragoza — PLAZA Logística">🔘 Zaragoza (PLAZA Logística)</button>
          <button type="button" class="btn btn-outline btn-sm btn-pnoa-preset" data-lat="39.4312" data-lon="-0.3340" data-zone="30" data-x="729510" data-y="4368140" data-name="Valencia — Acceso ZAL Portuaria">🔘 Valencia (Acceso ZAL)</button>
          <button type="button" class="btn btn-outline btn-sm btn-pnoa-preset" data-lat="41.3250" data-lon="2.1245" data-zone="31" data-x="426740" data-y="4575190" data-name="Barcelona — ZAL Prat">🔘 Barcelona (ZAL Prat)</button>
          <button type="button" class="btn btn-outline btn-sm btn-pnoa-preset" data-lat="37.4085" data-lon="-6.0020" data-zone="30" data-x="765450" data-y="4144670" data-name="Sevilla — Glorieta Cartuja">🔘 Sevilla (Glorieta Cartuja)</button>
        </div>
      </div>

      <!-- Coordenadas avanzadas (Lat/Lon o UTM) -->
      <details style="background:var(--bg-card);border:1px solid var(--border-color);border-radius:6px;padding:8px 12px;margin-bottom:14px;">
        <summary style="cursor:pointer;font-weight:600;color:var(--accent-cyan);font-size:11.5px;">Ajuste manual de coordenadas (Geográficas / UTM ETRS89)</summary>
        <div style="margin-top:8px;">
          <div class="form-row" style="margin-bottom:6px;">
            <div>
              <label class="form-label" for="inp-pnoa-lat">Latitud WGS84 (°)</label>
              <input type="number" step="0.0001" id="inp-pnoa-lat" value="40.3872" style="width:100%;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:4px;color:var(--text-main);" />
            </div>
            <div>
              <label class="form-label" for="inp-pnoa-lon">Longitud WGS84 (°)</label>
              <input type="number" step="0.0001" id="inp-pnoa-lon" value="-3.8785" style="width:100%;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:4px;color:var(--text-main);" />
            </div>
          </div>
          <div class="form-row" style="margin-bottom:6px;">
            <div>
              <label class="form-label" for="inp-pnoa-utmx">UTM ETRS89 X (m)</label>
              <input type="number" step="1" id="inp-pnoa-utmx" value="425420" style="width:100%;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:4px;color:var(--text-main);" />
            </div>
            <div>
              <label class="form-label" for="inp-pnoa-utmy">UTM ETRS89 Y (m)</label>
              <input type="number" step="1" id="inp-pnoa-utmy" value="4471080" style="width:100%;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:4px;color:var(--text-main);" />
            </div>
            <div style="max-width:80px;">
              <label class="form-label" for="sel-pnoa-huso">Huso</label>
              <select id="sel-pnoa-huso" style="width:100%;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:4px;color:var(--text-main);">
                <option value="28">28</option>
                <option value="29">29</option>
                <option value="30" selected>30</option>
                <option value="31">31</option>
              </select>
            </div>
          </div>
          <div style="display:flex;justify-content:flex-end;margin-top:6px;">
            <button type="button" id="btn-pnoa-apply-coords" class="btn btn-outline btn-sm">Aplicar coordenadas</button>
          </div>
        </div>
      </details>

      <div style="display:flex;justify-content:space-between;align-items:center;border-top:1px solid #334155;padding-top:12px;">
        <button type="button" id="btn-pnoa-recenter-view" class="btn btn-outline btn-sm" title="Centrar el visor en el origen (0,0) de la imagen aérea">⊡ Centrar visor en origen</button>
        <button type="button" id="btn-pnoa-save-close" class="btn btn-primary btn-sm">Aceptar y ver ortofoto</button>
      </div>
    </div>
  </dialog>

  <!-- Modal de Configuración de Capa de Ortoimagen por Servicio XYZ (WebODM / TMS) -->
  <dialog id="modal-xyz-config" class="modal-dialog-large" style="position:fixed;inset:0;margin:auto;max-width:640px;max-height:86vh;overflow-y:auto;background:var(--bg-panel);color:var(--text-main);border:1px solid var(--border-color);border-radius:8px;padding:22px;box-shadow:var(--shadow-panel);z-index:9999;">
    <div style="display:flex;justify-content:space-between;align-items:center;border-bottom:1px solid var(--border-color);padding-bottom:10px;margin-bottom:14px;">
      <h2 style="margin:0;font-size:16px;color:var(--accent-cyan);font-weight:700;" data-i18n="dialog_xyz_title">🛰️ Servicio XYZ — Ortoimagen WebODM / Teselas EPSG:3857</h2>
      <button type="button" id="btn-close-xyz-modal" class="btn btn-sm btn-outline" aria-label="Cerrar modal">✕</button>
    </div>

    <div style="font-size:12.5px;line-height:1.5;color:var(--text-secondary);">
      <p style="margin-top:0;margin-bottom:12px;color:#94a3b8;">
        Cargue una ortoimagen aérea procedente de cualquier servidor de teselas XYZ/TMS en proyección Web Mercator (EPSG:3857).
      </p>

      <div style="display:flex;gap:16px;align-items:center;background:var(--bg-card);padding:10px 12px;border-radius:6px;margin-bottom:14px;border:1px solid var(--border-color);">
        <label style="display:flex;align-items:center;gap:8px;font-weight:600;color:var(--text-main);cursor:pointer;flex:1;">
          <input type="checkbox" id="modal-chk-xyz-active" />
          <span>Activar capa Servicio XYZ</span>
        </label>
        <div style="flex:1;">
          <label class="form-label" for="slider-xyz-opacity" style="display:flex;justify-content:space-between;">
            <span>Opacidad</span>
            <strong id="lbl-xyz-opacity-val" style="color:#38bdf8;">90%</strong>
          </label>
          <input type="range" id="slider-xyz-opacity" min="10" max="100" step="5" value="90" style="width:100%;accent-color:#0284c7;" />
        </div>
      </div>

      <div style="background:var(--bg-card);padding:12px;border-radius:6px;margin-bottom:14px;border:1px solid var(--border-color);">
        <label class="form-label" for="inp-xyz-url" style="font-weight:600;color:var(--text-main);">URL de plantilla de teselas (<code>{z}/{x}/{y}</code>):</label>
        <div style="display:flex;gap:8px;margin-top:4px;">
          <input type="url" id="inp-xyz-url" style="flex:1;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:6px 8px;color:var(--text-main);font-size:11.5px;font-family:monospace;" spellcheck="false" />
          <button type="button" id="btn-xyz-detect" class="btn btn-primary btn-sm" title="Consultar tiles.json de WebODM para extraer bounds, centro y zoom">🔎 Detectar</button>
        </div>
        <div id="xyz-detect-status" style="font-size:11px;min-height:18px;margin-top:6px;color:var(--text-muted);"></div>

        <div style="margin-top:10px;">
          <label class="form-label" for="inp-xyz-token">Token / JWT WebODM (opcional, solo proyectos privados):</label>
          <input type="password" id="inp-xyz-token" style="width:100%;box-sizing:border-box;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:5px 8px;color:var(--text-main);font-size:11.5px;font-family:monospace;" autocomplete="off" />
        </div>
      </div>

      <details style="background:var(--bg-card);padding:10px 12px;border-radius:6px;margin-bottom:14px;border:1px solid var(--border-color);">
        <summary style="cursor:pointer;font-weight:600;color:var(--text-secondary);font-size:12px;">Parámetros avanzados (Esquema, rango de zoom y etiqueta)</summary>
        <div style="margin-top:10px;display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;">
          <div>
            <label class="form-label" for="sel-xyz-scheme">Esquema de filas Y</label>
            <select id="sel-xyz-scheme" style="width:100%;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:5px;color:var(--text-main);font-size:11.5px;">
              <option value="xyz">XYZ estándar (WebODM / OSM)</option>
              <option value="tms">TMS invertido (-y)</option>
            </select>
          </div>
          <div>
            <label class="form-label" for="inp-xyz-minzoom">Zoom mínimo</label>
            <input type="number" id="inp-xyz-minzoom" min="0" max="24" value="12" style="width:100%;box-sizing:border-box;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:5px;color:var(--text-main);font-size:11.5px;" />
          </div>
          <div>
            <label class="form-label" for="inp-xyz-maxzoom">Zoom máximo (overzoom > máx)</label>
            <input type="number" id="inp-xyz-maxzoom" min="0" max="24" value="22" style="width:100%;box-sizing:border-box;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:5px;color:var(--text-main);font-size:11.5px;" />
          </div>
        </div>
        <div style="margin-top:8px;">
          <label class="form-label" for="inp-xyz-attribution">Etiqueta en visor</label>
          <input type="text" id="inp-xyz-attribution" value="Servicio XYZ / WebODM" style="width:100%;box-sizing:border-box;background:var(--bg-input);border:1px solid var(--border-color);border-radius:4px;padding:5px 8px;color:var(--text-main);font-size:11.5px;" />
        </div>
      </details>

      <div style="display:flex;justify-content:space-between;align-items:center;border-top:1px solid #334155;padding-top:12px;">
        <button type="button" id="btn-xyz-recenter" class="btn btn-outline btn-sm" title="Centrar el visor en la extensión de la ortoimagen XYZ">⊡ Centrar en ortoimagen</button>
        <div style="display:flex;gap:8px;">
          <button type="button" id="btn-xyz-apply" class="btn btn-primary btn-sm">Aplicar y activar</button>
        </div>
      </div>
    </div>
  </dialog>

  <!-- Modal accesible de Guía Técnica, Metodología y Normativa (SEO-03) -->
  <dialog id="modal-methodology" class="modal-dialog-large" style="display:none;position:fixed;inset:0;margin:auto;max-width:860px;max-height:85vh;overflow-y:auto;background:var(--bg-panel);color:var(--text-main);border:1px solid var(--border-color);border-radius:8px;padding:24px;box-shadow:var(--shadow-panel);z-index:9999;">
    <div style="display:flex;justify-content:space-between;align-items:center;border-bottom:1px solid var(--border-color);padding-bottom:12px;margin-bottom:16px;">
      <h2 style="margin:0;font-size:18px;color:var(--accent-cyan);font-weight:700;" data-i18n="dialog_methodology_title">Guía técnica, metodología cinemática y normativa</h2>
      <button type="button" id="btn-close-methodology" class="btn btn-sm btn-outline" aria-label="Cerrar modal">✕</button>
    </div>
    <article id="methodology-article-es" style="line-height:1.6;font-size:13px;color:var(--text-secondary);">
      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">1. Modelo cinemático de tractriz e integración Runge-Kutta 4 (RK4)</h3>
      <p>TurnSim modela el arrastre cinemático de conjuntos articulados mediante las ecuaciones diferenciales no holónomas de la curva tractriz generalizada. La orientación instantánea de la tractora y la geometría de la quinta rueda definen la trayectoria del kingpin, transmitiendo el arrastre al eje virtual del semirremolque mediante la formulación:</p>
      <p style="font-family:monospace;background:var(--bg-card);padding:8px 12px;border-radius:4px;border-left:3px solid var(--accent-cyan);">dθ_t / ds = -sin(θ_t - θ_tr) / L_t</p>
      <p>La integración espacial a lo largo del recorrido se realiza mediante un esquema numérico Runge-Kutta de 4.º orden (RK4), garantizando una convergencia con tolerancia analítica inferior a 1 mm frente a soluciones infinitesimales continuas.</p>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">2. Directiva Europea 96/53/CE y Reglamento General de Vehículos</h3>
      <p>Conforme a la Directiva 96/53/CE del Consejo de la Unión Europea y el anexo IX del Reglamento General de Vehículos (Real Decreto 2822/1998):</p>
      <ul style="padding-left:20px;">
        <li><strong>Corona circular de giro reglamentaria:</strong> Todo conjunto articulado de hasta 16,50 m debe inscribirse en una corona circular con radio exterior R_ext = 12,50 m sin invasión exterior, manteniendo un radio interior libre mínimo R_int = 5,30 m.</li>
        <li><strong>Anchura máxima barrida:</strong> La anchura total barrida durante el giro de 360° en corona reglamentaria no debe exceder 7,20 m.</li>
        <li><strong>Ángulo de articulación admisible:</strong> Se evalúa el riesgo de tijera (jackknifing) cuando la articulación relativa γ entre tractora y semirremolque se aproxima a los límites geométricos de interferencia de la cabina.</li>
      </ul>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">3. Envolventes de barrido (Swept Path Envelopes) y margen de seguridad</h3>
      <p>La envolvente física de barrido representa la proyección horizontal del área total barrida por las carrocerías de la cabeza tractora y el semirremolque durante la maniobra. Adicionalmente, TurnSim calcula un margen de seguridad paramétrico (por defecto 0,30 m), generando un pasillo de gálibo holgado recomendado en el diseño de accesos viarios, plataformas logísticas y curvas cerradas.</p>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">4. Especificación técnica y catálogo de capas CAD DXF</h3>
      <p>El importador CAD reconoce entidades en archivos DXF (versiones R12 a R2018) y clasifica automáticamente las capas:</p>
      <ul style="padding-left:20px;">
        <li><strong>Eje de trayectoria:</strong> EJE_TRAZADO, TURNSIM_TRAYECTORIA, AXIS, PATH, CENTERLINE.</li>
        <li><strong>Obstáculos y edificación:</strong> EDIFICIOS, MUROS, PILARES, COLUMNAS, VALLADO_PERIMETRAL, FENCE, OBSTACULOS.</li>
        <li><strong>Bordillos y límites de calzada:</strong> CALZADA, VIALES, BORDILLOS, KERB, CURB, ROAD_EDGES.</li>
        <li><strong>Muelles de carga e instalaciones:</strong> MUELLES_CARGA, DOCK, PLATAFORMA.</li>
        <li><strong>Zonas restringidas / peatonales:</strong> PEATONAL, ISLETAS, RESTRICTED, ACERAS.</li>
      </ul>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">5. Significado de los estados, avisos y dictámenes</h3>
      <p>TurnSim clasifica cada interacción y el dictamen global de la maniobra según un orden estricto de gravedad conservadora:</p>
      <ul style="padding-left:20px;">
        <li><strong>Holgura verificada (<code>CLEAR</code> / <code>CONFORME</code>):</strong> No se produce contacto con obstáculos, no se superan los límites de dirección ni de articulación y la distancia mínima al obstáculo más cercano cumple o supera el margen de seguridad configurado (<code>d_mín ≥ margen</code>).</li>
        <li><strong>Margen de seguridad insuficiente (<code>MARGIN_VIOLATION</code>):</strong> No existe choque físico directo, pero la distancia mínima entre el vehículo y el obstáculo es inferior al margen de seguridad fijado (<code>0 &lt; d_mín &lt; margen</code>). Conviene ampliar ligeramente la trayectoria o revisar el obstáculo.</li>
        <li><strong>No evaluable / Límite excedido (<code>NOT_EVALUABLE</code>):</strong> El motor no puede emitir un dictamen concluyente por una de estas dos razones:
          <ul style="padding-left:18px;margin-top:4px;">
            <li><em>Límite cinemático excedido:</em> en algún punto del trazado se supera el ángulo máximo de dirección (<code>δ</code>) o de articulación (<code>γ</code>) del vehículo. Aunque el aviso se muestre junto a la interacción más cercana (con su PK y su holgura real), el exceso puede haberse producido en otro PK anterior o posterior. Revise el control deslizante y las curvas de telemetría para suavizar el radio en ese punto.</li>
            <li><em>Gálibo vertical 3D:</em> el obstáculo requiere comprobar altura libre vertical, análisis que no queda resuelto únicamente con la planta 2D.</li>
          </ul>
        </li>
        <li><strong>Invasión de zona restringida (<code>RESTRICTED_INVASION</code>):</strong> La envolvente del vehículo invade un polígono marcado como zona restringida, peatonal o excluida a la circulación.</li>
        <li><strong>Colisión geométrica (<code>COLLISION</code>):</strong> Existe solape físico directo entre la carrocería de la tractora o del remolque y un obstáculo sólido habilitado.</li>
      </ul>
      <p><strong>Indicador inferior de norma (<code>96/53/CE</code>):</strong> En la barra de estado inferior, el aviso «Fuera de 96/53/CE» indica que la geometría o el giro evaluado sobrepasa alguno de los parámetros de referencia de la corona europea (<code>R_ext = 12,50 m</code>, <code>R_int = 5,30 m</code> o anchura de barrido <code>7,20 m</code>); se refiere a la conformidad reglamentaria del conjunto/maniobra, no necesariamente a un choque.</p>
      <p><strong>Dictámenes técnicos del cuadro normativo del informe (PDF / Markdown):</strong></p>
      <ul style="padding-left:20px;">
        <li><strong><code>PATRÓN OFICIAL</code> / <code>EQUIVALENTE</code>:</strong> Indica si el vehículo analizado es un vehículo patrón oficial de la Norma 3.1-IC (Tabla A3.1) o un modelo comercial/personalizado evaluado frente a los límites equivalentes del RD 2822/1998.</li>
        <li><strong><code>CONFORME</code>:</strong> El criterio evaluado (longitud, anchura, radio mínimo de giro o resguardo frente a obstáculos) cumple el valor prescrito o recomendado.</li>
        <li><strong><code>EXCEDE LÍMITE</code>:</strong> La longitud total o la anchura de carrocería supera el máximo reglamentario del RD 2822/1998 (Anexo IX) para circulación ordinaria.</li>
        <li><strong><code>GIRO CERRADO</code> (amarillo):</strong> El radio mínimo trazado en el eje director delantero (<code>R_f,mín</code>) es inferior al radio mínimo de diseño recomendado por la Guía de Nudos Viarios (OC 32/2012, Tabla 2.3-D). No implica necesariamente colisión ni imposibilidad mecánica si <code>δ</code> y <code>γ</code> permanecen dentro de sus límites, pero advierte de que el giro es más cerrado que el estándar viario y conviene suavizarlo o justificarlo técnicamente (p. ej., maniobra a muy baja velocidad en recinto industrial).</li>
        <li><strong>Dictamen global del ingeniero proyectista:</strong> Solo resulta plenamente <em>viable y conforme</em> cuando se cumplen a la vez las dimensiones legales, el radio mínimo recomendado y la holgura libre frente a obstáculos; en caso contrario, señala <em>observaciones o restricciones</em> para su revisión o justificación en el pliego técnico.</li>
      </ul>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">6. Preguntas frecuentes técnicas (FAQ)</h3>
      <p><strong>¿Requiere conexión a un servidor para procesar planos DXF?</strong> No. El parser DXF, el motor de cálculo cinemático y los algoritmos de detección de colisiones se ejecutan íntegramente en el navegador web (100 % local en cliente), garantizando la total privacidad de planos técnicos e instalaciones industriales.</p>
      <p><strong>¿Qué formatos vectoriales permite exportar?</strong> Informes de auditoría técnica en PDF estructurado, planos vectoriales multicapa en CAD DXF con capas independientes para envolventes y cotas de barrido, e ilustraciones vectoriales SVG a escala métrica 1:1.</p>
    </article>
    <article id="methodology-article-en" style="display:none;line-height:1.6;font-size:13px;color:var(--text-secondary);">
      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">1. Generalized Tractrix Kinematic Model &amp; Runge-Kutta 4 (RK4) Integration</h3>
      <p>TurnSim models articulated vehicle tracking using the non-holonomic differential equations of the generalized tractrix curve. The tractor heading and fifth-wheel geometry define the kingpin path, transmitting drag to the semi-trailer virtual axle via:</p>
      <p style="font-family:monospace;background:var(--bg-card);padding:8px 12px;border-radius:4px;border-left:3px solid var(--accent-cyan);">dθ_t / ds = -sin(θ_t - θ_tr) / L_t</p>
      <p>Spatial integration along the path uses a 4th-order Runge-Kutta (RK4) scheme, ensuring convergence within 1 mm against continuous analytical solutions.</p>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">2. European Directive 96/53/EC &amp; Turning Circle Standards</h3>
      <p>In accordance with EU Council Directive 96/53/EC and Spanish Road Vehicle Regulations (RD 2822/1998 Annex IX):</p>
      <ul style="padding-left:20px;">
        <li><strong>Statutory turning annulus:</strong> Articulated combinations up to 16.50 m must turn within a concentric annulus of outer radius R_ext = 12.50 m and minimum inner radius R_int = 5.30 m without encroachment.</li>
        <li><strong>Maximum swept width:</strong> Total swept width during a 360° statutory turn must not exceed 7.20 m.</li>
        <li><strong>Admissible articulation angle:</strong> Jackknifing risk is evaluated whenever the relative articulation angle γ approaches cab-trailer geometric interference limits.</li>
      </ul>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">3. Swept Path Envelopes &amp; Safety Margin</h3>
      <p>The physical swept envelope represents the horizontal projection of the area swept by both tractor and trailer bodies throughout the maneuver. TurnSim also computes a parametric lateral safety margin (0.30 m by default) for road access, loading docks, and tight curve design.</p>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">4. Technical Specification &amp; CAD DXF Layer Catalog</h3>
      <p>The CAD importer parses DXF entities (R12 through R2018) and automatically classifies layers:</p>
      <ul style="padding-left:20px;">
        <li><strong>Trajectory axis:</strong> EJE_TRAZADO, TURNSIM_TRAYECTORIA, AXIS, PATH, CENTERLINE.</li>
        <li><strong>Obstacles &amp; buildings:</strong> EDIFICIOS, MUROS, PILARES, COLUMNAS, VALLADO_PERIMETRAL, FENCE, OBSTACULOS.</li>
        <li><strong>Curbs &amp; road edges:</strong> CALZADA, VIALES, BORDILLOS, KERB, CURB, ROAD_EDGES.</li>
        <li><strong>Loading docks:</strong> MUELLES_CARGA, DOCK, PLATAFORMA.</li>
        <li><strong>Restricted / pedestrian zones:</strong> PEATONAL, ISLETAS, RESTRICTED, ACERAS.</li>
      </ul>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">5. Meaning of Statuses, Warnings, and Findings</h3>
      <p>TurnSim classifies each obstacle interaction and the overall maneuver verdict using a strict conservative severity order:</p>
      <ul style="padding-left:20px;">
        <li><strong>Verified clearance (<code>CLEAR</code> / <code>COMPLIANT</code>):</strong> No obstacle contact occurs, steering and articulation limits are respected, and minimum clearance meets or exceeds the configured safety margin (<code>d_min ≥ margin</code>).</li>
        <li><strong>Insufficient safety margin (<code>MARGIN_VIOLATION</code>):</strong> There is no direct physical collision, but the minimum distance to an obstacle falls below the configured safety margin (<code>0 &lt; d_min &lt; margin</code>). Consider widening the path slightly or checking the obstacle.</li>
        <li><strong>Not evaluable / Limit exceeded (<code>NOT_EVALUABLE</code>):</strong> The solver cannot issue a conclusive verdict for one of two reasons:
          <ul style="padding-left:18px;margin-top:4px;">
            <li><em>Kinematic limit exceeded:</em> at some station along the path, the vehicle's maximum steering angle (<code>δ</code>) or articulation angle (<code>γ</code>) is exceeded. Even though the message is displayed alongside the closest interaction (with its PK and actual clearance), the exceedance itself may occur at a different PK along the maneuver. Check the timeline slider and telemetry curves to ease the turn radius there.</li>
            <li><em>3D vertical clearance:</em> the obstacle requires checking vertical overhead clearance, which cannot be resolved from the 2D plan alone.</li>
          </ul>
        </li>
        <li><strong>Restricted zone invasion (<code>RESTRICTED_INVASION</code>):</strong> The vehicle envelope encroaches into a polygon marked as a restricted, pedestrian, or no-go zone.</li>
        <li><strong>Geometric collision (<code>COLLISION</code>):</strong> Direct physical overlap occurs between the tractor or trailer body and an enabled solid obstacle.</li>
      </ul>
      <p><strong>Bottom regulatory indicator (<code>96/53/EC</code>):</strong> In the bottom status bar, «Out of 96/53/EC» means the vehicle geometry or evaluated turn exceeds one of the European turning-annulus reference values (<code>R_ext = 12.50 m</code>, <code>R_int = 5.30 m</code>, or swept width <code>7.20 m</code>); it relates to regulatory compliance rather than necessarily indicating a collision.</p>
      <p><strong>Technical verdicts in the report compliance table (PDF / Markdown):</strong></p>
      <ul style="padding-left:20px;">
        <li><strong><code>OFFICIAL PATTERN</code> / <code>EQUIVALENT</code>:</strong> Indicates whether the selected vehicle is an official Norma 3.1-IC design vehicle (Table A3.1) or a commercial/custom model evaluated against equivalent RD 2822/1998 limits.</li>
        <li><strong><code>COMPLIANT</code>:</strong> The evaluated criterion (length, width, minimum turning radius, or obstacle clearance) meets the prescribed or recommended threshold.</li>
        <li><strong><code>EXCEEDS LIMIT</code>:</strong> Total coupled length or body width exceeds the statutory RD 2822/1998 (Annex IX) maximum for standard road circulation.</li>
        <li><strong><code>TIGHT TURN</code> (amber):</strong> The minimum front steering axle radius (<code>R_f,min</code>) is tighter than the design radius recommended by Guía de Nudos Viarios (OC 32/2012, Table 2.3-D). It does not necessarily mean a collision or mechanical impossibility if <code>δ</code> and <code>γ</code> stay within vehicle limits, but warns that the turn is tighter than standard highway geometry and should be widened or technically justified (e.g., low-speed private industrial yard maneuver).</li>
        <li><strong>Project engineer overall verdict:</strong> Marked fully <em>feasible and compliant</em> only when legal dimensions, recommended minimum radius, and obstacle clearances all pass simultaneously; otherwise it flags <em>observations or restrictions</em> for review or technical justification.</li>
      </ul>

      <h3 style="color:#38bdf8;margin-top:16px;margin-bottom:6px;">6. Technical FAQ</h3>
      <p><strong>Does DXF processing require a backend server?</strong> No. The DXF parser, kinematic solver, and collision detector run 100% locally in your browser, keeping industrial and civil engineering drawings completely private.</p>
      <p><strong>Which export formats are supported?</strong> Structured printable/PDF technical audit reports, Markdown reports, multi-layer CAD DXF drawings, and true 1:1 metric scale SVG diagrams.</p>
    </article>
  </dialog>

  <!-- Código completo compilado desde web/js/ para ejecución local sin servidor ni restricciones CORS -->
  <script>
${bundledJs}
  </script>
</body>
</html>
`;

const targets = [
  path.join(WEB_DIR, "index.html"),
  path.join(WEB_DIR, "simulacion_threejs.html"),
  path.join(ROOT_DIR, "simulacion_threejs.html"),
  path.join(ROOT_DIR, "index.html"),
  path.join(ROOT_DIR, "TurnSim_Standalone.html")
];

for (const t of targets) {
  fs.writeFileSync(t, htmlDocument, "utf8");
  console.log(`Generado con éxito: ${path.relative(ROOT_DIR, t)} (${(htmlDocument.length / 1024).toFixed(1)} KB)`);
}
