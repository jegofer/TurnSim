/**
 * Módulo de generación de informes técnicos PDF, exportación gráfica del visor y exportación CAD (DXF / SVG)
 * Cumple el apartado 10 y Fase 7 de PROMT_ORIGINAL.md.
 */

import { computeDerivedVehicleMetrics } from "../models/vehicles.js";
import { getObstacleVertices } from "../engine/collisions.js";

function escapeHTML(str) {
  return String(str ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
}

function fmtNumEs(val, decimals = 2, lang = "es") {
  const num = Number(val);
  if (!Number.isFinite(num)) return "—";
  const str = decimals === null ? String(num) : num.toFixed(decimals);
  return lang === "en" ? str : str.replace(".", ",");
}

function translateReportStatus(status, fallbackLabel, lang = "es") {
  if (lang !== "en") return fallbackLabel || status || "—";
  const enMap = {
    CLEAR: "CLEAR (SAFE CLEARANCE)",
    MARGIN_VIOLATION: "WARNING: SAFETY MARGIN VIOLATION",
    RESTRICTED_INVASION: "INVASION: RESTRICTED / PEDESTRIAN AREA",
    COLLISION: "GEOMETRIC COLLISION DETECTED",
    NOT_EVALUABLE: "NOT EVALUABLE (KINEMATIC LIMIT EXCEEDED)"
  };
  return enMap[status] || fallbackLabel || status || "—";
}

/**
 * Calcula la caja envolvente (bounding box) estricta de la trayectoria de barrido
 * (envolvente, contornos, poligonales de vehículos y trazas) con un margen en metros.
 */
export function isObstacleOpenGeometry(obs) {
  if (!obs) return false;
  return (
    obs.shape === "polyline" ||
    obs.shape === "arc_curb" ||
    obs.type === "road_edge" ||
    obs.type === "boundary" ||
    Boolean(obs.isOpen)
  );
}

function computeTrajectoryBbox(simResult, paddingM = 2.0) {
  let minX = +Infinity;
  let minY = +Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;

  const includePt = (x, y) => {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
  };

  for (const pt of simResult?.envelope || []) includePt(pt[0], pt[1]);
  for (const island of simResult?.envelopePolygons || []) {
    for (const pt of island || []) includePt(pt[0], pt[1]);
  }
  for (const pt of simResult?.leftBoundary || []) includePt(pt[0], pt[1]);
  for (const pt of simResult?.rightBoundary || []) includePt(pt[0], pt[1]);
  for (const s of simResult?.states || []) {
    for (const pt of s.tractorPolygon || []) includePt(pt[0], pt[1]);
    if (Array.isArray(s.trailers) && s.trailers.length > 0) {
      for (const tr of s.trailers) {
        for (const pt of tr.polygon || []) includePt(pt[0], pt[1]);
      }
    } else {
      for (const pt of s.trailerPolygon || []) includePt(pt[0], pt[1]);
    }
  }
  if (simResult?.traces) {
    for (const key of ["tractor_front", "tractor_rear", "hitch", "trailer_rear"]) {
      for (const pt of simResult.traces[key] || []) includePt(pt[0], pt[1]);
    }
  }

  if (!Number.isFinite(minX)) {
    return { minX: -10, minY: -10, maxX: 35, maxY: 35 };
  }

  return {
    minX: minX - paddingM,
    minY: minY - paddingM,
    maxX: maxX + paddingM,
    maxY: maxY + paddingM
  };
}

/**
 * Construye un diagrama vectorial SVG en planta a escala métrica exacta para insertar en el informe técnico PDF
 * o descargar como archivo vectorial independiente.
 */
export function generateSVGDiagram(
  simResult,
  interferenceReport,
  obstacles = [],
  layerVisibility = {},
  cadBackgroundEntities = [],
  options = {}
) {
  const focusOnTrajectory = Boolean(options?.focusOnTrajectory);
  const overviewMode = Boolean(options?.overviewMode);
  const highlightBbox = options?.highlightBbox || null;

  const showCadBackground = layerVisibility.cadBackground !== false;
  const showReferenceAxes = layerVisibility.referenceAxes !== false;
  const referenceAxes = Array.isArray(options?.referenceAxes) ? options.referenceAxes : [];
  const showEnvelope = layerVisibility.envelope !== false;
  const showMargin = layerVisibility.margin !== false;
  const showWheelTraces = !overviewMode && layerVisibility.wheelTraces !== false;
  const showRefTraces = layerVisibility.refTraces !== false;
  const showGhosts = !overviewMode && layerVisibility.ghosts !== false;
  const showObstacles = layerVisibility.obstacles !== false;
  const showDimensions = !overviewMode && layerVisibility.dimensions !== false;

  // Calcular caja envolvente global (bounding box)
  let minX = +Infinity;
  let minY = +Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;

  const includePt = (x, y) => {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
  };

  for (const pt of simResult.envelope || []) includePt(pt[0], pt[1]);
  for (const island of simResult.envelopePolygons || []) {
    for (const pt of island || []) includePt(pt[0], pt[1]);
  }
  for (const pt of simResult.leftBoundary || []) includePt(pt[0], pt[1]);
  for (const pt of simResult.rightBoundary || []) includePt(pt[0], pt[1]);
  for (const s of simResult.states || []) {
    for (const pt of s.tractorPolygon || []) includePt(pt[0], pt[1]);
    if (Array.isArray(s.trailers) && s.trailers.length > 0) {
      for (const tr of s.trailers) {
        for (const pt of tr.polygon || []) includePt(pt[0], pt[1]);
      }
    } else {
      for (const pt of s.trailerPolygon || []) includePt(pt[0], pt[1]);
    }
  }
  if (!focusOnTrajectory) {
    for (const obs of obstacles || []) {
      if (obs.enabled === false) continue;
      for (const pt of getObstacleVertices(obs)) includePt(pt[0], pt[1]);
    }
    if (showCadBackground && cadBackgroundEntities) {
      for (const ent of cadBackgroundEntities) {
        for (const pt of ent.vertices || []) includePt(pt[0], pt[1]);
      }
    }
  }

  if (!Number.isFinite(minX)) {
    minX = -10;
    minY = -10;
    maxX = 35;
    maxY = 35;
  }

  const pad = Number.isFinite(options?.paddingM) ? options.paddingM : (focusOnTrajectory ? 2.0 : 4.0);
  minX -= pad;
  minY -= pad;
  maxX += pad;
  maxY += pad;

  const minSpan = focusOnTrajectory ? 4 : 10;
  const widthM = Math.max(minSpan, maxX - minX);
  const heightM = Math.max(minSpan, maxY - minY);
  const maxDimM = Math.max(widthM, heightM);
  const ovStroke = (base) => (overviewMode ? Math.max(base, maxDimM * 0.0045).toFixed(3) : String(base));

  // En SVG la coordenada Y crece hacia abajo; invertimos Y para mantener +Y hacia arriba (Norte)
  const tx = (x) => (x - minX).toFixed(3);
  const ty = (y) => (maxY - y).toFixed(3);

  const polyToPointsAttr = (pts) => pts.map(([x, y]) => `${tx(x)},${ty(y)}`).join(" ");

  const pathToSvgD = (outer, holes) => {
    if (!outer || outer.length < 3) return "";
    let d = `M ${tx(outer[0][0])} ${ty(outer[0][1])}`;
    for (let i = 1; i < outer.length; i++) {
      d += ` L ${tx(outer[i][0])} ${ty(outer[i][1])}`;
    }
    d += " Z";
    if (holes && holes.length > 0) {
      for (const h of holes) {
        if (!h || h.length < 3) continue;
        d += ` M ${tx(h[0][0])} ${ty(h[0][1])}`;
        for (let j = 1; j < h.length; j++) {
          d += ` L ${tx(h[j][0])} ${ty(h[j][1])}`;
        }
        d += " Z";
      }
    }
    return d;
  };

  const lines = [];
  lines.push(
    `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${widthM.toFixed(3)} ${heightM.toFixed(3)}" width="100%" height="100%" style="background:#f8fafc; border:1px solid #cbd5e1; border-radius:6px;">`
  );

  // Cuadrícula métrica cada 5 m
  lines.push(`  <g id="grid" stroke="#e2e8f0" stroke-width="0.04">`);
  const startGridX = Math.ceil(minX / 5) * 5;
  const startGridY = Math.ceil(minY / 5) * 5;
  for (let gx = startGridX; gx <= maxX; gx += 5) {
    lines.push(`    <line x1="${tx(gx)}" y1="0" x2="${tx(gx)}" y2="${heightM.toFixed(3)}" />`);
  }
  for (let gy = startGridY; gy <= maxY; gy += 5) {
    lines.push(`    <line x1="0" y1="${ty(gy)}" x2="${widthM.toFixed(3)}" y2="${ty(gy)}" />`);
  }
  lines.push(`  </g>`);

  // Ejes de coordenadas origen (0,0)
  if (0 >= minX && 0 <= maxX && 0 >= minY && 0 <= maxY) {
    lines.push(
      `  <g id="origin-axes" stroke="#94a3b8" stroke-width="0.06" stroke-dasharray="0.3 0.2">`,
      `    <line x1="${tx(minX)}" y1="${ty(0)}" x2="${tx(maxX)}" y2="${ty(0)}" />`,
      `    <line x1="${tx(0)}" y1="${ty(minY)}" x2="${tx(0)}" y2="${ty(maxY)}" />`,
      `  </g>`
    );
  }

  // 0. Plano de fondo CAD (referencia territorial / vial)
  if (showCadBackground && cadBackgroundEntities && cadBackgroundEntities.length > 0) {
    lines.push(`  <g id="cad-background">`);
    const cadStrokeW = ovStroke(0.05);
    for (const ent of cadBackgroundEntities) {
      if (!ent.vertices || ent.vertices.length < 2) continue;
      if (ent.closed) {
        lines.push(
          `    <polygon points="${polyToPointsAttr(ent.vertices)}" fill="#e2e8f0" fill-opacity="0.35" stroke="#94a3b8" stroke-width="${cadStrokeW}" />`
        );
      } else {
        lines.push(
          `    <polyline points="${polyToPointsAttr(ent.vertices)}" fill="none" stroke="#94a3b8" stroke-width="${cadStrokeW}" stroke-dasharray="0.25 0.15" />`
        );
      }
    }
    lines.push(`  </g>`);
  }

  // 0.5 Ejes viales de referencia
  if (showReferenceAxes && referenceAxes && referenceAxes.length > 0) {
    lines.push(`  <g id="reference-axes">`);
    const axisStrokeW = ovStroke(0.06);
    for (const ax of referenceAxes) {
      if (!ax.vertices || ax.vertices.length < 2) continue;
      lines.push(
        `    <polyline points="${polyToPointsAttr(ax.vertices)}" fill="none" stroke="#0891b2" stroke-width="${axisStrokeW}" stroke-dasharray="0.60 0.20 0.12 0.20" />`
      );
    }
    lines.push(`  </g>`);
  }

  // 1. Envolvente de margen de seguridad
  if (showMargin) {
    const marginIslands = Array.isArray(simResult.marginEnvelopePolygons) && simResult.marginEnvelopePolygons.length > 0
      ? simResult.marginEnvelopePolygons
      : (simResult.marginEnvelope && simResult.marginEnvelope.length >= 3 ? [simResult.marginEnvelope] : []);
    if (marginIslands.length > 0) {
      const marginD = marginIslands
        .map((isl, idx) => pathToSvgD(isl, idx === 0 ? simResult.marginEnvelopeHoles : []))
        .join(" ");
      lines.push(
        `  <path id="safety-margin-envelope" d="${marginD}" fill="#fef08a" fill-opacity="0.30" fill-rule="evenodd" stroke="#eab308" stroke-width="0.07" stroke-dasharray="0.35 0.20" />`
      );
    } else if (simResult.marginLeftBoundary && simResult.marginRightBoundary) {
      const marginLoop = [
        ...simResult.marginLeftBoundary,
        ...[...simResult.marginRightBoundary].reverse()
      ];
      if (marginLoop.length >= 3) {
        lines.push(
          `  <polygon points="${polyToPointsAttr(marginLoop)}" fill="#fef08a" fill-opacity="0.30" stroke="#eab308" stroke-width="0.07" stroke-dasharray="0.35 0.20" />`
        );
      }
    }
  }

  // 2. Envolvente física de barrido
  if (showEnvelope) {
    const envStrokeW = ovStroke(0.11);
    lines.push(`  <g id="swept-envelope">`);
    const envIslands = Array.isArray(simResult.envelopePolygons) && simResult.envelopePolygons.length > 0
      ? simResult.envelopePolygons
      : (simResult.envelope && simResult.envelope.length >= 3 ? [simResult.envelope] : []);
    if (envIslands.length > 0) {
      const envD = envIslands
        .map((isl, idx) => pathToSvgD(isl, idx === 0 ? simResult.envelopeHoles : []))
        .join(" ");
      lines.push(
        `    <path d="${envD}" fill="#fecaca" fill-opacity="0.35" fill-rule="evenodd" stroke="#dc2626" stroke-width="${envStrokeW}" />`
      );
    } else {
      for (let i = 0; i < simResult.states.length; i += 2) {
        const s = simResult.states[i];
        lines.push(
          `    <polygon points="${polyToPointsAttr(s.tractorPolygon)}" fill="#fecaca" fill-opacity="0.35" stroke="none" />`
        );
        if (Array.isArray(s.trailers) && s.trailers.length > 0) {
          for (const tr of s.trailers) {
            if (tr.polygon) {
              lines.push(
                `    <polygon points="${polyToPointsAttr(tr.polygon)}" fill="#fecaca" fill-opacity="0.35" stroke="none" />`
              );
            }
          }
        } else if (s.trailerPolygon) {
          lines.push(
            `    <polygon points="${polyToPointsAttr(s.trailerPolygon)}" fill="#fecaca" fill-opacity="0.35" stroke="none" />`
          );
        }
      }
      if (simResult.leftBoundary && simResult.leftBoundary.length > 1) {
        lines.push(
          `    <polyline points="${polyToPointsAttr(simResult.leftBoundary)}" fill="none" stroke="#dc2626" stroke-width="${envStrokeW}" />`
        );
      }
      if (simResult.rightBoundary && simResult.rightBoundary.length > 1) {
        lines.push(
          `    <polyline points="${polyToPointsAttr(simResult.rightBoundary)}" fill="none" stroke="#dc2626" stroke-width="${envStrokeW}" />`
        );
      }
    }
    lines.push(`  </g>`);
  }

  // 3. Obstáculos del entorno
  if (showObstacles && obstacles && obstacles.length > 0) {
    const obsOpenW = ovStroke(0.16);
    const obsClosedW = ovStroke(0.12);
    lines.push(`  <g id="obstacles">`);
    for (const obs of obstacles) {
      if (obs.enabled === false) continue;
      const verts = getObstacleVertices(obs);
      const isOpen = isObstacleOpenGeometry(obs);
      const color = obs.color || "#dc2626";
      if (isOpen) {
        lines.push(
          `    <polyline points="${polyToPointsAttr(verts)}" fill="none" stroke="${color}" stroke-width="${obsOpenW}" />`
        );
      } else {
        lines.push(
          `    <polygon points="${polyToPointsAttr(verts)}" fill="${color}" fill-opacity="0.22" stroke="${color}" stroke-width="${obsClosedW}" />`
        );
      }
    }
    lines.push(`  </g>`);
  }

  // 4. Huellas de ruedas (neumáticos)
  if (showWheelTraces && simResult.traces && simResult.traces.wheels) {
    const w = simResult.traces.wheels;
    lines.push(`  <g id="wheel-traces" fill="none" stroke="#64748b" stroke-width="0.04" stroke-dasharray="0.20 0.12">`);
    for (const key of Object.keys(w)) {
      if (
        (key.endsWith("_left") || key.endsWith("_right")) &&
        w[key] &&
        w[key].length > 1
      ) {
        lines.push(`    <polyline points="${polyToPointsAttr(w[key])}" />`);
      }
    }
    lines.push(`  </g>`);
  }

  // 5. Trayectorias de puntos de referencia
  if (showRefTraces && simResult.traces) {
    lines.push(`  <g id="reference-traces" fill="none" stroke-width="0.08">`);
    if (simResult.traces.tractor_front.length > 1) {
      lines.push(
        `    <polyline points="${polyToPointsAttr(simResult.traces.tractor_front)}" stroke="#0284c7" />`
      );
    }
    if (simResult.traces.tractor_rear.length > 1) {
      lines.push(
        `    <polyline points="${polyToPointsAttr(simResult.traces.tractor_rear)}" stroke="#16a34a" stroke-dasharray="0.3 0.15" />`
      );
    }
    if (simResult.traces.hitch.length > 1) {
      lines.push(
        `    <polyline points="${polyToPointsAttr(simResult.traces.hitch)}" stroke="#d97706" />`
      );
    }
    if (simResult.traces.trailer_rear.length > 1) {
      lines.push(
        `    <polyline points="${polyToPointsAttr(simResult.traces.trailer_rear)}" stroke="#9333ea" />`
      );
    }
    lines.push(`  </g>`);
  }

  // 6. Siluetas muestreadas (ghosts)
  if (showGhosts && simResult.ghosts) {
    lines.push(`  <g id="ghosts">`);
    for (let i = 0; i < simResult.ghosts.length; i++) {
      const g = simResult.ghosts[i];
      const isEndpoint = i === 0 || i === simResult.ghosts.length - 1;
      const strokeW = isEndpoint ? "0.09" : "0.045";
      const strokeCol = isEndpoint ? "#0f172a" : "#475569";
      lines.push(
        `    <polygon points="${polyToPointsAttr(g.tractorPolygon)}" fill="none" stroke="${strokeCol}" stroke-width="${strokeW}" />`
      );
      if (Array.isArray(g.trailers) && g.trailers.length > 0) {
        for (const tr of g.trailers) {
          if (tr.polygon) {
            lines.push(
              `    <polygon points="${polyToPointsAttr(tr.polygon)}" fill="none" stroke="${strokeCol}" stroke-width="${strokeW}" stroke-dasharray="${isEndpoint ? "none" : "0.2 0.1"}" />`
            );
          }
        }
      } else if (g.trailerPolygon) {
        lines.push(
          `    <polygon points="${polyToPointsAttr(g.trailerPolygon)}" fill="none" stroke="${strokeCol}" stroke-width="${strokeW}" stroke-dasharray="${isEndpoint ? "none" : "0.2 0.1"}" />`
        );
      }
    }
    lines.push(`  </g>`);
  }

  // 7. Acotaciones de anchura barrida y puntos de interferencia
  if (showDimensions && simResult.dimensions) {
    lines.push(`  <g id="dimensions">`);
    for (const d of simResult.dimensions) {
      const [x1, y1] = d.p1;
      const [x2, y2] = d.p2;
      const mx = 0.5 * (x1 + x2);
      const my = 0.5 * (y1 + y2);
      lines.push(
        `    <line x1="${tx(x1)}" y1="${ty(y1)}" x2="${tx(x2)}" y2="${ty(y2)}" stroke="#b45309" stroke-width="0.09" />`,
        `    <text x="${tx(mx)}" y="${ty(my)}" font-family="sans-serif" font-size="0.65" font-weight="bold" fill="#78350f" text-anchor="middle" dy="-0.2">${d.title}: ${d.val}</text>`
      );
    }
    lines.push(`  </g>`);
  }

  // 7.5 Puntos de alerta e interferencia sobre la planta técnica (solo en vista detalle)
  if (!overviewMode && interferenceReport?.obstacleReports?.length > 0) {
    const activeIncidents = interferenceReport.obstacleReports.filter(
      (r) =>
        (r.status === "COLLISION" || r.status === "RESTRICTED_INVASION" || r.status === "MARGIN_VIOLATION") &&
        (Array.isArray(r.pointOnObstacle) || Array.isArray(r.pointOnVehicle))
    );
    if (activeIncidents.length > 0) {
      const rOuter = Math.max(0.50, Math.min(2.2, maxDimM * 0.018));
      const rInner = rOuter * 0.42;
      const sw = Math.max(0.08, Math.min(0.35, maxDimM * 0.004));
      const fontSize = Math.max(0.70, Math.min(2.4, maxDimM * 0.022));
      lines.push(`  <g id="alert-markers">`);
      for (const r of activeIncidents) {
        const isCol = r.status === "COLLISION" || r.status === "RESTRICTED_INVASION";
        const color = isCol ? "#dc2626" : "#d97706";
        const pVeh = Array.isArray(r.pointOnVehicle) ? r.pointOnVehicle : null;
        const pObs = Array.isArray(r.pointOnObstacle) ? r.pointOnObstacle : null;
        const pt = pObs || pVeh;
        if (!pt) continue;

        if (pVeh && pObs) {
          const distPts = Math.hypot(pVeh[0] - pObs[0], pVeh[1] - pObs[1]);
          if (distPts > 0.05) {
            lines.push(
              `    <line x1="${tx(pVeh[0])}" y1="${ty(pVeh[1])}" x2="${tx(pObs[0])}" y2="${ty(pObs[1])}" stroke="${color}" stroke-width="${(sw * 0.9).toFixed(3)}" stroke-dasharray="${(rOuter * 0.5).toFixed(3)} ${(rOuter * 0.35).toFixed(3)}" />`
            );
          }
        }

        const cx = tx(pt[0]);
        const cy = ty(pt[1]);
        const pkStr = Number.isFinite(r.distAlongPathM) ? `PK ${r.distAlongPathM.toFixed(1)} m` : "";
        const label = pkStr ? `⚠ ${pkStr}` : "⚠";
        lines.push(
          `    <circle cx="${cx}" cy="${cy}" r="${rOuter.toFixed(3)}" fill="#ffffff" fill-opacity="0.75" stroke="${color}" stroke-width="${sw.toFixed(3)}" />`,
          `    <circle cx="${cx}" cy="${cy}" r="${rInner.toFixed(3)}" fill="${color}" />`,
          `    <text x="${(Number(cx) + rOuter * 1.25).toFixed(3)}" y="${(Number(cy) - rOuter * 0.85).toFixed(3)}" font-family="sans-serif" font-size="${fontSize.toFixed(3)}" font-weight="bold" fill="${color}" stroke="#ffffff" stroke-width="${(fontSize * 0.28).toFixed(3)}" paint-order="stroke">${escapeHTML(label)}</text>`
        );
      }
      lines.push(`  </g>`);
    }
  }

  // 8. Barra de escala gráfica y encuadre de detalle en vista general
  if (!overviewMode) {
    const scaleBarLen = widthM >= 10 ? 5 : 2;
    const sbX = minX + Math.min(1.8, widthM * 0.08);
    const sbY = minY + Math.min(1.4, heightM * 0.08);
    lines.push(
      `  <g id="scale-bar">`,
      `    <line x1="${tx(sbX)}" y1="${ty(sbY)}" x2="${tx(sbX + scaleBarLen)}" y2="${ty(sbY)}" stroke="#0f172a" stroke-width="0.12" />`,
      `    <line x1="${tx(sbX)}" y1="${ty(sbY - 0.3)}" x2="${tx(sbX)}" y2="${ty(sbY + 0.3)}" stroke="#0f172a" stroke-width="0.10" />`,
      `    <line x1="${tx(sbX + scaleBarLen)}" y1="${ty(sbY - 0.3)}" x2="${tx(sbX + scaleBarLen)}" y2="${ty(sbY + 0.3)}" stroke="#0f172a" stroke-width="0.10" />`,
      `    <text x="${tx(sbX + scaleBarLen * 0.5)}" y="${ty(sbY + 0.45)}" font-family="sans-serif" font-size="0.65" font-weight="bold" fill="#0f172a" text-anchor="middle">Escala gráfica: ${scaleBarLen},00 m</text>`,
      `  </g>`
    );
  }

  if (highlightBbox && Number.isFinite(highlightBbox.minX) && Number.isFinite(highlightBbox.maxX)) {
    const hx = tx(highlightBbox.minX);
    const hy = ty(highlightBbox.maxY);
    const hw = Math.max(0.5, highlightBbox.maxX - highlightBbox.minX).toFixed(3);
    const hh = Math.max(0.5, highlightBbox.maxY - highlightBbox.minY).toFixed(3);
    const sw = Math.max(0.25, maxDimM * 0.012).toFixed(3);
    const dashA = Math.max(0.6, maxDimM * 0.025).toFixed(3);
    const dashB = Math.max(0.4, maxDimM * 0.015).toFixed(3);
    lines.push(
      `  <g id="detail-viewport-indicator">`,
      `    <rect x="${hx}" y="${hy}" width="${hw}" height="${hh}" fill="#0284c7" fill-opacity="0.12" stroke="#0284c7" stroke-width="${sw}" stroke-dasharray="${dashA} ${dashB}" />`,
      `  </g>`
    );
  }

  lines.push(`</svg>`);
  return lines.join("\n");
}

/**
 * Genera el contenido de un archivo CAD DXF (formato ASCII R12/R2000 universalmente compatible
 * con AutoCAD, Civil 3D, FreeCAD, OpenCAD Studio y QGIS) directamente en el navegador.
 */
export function generateDXFContent(simResult, obstacles = [], cadBackgroundEntities = [], options = {}) {
  const originOffset = options.originOffset || simResult?.originOffset || simResult?.maneuver?.originOffset || null;
  const ox = Number(originOffset?.x || 0);
  const oy = Number(originOffset?.y || 0);

  const lines = [];
  const pushEntityPolylines = (pts, layer, closed = false, color = 7) => {
    if (!pts || pts.length < 2) return;
    let cleanPts = pts;
    if (closed && pts.length > 2) {
      const first = pts[0];
      const last = pts[pts.length - 1];
      if (Math.hypot(last[0] - first[0], last[1] - first[1]) < 1e-6) {
        cleanPts = pts.slice(0, -1);
      }
    }
    if (cleanPts.length < 2) return;
    lines.push("0", "POLYLINE", "8", layer, "62", String(color), "66", "1", "70", closed ? "1" : "0");
    for (const [x, y] of cleanPts) {
      lines.push("0", "VERTEX", "8", layer, "10", (x + ox).toFixed(4), "20", (y + oy).toFixed(4), "30", "0.0");
    }
    lines.push("0", "SEQEND");
  };

  // Cabecera DXF estándar con unidades en metros ($INSUNITS = 6, $MEASUREMENT = 1)
  lines.push(
    "0", "SECTION", "2", "HEADER",
    "9", "$ACADVER", "1", "AC1015",
    "9", "$INSUNITS", "70", "6",
    "9", "$MEASUREMENT", "70", "1",
    "0", "ENDSEC",
    "0", "SECTION", "2", "TABLES",
    "0", "ENDSEC",
    "0", "SECTION", "2", "ENTITIES"
  );

  // Ejes de referencia viales si están presentes
  if (Array.isArray(options.referenceAxes) && options.referenceAxes.length > 0) {
    for (const axis of options.referenceAxes) {
      if (axis && Array.isArray(axis.vertices) && axis.vertices.length >= 2) {
        pushEntityPolylines(axis.vertices, "0_EJES_REFERENCIA", false, 6);
      }
    }
  }

  // 0. Entidades de fondo CAD importadas (conservación para round-trip)
  if (cadBackgroundEntities && cadBackgroundEntities.length > 0) {
    for (const ent of cadBackgroundEntities) {
      if (!ent.vertices || ent.vertices.length < 2) continue;
      const targetLayer = ent.layer ? `CAD_REF_${ent.layer}` : "CAD_REF_FONDO";
      pushEntityPolylines(ent.vertices, targetLayer, Boolean(ent.closed), 8);
    }
  }

  // 1. Bordes de envolvente de barrido (GEOM-02: Polilínea cerrada exacta sin truncamientos, multi-isla)
  const envIslandsDxf = Array.isArray(simResult.envelopePolygons) && simResult.envelopePolygons.length > 0
    ? simResult.envelopePolygons
    : (simResult.envelope && simResult.envelope.length >= 3 ? [simResult.envelope] : []);
  if (envIslandsDxf.length > 0) {
    for (const isl of envIslandsDxf) {
      pushEntityPolylines(isl, "0_BARRIDO_ENVOLVENTE", true, 1);
    }
    if (simResult.envelopeHoles && simResult.envelopeHoles.length > 0) {
      for (const hole of simResult.envelopeHoles) {
        pushEntityPolylines(hole, "0_BARRIDO_ENVOLVENTE", true, 1);
      }
    }
  } else {
    pushEntityPolylines(simResult.leftBoundary, "0_BARRIDO_ENVOLVENTE", false, 1);
    pushEntityPolylines(simResult.rightBoundary, "0_BARRIDO_ENVOLVENTE", false, 1);
  }

  // 2. Margen de seguridad (GEOM-02: Polilínea cerrada con redondeo exacto, multi-isla)
  const marginIslandsDxf = Array.isArray(simResult.marginEnvelopePolygons) && simResult.marginEnvelopePolygons.length > 0
    ? simResult.marginEnvelopePolygons
    : (simResult.marginEnvelope && simResult.marginEnvelope.length >= 3 ? [simResult.marginEnvelope] : []);
  if (marginIslandsDxf.length > 0) {
    for (const isl of marginIslandsDxf) {
      pushEntityPolylines(isl, "0_MARGEN_SEGURIDAD", true, 2);
    }
    if (simResult.marginEnvelopeHoles && simResult.marginEnvelopeHoles.length > 0) {
      for (const hole of simResult.marginEnvelopeHoles) {
        pushEntityPolylines(hole, "0_MARGEN_SEGURIDAD", true, 2);
      }
    }
  } else if (simResult.marginLeftBoundary && simResult.marginRightBoundary) {
    pushEntityPolylines(simResult.marginLeftBoundary, "0_MARGEN_SEGURIDAD", false, 2);
    pushEntityPolylines(simResult.marginRightBoundary, "0_MARGEN_SEGURIDAD", false, 2);
  }

  // 3. Trazas de ejes de referencia y huellas de neumáticos
  if (simResult.traces) {
    pushEntityPolylines(simResult.traces.tractor_front, "0_HUELLA_EJE_DIRECTRIZ", false, 5);
    pushEntityPolylines(simResult.traces.tractor_rear, "0_HUELLA_EJE_REFERENCIA", false, 3);
    pushEntityPolylines(simResult.traces.hitch, "0_HUELLA_QUINTA_RUEDA", false, 2);
    pushEntityPolylines(simResult.traces.trailer_rear, "0_HUELLA_EJE_REMOLQUE", false, 4);
    if (simResult.traces.wheels) {
      for (const key of Object.keys(simResult.traces.wheels)) {
        if (!key.endsWith("_left") && !key.endsWith("_right")) continue;
        const wPts = simResult.traces.wheels[key];
        if (wPts && wPts.length > 1) {
          pushEntityPolylines(wPts, "0_HUELLA_NEUMATICO", false, 8);
        }
      }
    }
  }

  // 4. Siluetas muestreadas (ghosts)
  for (const g of simResult.ghosts || []) {
    pushEntityPolylines(g.tractorPolygon, "0_SILUETAS_VEHICULO", true, 8);
    if (Array.isArray(g.trailers) && g.trailers.length > 0) {
      for (const tr of g.trailers) {
        if (tr.polygon) {
          pushEntityPolylines(tr.polygon, "0_SILUETAS_VEHICULO", true, 8);
        }
      }
    } else if (g.trailerPolygon) {
      pushEntityPolylines(g.trailerPolygon, "0_SILUETAS_VEHICULO", true, 8);
    }
  }

  // 5. Obstáculos
  for (const obs of obstacles || []) {
    if (obs.enabled === false) continue;
    const verts = getObstacleVertices(obs);
    const isOpen = isObstacleOpenGeometry(obs);
    pushEntityPolylines(verts, "0_OBSTACULOS", !isOpen, 1);
  }

  // 6. Acotaciones de anchura barrida
  for (const d of simResult.dimensions || []) {
    pushEntityPolylines([d.p1, d.p2], "0_ACOTACIONES_ANCHURA", false, 2);
    const mx = 0.5 * (d.p1[0] + d.p2[0]) + ox;
    const my = 0.5 * (d.p1[1] + d.p2[1]) + oy;
    lines.push(
      "0",
      "TEXT",
      "8",
      "0_ACOTACIONES_ANCHURA",
      "62",
      "2",
      "10",
      mx.toFixed(4),
      "20",
      my.toFixed(4),
      "30",
      "0.0",
      "40",
      "0.40",
      "1",
      `${d.title}: ${d.val}`
    );
  }

  lines.push("0", "ENDSEC", "0", "EOF");
  return lines.join("\n");
}

/**
 * Evalúa y resume el cumplimiento de las normativas españolas y europeas para el informe técnico (MEJ-04).
 */
export function buildNormativeComplianceSummary({ vehicle, maneuver, simResult, interferenceReport }) {
  const isSpainF = vehicle?.id === "spain_furgon_f";
  const isSpainC = vehicle?.id === "spain_camion_ligero_c";
  const isSpainT = vehicle?.id === "spain_camion_articulado_t";
  const isSpainA = vehicle?.id === "spain_autobus_rigido_a";
  const isRigidVehicle = Boolean(vehicle?.isRigid || vehicle?.hasTrailer === false || !vehicle?.trailer);
  const trailersArr = Array.isArray(vehicle?.trailers) && vehicle.trailers.length > 0
    ? vehicle.trailers
    : vehicle?.trailer
      ? [vehicle.trailer]
      : [];
  const isMultiBody = trailersArr.length > 1;
  const isReefer = Boolean(
    vehicle?.trailer?.isReefer ||
    (Array.isArray(vehicle?.trailers) && vehicle.trailers.some((t) => t?.isReefer))
  );

  let patternCode = "Vehículo comercial / Ficha de fabricante";
  let minNormRf = 10.30; // Camión articulado como referencia más estricta
  let maxPermissibleLength = 16.50; // RD 2822/1998 Anexo IX
  let maxPermissibleWidth = isReefer ? 2.60 : 2.55;

  if (isSpainF) {
    patternCode = "Furgón patrón (F) — Norma 3.1-IC Tabla A3.1";
    minNormRf = 7.50;
    maxPermissibleLength = 12.00;
  } else if (isSpainC) {
    patternCode = "Camión rígido patrón (C) — Norma 3.1-IC Tabla A3.1";
    minNormRf = 9.10;
    maxPermissibleLength = 12.00;
  } else if (isSpainT) {
    patternCode = "Camión articulado patrón (T) — Norma 3.1-IC Tabla A3.1";
    minNormRf = 10.30;
    maxPermissibleLength = 16.50;
  } else if (isSpainA) {
    patternCode = "Autobús rígido 3 ejes patrón (A) — Norma 3.1-IC Tabla A3.1";
    minNormRf = 10.50;
    maxPermissibleLength = 15.00;
  } else if (isRigidVehicle) {
    minNormRf = 9.10;
    maxPermissibleLength = vehicle?.id?.includes("bus") ? 15.00 : 12.00;
  } else if (isMultiBody) {
    const isEms = Boolean(vehicle?.id && (vehicle.id.includes("ems") || vehicle.id.includes("mega")));
    patternCode = isEms ? "Conjunto Euro-Modular EMS (25,25 m)" : "Tren de carretera europeo (18,75 m)";
    maxPermissibleLength = isEms ? 25.25 : 18.75;
  }

  // Comprobar radio de dirección en la maniobra respecto al eje director delantero
  const Lwb = vehicle?.tractor?.wheelbase || 3.90;
  const isFrontRef = maneuver?.steeringReferencePoint === "front_axle";
  let minRfObserved = Infinity;

  for (const seg of (maneuver?.segments || [])) {
    if (seg.type === "arc") {
      const r = Number(seg.radius);
      const rf = isFrontRef ? r : Math.sqrt(r * r + Lwb * Lwb);
      if (rf < minRfObserved) minRfObserved = rf;
    } else if (seg.type === "spline" && Number.isFinite(seg.minRadius)) {
      const r = Number(seg.minRadius);
      const rf = isFrontRef ? r : Math.sqrt(r * r + Lwb * Lwb);
      if (rf < minRfObserved) minRfObserved = rf;
    }
  }

  const hasArcs = Number.isFinite(minRfObserved);
  const radiusCompliant = !hasArcs || minRfObserved >= minNormRf - 0.05;

  // Comprobar gálibos máximos (RD 2822/1998 Anexo IX)
  const metrics = computeDerivedVehicleMetrics(vehicle);
  const totalLength = metrics.totalCoupledLength;
  const maxWidth = Math.max(
    vehicle?.tractor?.width || 0,
    vehicle?.trailer?.width || 0,
    ...trailersArr.map((t) => t?.width || 0)
  );
  const lengthCompliant = totalLength <= maxPermissibleLength + 0.05;
  const widthCompliant = maxWidth <= maxPermissibleWidth + 0.05;

  // Comprobar holguras e interferencias
  const clearanceStatus = interferenceReport ? interferenceReport.globalStatus : "CLEAR";
  const clearanceCompliant = clearanceStatus === "CLEAR";

  return {
    patternCode,
    isStandardSpain: isSpainF || isSpainC || isSpainT || isSpainA,
    minNormRf,
    minRfObserved: hasArcs ? minRfObserved : null,
    hasArcs,
    radiusCompliant,
    totalLength,
    maxPermissibleLength,
    lengthCompliant,
    maxWidth,
    maxPermissibleWidth,
    widthCompliant,
    clearanceStatus,
    clearanceCompliant,
    globalCompliant: radiusCompliant && lengthCompliant && widthCompliant && clearanceStatus === "CLEAR"
  };
}

/**
 * Genera notas interpretativas dinámicas para los dictámenes no conformes o equivalentes
 * del cuadro normativo, explicando su alcance normativo, mecánico y operativo.
 */
function buildNormativeVerdictNotes({ compliance, vehicle, simResult, interferenceReport, lang = "es" }) {
  const isEn = lang === "en";
  const notes = [];
  if (!compliance) return notes;

  if (!compliance.isStandardSpain) {
    notes.push({
      badgeText: isEn ? "EQUIVALENT" : "EQUIVALENTE",
      badgeClass: "MARGIN_VIOLATION",
      label: isEn ? "Design vehicle" : "Vehículo de diseño",
      body: isEn
        ? "The simulated vehicle is a commercial or custom configuration rather than an official Norma 3.1-IC design vehicle (Table A3.1). Its dimensions and swept envelope are evaluated against equivalent statutory limits under RD 2822/1998 and Directive 96/53/EC."
        : "El vehículo analizado corresponde a una configuración comercial o personalizada en lugar de un vehículo patrón oficial de la Norma 3.1-IC (Tabla A3.1). Sus dimensiones y envolvente se evalúan frente a los límites legales equivalentes del Reglamento General de Vehículos (RD 2822/1998) y la Directiva 96/53/CE."
    });
  }

  if (!compliance.lengthCompliant) {
    const lSim = fmtNumEs(compliance.totalLength, 2, lang);
    const lLim = fmtNumEs(compliance.maxPermissibleLength, 2, lang);
    notes.push({
      badgeText: isEn ? "EXCEEDS LIMIT" : "EXCEDE LÍMITE",
      badgeClass: "COLLISION",
      label: isEn ? "Total length" : "Longitud total",
      body: isEn
        ? `Total coupled length (L = ${lSim} m) exceeds the statutory reference maximum (${lLim} m under RD 2822/1998, Annex IX). Circulation on ordinary public roads requires a special transport permit or selecting a shorter vehicle combination.`
        : `La longitud total del conjunto (L = ${lSim} m) supera el límite reglamentario de referencia (${lLim} m según el RD 2822/1998, Anexo IX). Circular por vías públicas ordinarias requiere autorización complementaria de circulación o emplear un conjunto más corto.`
    });
  }

  if (!compliance.widthCompliant) {
    const wSim = fmtNumEs(compliance.maxWidth, 2, lang);
    const wLim = fmtNumEs(compliance.maxPermissibleWidth, 2, lang);
    notes.push({
      badgeText: isEn ? "EXCEEDS LIMIT" : "EXCEDE LÍMITE",
      badgeClass: "COLLISION",
      label: isEn ? "Body width" : "Anchura de carrocería",
      body: isEn
        ? `Maximum body width (W = ${wSim} m) exceeds the ordinary statutory limit (${wLim} m under RD 2822/1998, Annex IX). This requires a special permit and closer verification of lateral clearances in constrained passages.`
        : `La anchura máxima de carrocería (W = ${wSim} m) supera el máximo ordinario permitido (${wLim} m según el RD 2822/1998, Anexo IX). Requiere autorización especial y revisar con detalle los resguardos laterales en pasos estrechos.`
    });
  }

  if (!compliance.radiusCompliant && compliance.hasArcs) {
    const rfSim = fmtNumEs(compliance.minRfObserved, 2, lang);
    const rfLim = fmtNumEs(compliance.minNormRf, 2, lang);
    const maxSteerSim = fmtNumEs(simResult?.summary?.maxSteerAngleDeg ?? 0, 1, lang);
    const maxSteerLim = fmtNumEs(vehicle?.tractor?.maxSteerAngleDeg ?? 40, 0, lang);
    const maxArtSim = fmtNumEs(simResult?.summary?.maxArticulationAngleDeg ?? 0, 1, lang);
    const maxArtLim = fmtNumEs(vehicle?.limits?.maxArticulationAngleDeg ?? 85, 0, lang);
    const kinExceeded = Boolean(simResult?.summary?.anySteerExceeded || simResult?.summary?.anyArticulationExceeded);

    const mechPart = kinExceeded
      ? (isEn
          ? `In addition, the path exceeds the vehicle's mechanical steering or articulation limits (δ_max = ${maxSteerSim}° / ${maxSteerLim}°, γ_max = ${maxArtSim}° / ${maxArtLim}°), so widening the curve radius is mandatory for the maneuver to be physically executable.`
          : `Además, el trazado supera los límites mecánicos de dirección o articulación del vehículo (δ_máx = ${maxSteerSim}° / ${maxSteerLim}°, γ_máx = ${maxArtSim}° / ${maxArtLim}°), por lo que resulta imprescindible ampliar el radio de giro para que la maniobra sea físicamente ejecutable.`)
      : (isEn
          ? `Mechanically, the vehicle can still complete the turn within its steering and articulation limits (δ_max = ${maxSteerSim}° / ${maxSteerLim}°, γ_max = ${maxArtSim}° / ${maxArtLim}°), so it does not imply a collision by itself. Operationally, it involves maneuvering at very low speed with reduced driver margin and higher trailer axle scrub; widening the radius is advised where space allows, or justifying it with reinforced pavement and clear marking.`
          : `Mecánicamente el vehículo puede realizar el giro dentro de sus topes de dirección y articulación (δ_máx = ${maxSteerSim}° / ${maxSteerLim}°, γ_máx = ${maxArtSim}° / ${maxArtLim}°), por lo que no implica colisión por sí mismo. Operativamente supone maniobrar a muy baja velocidad, con menor margen de corrección para el conductor y mayor arrastre lateral de los ejes del remolque; conviene suavizar el radio si el espacio lo permite o justificar la maniobra con firme resistente y balizamiento.`);

    notes.push({
      badgeText: isEn ? "TIGHT TURN" : "GIRO CERRADO",
      badgeClass: "MARGIN_VIOLATION",
      label: isEn ? "Minimum turning radius" : "Radio mínimo de giro",
      body: isEn
        ? `The minimum front steer axle radius (R_f,min = ${rfSim} m) is tighter than the highway design radius recommended by Guía de Nudos Viarios (OC 32/2012, Table 2.3-D: ≥ ${rfLim} m). ${mechPart}`
        : `El radio mínimo trazado en el eje director delantero (R_f,mín = ${rfSim} m) es inferior al radio mínimo de diseño recomendado por la Guía de Nudos Viarios (OC 32/2012, Tabla 2.3-D: ≥ ${rfLim} m). ${mechPart}`
    });
  }

  if (!compliance.clearanceCompliant && interferenceReport) {
    const st = compliance.clearanceStatus;
    const minD = interferenceReport.minClearanceM !== null && interferenceReport.minClearanceM !== undefined
      ? `${fmtNumEs(interferenceReport.minClearanceM, 3, lang)} m`
      : (isEn ? "N/A" : "N/D");
    const marginStr = `${fmtNumEs(interferenceReport.safetyMarginM ?? 0.30, 2, lang)} m`;

    if (st === "COLLISION") {
      notes.push({
        badgeText: isEn ? "COLLISION" : "COLISIÓN",
        badgeClass: "COLLISION",
        label: isEn ? "Obstacle clearance" : "Resguardo a obstáculos",
        body: isEn
          ? `Direct geometric contact occurs between the vehicle body and at least one enabled obstacle (d_min = ${minD}). The maneuver is not feasible as traced and requires modifying the alignment or relocating the obstacle.`
          : `Se produce contacto geométrico directo entre la carrocería del vehículo y al menos un obstáculo habilitado (d_mín = ${minD}). La maniobra no es viable en su trazado actual y exige modificar la trayectoria o desplazar el obstáculo.`
      });
    } else if (st === "RESTRICTED_INVASION") {
      notes.push({
        badgeText: isEn ? "RESTRICTED ZONE" : "ZONA RESTRINGIDA",
        badgeClass: "RESTRICTED_INVASION",
        label: isEn ? "Obstacle clearance" : "Resguardo a obstáculos",
        body: isEn
          ? "The vehicle swept envelope encroaches into an area designated as restricted or excluded from circulation. Adjust the trajectory or verify the boundary of the restricted zone."
          : "La envolvente de barrido invade una zona clasificada como restringida o excluida a la circulación. Es necesario reajustar la trayectoria o revisar la delimitación de dicha zona."
      });
    } else if (st === "MARGIN_VIOLATION") {
      notes.push({
        badgeText: isEn ? "INSUFFICIENT MARGIN" : "MARGEN INSUFICIENTE",
        badgeClass: "MARGIN_VIOLATION",
        label: isEn ? "Obstacle clearance" : "Resguardo a obstáculos",
        body: isEn
          ? `No direct physical contact occurs, but the minimum free clearance (d_min = ${minD}) falls below the configured safety margin (${marginStr}). Increasing lateral clearance is advised to absorb normal driving deviations.`
          : `No existe contacto físico directo, pero la distancia libre mínima (d_mín = ${minD}) queda por debajo del margen de seguridad configurado (${marginStr}). Se aconseja ampliar el resguardo lateral para absorber desviaciones habituales de conducción.`
      });
    } else if (st === "NOT_EVALUABLE") {
      notes.push({
        badgeText: isEn ? "NOT EVALUABLE" : "NO EVALUABLE",
        badgeClass: "NOT_EVALUABLE",
        label: isEn ? "Obstacle clearance" : "Resguardo a obstáculos",
        body: isEn
          ? "Clearance compliance is marked inconclusive because a steering or articulation limit is exceeded somewhere along the path (or an obstacle requires 3D overhead clearance verification). Review the full alignment to remove any kinematic exceedance before validating clearances."
          : "El dictamen de resguardo figura como no concluyente porque en algún punto del recorrido se supera el límite de dirección o articulación del vehículo (o existe un obstáculo que requiere comprobación de gálibo vertical 3D). Conviene revisar el trazado completo para eliminar el exceso cinemático antes de validar las holguras."
      });
    }
  }

  return notes;
}

function generateVehicleSchemaSVG(vehicle, metrics, lang = "es") {
  const isEn = lang === "en";
  const isRigid = Boolean(vehicle?.isRigid || vehicle?.hasTrailer === false || !vehicle?.trailer);
  const tr = vehicle?.tractor || {};
  const tl = vehicle?.trailer || {};

  if (isRigid) {
    return `
      <svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 112" width="100%" style="background:#f8fafc;border:1px solid #cbd5e1;border-radius:5px;margin:6px 0 8px 0;">
        <line x1="20" y1="82" x2="620" y2="82" stroke="#94a3b8" stroke-width="1" />
        <rect x="140" y="26" width="360" height="44" rx="4" fill="#e0f2fe" stroke="#0369a1" stroke-width="1.6" />
        <path d="M445,26 L485,26 L500,48 L500,70 L445,70 Z" fill="#bae6fd" stroke="#0369a1" stroke-width="1.4" />
        <circle cx="215" cy="75" r="9" fill="#ffffff" stroke="#0f172a" stroke-width="2" />
        <circle cx="445" cy="75" r="9" fill="#ffffff" stroke="#0f172a" stroke-width="2" />
        <line x1="215" y1="95" x2="445" y2="95" stroke="#0284c7" stroke-width="1.4" />
        <text x="330" y="106" font-size="10" font-family="monospace" fill="#0369a1" text-anchor="middle" font-weight="700">Lwb = ${fmtNumEs(tr.wheelbase || 0, 2, lang)} m</text>
        <line x1="140" y1="95" x2="215" y2="95" stroke="#475569" stroke-width="1.2" />
        <text x="177" y="106" font-size="9.5" font-family="monospace" fill="#334155" text-anchor="middle">Lro = ${fmtNumEs(tr.rearOverhang || 0, 2, lang)} m</text>
        <line x1="445" y1="95" x2="500" y2="95" stroke="#475569" stroke-width="1.2" />
        <text x="472" y="106" font-size="9.5" font-family="monospace" fill="#334155" text-anchor="middle">Lfo = ${fmtNumEs(tr.frontOverhang || 0, 2, lang)} m</text>
        <line x1="140" y1="15" x2="500" y2="15" stroke="#0f172a" stroke-width="1.3" />
        <text x="320" y="11" font-size="10" font-family="monospace" fill="#0f172a" text-anchor="middle" font-weight="700">Ltotal = ${fmtNumEs(metrics?.totalCoupledLength || 0, 2, lang)} m · W = ${fmtNumEs(tr.width || 0, 2, lang)} m</text>
      </svg>`;
  }

  return `
    <svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 640 116" width="100%" style="background:#f8fafc;border:1px solid #cbd5e1;border-radius:5px;margin:6px 0 8px 0;">
      <line x1="20" y1="84" x2="620" y2="84" stroke="#94a3b8" stroke-width="1" />
      <rect x="64" y="24" width="356" height="44" rx="3" fill="#f1f5f9" stroke="#334155" stroke-width="1.5" />
      <path d="M402,72 L402,60 L465,60 L465,26 L532,26 L556,48 L556,72 Z" fill="#e0f2fe" stroke="#0369a1" stroke-width="1.6" />
      <circle cx="132" cy="77" r="8" fill="#ffffff" stroke="#334155" stroke-width="1.8" />
      <circle cx="154" cy="77" r="8" fill="#ffffff" stroke="#334155" stroke-width="1.8" />
      <circle cx="176" cy="77" r="8" fill="#ffffff" stroke="#334155" stroke-width="1.8" />
      <circle cx="420" cy="77" r="8" fill="#ffffff" stroke="#0369a1" stroke-width="1.8" />
      <circle cx="520" cy="77" r="8" fill="#ffffff" stroke="#0369a1" stroke-width="1.8" />
      <circle cx="406" cy="64" r="3.5" fill="#d97706" />
      <line x1="64" y1="14" x2="556" y2="14" stroke="#0f172a" stroke-width="1.3" />
      <text x="310" y="10" font-size="10" font-family="monospace" fill="#0f172a" text-anchor="middle" font-weight="700">Ltotal = ${fmtNumEs(metrics?.totalCoupledLength || 0, 2, lang)} m (${isEn ? "Coupled" : "Acoplado"})</text>
      <line x1="154" y1="38" x2="406" y2="38" stroke="#64748b" stroke-width="1.1" stroke-dasharray="4 3" />
      <text x="280" y="34" font-size="9.5" font-family="monospace" fill="#334155" text-anchor="middle" font-weight="600">Lt = ${fmtNumEs(tl.wheelbase || 0, 2, lang)} m</text>
      <text x="154" y="56" font-size="9" font-family="monospace" fill="#475569" text-anchor="middle">Wt = ${fmtNumEs(tl.width || 0, 2, lang)} m</text>
      <line x1="420" y1="96" x2="520" y2="96" stroke="#0284c7" stroke-width="1.3" />
      <text x="470" y="108" font-size="9.5" font-family="monospace" fill="#0369a1" text-anchor="middle" font-weight="700">Lwb = ${fmtNumEs(tr.wheelbase || 0, 2, lang)} m</text>
      <text x="406" y="108" font-size="9" font-family="monospace" fill="#b45309" text-anchor="middle">h=${fmtNumEs(tr.hitchOffset || 0, 2, lang)}m</text>
      <text x="154" y="108" font-size="9" font-family="monospace" fill="#475569" text-anchor="middle">Rot = ${fmtNumEs(tl.rearOverhang || 0, 2, lang)} m</text>
    </svg>`;
}

function generatePKCurvesSVG(simResult, vehicle, interferenceReport, lang = "es") {
  const isEn = lang === "en";
  const states = simResult?.states || [];
  if (states.length < 2) return "";

  const getStateDist = (s) => (typeof s.distAlongPathM === "number" ? s.distAlongPathM : (typeof s.dist === "number" ? s.dist : 0));
  const lastDist = getStateDist(states[states.length - 1]);
  const totalDist = Math.max(0.01, simResult.summary?.totalDistanceM || lastDist || 1);
  const hasTrailer = Boolean(vehicle && vehicle.hasTrailer);

  const W = 860;
  const H = 155;
  const padL = 48;
  const padR = 24;
  const padT = 22;
  const padB = 32;
  const plotW = W - padL - padR;
  const plotH = H - padT - padB;

  let maxAngle = 45;
  for (const s of states) {
    if (Math.abs(s.steerAngleDeg) > maxAngle) maxAngle = Math.ceil(Math.abs(s.steerAngleDeg) / 5) * 5;
    if (hasTrailer && Math.abs(s.articulationAngleDeg) > maxAngle) maxAngle = Math.ceil(Math.abs(s.articulationAngleDeg) / 5) * 5;
  }
  maxAngle = Math.max(30, Math.min(85, maxAngle));

  const scaleX = (dist) => padL + (dist / totalDist) * plotW;
  const scaleY = (angle) => padT + plotH / 2 - (angle / maxAngle) * (plotH / 2);

  let gridSvg = `<line x1="${padL}" y1="${padT + plotH / 2}" x2="${padL + plotW}" y2="${padT + plotH / 2}" stroke="#94a3b8" stroke-dasharray="4 3" stroke-width="1" />`;
  gridSvg += `<line x1="${padL}" y1="${padT}" x2="${padL}" y2="${padT + plotH}" stroke="#475569" stroke-width="1.2" />`;
  gridSvg += `<line x1="${padL}" y1="${padT + plotH}" x2="${padL + plotW}" y2="${padT + plotH}" stroke="#475569" stroke-width="1.2" />`;
  gridSvg += `<text x="${padL}" y="${padT - 8}" fill="#0369a1" font-size="10" font-weight="700">${isEn ? "Angle (°)" : "Ángulo (°)"}</text>`;
  gridSvg += `<text x="${padL + plotW}" y="${padT + plotH + 27}" fill="#475569" font-size="9.5" text-anchor="end">${isEn ? "PK / Distance s (m)" : "PK / Distancia s (m)"}</text>`;

  for (const yt of [-maxAngle, -maxAngle / 2, 0, maxAngle / 2, maxAngle]) {
    const y = scaleY(yt);
    gridSvg += `<text x="${padL - 6}" y="${y + 3.5}" fill="#475569" font-size="9.5" text-anchor="end" font-family="monospace">${yt.toFixed(0)}°</text>`;
    if (yt !== 0) {
      gridSvg += `<line x1="${padL}" y1="${y}" x2="${padL + plotW}" y2="${y}" stroke="#e2e8f0" stroke-width="1" />`;
    }
  }

  const niceSteps = [5, 10, 20, 25, 50, 100, 200, 500];
  const xStep = niceSteps.find((st) => (st / totalDist) * plotW >= 55) || 500;
  for (let d = 0; d <= totalDist; d += xStep) {
    const x = scaleX(d);
    gridSvg += `<line x1="${x}" y1="${padT + plotH}" x2="${x}" y2="${padT + plotH + 4}" stroke="#475569" stroke-width="1" />`;
    gridSvg += `<text x="${x}" y="${padT + plotH + 14}" fill="#475569" font-size="9.5" text-anchor="middle" font-family="monospace">${d} m</text>`;
  }

  let steerPath = "";
  let articPath = "";
  for (let i = 0; i < states.length; i++) {
    const st = states[i];
    const x = scaleX(getStateDist(st)).toFixed(1);
    const ySteer = scaleY(st.steerAngleDeg).toFixed(1);
    steerPath += (i === 0 ? `M ${x} ${ySteer}` : ` L ${x} ${ySteer}`);
    if (hasTrailer) {
      const yArtic = scaleY(st.articulationAngleDeg).toFixed(1);
      articPath += (i === 0 ? `M ${x} ${yArtic}` : ` L ${x} ${yArtic}`);
    }
  }

  const reports = interferenceReport?.obstacleReports || [];
  const activeIncidents = reports.filter(
    (r) =>
      (r.status === "COLLISION" || r.status === "RESTRICTED_INVASION" || r.status === "MARGIN_VIOLATION") &&
      Number.isFinite(r.stepIndex)
  );
  let alertsSvg = "";
  for (const r of activeIncidents) {
    const clampedStep = Math.min(states.length - 1, Math.max(0, r.stepIndex));
    const incDist = Number.isFinite(r.distAlongPathM) ? r.distAlongPathM : getStateDist(states[clampedStep]);
    const ax = scaleX(incDist);
    const isCol = r.status === "COLLISION" || r.status === "RESTRICTED_INVASION";
    const color = isCol ? "#dc2626" : "#d97706";
    const bandFill = isCol ? "rgba(220,38,38,0.14)" : "rgba(217,119,6,0.14)";
    alertsSvg += `
      <rect x="${(ax - 4).toFixed(1)}" y="${padT}" width="8" height="${plotH}" fill="${bandFill}" />
      <line x1="${ax.toFixed(1)}" y1="${padT}" x2="${ax.toFixed(1)}" y2="${padT + plotH}" stroke="${color}" stroke-width="1.4" />
      <polygon points="${(ax - 4).toFixed(1)},${padT - 1} ${(ax + 4).toFixed(1)},${padT - 1} ${ax.toFixed(1)},${padT + 5}" fill="${color}" />
    `;
  }

  const legendX = W - padR;
  const legendSvg = `
    <g font-size="9.5" font-family="sans-serif" text-anchor="end">
      <text x="${legendX}" y="14" fill="#0f172a">
        <tspan fill="#0284c7" font-weight="700">━━</tspan> ${isEn ? "Steer δ(s)" : "Dirección δ(s)"}
        ${hasTrailer ? `<tspan dx="10" fill="#d97706" font-weight="700">━━</tspan> ${isEn ? "Artic. γ(s)" : "Articulación γ(s)"}` : ""}
        ${activeIncidents.length > 0 ? `<tspan dx="10" fill="#dc2626" font-weight="700">▼</tspan> ${isEn ? "Alerts" : "Alertas"}` : ""}
      </text>
    </g>
  `;

  return `
    <svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${W} ${H}" width="100%" style="background:#ffffff;border:1px solid #cbd5e1;border-radius:6px;margin:6px 0 8px 0;">
      ${gridSvg}
      ${alertsSvg}
      <path d="${steerPath}" fill="none" stroke="#0284c7" stroke-width="2" />
      ${hasTrailer ? `<path d="${articPath}" fill="none" stroke="#d97706" stroke-width="1.8" />` : ""}
      ${legendSvg}
    </svg>`;
}

/**
 * Genera y abre el Informe Técnico Estructurado Imprimible / PDF (Opción 2 del apartado 10).
 */
export function openStructuredTechnicalReport({
  projectName = "Estudio de viabilidad geométrica y barrido de vehículos pesados",
  scenarioName = "Escenario personalizado",
  vehicle,
  maneuver,
  simResult,
  interferenceReport,
  obstacles,
  layerVisibility,
  cadBackgroundEntities = [],
  referenceAxes = [],
  diligence = {},
  reportOptions = {},
  lang = "es"
}) {
  const isEn = lang === "en";
  const includeCurves = reportOptions?.includeCurves !== false;
  const includeOrthophoto = reportOptions?.includeOrthophoto !== false;
  const includeNormative = reportOptions?.includeNormative !== false;
  const orthophotoDataUrl = reportOptions?.orthophotoDataUrl || "";
  const orthophotoCorsBlocked = Boolean(reportOptions?.orthophotoCorsBlocked);
  const nowStr = new Date().toLocaleString(isEn ? "en-GB" : "es-ES", {
    dateStyle: "long",
    timeStyle: "short"
  });
  const metrics = computeDerivedVehicleMetrics(vehicle);
  const compliance = buildNormativeComplianceSummary({ vehicle, maneuver, simResult, interferenceReport });
  const verdictNotes = buildNormativeVerdictNotes({ compliance, vehicle, simResult, interferenceReport, lang });
  const verdictNotesHtml = verdictNotes.length > 0
    ? `<div style="margin-top:10px; padding:10px 14px; border:1px solid #cbd5e1; background:#f8fafc; border-radius:4px; page-break-inside:avoid;">
        <div style="font-weight:700; color:#334155; font-size:11.5px; margin-bottom:6px;">${isEn ? "Interpretative notes on technical verdicts:" : "Notas interpretativas de los dictámenes:"}</div>
        <ul style="margin:0; padding-left:16px; font-size:10.5px; color:#334155; line-height:1.45;">
          ${verdictNotes.map((n) => `<li style="margin-bottom:5px;"><span class="status-pill status-${escapeHTML(n.badgeClass)}" style="margin-right:5px;">${escapeHTML(n.badgeText)}</span><strong>${escapeHTML(n.label)}:</strong> ${escapeHTML(n.body)}</li>`).join("")}
        </ul>
      </div>`
    : "";
  const detailBbox = computeTrajectoryBbox(simResult, 2.0);
  const svgDiagram = generateSVGDiagram(
    simResult,
    interferenceReport,
    obstacles,
    layerVisibility,
    cadBackgroundEntities,
    { focusOnTrajectory: true, paddingM: 2.0, referenceAxes }
  );
  const overviewSvgDiagram = generateSVGDiagram(
    simResult,
    interferenceReport,
    obstacles,
    { ...layerVisibility, wheelTraces: false, ghosts: false, dimensions: false },
    cadBackgroundEntities,
    { focusOnTrajectory: false, overviewMode: true, highlightBbox: detailBbox, referenceAxes }
  );

  const segmentsRows = (maneuver.segments || [])
    .map((seg, idx) => {
      const dirLabel = seg.direction === -1
        ? (isEn ? "Reverse" : "Marcha atrás (Retroceso)")
        : (isEn ? "Forward (Direct)" : "Avance (Directo)");
      if (seg.type === "straight") {
        return `<tr>
          <td>${idx + 1}</td>
          <td>${isEn ? "Straight" : "Recta"}</td>
          <td>${dirLabel}</td>
          <td>${isEn ? "Length" : "Longitud"} L = ${fmtNumEs(seg.length, 2, lang)} m</td>
          <td>&kappa; = ${fmtNumEs(0, 3, lang)} m<sup>-1</sup> (&delta; = ${fmtNumEs(0, 1, lang)}°)</td>
        </tr>`;
      } else if (seg.type === "spline") {
        const nPts = seg.waypoints ? seg.waypoints.length : (seg.samples ? seg.samples.length : 0);
        const rMinStr = Number.isFinite(seg.minRadius) ? `${fmtNumEs(seg.minRadius, 2, lang)} m` : "—";
        const splLen = Number(seg.length ?? seg.totalLength ?? 0);
        return `<tr>
          <td>${idx + 1}</td>
          <td>${isEn ? "Continuous CAD spline (PCHIP)" : "Spline CAD continua (PCHIP)"}</td>
          <td>${dirLabel}</td>
          <td>${isEn ? "Length" : "Longitud"} L = ${fmtNumEs(splLen, 2, lang)} m (${nPts} waypoints)</td>
          <td>R<sub>${isEn ? "min" : "mín"}</sub> = ${rMinStr}</td>
        </tr>`;
      } else if (seg.type === "clothoid") {
        const lenC = Number(seg.length || 0);
        const k0 = Number(seg.kStart || 0);
        const k1 = Number(seg.kEnd || 0);
        const dK = Math.abs(k1 - k0);
        const paramA = dK > 1e-6 && lenC > 0 ? Math.sqrt(lenC / dK) : Infinity;
        const aStr = Number.isFinite(paramA) ? ` &bull; A = ${fmtNumEs(paramA, 2, lang)} m` : "";
        return `<tr>
          <td>${idx + 1}</td>
          <td>${isEn ? "Clothoid (Euler transition)" : "Clotoide (Transición Euler)"}</td>
          <td>${dirLabel}</td>
          <td>${isEn ? "Length" : "Longitud"} L = ${fmtNumEs(lenC, 2, lang)} m${aStr}</td>
          <td>&kappa;<sub>0</sub> = ${fmtNumEs(k0, 4, lang)} &rarr; &kappa;<sub>1</sub> = ${fmtNumEs(k1, 4, lang)} m<sup>-1</sup></td>
        </tr>`;
      } else {
        const turnDir = seg.angle >= 0 ? (isEn ? "Left (+)" : "Izquierda (+)") : (isEn ? "Right (-)" : "Derecha (-)");
        return `<tr>
          <td>${idx + 1}</td>
          <td>${isEn ? "Circular curve" : "Curva circular"} (${turnDir})</td>
          <td>${dirLabel}</td>
          <td>${isEn ? "Radius" : "Radio"} R<sub>ref</sub> = ${fmtNumEs(seg.radius, 2, lang)} m &bull; ${isEn ? "Angle" : "Ángulo"} &Delta;&theta; = ${fmtNumEs(seg.angle, 1, lang)}°</td>
          <td>&kappa; = ${fmtNumEs(1 / seg.radius, 4, lang)} m<sup>-1</sup></td>
        </tr>`;
      }
    })
    .join("");

  const obstaclesRows =
    interferenceReport && interferenceReport.obstacleReports.length > 0
      ? interferenceReport.obstacleReports
          .map(
            (r) => `<tr>
              <td><strong>${escapeHTML(r.name)}</strong><br><small>${escapeHTML(r.type)}</small></td>
              <td><span class="status-pill status-${escapeHTML(r.status)}">${escapeHTML(translateReportStatus(r.status, r.statusLabel, lang))}</span></td>
              <td>${r.minDistanceM !== null ? `${fmtNumEs(r.minDistanceM, 3, lang)} m` : "N/E"}</td>
              <td>PK ${fmtNumEs(r.distAlongPathM, 2, lang)} m (${escapeHTML(r.part || "—")})</td>
            </tr>`
          )
          .join("")
      : `<tr><td colspan="4">${isEn ? "No active obstacles defined in this scenario." : "No se han definido obstáculos activos en este escenario."}</td></tr>`;

  const safeProjectName = escapeHTML(projectName);
  const safeScenarioName = escapeHTML(scenarioName);
  const rawAuthor = (diligence?.author || "").trim();
  const rawCollegiate = (diligence?.collegiate || "").trim();
  const rawOrganization = (diligence?.organization || "").trim();
  const rawDiligenceDate = (diligence?.date || "").trim();
  const safeAuthor = escapeHTML(rawAuthor);
  const safeCollegiate = escapeHTML(rawCollegiate);
  const safeOrganization = escapeHTML(rawOrganization);
  const safeDiligenceDate = escapeHTML(rawDiligenceDate);

  const diligenceLinesHtml = [
    safeAuthor ? `<strong>${isEn ? "Study author:" : "Autor del estudio:"}</strong> ${safeAuthor}` : "",
    safeCollegiate ? `<strong>${isEn ? "Registration no.:" : "Colegiado n.º:"}</strong> ${safeCollegiate}` : "",
    safeOrganization ? `<strong>${isEn ? "Organization / consultancy:" : "Organismo o consultora:"}</strong> ${safeOrganization}` : ""
  ].filter(Boolean);
  const hasDiligenceTech = diligenceLinesHtml.length > 0;
  const hasSignatureBlock = Boolean(safeDiligenceDate || safeAuthor);
  const diligenceTechCardHtml = hasDiligenceTech
    ? `<div style="border:1px solid #cbd5e1; padding:8px 12px; border-radius:4px; font-size:10.5px;">
      <strong>${isEn ? "Project technical sign-off:" : "Diligencia técnica del proyecto:"}</strong><br>
      ${diligenceLinesHtml.join("<br>\n      ")}
    </div>`
    : "";
  const diligenceSignCardHtml = hasSignatureBlock
    ? `<div style="border:1px solid #cbd5e1; padding:8px 12px; border-radius:4px; font-size:10.5px; text-align:center;">
      <strong>${isEn ? "Conformity date, stamp and signature:" : "Firma, sello y fecha de conformidad:"}</strong>
      ${safeDiligenceDate ? `<br><span style="color:#334155;">${isEn ? "Date:" : "Fecha:"} ${safeDiligenceDate}</span>` : ""}
      <div style="height:26px;"></div>
      <span>${safeAuthor ? `${isEn ? "Signed:" : "Fdo.:"} ${safeAuthor}` : (isEn ? "Signed: ________________________" : "Fdo.: ________________________")}</span>
    </div>`
    : "";
  const diligenceSectionHtml = (hasDiligenceTech || hasSignatureBlock)
    ? `<div class="${hasDiligenceTech && hasSignatureBlock ? "grid-2" : ""}" style="margin-top:14px; page-break-inside:avoid;">
    ${diligenceTechCardHtml}
    ${diligenceSignCardHtml}
  </div>`
    : "";

  const vehicleSchemaSvg = generateVehicleSchemaSVG(vehicle, metrics, lang);
  const pkCurvesSvg = includeCurves ? generatePKCurvesSVG(simResult, vehicle, interferenceReport, lang) : "";

  const globalStatus = interferenceReport ? interferenceReport.globalStatus : "CLEAR";
  const isFail = globalStatus === "COLLISION" || globalStatus === "RESTRICTED_INVASION";
  const isWarn = globalStatus === "MARGIN_VIOLATION" || globalStatus === "NOT_EVALUABLE";
  const execBg = isFail ? "#fef2f2" : isWarn ? "#fffbeb" : "#ecfdf5";
  const execBorder = isFail ? "#dc2626" : isWarn ? "#d97706" : "#16a34a";
  const execTitle = isFail
    ? (isEn ? "FAIL — Geometric interference detected" : "NO APTO — Interferencia geométrica detectada")
    : isWarn
      ? (isEn ? "WARNING — Safety margin or kinematic alert" : "ALERTA — Invasión de margen o límite cinemático")
      : (isEn ? "PASS — Clear swept-path maneuver" : "APTO — Maniobra sin interferencias");
  const critText = interferenceReport?.criticalInteraction
    ? `${escapeHTML(interferenceReport.criticalInteraction.name || "")} (PK ${fmtNumEs(interferenceReport.criticalInteraction.distAlongPathM || 0, 2, lang)} m)`
    : (isEn ? "No critical interaction recorded" : "Sin interacciones críticas registradas");
  const minClrExec = interferenceReport && interferenceReport.minClearanceM !== null
    ? `${fmtNumEs(interferenceReport.minClearanceM, 2, lang)} m`
    : (isEn ? "No obstacles" : "Sin obstáculos");

  const execSummaryHtml = `
    <div style="border:1.5px solid ${execBorder};background:${execBg};border-radius:6px;padding:10px 14px;margin-bottom:12px;page-break-inside:avoid;">
      <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:8px;">
        <strong style="font-size:12.5px;color:#0f172a;">${isEn ? "EXECUTIVE SUMMARY & VERDICT:" : "RESUMEN EJECUTIVO Y DICTAMEN:"} ${execTitle}</strong>
        <span class="status-pill status-${escapeHTML(globalStatus)}">${interferenceReport ? escapeHTML(translateReportStatus(globalStatus, interferenceReport.globalStatusLabel, lang)) : (isEn ? "CLEAR" : "CONFORME")}</span>
      </div>
      <div style="display:grid;grid-template-columns:repeat(5,1fr);gap:8px;margin-bottom:6px;">
        <div style="background:#ffffff;border:1px solid #cbd5e1;border-radius:4px;padding:5px 7px;">
          <div style="font-size:9px;color:#475569;">${isEn ? "Max swept width" : "Ancho máx. barrido"}</div>
          <div style="font-size:12px;font-weight:700;font-family:monospace;color:#0369a1;">${fmtNumEs(simResult.summary.maxSweptWidthM, 2, lang)} m</div>
        </div>
        <div style="background:#ffffff;border:1px solid #cbd5e1;border-radius:4px;padding:5px 7px;">
          <div style="font-size:9px;color:#475569;">${isEn ? "Total distance" : "Recorrido total"}</div>
          <div style="font-size:12px;font-weight:700;font-family:monospace;color:#0f172a;">${fmtNumEs(simResult.summary.totalDistanceM, 2, lang)} m</div>
        </div>
        <div style="background:#ffffff;border:1px solid #cbd5e1;border-radius:4px;padding:5px 7px;">
          <div style="font-size:9px;color:#475569;">${isEn ? "Max steer (δ)" : "Dirección máx. (δ)"}</div>
          <div style="font-size:12px;font-weight:700;font-family:monospace;color:#0f172a;">${fmtNumEs(simResult.summary.maxSteerAngleDeg, 1, lang)}°</div>
        </div>
        <div style="background:#ffffff;border:1px solid #cbd5e1;border-radius:4px;padding:5px 7px;">
          <div style="font-size:9px;color:#475569;">${isEn ? "Max artic. (γ)" : "Articulación máx. (γ)"}</div>
          <div style="font-size:12px;font-weight:700;font-family:monospace;color:#0f172a;">${vehicle?.hasTrailer ? `${fmtNumEs(simResult.summary.maxArticulationAngleDeg, 1, lang)}°` : "N/A"}</div>
        </div>
        <div style="background:#ffffff;border:1px solid #cbd5e1;border-radius:4px;padding:5px 7px;">
          <div style="font-size:9px;color:#475569;">${isEn ? "Min clearance" : "Holgura mínima"}</div>
          <div style="font-size:12px;font-weight:700;font-family:monospace;color:${isFail ? "#dc2626" : isWarn ? "#b45309" : "#15803d"};">${minClrExec}</div>
        </div>
      </div>
      <div style="font-size:10px;color:#334155;">
        <strong>${isEn ? "Critical point:" : "Punto crítico:"}</strong> ${critText} &bull;
        <strong>${isEn ? "96/53/EC & 3.1-IC:" : "Directiva 96/53/CE y 3.1-IC:"}</strong> ${compliance.globalCompliant ? (isEn ? "Compliant" : "Conforme") : (isEn ? "With observations" : "Con observaciones")}
      </div>
    </div>`;

  const orthophotoSectionHtml = includeOrthophoto && orthophotoDataUrl
    ? `<div style="margin-top:12px;page-break-inside:avoid;">
        <h3 style="font-size:12px;margin:0 0 6px 0;color:#0369a1;">${isEn ? "3.1 Georeferenced orthophoto overlay (2D viewport capture)" : "3.1 Lámina complementaria sobre ortofoto aérea (captura del visor 2D)"}</h3>
        <div style="border:1px solid #cbd5e1;border-radius:6px;overflow:hidden;background:#0f172a;text-align:center;">
          <img src="${orthophotoDataUrl}" alt="${isEn ? "2D viewport with orthophoto" : "Vista 2D con ortofoto"}" style="max-width:100%;max-height:320px;object-fit:contain;display:block;margin:0 auto;" />
        </div>
      </div>`
    : (includeOrthophoto && orthophotoCorsBlocked
      ? `<div style="margin-top:8px;padding:6px 10px;background:#fffbeb;border:1px solid #f59e0b;border-radius:4px;font-size:10px;color:#92400e;">${isEn ? "Note: Active external XYZ orthophoto layer could not be embedded due to server CORS restrictions." : "Nota: La capa de ortoimagen XYZ externa activa no pudo incrustarse en el informe por restricciones CORS del servidor de teselas."}</div>`
      : "");

  const mdContent = generateMarkdownTechnicalReport({
    projectName,
    scenarioName,
    vehicle,
    maneuver,
    simResult,
    interferenceReport,
    obstacles,
    diligence,
    reportOptions: { includeNormative },
    lang
  });

  const reportHtml = `<!DOCTYPE html>
<html lang="${isEn ? "en" : "es"}">
<head>
  <meta charset="UTF-8">
  <title>${isEn ? "Swept Path Simulation Technical Report" : "Informe Técnico de Simulación de Barrido"} - ${safeProjectName}</title>
  <style>
    @page { size: A4 portrait; margin: 0; }
    * { box-sizing: border-box; }
    body {
      font-family: 'Segoe UI', system-ui, -apple-system, sans-serif;
      color: #0f172a;
      background: #ffffff;
      margin: 0;
      padding: 18px 26px;
      font-size: 12px;
      line-height: 1.45;
    }
    .no-print-bar {
      display: flex;
      justify-content: space-between;
      align-items: center;
      background: #0f172a;
      color: #f8fafc;
      padding: 10px 18px;
      border-radius: 8px;
      margin-bottom: 18px;
    }
    .no-print-bar button {
      background: #0284c7;
      color: #fff;
      border: none;
      padding: 8px 16px;
      border-radius: 6px;
      font-weight: 600;
      cursor: pointer;
      margin-left: 8px;
    }
    header {
      border-bottom: 2px solid #0f172a;
      padding-bottom: 10px;
      margin-bottom: 14px;
      display: flex;
      justify-content: space-between;
      align-items: flex-end;
    }
    h1 { font-size: 18px; margin: 0 0 4px 0; color: #0f172a; }
    h2 {
      font-size: 13.5px;
      margin: 14px 0 6px 0;
      padding-bottom: 3px;
      border-bottom: 1px solid #cbd5e1;
      color: #0369a1;
      page-break-after: avoid;
    }
    table {
      width: 100%;
      border-collapse: collapse;
      margin-bottom: 10px;
      page-break-inside: avoid;
    }
    th, td {
      border: 1px solid #cbd5e1;
      padding: 5px 8px;
      text-align: left;
      font-size: 11px;
    }
    th { background: #f1f5f9; font-weight: 600; }
    .grid-2 {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 12px;
      page-break-inside: avoid;
    }
    .diagram-wrapper {
      position: relative;
      width: 100%;
      height: 360px;
      margin: 8px 0;
      page-break-inside: avoid;
    }
    .diagram-box {
      width: 100%;
      height: 100%;
    }
    .diagram-overview-inset {
      position: absolute;
      top: 8px;
      left: 8px;
      width: 165px;
      height: 120px;
      background: rgba(255, 255, 255, 0.95);
      border: 1.5px solid #334155;
      border-radius: 5px;
      padding: 3px;
      box-shadow: 0 2px 6px rgba(15, 23, 42, 0.16);
      z-index: 5;
      display: flex;
      flex-direction: column;
      overflow: hidden;
    }
    .diagram-overview-inset .overview-label {
      font-size: 8.5px;
      font-weight: 700;
      color: #0f172a;
      text-transform: uppercase;
      letter-spacing: 0.3px;
      margin-bottom: 2px;
      text-align: center;
      background: #e2e8f0;
      border-radius: 2px;
      padding: 1px 4px;
      flex-shrink: 0;
    }
    .diagram-overview-inset svg {
      flex: 1;
      width: 100%;
      height: 100%;
      border: none !important;
      border-radius: 2px !important;
      min-height: 0;
    }
    .badge-verified {
      display: inline-block;
      padding: 2px 8px;
      border-radius: 4px;
      font-weight: 600;
      font-size: 10.5px;
      background: ${vehicle.verified ? "#dcfce7" : "#fef3c7"};
      color: ${vehicle.verified ? "#166534" : "#92400e"};
      border: 1px solid ${vehicle.verified ? "#86efac" : "#fcd34d"};
    }
    .status-pill {
      display: inline-block;
      padding: 2px 7px;
      border-radius: 4px;
      font-weight: 600;
      font-size: 10.5px;
    }
    .status-CLEAR { background: #dcfce7; color: #166534; }
    .status-MARGIN_VIOLATION { background: #fef3c7; color: #92400e; }
    .status-RESTRICTED_INVASION { background: #ffedd5; color: #9a3412; }
    .status-COLLISION { background: #fee2e2; color: #991b1b; }
    .status-NOT_EVALUABLE { background: #e2e8f0; color: #334155; }
    .warning-box {
      background: #fffbeb;
      border: 1px solid #f59e0b;
      border-left: 4px solid #d97706;
      padding: 8px 12px;
      border-radius: 4px;
      font-size: 11px;
      page-break-inside: avoid;
      margin-top: 10px;
    }
    .print-page-frame {
      width: 100%;
      border-collapse: collapse;
      margin: 0;
      font-size: inherit;
    }
    .print-page-frame > thead > tr > td,
    .print-page-frame > tbody > tr > td,
    .print-page-frame > tfoot > tr > td {
      border: none;
      padding: 0;
      vertical-align: top;
    }
    .print-header-space,
    .print-footer-space {
      display: none;
    }
    @media print {
      .no-print-bar { display: none !important; }
      body { padding: 0 14mm; }
      .print-header-space { display: block; height: 14mm; }
      .print-footer-space { display: block; height: 14mm; }
      h2 { break-after: avoid; page-break-after: avoid; }
    }
  </style>
</head>
<body>
  <div class="no-print-bar">
    <div><strong>${isEn ? "Structured Technical Report Preview (PDF)" : "Vista previa del informe técnico estructurado (PDF)"}</strong> — ${isEn ? "Review the document and click «Print / Save as PDF»." : "Verifique el documento y pulse «Imprimir / Guardar como PDF»."}</div>
    <div>
      <button onclick="window.print()">${isEn ? "Print / Save PDF" : "Imprimir / Guardar PDF"}</button>
      <button onclick="downloadMdReport()" style="background:#059669;">${isEn ? "Download Markdown (.md)" : "Descargar Markdown (.md)"}</button>
      <button onclick="closeReportPreview()" style="background:#475569;">${isEn ? "Close window" : "Cerrar ventana"}</button>
    </div>
  </div>

  <table class="print-page-frame">
    <thead><tr><td><div class="print-header-space"></div></td></tr></thead>
    <tfoot><tr><td><div class="print-footer-space"></div></td></tr></tfoot>
    <tbody><tr><td>

  <header>
    <div>
      <h1>${isEn ? "SWEPT PATH SIMULATION TECHNICAL REPORT" : "INFORME TÉCNICO DE SIMULACIÓN DE TRAYECTORIA DE BARRIDO"}</h1>
      <div><strong>${isEn ? "Project:" : "Proyecto:"}</strong> ${safeProjectName} &bull; <strong>${isEn ? "Scenario:" : "Escenario:"}</strong> ${safeScenarioName}</div>
    </div>
    <div style="text-align:right; font-size:11px;">
      <div><strong>${isEn ? "Date:" : "Fecha:"}</strong> ${nowStr}</div>
      <div><strong>${isEn ? "Kinematic engine:" : "Motor cinemático:"}</strong> ${isEn ? "RK4 differential tractrix" : "Tractriz diferencial RK4"}</div>
      <div><strong>${isEn ? "Generated with:" : "Generado con:"}</strong> TurnSim (OSPA)</div>
    </div>
  </header>

  ${execSummaryHtml}

  <h2>${isEn ? "1. Design vehicle and parameter traceability" : "1. Vehículo de diseño y trazabilidad de parámetros"}</h2>
  ${vehicleSchemaSvg}
  <p style="margin:4px 0 8px 0;">
    <strong>${isEn ? "Selected combination:" : "Conjunto seleccionado:"}</strong> ${vehicle.name} (${vehicle.modelVariant || ""})
    &nbsp;<span class="badge-verified">${vehicle.verificationBadge}</span>
  </p>
  <div class="grid-2">
    <table>
      <thead><tr><th colspan="2">${isEn ? "Tractor unit" : "Cabeza tractora"} (${vehicle.manufacturer})</th></tr></thead>
      <tbody>
        <tr><td>${isEn ? "Wheelbase (L<sub>wb</sub>)" : "Distancia entre ejes (Batalla L<sub>wb</sub>)"}</td><td>${fmtNumEs(vehicle.tractor.wheelbase, 3, lang)} m</td></tr>
        <tr><td>${isEn ? "Front (L<sub>fo</sub>) / rear (L<sub>ro</sub>) overhang" : "Voladizo delantero (L<sub>fo</sub>) / trasero (L<sub>ro</sub>)"}</td><td>${fmtNumEs(vehicle.tractor.frontOverhang, 3, lang)} m / ${fmtNumEs(vehicle.tractor.rearOverhang, 3, lang)} m</td></tr>
        <tr><td>${isEn ? "Tractor length / Width (W)" : "Longitud tractora sola / Anchura (W)"}</td><td>${fmtNumEs(metrics.tractorLength, 3, lang)} m / ${fmtNumEs(vehicle.tractor.width, 3, lang)} m</td></tr>
        <tr><td>${isEn ? "Fifth wheel offset (h ahead of drive axle)" : "Avance quinta rueda (h delante eje motriz)"}</td><td>${vehicle.tractor.hitchOffset >= 0 ? "+" : ""}${fmtNumEs(vehicle.tractor.hitchOffset, 3, lang)} m</td></tr>
        <tr><td>${isEn ? "Min. ref. / kerb / wall radius (R<sub>ref</sub> / R<sub>kerb</sub> / R<sub>wall</sub>)" : "Radio mín. eje ref. (R<sub>ref</sub>) / Rueda (R<sub>rueda,ext</sub>) / Pared (R<sub>barrido,ext</sub>)"}</td><td>${fmtNumEs(metrics.minRefRadius, 2, lang)} m / ${fmtNumEs(metrics.minKerbTurningRadius, 2, lang)} m / ${fmtNumEs(metrics.minWallTurningRadius, 2, lang)} m</td></tr>
      </tbody>
    </table>
    <table>
      <thead><tr><th colspan="2">${vehicle?.trailer ? (isEn ? "Semi-trailer / Trailers and coupled unit" : "Semirremolque / Remolques y conjunto acoplado") : (isEn ? "Vehicle configuration (Rigid unit)" : "Configuración del conjunto (Vehículo rígido)")}</th></tr></thead>
      <tbody>
        ${vehicle?.trailer ? `
          ${(Array.isArray(vehicle.trailers) && vehicle.trailers.length > 0 ? vehicle.trailers : [vehicle.trailer]).map((trDef, idx, arr) => `
            <tr><td>${arr.length > 1 ? `${isEn ? "Towed unit" : "Cuerpo remolcado"} ${idx + 1} — ${isEn ? "Wheelbase" : "Batalla"} (L<sub>t,${idx + 1}</sub>)` : (isEn ? "Kingpin to bogie center (L<sub>t</sub>)" : "Distancia kingpin a centro trídem (L<sub>t</sub>)")}</td><td>${fmtNumEs(trDef.wheelbase || 0, 3, lang)} m (${trDef.axleCount || 1} ${isEn ? "axles" : "ejes"}${trDef.axleSpacing ? `, ${isEn ? "sp." : "sep."} ${fmtNumEs(trDef.axleSpacing, 2, lang)} m` : ""})</td></tr>
            <tr><td>${arr.length > 1 ? `${isEn ? "Unit" : "Cuerpo"} ${idx + 1} — ` : ""}${isEn ? "Front / rear overhang" : "Voladizo delantero / trasero"}</td><td>${fmtNumEs(trDef.frontOverhang || 0, 3, lang)} m / ${fmtNumEs(trDef.rearOverhang || 0, 3, lang)} m</td></tr>
          `).join("")}
          <tr><td>${isEn ? "Trailer(s) length / Width (W<sub>t</sub>)" : "Longitud remolque(s) / Anchura (W<sub>t</sub>)"}</td><td>${fmtNumEs(metrics.trailerLength, 3, lang)} m / ${fmtNumEs(vehicle.trailer.width, 3, lang)} m</td></tr>
          <tr><td><strong>${isEn ? "Total coupled length (L<sub>total</sub>)" : "Longitud total del conjunto acoplado (L<sub>total</sub>)"}</strong></td><td><strong>${fmtNumEs(metrics.totalCoupledLength, 3, lang)} m</strong></td></tr>
          <tr><td>${isEn ? "Kingpin to rear / Front swing radius" : "Distancia kingpin a trasera / Radio barrido frontal"}</td><td>${fmtNumEs(metrics.kingpinToRear, 3, lang)} m / ${fmtNumEs(metrics.frontSwingRadius, 3, lang)} m</td></tr>
        ` : `
          <tr><td>${isEn ? "Body type" : "Tipo de carrocería"}</td><td>${isEn ? "Single-body rigid vehicle (no articulated trailer)" : "Vehículo rígido de cuerpo único (sin remolque articulado)"}</td></tr>
          <tr><td><strong>${isEn ? "Total vehicle length (L<sub>total</sub>)" : "Longitud total del vehículo (L<sub>total</sub>)"}</strong></td><td><strong>${fmtNumEs(metrics.totalCoupledLength, 3, lang)} m</strong></td></tr>
        `}
      </tbody>
    </table>
  </div>
  <div style="font-size:10.5px; color:#334155; margin-bottom:8px;">
    <strong>${isEn ? "Technical sources and confidence level:" : "Fuentes técnicas y nivel de confianza:"}</strong> ${(vehicle.traceability && vehicle.traceability.sources ? vehicle.traceability.sources.join("; ") : (isEn ? "Internal catalog" : "Catálogo interno"))}.
    <em>${(vehicle.traceability && vehicle.traceability.confidence) || ""}</em>
  </div>

  <h2>${isEn ? "2. Maneuver definition and numerical calculation parameters" : "2. Definición de la maniobra y parámetros numéricos de cálculo"}</h2>
  <table>
    <thead>
      <tr><th>${isEn ? "Segment" : "Tramo"}</th><th>${isEn ? "Alignment type" : "Tipo de alineación"}</th><th>${isEn ? "Direction" : "Sentido de marcha"}</th><th>${isEn ? "Segment geometry" : "Geometría del tramo"}</th><th>${isEn ? "Reference curvature" : "Curvatura de referencia"}</th></tr>
    </thead>
    <tbody>${segmentsRows}</tbody>
  </table>
  <table>
    <thead>
      <tr>
        <th>${isEn ? "Initial pose" : "Posición inicial"} (X<sub>0</sub>, Y<sub>0</sub>, &theta;<sub>0</sub>)</th>
        <th>${isEn ? "Total ref. axle path" : "Recorrido total eje ref."}</th>
        <th>${isEn ? "Discretization" : "Discretización"} (&Delta;s / &Delta;&theta;)</th>
        <th>${isEn ? "Est. chordal error" : "Error cordal estimado"}</th>
        <th>${isEn ? "Max. steering" : "Ángulo dirección máx."} (&delta;<sub>${isEn ? "max" : "máx"}</sub>)</th>
        <th>${isEn ? "Max. articulation" : "Ángulo articulación máx."} (&gamma;<sub>${isEn ? "max" : "máx"}</sub>)</th>
        <th>${isEn ? "Max. swept width" : "Anchura máx. barrida"}</th>
      </tr>
    </thead>
    <tbody>
      <tr>
        <td>(${fmtNumEs(maneuver.startPose?.x || 0, 2, lang)} m; ${fmtNumEs(maneuver.startPose?.y || 0, 2, lang)} m; ${fmtNumEs(maneuver.startPose?.headingDeg || 0, 1, lang)}°)</td>
        <td>${fmtNumEs(simResult.summary.totalDistanceM, 2, lang)} m (${simResult.summary.totalStates} ${isEn ? "states" : "estados"})</td>
        <td>${fmtNumEs(simResult.summary.discretization.straightStepM, null, lang)} m / ${fmtNumEs(simResult.summary.discretization.arcStepDeg, null, lang)}° (${simResult.summary.discretization.integrationMethod.toUpperCase()})</td>
        <td>&le; ${fmtNumEs(simResult.summary.discretization.estimatedChordalToleranceM * 1000, 2, lang)} mm</td>
        <td>${fmtNumEs(simResult.summary.maxSteerAngleDeg, 1, lang)}° (${isEn ? "lim." : "lím."} ${fmtNumEs(vehicle.tractor.maxSteerAngleDeg, null, lang)}°)</td>
        <td>${fmtNumEs(simResult.summary.maxArticulationAngleDeg, 1, lang)}° (${isEn ? "lim." : "lím."} ${fmtNumEs(vehicle.limits?.maxArticulationAngleDeg || 85, null, lang)}°)</td>
        <td><strong>${fmtNumEs(simResult.summary.maxSweptWidthM, 2, lang)} m</strong></td>
      </tr>
    </tbody>
  </table>
  ${pkCurvesSvg ? `<div style="page-break-inside:avoid;">
    <h3 style="font-size:12px;margin:8px 0 4px 0;color:#0369a1;">${isEn ? "2.1 Kinematic telemetry curves along path (PK)" : "2.1 Curvas de telemetría cinemática a lo largo del recorrido (PK)"}</h3>
    ${pkCurvesSvg}
  </div>` : ""}

  <h2>${isEn ? "3. Technical plan of trajectory, wheel tracks and swept envelope" : "3. Planta técnica de la trayectoria, huellas de ruedas y envolvente de barrido"}</h2>
  <div class="diagram-wrapper">
    <div class="diagram-overview-inset" title="${isEn ? "General location plan (full reference)" : "Plano general de situación (referencia completa)"}">
      <div class="overview-label">${isEn ? "General plan" : "Situación general"}</div>
      ${overviewSvgDiagram}
    </div>
    <div class="diagram-box">${svgDiagram}</div>
  </div>
  <div style="font-size:10px; color:#475569; display:flex; justify-content:space-between;">
    <span><strong>${isEn ? "Legend:" : "Leyenda:"}</strong> ${isEn ? `Red outline = Physical swept envelope &bull; Yellow band = Safety margin (${fmtNumEs(interferenceReport?.safetyMarginM ?? 0.30, 2, lang)} m) &bull; Blue = Front steer axle &bull; Green = Tractor ref. drive axle &bull; Orange = Fifth wheel &bull; Purple = Semi-trailer bogie center &bull; Dashed gray = Wheel tracks.` : `Contorno rojo = Envolvente física barrida &bull; Banda amarilla = Margen de seguridad (${fmtNumEs(interferenceReport?.safetyMarginM ?? 0.30, 2, lang)} m) &bull; Azul = Eje directriz &bull; Verde = Eje motriz ref. &bull; Naranja = Quinta rueda &bull; Morado = Centro trídem semirremolque &bull; Gris discontinuo = Huellas de ruedas.`}</span>
    <span>${isEn ? "Units: meters (SI)" : "Unidades: metros (SI)"}</span>
  </div>
  ${orthophotoSectionHtml}

  <h2>${isEn ? "4. Obstacle check, minimum clearances and interference verdict" : "4. Comprobación de obstáculos, distancias mínimas y dictamen de interferencias"}</h2>
  <p style="margin:4px 0 6px 0;">
    <strong>${isEn ? "Overall check result:" : "Resultado global de la comprobación:"}</strong>
    <span class="status-pill status-${interferenceReport ? interferenceReport.globalStatus : "CLEAR"}">
      ${interferenceReport ? translateReportStatus(interferenceReport.globalStatus, interferenceReport.globalStatusLabel, lang) : (isEn ? "NO OBSTACLES DEFINED" : "SIN OBSTÁCULOS DEFINIDOS")}
    </span>
    ${interferenceReport && interferenceReport.minClearanceM !== null ? `&nbsp;&bull;&nbsp; <strong>${isEn ? "Minimum clearance recorded:" : "Holgura mínima registrada:"}</strong> ${fmtNumEs(interferenceReport.minClearanceM, 3, lang)} m (${isEn ? "Configured margin:" : "Margen configurado:"} ${fmtNumEs(interferenceReport.safetyMarginM, 2, lang)} m)` : ""}
  </p>
  <table>
    <thead>
      <tr><th>${isEn ? "Obstacle / Road element" : "Obstáculo / Elemento viario"}</th><th>${isEn ? "Check status" : "Estado de comprobación"}</th><th>${isEn ? "Minimum clearance" : "Distancia mínima libre"}</th><th>${isEn ? "Critical maneuver point" : "Punto crítico de la maniobra"}</th></tr>
    </thead>
    <tbody>${obstaclesRows}</tbody>
  </table>

  ${includeNormative ? `<h2>${isEn ? "5. Regulatory compliance justification and verdict (Norma 3.1-IC, Guía de nudos viarios & EU regulations)" : "5. Justificación y dictamen de conformidad normativa (Norma 3.1-IC, Guía de nudos viarios y reglamentación UE)"}</h2>
  <table>
    <thead>
      <tr>
        <th>${isEn ? "Regulatory criterion" : "Criterio de evaluación normativa"}</th>
        <th>${isEn ? "Official reference" : "Referencia oficial"}</th>
        <th>${isEn ? "Prescribed limit" : "Valor prescrito o límite"}</th>
        <th>${isEn ? "Simulated value" : "Valor obtenido en simulación"}</th>
        <th>${isEn ? "Technical verdict" : "Dictamen técnico"}</th>
      </tr>
    </thead>
    <tbody>
      <tr>
        <td><strong>${isEn ? "Design vehicle pattern" : "Vehículo de diseño patrón"}</strong></td>
        <td>Norma 3.1-IC (Tabla A3.1)</td>
        <td>${isEn ? "Regulatory preset" : "Preset reglamentario"}</td>
        <td>${escapeHTML(compliance.patternCode)}</td>
        <td><span class="status-pill status-${compliance.isStandardSpain ? "CLEAR" : "MARGIN_VIOLATION"}">${compliance.isStandardSpain ? (isEn ? "OFFICIAL PATTERN" : "PATRÓN OFICIAL") : (isEn ? "EQUIVALENT" : "EQUIVALENTE")}</span></td>
      </tr>
      <tr>
        <td><strong>${isEn ? "Total coupled length" : "Longitud total del conjunto"}</strong></td>
        <td>RD 2822/1998 Anexo IX</td>
        <td>L &le; ${fmtNumEs(compliance.maxPermissibleLength, 2, lang)} m</td>
        <td>L = ${fmtNumEs(compliance.totalLength, 2, lang)} m</td>
        <td><span class="status-pill status-${compliance.lengthCompliant ? "CLEAR" : "COLLISION"}">${compliance.lengthCompliant ? (isEn ? "COMPLIANT" : "CONFORME") : (isEn ? "EXCEEDS LIMIT" : "EXCEDE LÍMITE")}</span></td>
      </tr>
      <tr>
        <td><strong>${isEn ? "Maximum body width" : "Anchura máxima de carrocería"}</strong></td>
        <td>RD 2822/1998 Anexo IX</td>
        <td>W &le; ${fmtNumEs(compliance.maxPermissibleWidth, 2, lang)} m</td>
        <td>W = ${fmtNumEs(compliance.maxWidth, 2, lang)} m</td>
        <td><span class="status-pill status-${compliance.widthCompliant ? "CLEAR" : "COLLISION"}">${compliance.widthCompliant ? (isEn ? "COMPLIANT" : "CONFORME") : (isEn ? "EXCEEDS LIMIT" : "EXCEDE LÍMITE")}</span></td>
      </tr>
      <tr>
        <td><strong>${isEn ? "Min. front steer axle radius" : "Radio de giro mín. en eje director delantero"}</strong></td>
        <td>Guía Nudos Viarios (Tabla 2.3-D)</td>
        <td>R<sub>f,${isEn ? "min" : "mín"}</sub> &ge; ${fmtNumEs(compliance.minNormRf, 2, lang)} m</td>
        <td>${compliance.hasArcs ? `R<sub>f,${isEn ? "min" : "mín"}</sub> = ${fmtNumEs(compliance.minRfObserved, 2, lang)} m` : (isEn ? "Straight alignment" : "Alineación recta")}</td>
        <td><span class="status-pill status-${compliance.radiusCompliant ? "CLEAR" : "MARGIN_VIOLATION"}">${compliance.radiusCompliant ? (isEn ? "COMPLIANT" : "CONFORME") : (isEn ? "TIGHT TURN" : "GIRO CERRADO")}</span></td>
      </tr>
      <tr>
        <td><strong>${isEn ? "Obstacle clearance and safety margin" : "Resguardo y holgura mínima a obstáculos"}</strong></td>
        <td>Instrucción de Carreteras</td>
        <td>${isEn ? "Clearance" : "Margen libre"} &ge; ${fmtNumEs(interferenceReport?.safetyMarginM ?? 0.30, 2, lang)} m</td>
        <td>d<sub>${isEn ? "min" : "mín"}</sub> = ${interferenceReport && interferenceReport.minClearanceM !== null ? `${fmtNumEs(interferenceReport.minClearanceM, 3, lang)} m` : (isEn ? "No obstacles" : "Sin obstáculos")}</td>
        <td><span class="status-pill status-${compliance.clearanceStatus}">${interferenceReport ? translateReportStatus(interferenceReport.globalStatus, interferenceReport.globalStatusLabel, lang) : (isEn ? "COMPLIANT" : "CONFORME")}</span></td>
      </tr>
    </tbody>
  </table>

  ${verdictNotesHtml}

  <div style="margin-top:12px; padding:10px 14px; border:1px solid #0284c7; background:#f0f9ff; border-radius:4px; page-break-inside:avoid;">
    <div style="font-weight:700; color:#0369a1; font-size:12px; margin-bottom:4px;">${isEn ? "Project engineer overall verdict:" : "Dictamen global del ingeniero proyectista:"}</div>
    <div style="font-size:11px; color:#0f172a;">
      ${compliance.globalCompliant
        ? (isEn
            ? "It is certified that the analyzed maneuver is GEOMETRICALLY FEASIBLE AND COMPLIANT with the geometric design specifications of Norma 3.1-IC and Guía de Nudos Viarios (OC 32/2012), respecting legal swept paths and required roadside clearances."
            : "Se certifica que la maniobra analizada RESULTA GEOMÉTRICAMENTE VIABLE Y CONFORME a las especificaciones de diseño geométrico de la Norma 3.1-IC de Trazado de Carreteras y de la Guía de Nudos Viarios (OC 32/2012) del Ministerio de Transportes, respetando los gálibos legales y las holguras de resguardo viario exigibles.")
        : (isEn
            ? "The analyzed maneuver presents OBSERVATIONS OR RESTRICTIONS regarding curve radii or safety clearances compared to recommended regulatory margins. Reviewing lane widenings and radii is advised."
            : "La maniobra analizada presenta OBSERVACIONES O RESTRICCIONES en radios de curvatura o distancias de seguridad respecto a los márgenes normativos recomendados. Se aconseja revisar los sobreanchos y radios de acuerdo con el pliego técnico.")
      }
    </div>
  </div>` : ""}

  ${diligenceSectionHtml}

  <div class="warning-box">
    <strong>${isEn ? "Technical warnings, assumptions and model limitations (Section 12):" : "Advertencias técnicas, hipótesis y limitaciones del modelo (Apartado 12):"}</strong>
    <ul style="margin:4px 0 0 18px; padding:0;">
      <li>${isEn ? "This report documents a low-speed geometric and kinematic check (v &le; 15 km/h) under zero-sideslip rolling assumptions (extended bicycle model + RK4 differential tractrix)." : "Este informe documenta una comprobación geométrica y cinemática a baja velocidad (v &le; 15 km/h) bajo hipótesis de rodadura sin deslizamiento lateral (modelo de bicicleta extendido + tractriz diferencial RK4)."}</li>
      <li>${isEn ? "Dynamic effects, centrifugal forces, superelevation, tire deflection, suspension roll, road friction and 3D overhead clearances are not modeled." : "No se modelan efectos dinámicos, fuerzas centrífugas, peraltes, deformación de neumáticos, balanceo de suspensión, adherencia ni gálibos aéreos tridimensionales."}</li>
      <li>${vehicle.verified
        ? (isEn ? "Chassis parameters come from manufacturer datasheets; exact fifth-wheel position and steering lock limits must be verified on the specific fleet." : "Los parámetros del chasis proceden de fichas técnicas de fabricante; la posición exacta de la quinta rueda y el ángulo límite de dirección deben verificarse con la flota específica.")
        : (isEn ? "WARNING: A PROVISIONAL or custom vehicle profile was used; this result is NOT valid to certify a real maneuver." : "ATENCIÓN: Se ha utilizado un perfil de vehículo PROVISIONAL o personalizado; este resultado NO es válido para certificar una maniobra real.")}</li>
      <li>${isEn ? "This simulation is a road design support tool and does not replace professional engineering supervision or on-site checks." : "Esta simulación es una herramienta de apoyo al diseño viario y no sustituye la supervisión facultativa ni las comprobaciones in situ."}</li>
    </ul>
  </div>

  <div style="margin-top:12px; padding-top:6px; border-top:1px solid #cbd5e1; font-size:10px; color:#475569; text-align:right;">
    ${isEn ? "Document generated with <strong>TurnSim</strong> &mdash; Open Swept Path Analyzer (OSPA)" : "Documento generado con <strong>TurnSim</strong> &mdash; Open Swept Path Analyzer (OSPA)"}
  </div>
    </td></tr></tbody>
  </table>

  \x3Cscript>
    function closeReportPreview() {
      if (window.parent && window.parent !== window) {
        window.parent.postMessage({ type: "turnsim-close-report" }, "*");
        return;
      }
      window.close();
      if (window.history && window.history.length > 1) {
        window.history.back();
      }
    }
    function downloadMdReport() {
      const mdText = ${JSON.stringify(mdContent)};
      const blob = new Blob([mdText], { type: "text/markdown;charset=utf-8" });
      const a = document.createElement("a");
      a.href = URL.createObjectURL(blob);
      a.download = "memoria_tecnica_barrido_${vehicle.id}.md";
      document.body.appendChild(a);
      a.click();
      document.body.removeChild(a);
    }
  \x3C/script>
</body>
</html>`;

  if (typeof document !== "undefined" && document.body) {
    const existing = document.getElementById("turnsim-report-preview-overlay");
    if (existing) existing.remove();

    const overlay = document.createElement("div");
    overlay.id = "turnsim-report-preview-overlay";
    overlay.style.cssText =
      "position:fixed;inset:0;z-index:10000;background:#0f172a;display:flex;flex-direction:column;";

    const iframe = document.createElement("iframe");
    iframe.id = "turnsim-report-preview-iframe";
    iframe.title = "Vista previa del informe técnico estructurado";
    iframe.style.cssText = "width:100%;height:100%;border:none;flex:1;background:#ffffff;";
    iframe.srcdoc = reportHtml;
    overlay.appendChild(iframe);

    const closeOverlay = () => {
      window.removeEventListener("message", onMessage);
      window.removeEventListener("keydown", onKeyDown);
      overlay.remove();
    };
    const onMessage = (e) => {
      if (e && e.data && e.data.type === "turnsim-close-report") {
        closeOverlay();
      }
    };
    const onKeyDown = (e) => {
      if (e.key === "Escape") {
        closeOverlay();
      }
    };
    window.addEventListener("message", onMessage);
    window.addEventListener("keydown", onKeyDown);
    iframe.addEventListener("load", () => {
      try {
        iframe.contentWindow?.addEventListener("keydown", onKeyDown);
      } catch (_) {
        // Ignorar si el navegador restringe el acceso al iframe
      }
    });

    document.body.appendChild(overlay);
  } else if (typeof window !== "undefined" && typeof window.open === "function") {
    const win = window.open("", "_blank");
    if (win) {
      win.document.open();
      win.document.write(reportHtml);
      win.document.close();
    } else {
      // Fallback si el navegador bloquea popups: descargar como archivo HTML imprimible
      downloadTextFile(
        `informe_tecnico_barrido_${vehicle.id}.html`,
        reportHtml,
        "text/html;charset=utf-8"
      );
    }
  }
  return reportHtml;
}

/**
 * Genera la Memoria Técnica Justificativa en formato Markdown (GFM) estructurado (MEJ-04).
 */
export function generateMarkdownTechnicalReport({
  projectName = "Estudio de viabilidad geométrica y barrido de vehículos pesados",
  scenarioName = "Escenario personalizado",
  vehicle,
  maneuver,
  simResult,
  interferenceReport,
  obstacles = [],
  diligence = {},
  lang = "es"
}) {
  const isEn = lang === "en";
  const nowStr = new Date().toLocaleString(isEn ? "en-GB" : "es-ES", {
    dateStyle: "long",
    timeStyle: "short"
  });
  const metrics = computeDerivedVehicleMetrics(vehicle);
  const compliance = buildNormativeComplianceSummary({ vehicle, maneuver, simResult, interferenceReport });
  const verdictNotesMdList = buildNormativeVerdictNotes({ compliance, vehicle, simResult, interferenceReport, lang });
  const verdictNotesMdBlock = verdictNotesMdList.length > 0
    ? `\n### ${isEn ? "Interpretative notes on technical verdicts" : "Notas interpretativas de los dictámenes"}\n${verdictNotesMdList.map((n) => `- **[${n.badgeText}] ${n.label}:** ${n.body}`).join("\n")}\n`
    : "";

  const segmentsMd = (maneuver?.segments || [])
    .map((seg, idx) => {
      const dirLabel = seg.direction === -1
        ? (isEn ? "Reverse" : "Marcha atrás (Retroceso)")
        : (isEn ? "Forward (Direct)" : "Avance (Directo)");
      if (seg.type === "straight") {
        return `| ${idx + 1} | ${isEn ? "Straight" : "Recta"} | ${dirLabel} | ${isEn ? "Length" : "Longitud"} $L = ${fmtNumEs(seg.length, 2, lang)}\\text{ m}$ | $\\kappa = ${fmtNumEs(0, 3, lang)}\\text{ m}^{-1}$ ($\\delta = ${fmtNumEs(0, 1, lang)}^\\circ$) |`;
      } else if (seg.type === "spline") {
        const nPts = seg.waypoints ? seg.waypoints.length : (seg.samples ? seg.samples.length : 0);
        const rMinStr = Number.isFinite(seg.minRadius) ? `${fmtNumEs(seg.minRadius, 2, lang)}\\text{ m}` : "—";
        const splLen = Number(seg.length ?? seg.totalLength ?? 0);
        return `| ${idx + 1} | ${isEn ? "Continuous CAD spline (PCHIP)" : "Spline CAD continua (PCHIP)"} | ${dirLabel} | ${isEn ? "Length" : "Longitud"} $L = ${fmtNumEs(splLen, 2, lang)}\\text{ m}$ (${nPts} waypoints) | $R_{${isEn ? "min" : "mín"}} = ${rMinStr}$ |`;
      } else if (seg.type === "clothoid") {
        const lenC = Number(seg.length || 0);
        const k0 = Number(seg.kStart || 0);
        const k1 = Number(seg.kEnd || 0);
        const dK = Math.abs(k1 - k0);
        const paramA = dK > 1e-6 && lenC > 0 ? Math.sqrt(lenC / dK) : Infinity;
        const aStr = Number.isFinite(paramA) ? `, A = ${fmtNumEs(paramA, 2, lang)}\\text{ m}` : "";
        return `| ${idx + 1} | ${isEn ? "Clothoid (Euler transition)" : "Clotoide (Transición Euler)"} | ${dirLabel} | ${isEn ? "Length" : "Longitud"} $L = ${fmtNumEs(lenC, 2, lang)}\\text{ m}${aStr}$ | $\\kappa_0 = ${fmtNumEs(k0, 4, lang)} \\to \\kappa_1 = ${fmtNumEs(k1, 4, lang)}\\text{ m}^{-1}$ |`;
      } else {
        const turnDir = seg.angle >= 0 ? (isEn ? "Left (+)" : "Izquierda (+)") : (isEn ? "Right (-)" : "Derecha (-)");
        return `| ${idx + 1} | ${isEn ? "Circular curve" : "Curva circular"} (${turnDir}) | ${dirLabel} | ${isEn ? "Radius" : "Radio"} $R_{ref} = ${fmtNumEs(seg.radius, 2, lang)}\\text{ m}$, ${isEn ? "Angle" : "Ángulo"} $\\Delta\\theta = ${fmtNumEs(seg.angle, 1, lang)}^\\circ$ | $\\kappa = ${fmtNumEs(1 / seg.radius, 4, lang)}\\text{ m}^{-1}$ |`;
      }
    })
    .join("\n");

  const obstaclesMd =
    interferenceReport && interferenceReport.obstacleReports && interferenceReport.obstacleReports.length > 0
      ? interferenceReport.obstacleReports
          .map(
            (r) =>
              `| **${r.name}** (${r.type}) | **${translateReportStatus(r.status, r.statusLabel, lang)}** | ${r.minDistanceM !== null ? `${fmtNumEs(r.minDistanceM, 3, lang)} m` : "N/E"} | PK ${fmtNumEs(r.distAlongPathM, 2, lang)} m (${r.part || "—"}) |`
          )
          .join("\n")
      : `| *${isEn ? "No active obstacles" : "Sin obstáculos activos"}* | CLEAR | — | — |`;

  if (isEn) {
    return `# Technical Justification Memorandum — Swept Path Analysis

**Project:** ${projectName}  
**Scenario:** ${scenarioName}  
**Calculation date:** ${nowStr}  
**Kinematic engine:** 4th-order Runge-Kutta (RK4) differential tractrix with continuous swept envelope integration (ClipperLib)  

---

## 1. Design vehicle and geometric traceability

- **Designation:** ${vehicle?.name || "Vehicle"} (${vehicle?.modelVariant || ""})
- **Technical accreditation:** ${vehicle?.verificationBadge || "User configuration"}
- **Documentary sources:** ${(vehicle?.traceability && vehicle.traceability.sources ? vehicle.traceability.sources.join("; ") : "Official catalog")}

### 1.1. Tractor unit or rigid vehicle
| Geometric parameter | Symbol | Value |
|---|:---:|---:|
| Wheelbase | $L_{wb}$ | ${fmtNumEs(vehicle?.tractor?.wheelbase, 3, lang)} m |
| Front / rear overhang | $L_{fo}$ / $L_{ro}$ | ${fmtNumEs(vehicle?.tractor?.frontOverhang, 3, lang)} m / ${fmtNumEs(vehicle?.tractor?.rearOverhang, 3, lang)} m |
| Tractor length | $L_{tractor}$ | ${fmtNumEs(metrics.tractorLength, 3, lang)} m |
| Body width | $W$ | ${fmtNumEs(vehicle?.tractor?.width, 3, lang)} m |
| Fifth wheel offset ahead of drive axle | $h$ | ${vehicle?.tractor?.hitchOffset !== undefined ? (vehicle.tractor.hitchOffset >= 0 ? "+" : "") + fmtNumEs(vehicle.tractor.hitchOffset, 3, lang) : "—"} m |
| Min. steer / kerb / wall turning radius | $R_{ref}$ / $R_{kerb}$ / $R_{wall}$ | ${fmtNumEs(metrics.minRefRadius, 2, lang)} m / ${fmtNumEs(metrics.minKerbTurningRadius, 2, lang)} m / ${fmtNumEs(metrics.minWallTurningRadius, 2, lang)} m |

### 1.2. Semi-trailer and coupled unit
${vehicle?.trailer ? `| Coupling parameter | Symbol | Value |
|---|:---:|---:|
| Kingpin to bogie center | $L_t$ | ${fmtNumEs(vehicle.trailer.wheelbase, 3, lang)} m (${vehicle.trailer.axleCount || 3} axles) |
| Front / rear overhang | $L_{t,fo}$ / $L_{t,ro}$ | ${fmtNumEs(vehicle.trailer.frontOverhang, 3, lang)} m / ${fmtNumEs(vehicle.trailer.rearOverhang, 3, lang)} m |
| Trailer length / width | $L_{trailer}$ / $W_t$ | ${fmtNumEs(metrics.trailerLength, 3, lang)} m / ${fmtNumEs(vehicle.trailer.width, 3, lang)} m |
| **Total coupled length** | **$L_{total}$** | **${fmtNumEs(metrics.totalCoupledLength, 3, lang)} m** |
| Front corner swing radius | $R_{front,swing}$ | ${fmtNumEs(metrics.frontSwingRadius, 3, lang)} m |` : "*Single-body rigid vehicle without articulated trailer.*"}

---

## 2. Geometric definition of the maneuver

| Segment | Alignment type | Direction | Geometry | Curvature $\\kappa$ |
|:---:|---|---|---|---|
${segmentsMd}

### 2.1. Numerical and kinematic parameters
- **Initial pose:** $(X_0 = ${fmtNumEs(maneuver?.startPose?.x || 0, 2, lang)}\\text{ m}, Y_0 = ${fmtNumEs(maneuver?.startPose?.y || 0, 2, lang)}\\text{ m}, \\theta_0 = ${fmtNumEs(maneuver?.startPose?.headingDeg || 0, 1, lang)}^\\circ)$
- **Total traveled length:** ${fmtNumEs(simResult?.summary?.totalDistanceM ?? 0, 2, lang)} m (${simResult?.summary?.totalStates || 0} integrated states)
- **Discretization:** $\\Delta s = ${fmtNumEs(simResult?.summary?.discretization?.straightStepM ?? 0.05, null, lang)}\\text{ m}$, $\\Delta\\theta = ${fmtNumEs(simResult?.summary?.discretization?.arcStepDeg ?? 0.5, null, lang)}^\\circ$ (Method: ${(simResult?.summary?.discretization?.integrationMethod || "rk4").toUpperCase()})
- **Estimated chordal tolerance:** $\\le ${fmtNumEs((simResult?.summary?.discretization?.estimatedChordalToleranceM || 0.001) * 1000, 2, lang)}\\text{ mm}$
- **Maximum steering angle reached:** $\\delta_{max} = ${fmtNumEs(simResult?.summary?.maxSteerAngleDeg ?? 0, 1, lang)}^\\circ$ (mechanical limit: ${vehicle?.tractor?.maxSteerAngleDeg || 45}^\\circ)
- **Maximum articulation angle reached:** $\\gamma_{max} = ${fmtNumEs(simResult?.summary?.maxArticulationAngleDeg ?? 0, 1, lang)}^\\circ$ (allowable limit: ${vehicle?.limits?.maxArticulationAngleDeg || 85}^\\circ)
- **Maximum dynamic swept width:** **${fmtNumEs(simResult?.summary?.maxSweptWidthM, 2, lang)} m**

---

## 3. Road elements, safety margins and clearances check

- **Overall clearance verdict:** **${interferenceReport ? translateReportStatus(interferenceReport.globalStatus, interferenceReport.globalStatusLabel, lang) : "NO OBSTACLES"}**
- **Configured safety margin:** ${fmtNumEs(interferenceReport?.safetyMarginM ?? 0.30, 2, lang)} m
- **Minimum recorded clearance to obstacles:** ${interferenceReport && interferenceReport.minClearanceM !== null ? `${fmtNumEs(interferenceReport.minClearanceM, 3, lang)} m` : "No active obstacles"}

| Road element or obstacle | Status | Minimum clearance | Critical PK |
|---|:---:|:---:|:---:|
${obstaclesMd}

---

## 4. Spanish and European regulatory compliance summary

| Evaluation criterion | Reference standard | Prescribed limit | Simulated value | Verdict |
|---|---|---|---|---|
| **Design vehicle pattern** | Norma 3.1-IC (Tabla A3.1) | Regulatory F, C, T or A | ${compliance.patternCode} | **${compliance.isStandardSpain ? "OFFICIAL PATTERN" : "EQUIVALENT"}** |
| **Total coupled length** | RD 2822/1998 Anexo IX | $L \\le ${fmtNumEs(compliance.maxPermissibleLength, 2, lang)}\\text{ m}$ | $L = ${fmtNumEs(compliance.totalLength, 2, lang)}\\text{ m}$ | **${compliance.lengthCompliant ? "COMPLIANT" : "EXCEEDS LIMIT"}** |
| **Maximum exterior width** | RD 2822/1998 Anexo IX | $W \\le ${fmtNumEs(compliance.maxPermissibleWidth, 2, lang)}\\text{ m}$ | $W = ${fmtNumEs(compliance.maxWidth, 2, lang)}\\text{ m}$ | **${compliance.widthCompliant ? "COMPLIANT" : "EXCEEDS LIMIT"}** |
| **Min. front steer axle radius** | Guía Nudos Viarios (Tabla 2.3-D) | $R_{f,min} \\ge ${fmtNumEs(compliance.minNormRf, 2, lang)}\\text{ m}$ | ${compliance.hasArcs ? `R_{f,min} = ${fmtNumEs(compliance.minRfObserved, 2, lang)} m` : "Straight alignment"} | **${compliance.radiusCompliant ? "COMPLIANT" : "TIGHT TURN"}** |
| **Roadside element clearance** | Instrucción de Carreteras | Free clearance $\\ge ${fmtNumEs(interferenceReport?.safetyMarginM ?? 0.30, 2, lang)}\\text{ m}$ | $d_{min} = ${interferenceReport && interferenceReport.minClearanceM !== null ? `${fmtNumEs(interferenceReport.minClearanceM, 3, lang)} m` : "N/A"}$ | **${compliance.clearanceCompliant ? "COMPLIANT" : "REVIEW MARGIN"}** |
${verdictNotesMdBlock}
### 4.1. Final geometric feasibility verdict
${compliance.globalCompliant
  ? "> **FAVORABLE VERDICT:** The tested maneuver is **GEOMETRICALLY FEASIBLE AND COMPLIANT** with the technical parameters and recommendations of **Norma 3.1-IC** and **Guía de Nudos Viarios (OC 32/2012)**, respecting legal swept envelopes and required roadside clearances."
  : "> **CONDITIONAL / UNFAVORABLE VERDICT:** The analyzed maneuver presents safety margin encroachments or turning radii below official technical recommendations. Increasing curve radii or carriageway widening is recommended."
}

---

## 5. Project technical sign-off

- **Study author:** ${(diligence?.author || "").trim() || "..................................................."}
- **Registration no.:** ${(diligence?.collegiate || "").trim() || "..................................................."}
- **Organization / consultancy:** ${(diligence?.organization || "").trim() || "..................................................."}
- **Date and signature:** ${(diligence?.date || "").trim() || "..................................................."}

---
*Document automatically generated by TurnSim / Open Swept Path Analyzer (OSPA).*  
*Calculation assumptions: low-speed rolling kinematics ($v \\le 15\\text{ km/h}$) without lateral sideslip (Ackermann + RK4 differential tractrix).*
`;
  }

  return `# Memoria técnica de justificación de trayectoria de barrido (Swept Path Analysis)

**Proyecto:** ${projectName}  
**Escenario:** ${scenarioName}  
**Fecha de cálculo:** ${nowStr}  
**Motor cinemático:** Tractriz diferencial Runge-Kutta 4.º orden (RK4) con integración continua de envolvente (ClipperLib)  

---

## 1. Vehículo de diseño y trazabilidad geométrica

- **Denominación:** ${vehicle?.name || "Vehículo"} (${vehicle?.modelVariant || ""})
- **Acreditación técnica:** ${vehicle?.verificationBadge || "Configuración de usuario"}
- **Fuentes documentales:** ${(vehicle?.traceability && vehicle.traceability.sources ? vehicle.traceability.sources.join("; ") : "Catálogo oficial")}

### 1.1. Cabeza tractora o vehículo tractor
| Parámetro geométrico | Símbolo | Valor |
|---|:---:|---:|
| Distancia entre ejes (Batalla) | $L_{wb}$ | ${vehicle?.tractor?.wheelbase?.toFixed(3) || "—"} m |
| Voladizo delantero / trasero | $L_{fo}$ / $L_{ro}$ | ${vehicle?.tractor?.frontOverhang?.toFixed(3) || "—"} m / ${vehicle?.tractor?.rearOverhang?.toFixed(3) || "—"} m |
| Longitud de tractora sola | $L_{tractor}$ | ${metrics.tractorLength.toFixed(3)} m |
| Anchura de carrocería | $W$ | ${vehicle?.tractor?.width?.toFixed(3) || "—"} m |
| Avance de quinta rueda sobre eje motriz | $h$ | ${vehicle?.tractor?.hitchOffset !== undefined ? (vehicle.tractor.hitchOffset >= 0 ? "+" : "") + vehicle.tractor.hitchOffset.toFixed(3) : "—"} m |
| Radio mínimo eje director / bordillo / barrido | $R_{ref}$ / $R_{rueda}$ / $R_{pared}$ | ${metrics.minRefRadius.toFixed(2)} m / ${metrics.minKerbTurningRadius.toFixed(2)} m / ${metrics.minWallTurningRadius.toFixed(2)} m |

### 1.2. Semirremolque y conjunto articulado
${vehicle?.trailer ? `| Parámetro de acoplamiento | Símbolo | Valor |
|---|:---:|---:|
| Distancia kingpin a centro trídem | $L_t$ | ${vehicle.trailer.wheelbase.toFixed(3)} m (${vehicle.trailer.axleCount || 3} ejes) |
| Voladizo delantero / trasero | $L_{t,fo}$ / $L_{t,ro}$ | ${vehicle.trailer.frontOverhang.toFixed(3)} m / ${vehicle.trailer.rearOverhang.toFixed(3)} m |
| Longitud semirremolque / Anchura | $L_{trailer}$ / $W_t$ | ${metrics.trailerLength.toFixed(3)} m / ${vehicle.trailer.width.toFixed(3)} m |
| **Longitud total del conjunto acoplado** | **$L_{total}$** | **${metrics.totalCoupledLength.toFixed(3)} m** |
| Radio de barrido frontal de esquina | $R_{front,swing}$ | ${metrics.frontSwingRadius.toFixed(3)} m |` : "*Vehículo rígido sin remolque articulado.*"}

---

## 2. Definición geométrica de la maniobra

| Tramo | Tipo de alineación | Sentido | Geometría | Curvatura $\\kappa$ |
|:---:|---|---|---|---|
${segmentsMd}

### 2.1. Parámetros numéricos y cinemáticos
- **Posición inicial:** $(X_0 = ${Number(maneuver?.startPose?.x || 0).toFixed(2)}\\text{ m}, Y_0 = ${Number(maneuver?.startPose?.y || 0).toFixed(2)}\\text{ m}, \\theta_0 = ${Number(maneuver?.startPose?.headingDeg || 0).toFixed(1)}^\\circ)$
- **Longitud total recorrida:** ${simResult?.summary?.totalDistanceM?.toFixed(2) || "0.00"} m (${simResult?.summary?.totalStates || 0} estados integrados)
- **Discretización:** $\\Delta s = ${simResult?.summary?.discretization?.straightStepM ?? 0.05}\\text{ m}$, $\\Delta\\theta = ${simResult?.summary?.discretization?.arcStepDeg ?? 0.5}^\\circ$ (Método: ${(simResult?.summary?.discretization?.integrationMethod || "rk4").toUpperCase()})
- **Tolerancia cordal estimada:** $\\le ${((simResult?.summary?.discretization?.estimatedChordalToleranceM || 0.001) * 1000).toFixed(2)}\\text{ mm}$
- **Ángulo de dirección máximo alcanzado:** $\\delta_{máx} = ${simResult?.summary?.maxSteerAngleDeg?.toFixed(1) || "0.0"}^\\circ$ (límite mecánico: ${vehicle?.tractor?.maxSteerAngleDeg || 45}^\\circ)
- **Ángulo de articulación máximo alcanzado:** $\\gamma_{máx} = ${simResult?.summary?.maxArticulationAngleDeg?.toFixed(1) || "0.0"}^\\circ$ (límite admisible: ${vehicle?.limits?.maxArticulationAngleDeg || 85}^\\circ)
- **Anchura máxima de barrido dinámico:** **${simResult?.summary?.maxSweptWidthM?.toFixed(2) || "—"} m**

---

## 3. Comprobación de elementos viarios, márgenes y distancias libres

- **Dictamen global de holguras:** **${interferenceReport ? interferenceReport.globalStatusLabel : "SIN OBSTÁCULOS"}**
- **Margen de seguridad configurado:** ${(interferenceReport?.safetyMarginM ?? 0.30).toFixed(2)} m
- **Distancia mínima registrada a obstáculos:** ${interferenceReport && interferenceReport.minClearanceM !== null ? `${interferenceReport.minClearanceM.toFixed(3)} m` : "Sin obstáculos activos"}

| Elemento viario u obstáculo | Estado | Distancia mínima libre | PK crítico |
|---|:---:|:---:|:---:|
${obstaclesMd}

---

## 4. Cuadro de conformidad normativa española y europea

| Criterio de evaluación | Norma de referencia | Valor prescrito o límite | Valor simulado | Dictamen |
|---|---|---|---|:---:|
| **Vehículo patrón de diseño** | Norma 3.1-IC (Tabla A3.1) | F, C, T o A reglamentario | ${compliance.patternCode} | **${compliance.isStandardSpain ? "PATRÓN OFICIAL" : "EQUIVALENTE"}** |
| **Longitud total del conjunto** | RD 2822/1998 Anexo IX | $L \\le ${compliance.maxPermissibleLength.toFixed(2)}\\text{ m}$ | $L = ${compliance.totalLength.toFixed(2)}\\text{ m}$ | **${compliance.lengthCompliant ? "CONFORME" : "EXCEDE LÍMITE"}** |
| **Anchura máxima exterior** | RD 2822/1998 Anexo IX | $W \\le ${compliance.maxPermissibleWidth.toFixed(2)}\\text{ m}$ | $W = ${compliance.maxWidth.toFixed(2)}\\text{ m}$ | **${compliance.widthCompliant ? "CONFORME" : "EXCEDE LÍMITE"}** |
| **Radio mín. eje director delantero** | Guía Nudos Viarios (Tabla 2.3-D) | $R_{f,min} \\ge ${compliance.minNormRf.toFixed(2)}\\text{ m}$ | ${compliance.hasArcs ? `R_{f,min} = ${compliance.minRfObserved.toFixed(2)} m` : "Alineación recta"} | **${compliance.radiusCompliant ? "CONFORME" : "GIRO CERRADO"}** |
| **Resguardo a elementos viarios** | Instrucción de Carreteras | Holgura libre $\\ge ${(interferenceReport?.safetyMarginM ?? 0.30).toFixed(2)}\\text{ m}$ | $d_{min} = ${interferenceReport && interferenceReport.minClearanceM !== null ? `${interferenceReport.minClearanceM.toFixed(3)} m` : "N/A"}$ | **${compliance.clearanceCompliant ? "CONFORME" : "REVISAR MARGEN"}** |
${verdictNotesMdBlock}
### 4.1. Dictamen final de viabilidad geométrica
${compliance.globalCompliant
  ? "> **DICTAMEN FAVORABLE:** Se dictamina que la maniobra ensayada resulta **GEOMÉTRICAMENTE VIABLE Y CONFORME** con los parámetros y recomendaciones técnicas de la **Norma 3.1-IC de Trazado de Carreteras** y de la **Guía de Nudos Viarios (OC 32/2012)** del Ministerio de Transportes, respetando los gálibos legales y las holguras de resguardo viario exigibles."
  : "> **DICTAMEN CONDICIONADO / DESFAVORABLE:** La maniobra analizada presenta invasiones de márgenes de resguardo o radios de giro inferiores a las recomendaciones técnicas oficiales. Se recomienda el rediseño del radio de curvatura o la ampliación del sobreancho de calzada."
}

---

## 5. Diligencia de responsabilidad y visado facultativo

- **Autor del estudio:** ${(diligence?.author || "").trim() || "..................................................."}
- **N.º de colegiado:** ${(diligence?.collegiate || "").trim() || "..................................................."}
- **Organismo o consultora:** ${(diligence?.organization || "").trim() || "..................................................."}
- **Fecha y firma:** ${(diligence?.date || "").trim() || "..................................................."}

---
*Documento generado automáticamente por TurnSim / Open Swept Path Analyzer (OSPA).*  
*Hipótesis de cálculo: cinemática de arrastre a baja velocidad ($v \\le 15\\text{ km/h}$) sin deslizamiento lateral (Ackermann + tractriz diferencial RK4).*
`;
}

/**
 * Descarga directamente la Memoria Técnica en formato Markdown (MEJ-04).
 */
export function downloadMarkdownTechnicalReport(options) {
  const md = generateMarkdownTechnicalReport(options);
  const vehId = options.vehicle?.id || "vehiculo";
  downloadTextFile(`memoria_tecnica_barrido_${vehId}.md`, md, "text/markdown;charset=utf-8");
}

/**
 * Abre una hoja gráfica de impresión de la vista actual (Opción 1 del apartado 10: Exportación gráfica del visor).
 */
export function exportGraphicViewSnapshot({
  canvasElement,
  viewModeLabel,
  vehicle,
  scenarioName,
  simResult,
  interferenceReport,
  lang = "es"
}) {
  const isEn = lang === "en";
  if (!canvasElement) return;
  let dataUrl = "";
  try {
    dataUrl = canvasElement.toDataURL("image/png");
  } catch (err) {
    throw new Error(
      isEn
        ? "Could not capture canvas because the external XYZ orthophoto server does not enable CORS headers (tainted canvas). Temporarily disable the XYZ layer or enable Access-Control-Allow-Origin."
        : "No se pudo capturar el lienzo porque el servidor de ortoimagen XYZ externo no habilita cabeceras CORS (canvas tainted). Desactive temporalmente la capa XYZ o habilite Access-Control-Allow-Origin en el servidor."
    );
  }
  const nowStr = new Date().toLocaleString(isEn ? "en-GB" : "es-ES");

  const html = `<!DOCTYPE html>
<html lang="${isEn ? "en" : "es"}">
<head>
  <meta charset="UTF-8">
  <title>${isEn ? "Graphic Viewport Export" : "Exportación Gráfica del Visor"} (${viewModeLabel})</title>
  <style>
    @page { size: A4 landscape; margin: 10mm; }
    body { font-family: 'Segoe UI', system-ui, sans-serif; margin: 0; padding: 14px; color: #0f172a; }
    .toolbar { background: #0f172a; color: #fff; padding: 10px 16px; border-radius: 6px; margin-bottom: 12px; display:flex; justify-content:space-between; align-items:center; }
    .toolbar button { background: #0284c7; color: #fff; border: none; padding: 7px 14px; border-radius: 5px; cursor: pointer; font-weight: 600; }
    .frame { border: 2px solid #0f172a; padding: 10px; border-radius: 4px; }
    .img-wrap { text-align: center; background: #0f172a; border-radius: 4px; overflow: hidden; }
    .img-wrap img { max-width: 100%; max-height: 145mm; object-fit: contain; display: block; margin: 0 auto; }
    .title-block { display: grid; grid-template-columns: 2fr 2fr 1.5fr; gap: 10px; margin-top: 10px; padding-top: 8px; border-top: 1px solid #cbd5e1; font-size: 11px; }
    @media print { .toolbar { display: none !important; } body { padding: 0; } }
  </style>
</head>
<body>
  <div class="toolbar">
    <div><strong>${isEn ? "Graphic Viewport Export" : "Exportación gráfica del visor"} (${viewModeLabel})</strong></div>
    <div>
      <button onclick="window.print()">${isEn ? "Print / Save Graphic PDF" : "Imprimir / Guardar PDF gráfico"}</button>
      <a href="${dataUrl}" download="captura_visor_${viewModeLabel.toLowerCase()}.png" style="color:#38bdf8; margin-left:14px; text-decoration:none; font-weight:600;">${isEn ? "Download PNG" : "Descargar PNG"}</a>
    </div>
  </div>
  <div class="frame">
    <div class="img-wrap"><img src="${dataUrl}" alt="${isEn ? "Simulator view" : "Vista del simulador"}" /></div>
    <div class="title-block">
      <div><strong>${isEn ? "Vehicle:" : "Vehículo:"}</strong> ${vehicle.name}<br><strong>${isEn ? "Scenario:" : "Escenario:"}</strong> ${scenarioName}</div>
      <div><strong>${isEn ? "Max. swept width:" : "Anchura máx. barrida:"}</strong> ${fmtNumEs(simResult?.summary?.maxSweptWidthM ?? 0, 2, lang)} m &bull; <strong>${isEn ? "Distance:" : "Recorrido:"}</strong> ${fmtNumEs(simResult?.summary?.totalDistanceM ?? 0, 2, lang)} m<br><strong>${isEn ? "Interference status:" : "Estado interferencias:"}</strong> ${interferenceReport ? translateReportStatus(interferenceReport.globalStatus, interferenceReport.globalStatusLabel, lang) : (isEn ? "Verified" : "Verificado")}</div>
      <div style="text-align:right;"><strong>${isEn ? "View:" : "Vista:"}</strong> ${viewModeLabel}<br><strong>${isEn ? "Date:" : "Fecha:"}</strong> ${nowStr}</div>
    </div>
    <div style="margin-top:8px;padding-top:6px;border-top:1px solid #cbd5e1;font-size:10px;color:#334155;">
      <strong>${isEn ? "Swept line legend:" : "Leyenda de líneas de barrido:"}</strong>
      <span style="color:#dc2626;font-weight:700;">■ ${isEn ? "Solid red:" : "Rojo continuo:"}</span> ${isEn ? "Physical swept envelope" : "Envolvente física de barrido"} &bull;
      <span style="color:#ca8a04;font-weight:700;">▨ ${isEn ? "Dashed yellow:" : "Amarillo discontinuo:"}</span> ${isEn ? "Safety margin" : "Margen de seguridad"} &bull;
      <span style="color:#0284c7;font-weight:700;">━ ${isEn ? "Cyan blue:" : "Azul cian:"}</span> ${isEn ? "Front steer axle" : "Eje directriz delantero"} &bull;
      <span style="color:#16a34a;font-weight:700;">┅ ${isEn ? "Dashed green:" : "Verde discontinuo:"}</span> ${isEn ? "Tractor ref. drive axle" : "Eje motriz ref. tractora"} &bull;
      <span style="color:#d97706;font-weight:700;">━ ${isEn ? "Amber:" : "Ámbar:"}</span> ${isEn ? "Fifth wheel (kingpin)" : "Quinta rueda (kingpin)"} &bull;
      <span style="color:#9333ea;font-weight:700;">━ ${isEn ? "Purple:" : "Morado:"}</span> ${isEn ? "Semi-trailer bogie center" : "Centro trídem semirremolque"} &bull;
      <span style="color:#64748b;font-weight:700;">┈ ${isEn ? "Dotted gray/violet:" : "Gris/Violeta punteado:"}</span> ${isEn ? "Wheel tracks." : "Huellas de neumáticos."}
    </div>
  </div>
</body>
</html>`;

  if (typeof window !== "undefined" && typeof window.open === "function") {
    const win = window.open("", "_blank");
    if (win) {
      win.document.open();
      win.document.write(html);
      win.document.close();
    } else {
      downloadTextFile(`captura_visor_${vehicle.id}.html`, html, "text/html;charset=utf-8");
    }
  }
  return html;
}

/**
 * Descarga un archivo de texto (DXF, SVG, JSON, HTML) en el navegador.
 */
export function downloadTextFile(filename, content, mimeType = "text/plain;charset=utf-8") {
  const blob = new Blob([content], { type: mimeType });
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  setTimeout(() => URL.revokeObjectURL(url), 1500);
}
