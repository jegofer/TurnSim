/**
 * Auditoría independiente de invariancia visual, paridad multicuerpo, exportaciones (DXF, SVG, HTML/PDF, MD)
 * y compatibilidad entre versiones HTML + prueba de compilación aislada (sin tocar el repositorio).
 */
import fs from "node:fs";
import path from "node:path";
import crypto from "node:crypto";
import { execSync } from "node:child_process";
import { fileURLToPath } from "node:url";

import { cloneVehicleProfile, buildCombinedVehicle } from "../../../web/js/models/vehicles.js";
import { buildCompleteSimulationResult } from "../../../web/js/engine/envelope.js";
import { evaluateObstacleInterferences } from "../../../web/js/engine/collisions.js";
import {
  generateDXFContent,
  generateSVGDiagram,
  buildNormativeComplianceSummary,
  generateMarkdownTechnicalReport
} from "../../../web/js/export/exporters.js";

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, "../../..");

function sha256File(p) {
  return crypto.createHash("sha256").update(fs.readFileSync(p)).digest("hex");
}

function checkBodyRigidity(poly, expectedLen, expectedWidth) {
  if (!poly || poly.length !== 4) return { ok: false, lenErr: Infinity, widthErr: Infinity, orthoErr: Infinity };
  const wRear = Math.hypot(poly[1][0] - poly[0][0], poly[1][1] - poly[0][1]);
  const wFront = Math.hypot(poly[2][0] - poly[3][0], poly[2][1] - poly[3][1]);
  const lLeft = Math.hypot(poly[2][0] - poly[1][0], poly[2][1] - poly[1][1]);
  const lRight = Math.hypot(poly[3][0] - poly[0][0], poly[3][1] - poly[0][1]);
  const vx = poly[3][0] - poly[0][0];
  const vy = poly[3][1] - poly[0][1];
  const wx = poly[1][0] - poly[0][0];
  const wy = poly[1][1] - poly[0][1];
  const dot = Math.abs(vx * wx + vy * wy) / (Math.hypot(vx, vy) * Math.hypot(wx, wy));
  return {
    ok: true,
    lenErr: Math.max(Math.abs(lLeft - expectedLen), Math.abs(lRight - expectedLen)),
    widthErr: Math.max(Math.abs(wRear - expectedWidth), Math.abs(wFront - expectedWidth)),
    orthoErr: dot
  };
}

const man = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
  segments: [
    { type: "straight", length: 10, direction: 1 },
    { type: "arc", radius: 13.5, angle: 90, direction: 1 },
    { type: "straight", length: 10, direction: 1 }
  ]
};

// 1. Rigidez 2D -> coordenadas de motores/visores
const vehT = cloneVehicleProfile("spain_camion_articulado_t");
const vehEMS = cloneVehicleProfile("ems_megatruck_2525");
const vehRT = cloneVehicleProfile("road_train_1875");
const vehRigid = cloneVehicleProfile("spain_camion_ligero_c");
const vehReefer = cloneVehicleProfile("renault_t_4x2_sko");

const simT = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.1, arcStepDeg: 1.0, safetyMarginM: 0.3 });
const simEMS = buildCompleteSimulationResult(vehEMS, man, { straightStepM: 0.2, arcStepDeg: 1.0, safetyMarginM: 0.3 });
const simRT = buildCompleteSimulationResult(vehRT, man, { straightStepM: 0.2, arcStepDeg: 1.0, safetyMarginM: 0.3 });
const simRigid = buildCompleteSimulationResult(vehRigid, man, { straightStepM: 0.2, arcStepDeg: 1.0, safetyMarginM: 0.3 });
const simReefer = buildCompleteSimulationResult(vehReefer, man, { straightStepM: 0.2, arcStepDeg: 1.0, safetyMarginM: 0.3 });

const rigidityAudit = {};
for (const [label, v, sim] of [["T", vehT, simT], ["EMS", vehEMS, simEMS], ["RT", vehRT, simRT]]) {
  const expTrLen = v.tractor.wheelbase + v.tractor.frontOverhang + v.tractor.rearOverhang;
  let maxTrLenErr = 0, maxTrWidErr = 0, maxOrthoErr = 0;
  const trailerErrs = (v.trailers || (v.trailer ? [v.trailer] : [])).map(() => ({ lenErr: 0, widErr: 0 }));

  for (const s of sim.states) {
    const rT = checkBodyRigidity(s.tractorPolygon, expTrLen, v.tractor.width);
    maxTrLenErr = Math.max(maxTrLenErr, rT.lenErr);
    maxTrWidErr = Math.max(maxTrWidErr, rT.widthErr);
    maxOrthoErr = Math.max(maxOrthoErr, rT.orthoErr);
    const tDefs = v.trailers || (v.trailer ? [v.trailer] : []);
    for (let j = 0; j < tDefs.length; j++) {
      const td = tDefs[j];
      const poly = s.trailers?.[j]?.polygon;
      if (poly) {
        const expL = td.wheelbase + td.frontOverhang + td.rearOverhang;
        const rTl = checkBodyRigidity(poly, expL, td.width);
        trailerErrs[j].lenErr = Math.max(trailerErrs[j].lenErr, rTl.lenErr);
        trailerErrs[j].widErr = Math.max(trailerErrs[j].widErr, rTl.widthErr);
        maxOrthoErr = Math.max(maxOrthoErr, rTl.orthoErr);
      }
    }
  }
  rigidityAudit[label] = { states: sim.states.length, maxTrLenErr, maxTrWidErr, maxOrthoErr, trailerErrs };
}

// 2. Auditoría DXF / SVG / MD / Normativa
const interfT = evaluateObstacleInterferences(simT, [], { safetyMargin: 0.3 });
const interfEMS = evaluateObstacleInterferences(simEMS, [], { safetyMargin: 0.3 });
const interfRT = evaluateObstacleInterferences(simRT, [], { safetyMargin: 0.3 });

const dxfT = generateDXFContent(simT, [], [], { vehicle: vehT });
const dxfEMS = generateDXFContent(simEMS, [], [], { vehicle: vehEMS });
const dxfRT = generateDXFContent(simRT, [], [], { vehicle: vehRT });

const svgT = generateSVGDiagram(simT, interfT, [], {}, [], { vehicle: vehT });
const svgEMS = generateSVGDiagram(simEMS, interfEMS, [], {}, [], { vehicle: vehEMS });
const svgRT = generateSVGDiagram(simRT, interfRT, [], {}, [], { vehicle: vehRT });

function countDxfLayerPolylines(dxfStr, layerName) {
  const lines = dxfStr.split(/\r?\n/).map((l) => l.trim());
  let count = 0;
  for (let i = 0; i < lines.length - 2; i++) {
    if (lines[i] === "POLYLINE" && lines[i + 1] === "8" && lines[i + 2] === layerName) {
      count++;
    }
  }
  return count;
}

function extractDxfLayerCoords(dxfStr, layerName) {
  const lines = dxfStr.split(/\r?\n/).map((l) => l.trim());
  const polys = [];
  for (let i = 0; i < lines.length - 2; i++) {
    if (lines[i] === "POLYLINE" && lines[i + 1] === "8" && lines[i + 2] === layerName) {
      const pts = [];
      let j = i + 3;
      while (j < lines.length - 1 && lines[j] !== "SEQEND") {
        if (lines[j] === "VERTEX") {
          let k = j + 1;
          let vx = null, vy = null;
          while (k < lines.length - 1 && lines[k] !== "0") {
            if (lines[k] === "10") vx = parseFloat(lines[k + 1]);
            else if (lines[k] === "20") vy = parseFloat(lines[k + 1]);
            k += 2;
          }
          if (vx !== null && vy !== null) pts.push([vx, vy]);
          j = k;
        } else {
          j++;
        }
      }
      polys.push(pts);
    }
  }
  return polys;
}

// Comparar vértices de envolvente y silueta inicial en DXF respecto al motor
const dxfEnvPolysT = extractDxfLayerCoords(dxfT, "0_BARRIDO_ENVOLVENTE");
const dxfSilPolysEMS = extractDxfLayerCoords(dxfEMS, "0_SILUETAS_VEHICULO");
let dxfEnvMaxCoordErrT = Infinity;
if (dxfEnvPolysT.length > 0 && simT.envelope.length === dxfEnvPolysT[0].length) {
  dxfEnvMaxCoordErrT = 0;
  for (let i = 0; i < simT.envelope.length; i++) {
    dxfEnvMaxCoordErrT = Math.max(
      dxfEnvMaxCoordErrT,
      Math.hypot(simT.envelope[i][0] - dxfEnvPolysT[0][i][0], simT.envelope[i][1] - dxfEnvPolysT[0][i][1])
    );
  }
}

// Normativa en rígidos, frigoríficos ATP, configuraciones combinadas y multicuerpo
const normRigidCatalog = buildNormativeComplianceSummary({
  vehicle: vehRigid, maneuver: man, simResult: simRigid, interferenceReport: null
});
const vehRigidCombined = buildCombinedVehicle("spain_camion_ligero_c", "none");
const normRigidCombined = buildNormativeComplianceSummary({
  vehicle: vehRigidCombined, maneuver: man, simResult: simRigid, interferenceReport: null
});
const normReefer = buildNormativeComplianceSummary({
  vehicle: vehReefer, maneuver: man, simResult: simReefer, interferenceReport: null
});
const vehReeferCombined = buildCombinedVehicle("renault_t_4x2", "schmitz_s_ko_cool");
const normReeferCombined = buildNormativeComplianceSummary({
  vehicle: vehReeferCombined, maneuver: man, simResult: simReefer, interferenceReport: null
});
const normEMS = buildNormativeComplianceSummary({
  vehicle: vehEMS, maneuver: man, simResult: simEMS, interferenceReport: interfEMS
});
const normRT = buildNormativeComplianceSummary({
  vehicle: vehRT, maneuver: man, simResult: simRT, interferenceReport: interfRT
});

const mdEMS = generateMarkdownTechnicalReport({
  vehicle: vehEMS, maneuver: man, simResult: simEMS, interferenceReport: interfEMS,
  obstacles: [], diligence: { author: "Auditoría", collegiate: "0000", date: "2026-12-15", org: "TurnSim QA" }
});

// 3. Verificación de los 5 archivos HTML y prueba de build aislada en /tmp
const htmlFiles = [
  "index.html",
  "simulacion_threejs.html",
  "TurnSim_Standalone.html",
  "web/index.html",
  "web/simulacion_threejs.html"
];
const htmlAudit = {};
for (const hf of htmlFiles) {
  const full = path.join(repoRoot, hf);
  const content = fs.readFileSync(full, "utf8");
  htmlAudit[hf] = {
    sizeBytes: fs.statSync(full).size,
    sha256: sha256File(full),
    hasInlineModuleScripts: content.includes('<script type="module">'),
    externalUrlsCount: (content.match(/https?:\/\/[^\s"'<>]+/g) || []).length
  };
}

let isolatedBuildResult = null;
const tmpDir = "/tmp/turnsim_build_check";
try {
  fs.rmSync(tmpDir, { recursive: true, force: true });
  fs.mkdirSync(tmpDir, { recursive: true });
  // Copiar package.json, scripts/, web/ al directorio temporal
  fs.cpSync(path.join(repoRoot, "package.json"), path.join(tmpDir, "package.json"));
  fs.cpSync(path.join(repoRoot, "scripts"), path.join(tmpDir, "scripts"), { recursive: true });
  fs.cpSync(path.join(repoRoot, "web"), path.join(tmpDir, "web"), { recursive: true });
  fs.symlinkSync(path.join(repoRoot, "node_modules"), path.join(tmpDir, "node_modules"));

  execSync("node scripts/build_standalone_html.mjs", { cwd: tmpDir, stdio: "pipe" });
  const builtHash = sha256File(path.join(tmpDir, "TurnSim_Standalone.html"));
  const repoHash = sha256File(path.join(repoRoot, "TurnSim_Standalone.html"));
  isolatedBuildResult = {
    success: true,
    builtStandaloneSha256: builtHash,
    matchesRepoStandalone: builtHash === repoHash,
    overwritesWebIndexHtml: sha256File(path.join(tmpDir, "web/index.html")) === builtHash,
    builtSizeBytes: fs.statSync(path.join(tmpDir, "TurnSim_Standalone.html")).size
  };
} catch (err) {
  isolatedBuildResult = { success: false, error: err.message };
} finally {
  fs.rmSync(tmpDir, { recursive: true, force: true });
}

const report = {
  generatedAt: new Date().toISOString(),
  rigidityAudit,
  exportAudit: {
    dxfT_wheelTracesCount: countDxfLayerPolylines(dxfT, "0_HUELLA_NEUMATICO"),
    dxfEMS_wheelTracesCount: countDxfLayerPolylines(dxfEMS, "0_HUELLA_NEUMATICO"),
    dxfRT_wheelTracesCount: countDxfLayerPolylines(dxfRT, "0_HUELLA_NEUMATICO"),
    dxfT_silhouettePolys: countDxfLayerPolylines(dxfT, "0_SILUETAS_VEHICULO"),
    dxfEMS_silhouettePolys: countDxfLayerPolylines(dxfEMS, "0_SILUETAS_VEHICULO"),
    dxfRT_silhouettePolys: countDxfLayerPolylines(dxfRT, "0_SILUETAS_VEHICULO"),
    dxfEnvMaxCoordErrT,
    dxfSilPolysEMS_firstGhostCount: dxfSilPolysEMS.length,
    svgT_polygonTags: (svgT.match(/<polygon /g) || []).length,
    svgEMS_polygonTags: (svgEMS.match(/<polygon /g) || []).length,
    svgRT_polygonTags: (svgRT.match(/<polygon /g) || []).length,
    svgT_wheelPolylines: (svgT.match(/<polyline /g) || []).length,
    svgEMS_wheelPolylines: (svgEMS.match(/<polyline /g) || []).length,
    mdEMS_hasCoupledLength2525: mdEMS.includes("25.25") || mdEMS.includes("25,25")
  },
  normativeAudit: {
    rigidCatalog: {
      isRigidTopLevel: vehRigid.isRigid,
      maxPermissibleLength: normRigidCatalog.maxPermissibleLength,
      lengthCompliant: normRigidCatalog.lengthCompliant
    },
    rigidCombined: {
      isRigidTopLevel: vehRigidCombined?.isRigid,
      maxPermissibleLength: normRigidCombined.maxPermissibleLength,
      lengthCompliant: normRigidCombined.lengthCompliant
    },
    reeferCatalog: {
      width: vehReefer.trailer.width,
      maxPermissibleWidth: normReefer.maxPermissibleWidth,
      widthCompliant: normReefer.widthCompliant
    },
    reeferCombined: {
      width: vehReeferCombined?.trailer?.width,
      maxPermissibleWidth: normReeferCombined.maxPermissibleWidth,
      widthCompliant: normReeferCombined.widthCompliant
    },
    ems: {
      totalLength: normEMS.totalLength,
      maxPermissibleLength: normEMS.maxPermissibleLength,
      lengthCompliant: normEMS.lengthCompliant
    },
    roadTrain: {
      totalLength: normRT.totalLength,
      maxPermissibleLength: normRT.maxPermissibleLength,
      lengthCompliant: normRT.lengthCompliant
    }
  },
  htmlAudit,
  isolatedBuildResult
};

fs.writeFileSync(path.join(__dirname, "visual_exports_compatibility_report.json"), JSON.stringify(report, null, 2));
console.log("Exportado visual_exports_compatibility_report.json correctamente.");
