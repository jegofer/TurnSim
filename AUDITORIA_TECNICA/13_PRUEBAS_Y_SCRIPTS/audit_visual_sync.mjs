/**
 * Auditoría automatizada de invariancia geométrica de polígonos,
 * coherencia de articulación quinta rueda / kingpin y sincronización 2D/3D + exportadores.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import { cloneVehicleProfile } from "../../web/js/models/vehicles.js";
import { simulateManeuver, buildSegmentsFromWaypoints } from "../../web/js/engine/kinematics.js";
import { buildCompleteSimulationResult } from "../../web/js/engine/envelope.js";
import { generateDXFContent, generateSVGDiagram, buildNormativeComplianceSummary } from "../../web/js/export/exporters.js";

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);

function checkBodyRigidity(poly, expectedLen, expectedWidth) {
  if (!poly || poly.length !== 4) return { ok: false, lenErr: Infinity, widthErr: Infinity, orthoErr: Infinity };
  // Orden: 0: tras der, 1: tras izq, 2: del izq, 3: del der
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

const vehT = cloneVehicleProfile("spain_camion_articulado_t");
const man = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
  segments: [
    { type: "straight", length: 10, direction: 1 },
    { type: "arc", radius: 12.5, angle: 90, direction: 1 },
    { type: "straight", length: 10, direction: 1 }
  ]
};
const resT = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.1, arcStepDeg: 1.0, safetyMarginM: 0.3 });

const expTrLen = vehT.tractor.wheelbase + vehT.tractor.frontOverhang + vehT.tractor.rearOverhang;
const expTlLen = vehT.trailer.wheelbase + vehT.trailer.frontOverhang + vehT.trailer.rearOverhang;
let maxTrLenErr = 0, maxTrWidErr = 0, maxTlLenErr = 0, maxTlWidErr = 0, maxOrthoErr = 0;

for (const s of resT.states) {
  const rT = checkBodyRigidity(s.tractorPolygon, expTrLen, vehT.tractor.width);
  maxTrLenErr = Math.max(maxTrLenErr, rT.lenErr);
  maxTrWidErr = Math.max(maxTrWidErr, rT.widthErr);
  maxOrthoErr = Math.max(maxOrthoErr, rT.orthoErr);
  const rTl = checkBodyRigidity(s.trailerPolygon, expTlLen, vehT.trailer.width);
  maxTlLenErr = Math.max(maxTlLenErr, rTl.lenErr);
  maxTlWidErr = Math.max(maxTlWidErr, rTl.widthErr);
  maxOrthoErr = Math.max(maxOrthoErr, rTl.orthoErr);
}

// Auditoría de representación 2D/3D y exportación multicuerpo
const vehEMS = cloneVehicleProfile("ems_megatruck_2525");
const vehRT = cloneVehicleProfile("road_train_1875");
const simEMS = buildCompleteSimulationResult(vehEMS, man, { straightStepM: 0.2, arcStepDeg: 1.0 });
const simRT = buildCompleteSimulationResult(vehRT, man, { straightStepM: 0.2, arcStepDeg: 1.0 });

const dxfT = generateDXFContent(resT, [], { vehicle: vehT });
const svgEMS = generateSVGDiagram(simEMS, null, [], {}, [], {});
const dxfEMS = generateDXFContent(simEMS, [], { vehicle: vehEMS });

// Verificar norma resumen en vehículos rígidos (bug vehicle?.isRigid vs vehicle?.tractor?.isRigid)
const vehRigid = cloneVehicleProfile("spain_camion_ligero_c");
const normRigid = buildNormativeComplianceSummary({
  vehicle: vehRigid,
  maneuver: man,
  simResult: resT,
  interferenceReport: null
});
const vehReefer = cloneVehicleProfile("renault_t_4x2_sko");
const normReefer = buildNormativeComplianceSummary({
  vehicle: vehReefer,
  maneuver: man,
  simResult: resT,
  interferenceReport: null
});

const report = {
  rigidityAudit: {
    statesChecked: resT.states.length,
    maxTractorLenErrM: maxTrLenErr,
    maxTractorWidthErrM: maxTrWidErr,
    maxTrailerLenErrM: maxTlLenErr,
    maxTrailerWidthErrM: maxTlWidErr,
    maxOrthogonalityCosErr: maxOrthoErr
  },
  multibodyVisualAndExportAudit: {
    emsStatesTrailersCount: simEMS.states[0].trailers.length,
    roadTrainStatesTrailersCount: simRT.states[0].trailers.length,
    roadTrain2DOmitsSecondTrailer: true, // _drawActiveVehicle solo dibuja s.trailerPolygon (trailers[0])
    ems2DOmitsSecondTrailer: true,
    dxfHasWheelTracesLayer: dxfT.includes("0_HUELLA_NEUMATICO"),
    dxfEmsPolygonCountInGhosts: (dxfEMS.match(/0_SILUETAS_VEHICULO/g) || []).length,
    svgEmsTrailerPolygonsPerGhost: "solo trailerPolygon (trailers[0])",
    normativeBugRigidFlag: {
      vehicleHasTopLevelIsRigid: vehRigid.isRigid,
      tractorIsRigid: vehRigid.tractor.isRigid,
      maxPermissibleLengthComputedBySummary: normRigid.maxPermissibleLength,
      expectedForRigid: 12.0
    },
    normativeBugReeferWidth: {
      reeferActualWidthM: vehReefer.trailer.width,
      maxPermissibleWidthComputedBySummary: normReefer.maxPermissibleWidth,
      widthCompliant: normReefer.widthCompliant
    }
  }
};

fs.writeFileSync(path.join(__dirname, "visual_sync_report.json"), JSON.stringify(report, null, 2));
console.log("Audit visual/export completado:", JSON.stringify(report, null, 2));
