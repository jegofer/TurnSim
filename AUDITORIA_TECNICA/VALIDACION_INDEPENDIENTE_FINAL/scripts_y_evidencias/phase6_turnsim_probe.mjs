/**
 * FASE 6 — Sondeo independiente de solo lectura sobre TurnSim (versión candidata 8ec7a4a)
 * No modifica ningún archivo del código fuente ni de pruebas existentes.
 * Genera: phase6_turnsim_probe_outputs.json
 */

import fs from "node:fs";
import path from "node:path";
import crypto from "node:crypto";
import vm from "node:vm";
import { execSync } from "node:child_process";
import { fileURLToPath } from "node:url";

import {
  VEHICLE_CATALOG,
  cloneVehicleProfile,
  computeDerivedVehicleMetrics,
  computeEffectiveTrailerWheelbase,
  validateVehicleParams
} from "../../../web/js/models/vehicles.js";
import {
  simulateManeuver,
  simulatePathFollowing,
  buildSegmentsFromWaypoints,
  buildSegmentsFromSplineWaypoints,
  computeBodyPolygon,
  normalizeAngle
} from "../../../web/js/engine/kinematics.js";
import {
  computeSweptEnvelope,
  buildAllOBBs,
  buildCompleteSimulationResult
} from "../../../web/js/engine/envelope.js";
import {
  polygonToArcDistance,
  getObstacleVertices,
  evaluateObstacleInterferences,
  evaluateEURegulation1230Maneuverability,
  PRESET_SCENARIOS
} from "../../../web/js/engine/collisions.js";
import {
  generateDXFContent,
  generateSVGDiagram,
  buildNormativeComplianceSummary,
  openStructuredTechnicalReport,
  generateMarkdownTechnicalReport,
  isObstacleOpenGeometry
} from "../../../web/js/export/exporters.js";
import { parseDXF } from "../../../web/js/export/dxf_importer.js";
import { INLINE_WORKER_SOURCE } from "../../../web/js/engine/worker_source.js";
import { LOCALES } from "../../../web/js/i18n/locales.js";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const REPO_ROOT = path.resolve(__dirname, "../../..");

function sha256File(relPath) {
  const buf = fs.readFileSync(path.join(REPO_ROOT, relPath));
  return {
    bytes: buf.length,
    sha256: crypto.createHash("sha256").update(buf).digest("hex")
  };
}

function compactState(s) {
  return {
    stepIndex: s.stepIndex,
    dist: s.dist,
    signedDist: s.signedDist,
    direction: s.direction,
    x: s.x,
    y: s.y,
    heading: s.heading,
    curvature: s.curvature,
    steerAngleDeg: s.steerAngleDeg,
    hitch: s.hitch,
    tx: s.tx,
    ty: s.ty,
    theading: s.theading,
    articulationAngleDeg: s.articulationAngleDeg,
    exceedsMaxSteer: s.exceedsMaxSteer,
    exceedsMaxArticulation: s.exceedsMaxArticulation,
    tractorPolygon: s.tractorPolygon,
    trailerPolygon: s.trailerPolygon,
    trailers: (s.trailers || []).map((t) => ({
      index: t.index,
      id: t.id,
      tx: t.tx,
      ty: t.ty,
      theading: t.theading,
      hitch: t.hitch,
      articulationAngleDeg: t.articulationAngleDeg,
      polygon: t.polygon,
      axlesCount: t.axles ? t.axles.length : 0
    }))
  };
}

const AUDITED_FILES = [
  "web/js/models/vehicles.js",
  "web/js/engine/kinematics.js",
  "web/js/engine/envelope.js",
  "web/js/engine/collisions.js",
  "web/js/engine/worker_client.js",
  "web/js/engine/worker_source.js",
  "web/js/export/exporters.js",
  "web/js/view2d/viewer2d.js",
  "web/js/view3d/viewer3d.js",
  "web/js/app.js",
  "web/js/i18n/locales.js",
  "web/css/styles.css",
  "scripts/build_standalone_html.mjs",
  "models/daf_xf_4x2_eu.toml",
  "TurnSim_Standalone.html",
  "index.html",
  "simulacion_threejs.html",
  "web/index.html",
  "web/simulacion_threejs.html"
];

const gitHead = execSync("git rev-parse HEAD", { cwd: REPO_ROOT }).toString().trim();
const gitBranch = execSync("git rev-parse --abbrev-ref HEAD", { cwd: REPO_ROOT }).toString().trim();
const fileHashes = {};
for (const f of AUDITED_FILES) {
  fileHashes[f] = sha256File(f);
}

const out = {
  metadata: {
    timestamp: new Date().toISOString(),
    nodeVersion: process.version,
    gitHead,
    gitBranch,
    fileHashes
  },
  PI01_turn90: {},
  PI02_turn180: {},
  PI03_constantRadiusAndEU1230: {},
  PI04_reverseMotion: {},
  PI05_reverseDirectionChange: {},
  PI06_tightSpaceAndSelfCollision: {},
  PI07_obstaclesArcsAndCCD: {},
  PI08_convergenceAndOrder: {},
  adversarialFindings: {},
  bundleAndExportsVerification: {}
};

const vehSpainT = cloneVehicleProfile("spain_camion_articulado_t");
const vehDaf = cloneVehicleProfile("daf_xf_4x2_eu");
const vehRen = cloneVehicleProfile("renault_t_4x2_sko");
const vehEMS = cloneVehicleProfile("ems_megatruck_2525");
const vehRT = cloneVehicleProfile("road_train_1875");
const vehRigid = cloneVehicleProfile("rigid_truck_2axle");

// ============================================================================
// PI-01: Giro de 90° (recta 15 m + arco R=12.5 m 90° + recta 15 m)
// ============================================================================
const man90 = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
  segments: [
    { type: "straight", length: 15.0, direction: 1 },
    { type: "arc", radius: 12.5, angle: 90.0, direction: 1 },
    { type: "straight", length: 15.0, direction: 1 }
  ]
};
for (const [key, veh] of [["spain_camion_articulado_t", vehSpainT], ["daf_xf_4x2_eu", vehDaf]]) {
  const full = buildCompleteSimulationResult(veh, man90, { straightStepM: 0.05, arcStepDeg: 0.5, safetyMarginM: 0.30 });
  out.PI01_turn90[key] = {
    vehicle: veh,
    maneuver: man90,
    summary: full.summary,
    envelope: full.envelope,
    envelopeHoles: full.envelopeHoles,
    states: full.states.map(compactState)
  };
}

// ============================================================================
// PI-02: Giro de 180° (semirremolque europeo y megacamión EMS 25,25 m)
// ============================================================================
const man180 = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
  segments: [
    { type: "straight", length: 10.0, direction: 1 },
    { type: "arc", radius: 12.5, angle: 180.0, direction: 1 },
    { type: "straight", length: 12.0, direction: 1 }
  ]
};
for (const [key, veh] of [["renault_t_4x2_sko", vehRen], ["ems_megatruck_2525", vehEMS]]) {
  const full = buildCompleteSimulationResult(veh, man180, { straightStepM: 0.05, arcStepDeg: 0.5, safetyMarginM: 0.30 });
  out.PI02_turn180[key] = {
    vehicle: veh,
    maneuver: man180,
    summary: full.summary,
    envelope: full.envelope,
    envelopeHoles: full.envelopeHoles,
    states: full.states.map(compactState)
  };
}

// ============================================================================
// PI-03: Curva de radio constante (540°, R=10.0 m) + Homologación UE 1230/2012 (18 vehículos)
// ============================================================================
const manConst540 = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
  segments: [{ type: "arc", radius: 10.0, angle: 540.0, direction: 1 }]
};
const simConst540 = buildCompleteSimulationResult(vehDaf, manConst540, { straightStepM: 0.05, arcStepDeg: 0.25 });
out.PI03_constantRadiusAndEU1230.constantRadius540_R10 = {
  vehicle: vehDaf,
  maneuver: manConst540,
  summary: simConst540.summary,
  envelope: simConst540.envelope,
  envelopeHoles: simConst540.envelopeHoles,
  endState: compactState(simConst540.states[simConst540.states.length - 1]),
  sampleStates: simConst540.states.filter((_, i) => i % 20 === 0 || i === simConst540.states.length - 1).map(compactState)
};

out.PI03_constantRadiusAndEU1230.eu1230Catalog = {};
for (const [id, v] of Object.entries(VEHICLE_CATALOG)) {
  const vehClone = cloneVehicleProfile(id);
  const euRes = evaluateEURegulation1230Maneuverability(vehClone, { stepSizeM: 0.05 });
  out.PI03_constantRadiusAndEU1230.eu1230Catalog[id] = {
    vehicle: vehClone,
    metrics: computeDerivedVehicleMetrics(vehClone),
    euResult: euRes
  };
}

// ============================================================================
// PI-04: Marcha atrás (recta perturbada próxima al plegado, arco en retroceso y spline)
// ============================================================================
// 4a. Recta marcha atrás con perturbación inicial gamma_0 = 5° durante 20 m (crecimiento exponencial hasta ~60°)
const manRevStraight = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 5.0 },
  segments: [{ type: "straight", length: 20.0, direction: -1 }]
};
const simRevStraight = simulateManeuver(vehRen, manRevStraight, { straightStep: 0.05 });
out.PI04_reverseMotion.straightPerturbed5Deg_20m = {
  vehicle: vehRen,
  maneuver: manRevStraight,
  summary: simRevStraight.summary,
  states: simRevStraight.states.map(compactState)
};

// 4b. Arco marcha atrás R=25 m, 45°
const manRevArc = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0.0 },
  segments: [{ type: "arc", radius: 25.0, angle: 45.0, direction: -1 }]
};
const simRevArc = simulateManeuver(vehRen, manRevArc, { straightStep: 0.05, arcStepDeg: 0.25 });
out.PI04_reverseMotion.curvedReverseArc_R25_45 = {
  vehicle: vehRen,
  maneuver: manRevArc,
  summary: simRevArc.summary,
  states: simRevArc.states.map(compactState)
};

// 4c. Spline marcha atrás factible (atraque S suave), horquilla imposible (jackknife > 85°) y multicuerpo EMS
const wpsRevGentleS = [
  [48, 3.0],
  [36, 2.8],
  [24, 1.5],
  [12, 0.2],
  [0, 0]
];
const builtRevGentleS = buildSegmentsFromSplineWaypoints(wpsRevGentleS, -1, { stepM: 0.05, vehicle: vehRen });
const simRevGentleS = simulateManeuver(vehRen, builtRevGentleS, { straightStep: 0.05 });
out.PI04_reverseMotion.reverseSplineGentleDockS = {
  waypoints: wpsRevGentleS,
  summary: simRevGentleS.summary,
  states: simRevGentleS.states.map(compactState)
};

const wpsRevDockS = [
  [30, 6],
  [22, 5.5],
  [14, 2.5],
  [7, 0.3],
  [0, 0]
];
const builtRevDockS = buildSegmentsFromSplineWaypoints(wpsRevDockS, -1, { stepM: 0.05, vehicle: vehRen });
const simRevDockS = simulateManeuver(vehRen, builtRevDockS, { straightStep: 0.05 });
out.PI04_reverseMotion.reverseSplineFeasibleDockS = {
  waypoints: wpsRevDockS,
  summary: simRevDockS.summary,
  states: simRevDockS.states.map(compactState)
};

const wpsRevHairpin = [
  [0, 0],
  [-6, 0],
  [-9, 4],
  [-6, 8],
  [0, 8]
];
const builtRevHairpin = buildSegmentsFromSplineWaypoints(wpsRevHairpin, -1, { stepM: 0.05, vehicle: vehRen });
const simRevHairpin = simulateManeuver(vehRen, builtRevHairpin, { straightStep: 0.05 });
out.PI04_reverseMotion.reverseSplineImpossibleHairpin = {
  waypoints: wpsRevHairpin,
  summary: simRevHairpin.summary,
  endState: compactState(simRevHairpin.states[simRevHairpin.states.length - 1])
};

const builtRevEMS = buildSegmentsFromSplineWaypoints(wpsRevDockS, -1, { stepM: 0.05, vehicle: vehEMS });
const simRevEMS = simulateManeuver(vehEMS, builtRevEMS, { straightStep: 0.05 });
const colRevEMS = evaluateObstacleInterferences(simRevEMS, [], { safetyMargin: 0.30, vehicle: vehEMS });
out.PI04_reverseMotion.reverseSplineMultibodyEMS = {
  summary: simRevEMS.summary,
  interferenceGlobalStatus: colRevEMS.globalStatus,
  kinematicInvalid: colRevEMS.kinematicInvalid,
  endState: compactState(simRevEMS.states[simRevEMS.states.length - 1])
};

// ============================================================================
// PI-05: Marcha atrás con cambio de dirección (maniobra en K avance -> retroceso -> avance)
// ============================================================================
const kTurnWaypoints = [
  { x: 0, y: 0, direction: 1, directionExplicit: true },
  { x: 18, y: 0, direction: 1, directionExplicit: true },
  { x: 28, y: 7, direction: -1, directionExplicit: true }, // Cúspide 1: inversión a marcha atrás con desvío angular
  { x: 15, y: 12, direction: 1, directionExplicit: true }, // Cúspide 2: inversión a avance
  { x: 32, y: 18, direction: 1, directionExplicit: true }
];
const builtKFillet = buildSegmentsFromWaypoints(kTurnWaypoints, 10.0, 1, { mode: "fillet", vehicle: vehSpainT });
const simKFillet = simulateManeuver(vehSpainT, builtKFillet, { straightStep: 0.05, arcStepDeg: 0.5 });

const builtKSpline = buildSegmentsFromSplineWaypoints(kTurnWaypoints, 1, { stepM: 0.05, vehicle: vehSpainT });
const simKSpline = simulateManeuver(vehSpainT, builtKSpline, { straightStep: 0.05 });

out.PI05_reverseDirectionChange = {
  waypoints: kTurnWaypoints,
  filletMode: {
    maneuver: builtKFillet,
    summary: simKFillet.summary,
    states: simKFillet.states.map(compactState)
  },
  splineMode: {
    summary: simKSpline.summary,
    states: simKSpline.states.map(compactState)
  }
};

// ============================================================================
// PI-06: Maniobra en espacio reducido (atraque en muelle entre camiones + autocolisión)
// ============================================================================
const dockPreset = PRESET_SCENARIOS.loading_dock_reverse;
const simDock = buildCompleteSimulationResult(vehDaf, dockPreset.maneuver, {
  straightStepM: 0.05,
  arcStepDeg: 0.5,
  safetyMarginM: dockPreset.safetyMarginM
});
const colDock = evaluateObstacleInterferences(simDock, dockPreset.obstacles, {
  safetyMargin: dockPreset.safetyMarginM,
  vehicle: vehDaf
});
out.PI06_tightSpaceAndSelfCollision.loadingDockPreset = {
  vehicle: vehDaf,
  safetyMarginM: dockPreset.safetyMarginM,
  obstacles: dockPreset.obstacles,
  summary: simDock.summary,
  interferenceReport: colDock,
  states: simDock.states.map(compactState)
};

// Autocolisión: tractora corta wb=3.20 m vs tractora estándar wb=3.80 m en plegado marcha atrás
const vehShortCab = cloneVehicleProfile("renault_t_4x2_sko");
vehShortCab.tractor.wheelbase = 3.20;
vehShortCab.tractor.frontOverhang = 1.25;
const manJackknife = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 25.0 },
  segments: [{ type: "straight", length: 18.0, direction: -1 }]
};
const simShortJK = buildCompleteSimulationResult(vehShortCab, manJackknife, { straightStepM: 0.05 });
const colShortJK = evaluateObstacleInterferences(simShortJK, [], 0.30);

const simStdJK = buildCompleteSimulationResult(vehRen, manJackknife, { straightStepM: 0.05 });
const colStdJK = evaluateObstacleInterferences(simStdJK, [], 0.30);

out.PI06_tightSpaceAndSelfCollision.selfCollisionShortVsStandardTractor = {
  shortTractor320: {
    maxArticDeg: simShortJK.summary.maxArticulationAngleDeg,
    anyArticExceeded: simShortJK.summary.anyArticulationExceeded,
    globalStatus: colShortJK.globalStatus,
    hasSelfCollision: colShortJK.obstacleReports.some((r) => r.obstacleId === "__self_collision__")
  },
  standardTractor380: {
    maxArticDeg: simStdJK.summary.maxArticulationAngleDeg,
    anyArticExceeded: simStdJK.summary.anyArticulationExceeded,
    globalStatus: colStdJK.globalStatus,
    hasSelfCollision: colStdJK.obstacleReports.some((r) => r.obstacleId === "__self_collision__")
  }
};

// ============================================================================
// PI-07: Detección de obstáculos próximos, arcos frontera y CCD entre pasos
// ============================================================================
const deg = (d) => (d * Math.PI) / 180;
const boxWest = [[-12, -1], [-8, -1], [-8, 1], [-12, 1]];
const boxEastInner = [[8.0, -1.5], [9.6, -1.5], [9.6, 1.5], [8.0, 1.5]];
out.PI07_obstaclesArcsAndCCD.arcBoundaryCases = {
  wrapZero_350_to_10_vs_westBox: {
    poly: boxWest, cx: 0, cy: 0, r: 10, startDeg: 350, endDeg: 10,
    res: polygonToArcDistance(boxWest, 0, 0, 10, deg(350), deg(10)),
    verts: getObstacleVertices({ shape: "arc_curb", x: 0, y: 0, radius: 10, startAngleDeg: 350, endAngleDeg: 10 })
  },
  reversedSign_45_to_neg45_vs_westBox: {
    poly: boxWest, cx: 0, cy: 0, r: 10, startDeg: 45, endDeg: -45,
    res: polygonToArcDistance(boxWest, 0, 0, 10, deg(45), deg(-45)),
    verts: getObstacleVertices({ shape: "arc_curb", x: 0, y: 0, radius: 10, startAngleDeg: 45, endAngleDeg: -45 })
  },
  concaveInnerVertex_neg30_to_30: {
    poly: boxEastInner, cx: 0, cy: 0, r: 10, startDeg: -30, endDeg: 30,
    res: polygonToArcDistance(boxEastInner, 0, 0, 10, deg(-30), deg(30)),
    verts: getObstacleVertices({ shape: "arc_curb", x: 0, y: 0, radius: 10, startAngleDeg: -30, endAngleDeg: 30 })
  },
  positiveDescending_120_to_30_vs_northBox: {
    poly: [[-1, 8], [1, 8], [1, 9.5], [-1, 9.5]], cx: 0, cy: 0, r: 10, startDeg: 120, endDeg: 30,
    res: polygonToArcDistance([[-1, 8], [1, 8], [1, 9.5], [-1, 9.5]], 0, 0, 10, deg(120), deg(30)),
    verts: getObstacleVertices({ shape: "arc_curb", x: 0, y: 0, radius: 10, startAngleDeg: 120, endAngleDeg: 30 })
  }
};

// CCD: bolardo delgado (r = 0.08 m) entre pasos gruesos (avance recto con paso 2.5 m) vs bolardo interior cóncavo a 35 mm
const manCoarse = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
  segments: [{ type: "straight", length: 20.0, direction: 1 }]
};
const simCoarse = simulateManeuver(vehRigid, manCoarse, { straightStep: 7.5 }); // Solo 4 estados separados 6.67 m (> longitud rígido? probemos vehículo corto furgón 5.99 m con paso 7.0 m)
const vehVan = cloneVehicleProfile("spain_furgon_f"); // L = 6.00 m
const simVanCoarse = simulateManeuver(vehVan, {
  startPose: { x: 0, y: 0, headingDeg: 0 },
  segments: [{ type: "straight", length: 21.0, direction: 1 }]
}, { straightStep: 10.5 }); // Estados en x=0, 10.5, 21.0 -> hueco entre [0-1.65..0+4.35] y [10.5-1.65..10.5+4.35] es x in [4.35, 8.85]!
const bollardMidGap = [{ id: "b_gap", name: "Bolardo entre pasos", type: "pillar", shape: "circle", x: 6.5, y: 0.0, radius: 0.10 }];
const ccdOnRes = evaluateObstacleInterferences(simVanCoarse, bollardMidGap, { safetyMargin: 0.20, enableCCD: true, vehicle: vehVan });
const ccdOffRes = evaluateObstacleInterferences(simVanCoarse, bollardMidGap, { safetyMargin: 0.20, enableCCD: false, vehicle: vehVan });

// Sensibilidad de paso CCD frente a bolardo interior situado a +40 mm del borde interior exacto en giro R=12.5 m
// Para daf_xf_4x2_eu en R_ref = 12.5 m (centro en (0, 12.5)): radio interior exacto del semirremolque en régimen estacionario
const simInnerRef = simulateManeuver(vehDaf, {
  startPose: { x: 0, y: 0, headingDeg: 0 },
  segments: [{ type: "arc", radius: 12.5, angle: 360, direction: 1 }]
}, { arcStepDeg: 0.1 });
const stMid = simInnerRef.states[Math.floor(simInnerRef.states.length * 0.75)];
// Distancia mínima exacta del eje del semirremolque al centro (0, 12.5) menos semiancho
const rTrCenter = Math.hypot(stMid.tx - 0, stMid.ty - 12.5);
const rInnerExact = rTrCenter - vehDaf.trailer.width / 2;
const rBollardCenter = rInnerExact - 0.15; // Centro del bolardo r=0.11 m -> holgura real exacta = 0.040 m (40 mm, sin colisión física)
const innerBollard = [{
  id: "b_inner",
  name: "Bolardo interior +40 mm",
  type: "pillar",
  shape: "circle",
  x: 0.0,
  y: 12.5 + rBollardCenter, // ángulo +90°
  radius: 0.11
}];
const ccdInnerByStep = [];
for (const aStep of [2.0, 1.0, 0.5, 0.25, 0.1]) {
  const sTurn = simulateManeuver(vehDaf, {
    startPose: { x: 0, y: 0, headingDeg: 0 },
    segments: [{ type: "arc", radius: 12.5, angle: 360, direction: 1 }]
  }, { arcStepDeg: aStep });
  const rCol = evaluateObstacleInterferences(sTurn, innerBollard, { safetyMargin: 0.02, enableCCD: true, vehicle: vehDaf });
  ccdInnerByStep.push({
    arcStepDeg: aStep,
    status: rCol.globalStatus,
    minClearanceM: rCol.minClearanceM
  });
}

out.PI07_obstaclesArcsAndCCD.ccdTunnelingAndInnerSensitivity = {
  interStepTunnelingVan: {
    statesX: simVanCoarse.states.map((s) => s.x),
    ccdEnabledStatus: ccdOnRes.globalStatus,
    ccdEnabledMinDistM: ccdOnRes.minClearanceM,
    ccdDisabledStatus: ccdOffRes.globalStatus,
    ccdDisabledMinDistM: ccdOffRes.minClearanceM
  },
  innerConcaveBollard40mm: {
    rInnerExactM: rInnerExact,
    expectedClearanceM: 0.040,
    byArcStep: ccdInnerByStep
  }
};

// ============================================================================
// PI-08: Convergencia multi-paso (clotoide S multicuerpo, recta perturbada multicuerpo, spline front_axle)
// ============================================================================
const manClothoidS = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
  segments: [
    { type: "clothoid", length: 18.0, kStart: 0.0, kEnd: 0.07, direction: 1 },
    { type: "clothoid", length: 18.0, kStart: 0.07, kEnd: -0.07, direction: 1 }
  ]
};
out.PI08_convergenceAndOrder.clothoidS_EMS = [];
for (const ds of [0.40, 0.20, 0.10, 0.05, 0.025]) {
  const s = simulateManeuver(vehEMS, manClothoidS, { straightStep: ds });
  out.PI08_convergenceAndOrder.clothoidS_EMS.push({
    ds,
    totalStates: s.states.length,
    endState: compactState(s.states[s.states.length - 1])
  });
}

const manStraightPertEMS = {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 20.0 },
  segments: [{ type: "straight", length: 16.0, direction: 1 }]
};
out.PI08_convergenceAndOrder.straightPert20_EMS = [];
for (const ds of [0.40, 0.20, 0.10, 0.05, 0.025]) {
  const s = simulateManeuver(vehEMS, manStraightPertEMS, { straightStep: ds });
  out.PI08_convergenceAndOrder.straightPert20_EMS.push({
    ds,
    totalStates: s.states.length,
    step0: compactState(s.states[0]),
    step1: compactState(s.states[1]),
    endState: compactState(s.states[s.states.length - 1])
  });
}

out.PI08_convergenceAndOrder.splineFrontAxleCircle_Rf13 = [];
for (const ds of [0.40, 0.20, 0.10, 0.05, 0.025]) {
  const arcLen = 13.0 * (Math.PI / 2);
  const nPts = Math.round(arcLen / ds);
  const exactSamples = [];
  for (let k = 0; k <= nPts; k++) {
    const a = (k / nPts) * (Math.PI / 2);
    exactSamples.push({
      x: 13.0 * Math.sin(a),
      y: 13.0 * (1 - Math.cos(a)),
      headingRad: a,
      curvature: 1 / 13.0,
      radius: 13.0
    });
  }
  const s = simulateManeuver(vehRen, {
    startPose: { x: -vehRen.tractor.wheelbase, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    steeringReferencePoint: "front_axle",
    segments: [{ type: "spline", direction: 1, samples: exactSamples, length: arcLen, minRadius: 13.0, steeringReferencePoint: "front_axle" }]
  }, { straightStep: ds, steeringReferencePoint: "front_axle" });
  out.PI08_convergenceAndOrder.splineFrontAxleCircle_Rf13.push({
    ds,
    totalStates: s.states.length,
    endState: compactState(s.states[s.states.length - 1])
  });
}

// ============================================================================
// SONDEOS ADVERSARIALES ESPECÍFICOS (N-01 .. N-06)
// ============================================================================

// N-01: evaluateEURegulation1230Maneuverability ignora maxSteerAngleDeg mecánico en vehículos personalizados
const vehRestrictedSteer = cloneVehicleProfile("daf_xf_4x2_eu");
vehRestrictedSteer.id = "custom_restricted_steer_18deg";
vehRestrictedSteer.tractor.maxSteerAngleDeg = 18.0; // Físicamente incapaz de girar R_ext = 12.50 m (requiere 22.84°)
const euRestricted = evaluateEURegulation1230Maneuverability(vehRestrictedSteer, { stepSizeM: 0.05 });
out.adversarialFindings.N01_eu1230IgnoresMaxSteerLimit = {
  maxSteerAngleDeg: vehRestrictedSteer.tractor.maxSteerAngleDeg,
  steerAngleEquivRequiredDeg: euRestricted.steerAngleEquivDeg,
  compliantReturned: euRestricted.compliant,
  euResult: euRestricted
};

// N-02: Salto de recuperación post-saturación en spline en avance (curva cerrada R=2.5 m seguida de recta)
const wpsSatThenStraight = [
  [0, 0],
  [5, 0],
  [7.5, 2.5],
  [5, 5],
  [0, 5],
  [-12, 5]
];
for (const refMode of ["rear_axle", "front_axle"]) {
  const builtSat = buildSegmentsFromSplineWaypoints(wpsSatThenStraight, 1, {
    stepM: 0.15,
    vehicle: vehRen,
    steeringReferencePoint: refMode
  });
  const simSat = simulateManeuver(vehRen, builtSat, { straightStep: 0.15, steeringReferencePoint: refMode });
  const colSat = evaluateObstacleInterferences(simSat, [], { safetyMargin: 0.30, vehicle: vehRen });
  let maxStepJumpM = 0;
  let jumpStepIdx = -1;
  for (let i = 1; i < simSat.states.length; i++) {
    const d = Math.hypot(simSat.states[i].x - simSat.states[i - 1].x, simSat.states[i].y - simSat.states[i - 1].y);
    if (d > maxStepJumpM) {
      maxStepJumpM = d;
      jumpStepIdx = i;
    }
  }
  out.adversarialFindings[`N02_saturatedSplineRecovery_${refMode}`] = {
    anySteerExceeded: simSat.summary.anySteerExceeded,
    interferenceStatus: colSat.globalStatus,
    nominalStepM: 0.15,
    maxTractorStepJumpM: Number(maxStepJumpM.toFixed(4)),
    jumpStepIdx
  };
}

// N-03: Desfase longitudinal OBB / Viewer3D vs polígono 2D cuando se activa eje autodireccional pasivo
const vehSelfSteer = cloneVehicleProfile("daf_xf_4x2_eu");
vehSelfSteer.trailer.hasSelfSteeringAxle = true; // L_eff = 7.63 - 0.655 = 6.975 m
const simSelfSteer = buildCompleteSimulationResult(vehSelfSteer, {
  startPose: { x: 0, y: 0, headingDeg: 0 },
  segments: [{ type: "straight", length: 5.0, direction: 1 }]
}, { straightStepM: 0.5 });
const st0 = simSelfSteer.states[0];
// En heading = 0: kingpin está en hx = 0.585; poly2D frente = max x de trailerPolygon; OBB frente = max x de obbs[1].corners
const poly2DFrontX = Math.max(...st0.trailerPolygon.map((p) => p[0]));
const poly2DRearX = Math.min(...st0.trailerPolygon.map((p) => p[0]));
const obbTrailer = simSelfSteer.obbs[1];
const obbFrontX = Math.max(...obbTrailer.corners.map((p) => p[0]));
const obbRearX = Math.min(...obbTrailer.corners.map((p) => p[0]));
out.adversarialFindings.N03_selfSteeringOBBAnd3DShift = {
  kingpinX: st0.hitch[0],
  declaredFrontOverhang: vehSelfSteer.trailer.frontOverhang,
  expectedFrontX: Number((st0.hitch[0] + vehSelfSteer.trailer.frontOverhang).toFixed(4)),
  poly2DFrontX: Number(poly2DFrontX.toFixed(4)),
  obbFrontX: Number(obbFrontX.toFixed(4)),
  obbVsPoly2DShiftM: Number((obbFrontX - poly2DFrontX).toFixed(4)),
  poly2DLengthM: Number((poly2DFrontX - poly2DRearX).toFixed(4)),
  obbLengthM: Number((obbFrontX - obbRearX).toFixed(4))
};

// N-04: Autocolisión entre remolques omitida si se pasa array crudo states[] sin options.vehicle
const vehEMSTight = cloneVehicleProfile("ems_megatruck_2525");
const simEMSJack = simulateManeuver(vehEMSTight, {
  startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 35.0 },
  segments: [{ type: "straight", length: 22.0, direction: -1 }]
}, { straightStep: 0.1 });
const colWithVeh = evaluateObstacleInterferences(simEMSJack.states, [], { vehicle: vehEMSTight });
const colRawNoVeh = evaluateObstacleInterferences(simEMSJack.states, []);
out.adversarialFindings.N04_rawStatesSelfCollisionBypass = {
  withVehicleStatus: colWithVeh.globalStatus,
  withVehicleHasSelfCol: colWithVeh.obstacleReports.some((r) => r.obstacleId === "__self_collision__"),
  rawStatesNoVehicleStatus: colRawNoVeh.globalStatus,
  rawStatesNoVehicleHasSelfCol: colRawNoVeh.obstacleReports.some((r) => r.obstacleId === "__self_collision__")
};

// N-05: Fallback de signo positivo +(rearOverhang || 0) en clotoide cuando un multicuerpo personalizado omite hitchOffset
const vehCustomMulti = cloneVehicleProfile("ems_megatruck_2525");
delete vehCustomMulti.trailers[0].hitchOffset; // Debería usar -rearOverhang (-2.60 m) igual que en init/straight/arc
const simCustomMultiCloth = simulateManeuver(vehCustomMulti, {
  startPose: { x: 0, y: 0, headingDeg: 0 },
  segments: [{ type: "clothoid", length: 5.0, kStart: 0.0, kEnd: 0.05, direction: 1 }]
}, { straightStep: 0.5 });
const s0c = simCustomMultiCloth.states[0];
const s1c = simCustomMultiCloth.states[1];
const hitchJumpStep1M = Math.hypot(
  s1c.trailers[1].hitch[0] - s0c.trailers[1].hitch[0],
  s1c.trailers[1].hitch[1] - s0c.trailers[1].hitch[1]
);
out.adversarialFindings.N05_clothoidMissingHitchOffsetFallback = {
  step0_tr1_hitch: s0c.trailers[1].hitch,
  step1_tr1_hitch: s1c.trailers[1].hitch,
  nominalStepM: 0.5,
  hitchJumpStep1M: Number(hitchJumpStep1M.toFixed(4))
};

// ============================================================================
// VERIFICACIÓN DE BUNDLE STANDALONE, WORKER VM, EXPORTACIONES E I18N
// ============================================================================
const htmlContent = fs.readFileSync(path.join(REPO_ROOT, "TurnSim_Standalone.html"), "utf8");
const inlineJsBlocks = [...htmlContent.matchAll(/<script(?:\s([^>]*))?>([\s\S]*?)<\/script>/gi)]
  .filter((m) => !(m[1] && /ld\+json/i.test(m[1])))
  .map((m) => m[2])
  .filter((s) => s.trim().length > 0);
for (const blk of inlineJsBlocks) {
  new vm.Script(blk);
}

const workerMsgs = [];
const sandbox = {
  self: { postMessage(msg) { workerMsgs.push(msg); } },
  navigator: { userAgent: "node-vm" },
  console, Math, Number, Array, Object, Boolean, String, JSON, Float64Array, Int32Array, Map, Set, Date, Error, TypeError, RangeError, isFinite, isNaN, parseFloat, parseInt
};
sandbox.globalThis = sandbox;
vm.runInNewContext(INLINE_WORKER_SOURCE, sandbox);
sandbox.self.onmessage({
  data: {
    id: 101,
    action: "RECOMPUTE_ALL",
    payload: {
      vehicle: vehEMS,
      maneuver: man180,
      obstacles: PRESET_SCENARIOS.industrial_turn_90.obstacles,
      safetyMarginM: 0.30,
      options: { straightStepM: 0.10, arcStepDeg: 0.5, safetyMarginM: 0.30 }
    }
  }
});
const wRes1 = workerMsgs[0];

// Exportaciones DXF, SVG, HTML y resumen normativo
const dxfEMS = generateDXFContent(wRes1.simResult, PRESET_SCENARIOS.industrial_turn_90.obstacles, [], {
  originOffset: { x: 440000, y: 4474000 },
  referenceAxes: [{ id: "ax1", name: "Eje Vial", vertices: [[0, 0], [20, 0]] }]
});
// Contar polilíneas en 0_HUELLA_NEUMATICO y comprobar si hay polilíneas idénticas duplicadas (N-06)
const dxfLines = dxfEMS.split(/\r?\n/);
let wheelPolyCount = 0;
for (let i = 0; i < dxfLines.length - 4; i++) {
  if (dxfLines[i] === "0" && (dxfLines[i + 1] === "POLYLINE" || dxfLines[i + 1] === "LWPOLYLINE")) {
    if (dxfLines[i + 2] === "8" && dxfLines[i + 3] === "0_HUELLA_NEUMATICO") {
      wheelPolyCount++;
    }
  }
}
const dxfHasAc1015Header = dxfEMS.includes("$ACADVER\n1\nAC1015");
const dxfHasSubclassMarkers100 = dxfEMS.includes("\n100\nAcDbEntity\n");
const dxfRoundTripParsed = parseDXF(dxfEMS);
const wheelKeysEMS = Object.keys(wRes1.simResult.traces.wheels).filter(
  (k) => (k.endsWith("_left") || k.endsWith("_right")) && wRes1.simResult.traces.wheels[k].length > 1
);
const secLeft = JSON.stringify(wRes1.simResult.traces.wheels.secondary_left);
const tr2Left = JSON.stringify(wRes1.simResult.traces.wheels.trailer_2_left);

const svgEMS = generateSVGDiagram(
  wRes1.simResult,
  wRes1.interferenceReport,
  [{ id: "bnd1", name: "Límite abierto", type: "boundary", vertices: [[0, -5], [15, -5], [15, 5]] }],
  { envelope: true, margin: true, obstacles: true }
);

const simRigid = buildCompleteSimulationResult(vehRigid, man90, { straightStepM: 0.1, arcStepDeg: 1.0, safetyMarginM: 0.30 });
const htmlRigid = openStructuredTechnicalReport({
  vehicle: vehRigid,
  maneuver: man90,
  simResult: simRigid,
  interferenceReport: {
    globalStatus: "MARGIN_VIOLATION",
    globalStatusLabel: "MARGEN INSUFICIENTE",
    safetyMarginM: 0.30,
    minClearanceM: 0.12,
    obstacleReports: []
  }
});
const normMargin = buildNormativeComplianceSummary({
  vehicle: vehRigid,
  maneuver: man90,
  simResult: simRigid,
  interferenceReport: {
    globalStatus: "MARGIN_VIOLATION",
    safetyMarginM: 0.30,
    minClearanceM: 0.12
  }
});

const builtSpline = buildSegmentsFromSplineWaypoints([[0, 0], [12, 0], [22, 8]], 1, { stepM: 0.1, vehicle: vehDaf });
const simSpline = buildCompleteSimulationResult(vehDaf, builtSpline, { straightStepM: 0.1 });
const mdSplineCloth = generateMarkdownTechnicalReport({
  vehicle: vehDaf,
  maneuver: {
    startPose: { x: 0, y: 0, headingDeg: 0 },
    segments: [
      ...builtSpline.segments,
      { type: "clothoid", length: 12.0, kStart: 0.0, kEnd: 0.05, direction: 1 }
    ]
  },
  simResult: simSpline,
  interferenceReport: { globalStatus: "CLEAR", safetyMarginM: 0.30, minClearanceM: 1.5, obstacleReports: [] }
});

out.bundleAndExportsVerification = {
  standaloneHtmlIdenticalHashes:
    new Set([
      fileHashes["TurnSim_Standalone.html"].sha256,
      fileHashes["index.html"].sha256,
      fileHashes["simulacion_threejs.html"].sha256,
      fileHashes["web/index.html"].sha256,
      fileHashes["web/simulacion_threejs.html"].sha256
    ]).size === 1,
  inlineScriptBlocksSyntaxValid: inlineJsBlocks.length,
  workerVmSuccess: Boolean(wRes1?.success),
  dxfHasHeaderInsunits6: dxfEMS.includes("$INSUNITS\n70\n6"),
  dxfHasAc1015Header,
  dxfHasSubclassMarkers100,
  dxfRoundTripEntitiesCount: dxfRoundTripParsed?.entities?.length || 0,
  dxfHasReferenceAxesLayer: dxfEMS.includes("0_EJES_REFERENCIA"),
  dxfWheelPolylineCountEMS: wheelPolyCount,
  dxfWheelKeysEMS: wheelKeysEMS,
  N06_duplicateSecondaryAndTrailer2WheelTrace: secLeft === tr2Left && secLeft.length > 10,
  svgBoundaryRenderedAsPolylineOpen: svgEMS.includes("<polyline") && !svgEMS.includes('id="bnd1"'),
  rigidHtmlReportGeneratedCleanly: typeof htmlRigid === "string" && htmlRigid.includes("<!DOCTYPE html>") && !htmlRigid.includes("NaN"),
  marginViolationComplianceIsFalse: normMargin.clearanceCompliant === false,
  markdownSplineHasRealLength: !mdSplineCloth.includes("Longitud $L = 0.00\\text{ m}$"),
  markdownClothoidHasNoNaN: !mdSplineCloth.includes("NaN"),
  enLocaleCleanOfSpanish: !JSON.stringify(LOCALES.en).includes("Borrar trazado")
};

const outPath = path.join(__dirname, "phase6_turnsim_probe_outputs.json");
fs.writeFileSync(outPath, JSON.stringify(out, null, 2), "utf8");
console.log(`Fase 6 — Sondeo TurnSim completado: ${outPath}`);
