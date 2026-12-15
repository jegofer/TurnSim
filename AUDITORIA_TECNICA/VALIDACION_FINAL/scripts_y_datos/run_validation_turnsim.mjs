/**
 * Batería de validación técnica independiente para TurnSim (solo lectura sobre web/js/).
 * Reproduce EXP-01..18 y ejecuta campañas KIN, NUM, REV, GEO, COL, CAT y STR.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import {
  VEHICLE_CATALOG,
  cloneVehicleProfile,
  computeDerivedVehicleMetrics,
  validateVehicleParams,
  computeEffectiveTrailerWheelbase,
  buildCombinedVehicle
} from "../../../web/js/models/vehicles.js";

import {
  simulateManeuver,
  buildSegmentsFromWaypoints,
  simulatePathFollowing,
  sampleCatmullRomSpline
} from "../../../web/js/engine/kinematics.js";

import {
  buildCompleteSimulationResult,
  computeSweptEnvelope,
  computeAdaptiveSampledIndices
} from "../../../web/js/engine/envelope.js";

import {
  evaluateObstacleInterferences,
  evaluateEURegulation1230Maneuverability,
  polygonToArcDistance,
  polygonToCircleDistance,
  polygonToGeometryDistance,
  PRESET_SCENARIOS
} from "../../../web/js/engine/collisions.js";

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);

function compactState(s) {
  return {
    stepIndex: s.stepIndex,
    x: s.x,
    y: s.y,
    heading: s.heading,
    dist: s.dist,
    signedDist: s.signedDist,
    direction: s.direction,
    curvature: s.curvature,
    steerAngleRad: s.steerAngleRad,
    steerAngleDeg: s.steerAngleDeg,
    hitch: s.hitch,
    tx: s.tx,
    ty: s.ty,
    theading: s.theading,
    articulationAngleDeg: s.articulationAngleDeg,
    exceedsMaxSteer: s.exceedsMaxSteer,
    exceedsMaxArticulation: s.exceedsMaxArticulation,
    tractorFrontAxle: s.tractorFrontAxle || null,
    tractorRearAxle: s.tractorRearAxle || null,
    trailerAxles: s.trailerAxles || null,
    tractorPolygon: s.tractorPolygon,
    trailerPolygon: s.trailerPolygon,
    trailers: (s.trailers || []).map((t) => ({
      index: t.index,
      tx: t.tx,
      ty: t.ty,
      theading: t.theading,
      hitch: t.hitch,
      articulationAngleDeg: t.articulationAngleDeg,
      axles: t.axles || null,
      polygon: t.polygon
    }))
  };
}

function packSim(id, label, vehicle, maneuver, simResult, extra = {}) {
  return {
    id,
    label,
    vehicle: {
      id: vehicle.id,
      name: vehicle.name,
      hasTrailer: vehicle.hasTrailer,
      isRigid: Boolean(vehicle.isRigid || vehicle.tractor?.isRigid || !vehicle.hasTrailer),
      tractor: vehicle.tractor,
      trailer: vehicle.trailer,
      trailers: vehicle.trailers || null,
      limits: vehicle.limits || null
    },
    maneuver,
    summary: simResult.summary,
    envelope: simResult.envelope || null,
    envelopeHoles: simResult.envelopeHoles || null,
    marginEnvelope: simResult.marginEnvelope || null,
    marginEnvelopeHoles: simResult.marginEnvelopeHoles || null,
    traces: simResult.traces || null,
    states: simResult.states.map(compactState),
    ...extra
  };
}

const vehT = cloneVehicleProfile("spain_camion_articulado_t");
const vehRenault = cloneVehicleProfile("renault_t_4x2_sko");
const vehRigid = cloneVehicleProfile("spain_camion_ligero_c");
const vehRigid2 = cloneVehicleProfile("rigid_truck_2axle");
const vehTurismo = cloneVehicleProfile("standard_turismo_p");
const vehFurgon = cloneVehicleProfile("spain_furgon_f");
const vehBus15 = cloneVehicleProfile("coach_bus_15m");
const vehRoadTrain = cloneVehicleProfile("road_train_1875");
const vehEMS = cloneVehicleProfile("ems_megatruck_2525");

// =========================================================================
// 1. FASE B: REPRODUCCIÓN EXACTA DE EXP-01..EXP-18
// =========================================================================
const cases = {};

{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 100, direction: 1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.1, safetyMarginM: 0.3 });
  cases["EXP-01"] = packSim("EXP-01", "Movimiento rectilíneo 100 m (Articulado T)", vehT, man, res);
}

{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 12.5, angle: 540, direction: 1 }] };
  const res = buildCompleteSimulationResult(vehRenault, man, { straightStepM: 0.05, arcStepDeg: 0.5, safetyMarginM: 0.3 });
  cases["EXP-02"] = packSim("EXP-02", "Giro circular constante R=12.5 m, 540° (Renault T480+S.KO)", vehRenault, man, res);
}

{
  const man = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    segments: [
      { type: "straight", length: 15, direction: 1 },
      { type: "arc", radius: 12.5, angle: 90, direction: 1 },
      { type: "straight", length: 25, direction: 1 }
    ]
  };
  const res = buildCompleteSimulationResult(vehRenault, man, { straightStepM: 0.05, arcStepDeg: 0.5, safetyMarginM: 0.3 });
  cases["EXP-03"] = packSim("EXP-03", "Giro 90° estándar (15m + R=12.5m/90° + 25m)", vehRenault, man, res);
}

{
  const manFront = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    steeringReferencePoint: "front_axle",
    segments: [
      { type: "straight", length: 10, direction: 1 },
      { type: "arc", radius: 10.3, angle: 180, direction: 1, steeringReferencePoint: "front_axle" },
      { type: "straight", length: 10, direction: 1 }
    ]
  };
  const resFront = buildCompleteSimulationResult(vehT, manFront, { straightStepM: 0.05, arcStepDeg: 0.5, steeringReferencePoint: "front_axle" });
  cases["EXP-04"] = packSim("EXP-04", "Giro 180° en U (R_f=10.3 m ref eje delantero)", vehT, manFront, resFront);
}

{
  const man = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    segments: [
      { type: "arc", radius: 14, angle: 45, direction: 1 },
      { type: "arc", radius: 14, angle: -45, direction: 1 }
    ]
  };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.05, arcStepDeg: 0.5, safetyMarginM: 0.3 });
  const ppRes = simulatePathFollowing(vehT, [
    [0, 0], [10, 0], [20, 6], [30, 14], [40, 14]
  ], { stepSizeM: 0.1 });
  cases["EXP-05"] = packSim("EXP-05", "Maniobra en S (+45° / -45° sin recta intermedia)", vehT, man, res, {
    purePursuitSummary: ppRes.summary,
    purePursuitEndState: compactState(ppRes.states[ppRes.states.length - 1])
  });
}

{
  const man = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    segments: [{ type: "clothoid", length: 20, kStart: 0, kEnd: 1 / 12.5, direction: 1 }]
  };
  const res = buildCompleteSimulationResult(vehRenault, man, { straightStepM: 0.05, safetyMarginM: 0.3 });
  cases["EXP-06"] = packSim("EXP-06", "Clotoide de transición L=20 m (k: 0 -> 0.08 m^-1)", vehRenault, man, res);
}

{
  const man = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    segments: [{ type: "arc", radius: 6.5, angle: 180, direction: 1 }]
  };
  const res = buildCompleteSimulationResult(vehRenault, man, { straightStepM: 0.05, arcStepDeg: 0.5 });
  const manClipped = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    steeringReferencePoint: "front_axle",
    segments: [{ type: "arc", radius: 2.0, angle: 90, direction: 1, steeringReferencePoint: "front_axle" }]
  };
  const simClipped = simulateManeuver(vehRenault, manClipped, { steeringReferencePoint: "front_axle" });
  cases["EXP-07"] = packSim("EXP-07", "Giro cerrado R=6.5 m (próximo al límite de dirección)", vehRenault, man, res, {
    frontAxleUnderMinRadiusSummary: simClipped.summary
  });
}

{
  const scGl = PRESET_SCENARIOS.roundabout_standard || Object.values(PRESET_SCENARIOS)[1];
  const res = buildCompleteSimulationResult(vehT, scGl.maneuver, { straightStepM: 0.05, arcStepDeg: 0.5, safetyMarginM: 0.3 });
  const interf = evaluateObstacleInterferences(res, scGl.obstacles, { safetyMargin: 0.3 });
  const eu1230 = evaluateEURegulation1230Maneuverability(vehRenault, { stepSizeM: 0.05 });
  cases["EXP-08"] = packSim("EXP-08", `Glorieta (${scGl.id}) y Corona UE 1230/2012`, vehT, scGl.maneuver, res, {
    interference: { globalStatus: interf.globalStatus, minClearanceM: interf.minClearanceM },
    eu1230
  });
}

{
  const manNom = { startPose: { x: 50, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 25, direction: -1 }] };
  const resNom = buildCompleteSimulationResult(vehRenault, manNom, { straightStepM: 0.05 });
  const manPert = { startPose: { x: 50, y: 0, headingDeg: 0, initialArticulationDeg: 2.0 }, segments: [{ type: "straight", length: 25, direction: -1 }] };
  const simPert = simulateManeuver(vehRenault, manPert, { straightStep: 0.05 });
  cases["EXP-09"] = packSim("EXP-09", "Marcha atrás en línea recta 25 m (nominal y perturbada 2°)", vehRenault, manNom, resNom, {
    perturbed2DegStates: simPert.states.map(compactState),
    perturbed2DegSummary: simPert.summary
  });
}

{
  const manArcRev = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 14, angle: 60, direction: -1 }] };
  const resArcRev = buildCompleteSimulationResult(vehT, manArcRev, { straightStepM: 0.05, arcStepDeg: 0.5 });
  const wpsRev = [{ x: 0, y: 0, direction: -1 }, { x: -10, y: -2, direction: -1 }, { x: -20, y: -8, direction: -1 }, { x: -28, y: -18, direction: -1 }];
  const manSplineRev = buildSegmentsFromWaypoints(wpsRev, 12.5, -1, { mode: "spline", vehicle: vehT });
  const resSplineRev = buildCompleteSimulationResult(vehT, manSplineRev, { straightStepM: 0.1 });
  cases["EXP-10"] = packSim("EXP-10", "Retroceso en curva (arc RK4 dir=-1 vs spline dir=-1)", vehT, manArcRev, resArcRev, {
    splineReverseManeuver: manSplineRev,
    splineReverseStates: resSplineRev.states.map(compactState),
    splineReverseSummary: resSplineRev.summary
  });
}

{
  const wpsDock = [
    { x: 0, y: 0, direction: 1 },
    { x: 18, y: 0, direction: 1 },
    { x: 34, y: 6, direction: -1 },
    { x: 24, y: -4, direction: -1 },
    { x: 16, y: -16, direction: -1 },
    { x: 16, y: -28, direction: -1 }
  ];
  const manSpline = buildSegmentsFromWaypoints(wpsDock, 12.5, 1, { mode: "spline", vehicle: vehT });
  const resSpline = buildCompleteSimulationResult(vehT, manSpline, { straightStepM: 0.1 });
  const manFillet = buildSegmentsFromWaypoints(wpsDock, 12.5, 1, { mode: "fillet", vehicle: vehT });
  const resFillet = buildCompleteSimulationResult(vehT, manFillet, { straightStepM: 0.1 });
  cases["EXP-11"] = packSim("EXP-11", "Retroceso hacia muelle (cúspide + giro 90°, spline vs fillet)", vehT, manSpline, resSpline, {
    waypoints: wpsDock,
    filletSummary: resFillet.summary,
    filletStates: resFillet.states.map(compactState)
  });
}

{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 5.5, angle: 90, direction: -1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.05, arcStepDeg: 0.5 });
  const wpsTight = [{ x: 0, y: 0, direction: -1 }, { x: -6, y: 0, direction: -1 }, { x: -10, y: -6, direction: -1 }, { x: -10, y: -14, direction: -1 }];
  const manTightSp = buildSegmentsFromWaypoints(wpsTight, 12.5, -1, { mode: "spline", vehicle: vehT });
  const simTightSp = simulateManeuver(vehT, manTightSp, { straightStep: 0.1 });
  cases["EXP-12"] = packSim("EXP-12", "Maniobra próxima al límite de articulación (retroceso R=5.5 m)", vehT, man, res, {
    splineTightSummary: simTightSp.summary,
    splineTightMaxArticDeg: simTightSp.summary.maxArticulationAngleDeg,
    splineTightStates: simTightSp.states.map(compactState)
  });
}

{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 35 }, segments: [{ type: "straight", length: 18, direction: -1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.05 });
  cases["EXP-13"] = packSim("EXP-13", "Situación de jackknifing (retroceso 18 m desde gamma_0=35°)", vehT, man, res);
}

{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 30, direction: 1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.1, safetyMarginM: 0.5 });
  const obsList = [
    { id: "obs_near_wall", name: "Muro próximo", type: "building", shape: "rect", x: 15, y: 2.5, length: 8, width: 2.0, headingDeg: 0 },
    { id: "obs_near_circle", name: "Pilar circular", type: "pillar", shape: "circle", x: 22, y: -2.5, radius: 1.0 }
  ];
  const interf = evaluateObstacleInterferences(res, obsList, { safetyMargin: 0.5 });
  cases["EXP-14"] = packSim("EXP-14", "Maniobra con obstáculo próximo (MARGIN_VIOLATION d=0.225m < 0.50m)", vehT, man, res, {
    obstacles: obsList,
    interference: interf
  });
}

{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 30, direction: 1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.1, safetyMarginM: 0.3 });
  const obsArcSecant = {
    id: "obs_arc_secant", name: "Bordillo en arco atravesado por camión",
    type: "curb", shape: "arc_curb", x: 15, y: 0, radius: 5.0, startAngleDeg: -80, endAngleDeg: 80
  };
  const obsArcInside = {
    id: "obs_arc_inside", name: "Bordillo en arco corto interior",
    type: "curb", shape: "arc_curb", x: 15, y: 0, radius: 0.8, startAngleDeg: -20, endAngleDeg: 20
  };
  const obsTangential = {
    id: "obs_tangential", name: "Muro tangencial exacto",
    type: "building", shape: "rect", x: 15, y: 2.275, length: 4, width: 2.0, headingDeg: 0
  };
  const interf = evaluateObstacleInterferences(res, [obsArcSecant, obsArcInside, obsTangential], { safetyMargin: 0.3 });
  const unitBox = [[18, -1.275], [22, -1.275], [22, 1.275], [18, 1.275]];
  const unitArcSecantRes = polygonToArcDistance(unitBox, 15, 0, 5.0, -80 * Math.PI / 180, 80 * Math.PI / 180);
  const unitBoxInside = [[10, -2], [20, -2], [20, 2], [10, 2]];
  const unitArcInsideRes = polygonToArcDistance(unitBoxInside, 15, 0, 0.8, -20 * Math.PI / 180, 20 * Math.PI / 180);

  cases["EXP-15"] = packSim("EXP-15", "Colisión tangencial y corte secante con arc_curb", vehT, man, res, {
    obstacles: [obsArcSecant, obsArcInside, obsTangential],
    interference: interf,
    unitPolygonToArcSecant: { box: unitBox, arc: { cx: 15, cy: 0, r: 5.0, startDeg: -80, endDeg: 80 }, result: unitArcSecantRes },
    unitPolygonToArcInside: { box: unitBoxInside, arc: { cx: 15, cy: 0, r: 0.8, startDeg: -20, endDeg: 20 }, result: unitArcInsideRes }
  });
}

{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 12, direction: 1 }, { type: "arc", radius: 11, angle: 90, direction: 1 }, { type: "straight", length: 12, direction: 1 }] };
  const fleet = {};
  for (const v of [vehTurismo, vehFurgon, vehRigid, vehBus15, vehT]) {
    const r = buildCompleteSimulationResult(v, man, { straightStepM: 0.1, arcStepDeg: 1.0, safetyMarginM: 0.3 });
    fleet[v.id] = {
      summary: r.summary,
      derivedMetrics: computeDerivedVehicleMetrics(v),
      validation: validateVehicleParams(v)
    };
  }
  cases["EXP-16"] = { id: "EXP-16", label: "Comparativa dimensional y de barrido por tipología vehicular", fleet };
}

{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 15, direction: 1 }, { type: "arc", radius: 13.5, angle: 90, direction: 1 }, { type: "straight", length: 20, direction: 1 }] };
  const resRT = buildCompleteSimulationResult(vehRoadTrain, man, { straightStepM: 0.1, arcStepDeg: 1.0 });
  const resEMS = buildCompleteSimulationResult(vehEMS, man, { straightStepM: 0.1, arcStepDeg: 1.0 });
  cases["EXP-17"] = {
    id: "EXP-17",
    label: "Combinaciones multicuerpo (Tren de carretera 18.75m y EMS 25.25m)",
    roadTrain: packSim("EXP-17-RT", "Road Train 18.75 m", vehRoadTrain, man, resRT, {
      derivedMetrics: computeDerivedVehicleMetrics(vehRoadTrain),
      validation: validateVehicleParams(vehRoadTrain)
    }),
    ems: packSim("EXP-17-EMS", "EMS B-Double 25.25 m", vehEMS, man, resEMS, {
      derivedMetrics: computeDerivedVehicleMetrics(vehEMS),
      validation: validateVehicleParams(vehEMS)
    })
  };
}

{
  const wpsJump = [
    { x: 0, y: 0, direction: 1 },
    { x: 20, y: 0, direction: 1 },
    { x: 20, y: 20, direction: -1 },
    { x: 30, y: 30, direction: -1 }
  ];
  const manJump = buildSegmentsFromWaypoints(wpsJump, 12.5, 1, { mode: "spline", vehicle: vehT });
  const simJump = simulateManeuver(vehT, manJump, { straightStep: 0.1 });
  cases["EXP-18"] = packSim("EXP-18", "Transición avance->retroceso con ángulo > 105° en spline", vehT, manJump, { summary: simJump.summary, states: simJump.states }, {
    waypoints: wpsJump
  });
}

// =========================================================================
// 2. FASE C: REGRESIÓN CINEMÁTICA AMPLIADA (KIN-01..KIN-10)
// =========================================================================
const kinematicsSuite = {};

// KIN-01: Recta avance y retroceso
{
  const manF = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 40, direction: 1 }] };
  const manR = { startPose: { x: 40, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 40, direction: -1 }] };
  kinematicsSuite["KIN-01_fwd"] = packSim("KIN-01_fwd", "Recta avance 40 m", vehT, manF, simulateManeuver(vehT, manF, { straightStep: 0.05 }));
  kinematicsSuite["KIN-01_rev"] = packSim("KIN-01_rev", "Recta retroceso 40 m", vehT, manR, simulateManeuver(vehT, manR, { straightStep: 0.05 }));
}

// KIN-02: Giros circulares constantes R=10, 12.5, 15 m
for (const rad of [10.0, 12.5, 15.0]) {
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: rad, angle: 360, direction: 1 }] };
  kinematicsSuite[`KIN-02_R${rad}`] = packSim(`KIN-02_R${rad}`, `Giro circular 360° R=${rad}m`, vehRenault, man, simulateManeuver(vehRenault, man, { arcStepDeg: 0.5 }));
}

// KIN-03: Giros 90° y 180° (rear_axle)
{
  const m90 = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 12.5, angle: 90, direction: 1 }] };
  const m180 = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 12.5, angle: 180, direction: 1 }] };
  kinematicsSuite["KIN-03_90"] = packSim("KIN-03_90", "Giro 90° R=12.5 m", vehT, m90, simulateManeuver(vehT, m90, { arcStepDeg: 0.5 }));
  kinematicsSuite["KIN-03_180"] = packSim("KIN-03_180", "Giro 180° R=12.5 m", vehT, m180, simulateManeuver(vehT, m180, { arcStepDeg: 0.5 }));
}

// KIN-04: Maniobra en S continua con clotoides (clotoide-arco-clotoide-clotoide-arco-clotoide)
{
  const manS = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    segments: [
      { type: "clothoid", length: 15, kStart: 0, kEnd: 1 / 14, direction: 1 },
      { type: "arc", radius: 14, angle: 30, direction: 1 },
      { type: "clothoid", length: 15, kStart: 1 / 14, kEnd: 0, direction: 1 },
      { type: "clothoid", length: 15, kStart: 0, kEnd: -1 / 14, direction: 1 },
      { type: "arc", radius: 14, angle: -30, direction: 1 },
      { type: "clothoid", length: 15, kStart: -1 / 14, kEnd: 0, direction: 1 }
    ]
  };
  kinematicsSuite["KIN-04_S_clothoid"] = packSim("KIN-04_S_clothoid", "Maniobra en S G2 con clotoides", vehRenault, manS, simulateManeuver(vehRenault, manS, { straightStep: 0.05, arcStepDeg: 0.5 }));
}

// KIN-05: Cambio abrupto de curvatura sin clotoide (straight -> arc+ -> arc- -> straight)
{
  const manCurv = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    segments: [
      { type: "straight", length: 10, direction: 1 },
      { type: "arc", radius: 12, angle: 60, direction: 1 },
      { type: "arc", radius: 12, angle: -60, direction: 1 },
      { type: "straight", length: 10, direction: 1 }
    ]
  };
  kinematicsSuite["KIN-05_step_curvature"] = packSim("KIN-05_step_curvature", "Cambio escalón de curvatura", vehT, manCurv, simulateManeuver(vehT, manCurv, { straightStep: 0.05, arcStepDeg: 0.5 }));
}

// KIN-06: Giro cerrado próximo a R_min (R=5.8 m para Renault T480 donde minRearRadius ~ 5.05 m)
{
  const manTight = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 5.8, angle: 180, direction: 1 }] };
  kinematicsSuite["KIN-06_tight_turn"] = packSim("KIN-06_tight_turn", "Giro cerrado R=5.8 m", vehRenault, manTight, simulateManeuver(vehRenault, manTight, { arcStepDeg: 0.5 }));
}

// KIN-07: Trayectoria compuesta avance + retroceso + avance en fillet
{
  const wpsComp = [
    { x: 0, y: 0, direction: 1 },
    { x: 20, y: 0, direction: 1 },
    { x: 35, y: 8, direction: -1 },
    { x: 20, y: 14, direction: 1 },
    { x: 40, y: 18, direction: 1 }
  ];
  const manComp = buildSegmentsFromWaypoints(wpsComp, 12.5, 1, { mode: "fillet", vehicle: vehT });
  kinematicsSuite["KIN-07_composite_fillet"] = packSim("KIN-07_composite_fillet", "Compuesta avance-retroceso-avance (fillet)", vehT, manComp, simulateManeuver(vehT, manComp, { straightStep: 0.05, arcStepDeg: 0.5 }));
}

// KIN-08: Saturación de dirección en spline avance (front_axle y rear_axle) sobre curva de radio muy cerrado R~3m
{
  const wpsSharp = [
    { x: 0, y: 0, direction: 1 },
    { x: 10, y: 0, direction: 1 },
    { x: 12, y: 6, direction: 1 },
    { x: 6, y: 10, direction: 1 }
  ];
  const manSpRear = buildSegmentsFromWaypoints(wpsSharp, 12.5, 1, { mode: "spline", vehicle: vehRenault, steeringReferencePoint: "rear_axle" });
  const simSpRear = simulateManeuver(vehRenault, manSpRear, { straightStep: 0.05, steeringReferencePoint: "rear_axle" });
  const manSpFront = buildSegmentsFromWaypoints(wpsSharp, 12.5, 1, { mode: "spline", vehicle: vehRenault, steeringReferencePoint: "front_axle" });
  const simSpFront = simulateManeuver(vehRenault, manSpFront, { straightStep: 0.05, steeringReferencePoint: "front_axle" });
  kinematicsSuite["KIN-08_spline_sat_rear"] = packSim("KIN-08_spline_sat_rear", "Spline avance rear_axle con curva bajo R_min", vehRenault, manSpRear, simSpRear);
  kinematicsSuite["KIN-08_spline_sat_front"] = packSim("KIN-08_spline_sat_front", "Spline avance front_axle con curva bajo R_min", vehRenault, manSpFront, simSpFront);
}

// KIN-09: Límites de articulación y jackknifing en arco cerrado + marcha atrás
{
  const manJk = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 5.5, angle: 120, direction: -1 }] };
  kinematicsSuite["KIN-09_jackknife_arc"] = packSim("KIN-09_jackknife_arc", "Jackknifing en arco cerrado R=5.5 m retroceso", vehT, manJk, simulateManeuver(vehT, manJk, { arcStepDeg: 0.5 }));
}

// KIN-10: Simetría especular izquierda (+90) vs derecha (-90)
{
  const manL = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 10, direction: 1 }, { type: "arc", radius: 12, angle: 90, direction: 1 }] };
  const manR = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 10, direction: 1 }, { type: "arc", radius: 12, angle: -90, direction: 1 }] };
  kinematicsSuite["KIN-10_left"] = packSim("KIN-10_left", "Simetría izquierda +90", vehRenault, manL, simulateManeuver(vehRenault, manL, { straightStep: 0.05, arcStepDeg: 0.5 }));
  kinematicsSuite["KIN-10_right"] = packSim("KIN-10_right", "Simetría derecha -90", vehRenault, manR, simulateManeuver(vehRenault, manR, { straightStep: 0.05, arcStepDeg: 0.5 }));
}

// KIN-11: Prueba específica H-12 (EMS comenzando con straight y initialArticulationDeg = 5° para detectar salto en paso 1 de trailers[1])
{
  const manH12 = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 5.0 }, segments: [{ type: "straight", length: 10, direction: 1 }] };
  kinematicsSuite["KIN-11_ems_h12_straight"] = packSim("KIN-11", "EMS straight con gamma0=5° (verificación H-12)", vehEMS, manH12, simulateManeuver(vehEMS, manH12, { straightStep: 0.05 }));
  const manH12Sp = buildSegmentsFromWaypoints([{ x: 0, y: 0 }, { x: 10, y: 2 }, { x: 20, y: 8 }], 14, 1, { mode: "spline", vehicle: vehEMS });
  kinematicsSuite["KIN-12_ems_h12_spline"] = packSim("KIN-12", "EMS spline avance (verificación H-12)", vehEMS, manH12Sp, simulateManeuver(vehEMS, manH12Sp, { straightStep: 0.05 }));
}

// KIN-13: Enlace cúspide fillet con initDelta = -30°
{
  const wpsF = [{ x: 0, y: 0, direction: 1 }, { x: 20, y: 0, direction: 1 }, { x: 20 - 20 * Math.cos(Math.PI / 6), y: -20 * Math.sin(Math.PI / 6), direction: -1 }, { x: 0, y: -15, direction: -1 }];
  const manF = buildSegmentsFromWaypoints(wpsF, 12.5, 1, { mode: "fillet", vehicle: vehT });
  kinematicsSuite["KIN-13_fillet_cusp_30deg"] = packSim("KIN-13", "Enlace cúspide fillet 30°", vehT, manF, simulateManeuver(vehT, manF, { straightStep: 0.05, arcStepDeg: 0.5 }), { waypoints: wpsF });
}

// KIN-14: Spline antiparalela (180°) y casi antiparalela (175°)
{
  const sp180 = sampleCatmullRomSpline([{ x: 0, y: 0 }, { x: 20, y: 0 }, { x: 0, y: 0 }], { stepM: 0.2 });
  const sp175 = sampleCatmullRomSpline([{ x: 0, y: 0 }, { x: 20, y: 0 }, { x: 0, y: 1.75 }], { stepM: 0.2 });
  kinematicsSuite["KIN-14_antiparallel"] = {
    id: "KIN-14",
    sp180_maxX: Math.max(...sp180.map(p => p.x)),
    sp180_minR: Math.min(...sp180.map(p => p.radius)),
    sp175_minR: Math.min(...sp175.map(p => p.radius)),
    sp175_maxX: Math.max(...sp175.map(p => p.x))
  };
}

// =========================================================================
// 3. FASE D: CONVERGENCIA NUMÉRICA RK4 (NUM-01..NUM-06)
// =========================================================================
const convergence = {
  arc_renault_j0: [],
  arc_roadtrain_j0_j1: [],
  arc_ems_j0_j1: [],
  clothoid_renault_j0: [],
  clothoid_ems_j0_j1: [],
  tight_arc_j0: [],
  rev_perturbed_5deg: []
};

{
  const manArc = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 12.5, angle: 180, direction: 1 }] };
  for (const arcStepDeg of [4.0, 2.0, 1.0, 0.5, 0.25, 0.125]) {
    const sim = simulateManeuver(vehRenault, manArc, { arcStepDeg, integrationMethod: "rk4" });
    const last = sim.states[sim.states.length - 1];
    convergence.arc_renault_j0.push({ arcStepDeg, x: last.x, y: last.y, heading: last.heading, tx: last.tx, ty: last.ty, theading: last.theading, statesCount: sim.states.length });

    const simRT = simulateManeuver(vehRoadTrain, manArc, { arcStepDeg, integrationMethod: "rk4" });
    const lastRT = simRT.states[simRT.states.length - 1];
    convergence.arc_roadtrain_j0_j1.push({ arcStepDeg, x: lastRT.x, y: lastRT.y, heading: lastRT.heading, trailers: lastRT.trailers.map(t => ({ tx: t.tx, ty: t.ty, theading: t.theading })), statesCount: simRT.states.length });

    const simEMS = simulateManeuver(vehEMS, manArc, { arcStepDeg, integrationMethod: "rk4" });
    const lastEMS = simEMS.states[simEMS.states.length - 1];
    convergence.arc_ems_j0_j1.push({ arcStepDeg, x: lastEMS.x, y: lastEMS.y, heading: lastEMS.heading, trailers: lastEMS.trailers.map(t => ({ tx: t.tx, ty: t.ty, theading: t.theading })), statesCount: simEMS.states.length });
  }

  const manCloth = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "clothoid", length: 20, kStart: 0, kEnd: 1 / 12.5, direction: 1 }] };
  for (const straightStep of [0.40, 0.20, 0.10, 0.05, 0.025, 0.0125]) {
    const sim = simulateManeuver(vehRenault, manCloth, { straightStep, integrationMethod: "rk4" });
    const last = sim.states[sim.states.length - 1];
    convergence.clothoid_renault_j0.push({ straightStep, x: last.x, y: last.y, heading: last.heading, tx: last.tx, ty: last.ty, theading: last.theading, statesCount: sim.states.length });

    const simEMS = simulateManeuver(vehEMS, manCloth, { straightStep, integrationMethod: "rk4" });
    const lastEMS = simEMS.states[simEMS.states.length - 1];
    convergence.clothoid_ems_j0_j1.push({ straightStep, x: lastEMS.x, y: lastEMS.y, heading: lastEMS.heading, trailers: lastEMS.trailers.map(t => ({ tx: t.tx, ty: t.ty, theading: t.theading })), statesCount: simEMS.states.length });
  }

  const manTight = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 7.5, angle: 180, direction: 1 }] };
  for (const arcStepDeg of [4.0, 2.0, 1.0, 0.5, 0.25, 0.125]) {
    const sim = simulateManeuver(vehRenault, manTight, { arcStepDeg, integrationMethod: "rk4" });
    const last = sim.states[sim.states.length - 1];
    convergence.tight_arc_j0.push({ arcStepDeg, x: last.x, y: last.y, heading: last.heading, tx: last.tx, ty: last.ty, theading: last.theading, statesCount: sim.states.length });
  }

  const manRevP = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 5.0 }, segments: [{ type: "straight", length: 15, direction: -1 }] };
  for (const straightStep of [0.40, 0.20, 0.10, 0.05, 0.025, 0.0125]) {
    const sim = simulateManeuver(vehRenault, manRevP, { straightStep, integrationMethod: "rk4" });
    const last = sim.states[sim.states.length - 1];
    convergence.rev_perturbed_5deg.push({ straightStep, x: last.x, y: last.y, heading: last.heading, tx: last.tx, ty: last.ty, theading: last.theading, articulationAngleDeg: last.articulationAngleDeg, statesCount: sim.states.length });
  }
}

// =========================================================================
// 4. FASE E: CAMPAÑA PRIORITARIA DE MARCHA ATRÁS (REV-01..REV-12)
// =========================================================================
const reverseCampaign = {};

// REV-01: Reversibilidad exacta en recta
{
  const man = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    segments: [
      { type: "straight", length: 25, direction: 1 },
      { type: "straight", length: 25, direction: -1 }
    ]
  };
  reverseCampaign["REV-01_reversibility"] = packSim("REV-01", "Recta ida 25 m + vuelta 25 m", vehRenault, man, simulateManeuver(vehRenault, man, { straightStep: 0.05 }));
}

// REV-02: Recta marcha atrás con perturbación gamma_0 = 5°
{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 5.0 }, segments: [{ type: "straight", length: 25, direction: -1 }] };
  reverseCampaign["REV-02_pert_5deg"] = packSim("REV-02", "Recta marcha atrás con gamma_0=5°", vehRenault, man, simulateManeuver(vehRenault, man, { straightStep: 0.05 }));
}

// REV-03: Arco circular constante en marcha atrás
{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 14, angle: 90, direction: -1 }] };
  reverseCampaign["REV-03_arc_90"] = packSim("REV-03", "Arco R=14 m 90° marcha atrás", vehT, man, simulateManeuver(vehT, man, { arcStepDeg: 0.5 }));
}

// REV-04: Atraque a muelle 90° viable en modo spline (radio amplio R ~ 22 m)
{
  const wpsViable = [
    { x: 0, y: 0, direction: 1 },
    { x: 25, y: 0, direction: 1 },
    { x: 50, y: 0, direction: -1 },
    { x: 35, y: -4, direction: -1 },
    { x: 24, y: -15, direction: -1 },
    { x: 20, y: -32, direction: -1 },
    { x: 20, y: -48, direction: -1 }
  ];
  const man = buildSegmentsFromWaypoints(wpsViable, 14, 1, { mode: "spline", vehicle: vehT });
  reverseCampaign["REV-04_dock_viable_spline"] = packSim("REV-04", "Atraque a muelle viable en spline", vehT, man, simulateManeuver(vehT, man, { straightStep: 0.1 }), { waypoints: wpsViable });
}

// REV-05: Atraque a muelle cerrado (EXP-11) con detalle de seguimiento y desviación
{
  const wpsInviable = [
    { x: 0, y: 0, direction: -1 },
    { x: -8, y: 0, direction: -1 },
    { x: -14, y: -4, direction: -1 },
    { x: -16, y: -12, direction: -1 },
    { x: -16, y: -22, direction: -1 }
  ];
  const man = buildSegmentsFromWaypoints(wpsInviable, 12.5, -1, { mode: "spline", vehicle: vehT });
  reverseCampaign["REV-05_dock_tight_spline"] = packSim("REV-05", "Atraque cerrado en spline dir=-1", vehT, man, simulateManeuver(vehT, man, { straightStep: 0.1 }), { waypoints: wpsInviable });
}

// REV-06: Curva en S en marcha atrás sobre spline
{
  const wpsSRev = [
    { x: 0, y: 0, direction: -1 },
    { x: -15, y: 0, direction: -1 },
    { x: -30, y: -8, direction: -1 },
    { x: -45, y: -12, direction: -1 },
    { x: -60, y: -4, direction: -1 },
    { x: -75, y: 0, direction: -1 }
  ];
  const man = buildSegmentsFromWaypoints(wpsSRev, 14, -1, { mode: "spline", vehicle: vehT });
  reverseCampaign["REV-06_S_spline_rev"] = packSim("REV-06", "Curva en S marcha atrás sobre spline", vehT, man, simulateManeuver(vehT, man, { straightStep: 0.1 }), { waypoints: wpsSRev });
}

// REV-07: Sensibilidad a pequeñas variaciones de dirección inicial y paso en spline marcha atrás
{
  const wpsSens = [
    { x: 0, y: 0, direction: -1 },
    { x: -12, y: 0, direction: -1 },
    { x: -24, y: -6, direction: -1 },
    { x: -34, y: -18, direction: -1 }
  ];
  const manSens = buildSegmentsFromWaypoints(wpsSens, 14, -1, { mode: "spline", vehicle: vehT });
  const sensResults = {};
  for (const initDeg of [0, 0.5, 1.0, 2.0]) {
    const mClone = JSON.parse(JSON.stringify(manSens));
    mClone.startPose.initialArticulationDeg = initDeg;
    const sim = simulateManeuver(vehT, mClone, { straightStep: 0.05 });
    const last = sim.states[sim.states.length - 1];
    sensResults[`gamma0_${initDeg}`] = { endTx: last.tx, endTy: last.ty, endX: last.x, endY: last.y, maxArticDeg: sim.summary.maxArticulationAngleDeg, exceedsMaxArtic: sim.summary.anyArticulationExceeded };
  }
  for (const ds of [0.02, 0.05, 0.10]) {
    const sim = simulateManeuver(vehT, manSens, { straightStep: ds });
    const last = sim.states[sim.states.length - 1];
    sensResults[`ds_${ds}`] = { endTx: last.tx, endTy: last.ty, endX: last.x, endY: last.y, maxArticDeg: sim.summary.maxArticulationAngleDeg, statesCount: sim.states.length };
  }
  reverseCampaign["REV-07_sensitivity"] = { id: "REV-07", label: "Sensibilidad marcha atrás spline", results: sensResults };
}

// REV-08: Transición avance -> retroceso en cúspide (TEST-46 y ángulo agudo) en spline y fillet
{
  const wpsCusp = [
    { x: 0, y: 0, direction: 1 },
    { x: 18, y: 0, direction: 1 },
    { x: 30, y: 12, direction: -1 },
    { x: 14, y: 20, direction: -1 },
    { x: 4, y: 20, direction: -1 }
  ];
  const manSp = buildSegmentsFromWaypoints(wpsCusp, 12.5, 1, { mode: "spline", vehicle: vehT });
  const manFl = buildSegmentsFromWaypoints(wpsCusp, 12.5, 1, { mode: "fillet", vehicle: vehT });
  reverseCampaign["REV-08_cusp_spline"] = packSim("REV-08_sp", "Cúspide avance->retroceso (spline)", vehT, manSp, simulateManeuver(vehT, manSp, { straightStep: 0.1 }), { waypoints: wpsCusp });
  reverseCampaign["REV-08_cusp_fillet"] = packSim("REV-08_fl", "Cúspide avance->retroceso (fillet)", vehT, manFl, simulateManeuver(vehT, manFl, { straightStep: 0.1 }), { waypoints: wpsCusp });
}

// REV-09: Maniobra 3 puntas (retroceso -> avance -> retroceso)
{
  const wps3pt = [
    { x: 0, y: 0, direction: -1 },
    { x: -16, y: 0, direction: -1 },
    { x: -24, y: -4, direction: 1 },
    { x: -6, y: -12, direction: -1 },
    { x: -24, y: -20, direction: -1 }
  ];
  const man3 = buildSegmentsFromWaypoints(wps3pt, 12.5, -1, { mode: "spline", vehicle: vehT });
  reverseCampaign["REV-09_3point_spline"] = packSim("REV-09", "Maniobra 3 puntas en spline", vehT, man3, simulateManeuver(vehT, man3, { straightStep: 0.1 }), { waypoints: wps3pt });
}

// REV-10: Vehículo rígido en marcha atrás en spline curva
{
  const wpsRig = [
    { x: 0, y: 0, direction: -1 },
    { x: -10, y: 0, direction: -1 },
    { x: -18, y: -5, direction: -1 },
    { x: -24, y: -15, direction: -1 }
  ];
  const manRig = buildSegmentsFromWaypoints(wpsRig, 10, -1, { mode: "spline", vehicle: vehRigid2 });
  reverseCampaign["REV-10_rigid_spline_rev"] = packSim("REV-10", "Vehículo rígido en marcha atrás spline", vehRigid2, manRig, simulateManeuver(vehRigid2, manRig, { straightStep: 0.05 }), { waypoints: wpsRig });
}

// REV-11: Multicuerpo (Road Train 18.75 m y EMS 25.25 m) en marcha atrás arc y spline
{
  const manArcMult = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 18, angle: 30, direction: -1 }] };
  reverseCampaign["REV-11_RT_arc"] = packSim("REV-11_RT_arc", "Road Train arco retroceso", vehRoadTrain, manArcMult, simulateManeuver(vehRoadTrain, manArcMult, { arcStepDeg: 0.5 }));
  reverseCampaign["REV-11_EMS_arc"] = packSim("REV-11_EMS_arc", "EMS B-Double arco retroceso", vehEMS, manArcMult, simulateManeuver(vehEMS, manArcMult, { arcStepDeg: 0.5 }));

  const wpsEmsSp = [{ x: 0, y: 0, direction: -1 }, { x: -15, y: 0, direction: -1 }, { x: -28, y: -8, direction: -1 }, { x: -35, y: -20, direction: -1 }];
  const manEmsSp = buildSegmentsFromWaypoints(wpsEmsSp, 16, -1, { mode: "spline", vehicle: vehEMS });
  reverseCampaign["REV-11_EMS_spline"] = packSim("REV-11_EMS_spline", "EMS B-Double spline retroceso", vehEMS, manEmsSp, simulateManeuver(vehEMS, manEmsSp, { straightStep: 0.1 }));
  const manRtSp = buildSegmentsFromWaypoints(wpsEmsSp, 16, -1, { mode: "spline", vehicle: vehRoadTrain });
  reverseCampaign["REV-11_RT_spline"] = packSim("REV-11_RT_spline", "Road Train spline retroceso", vehRoadTrain, manRtSp, simulateManeuver(vehRoadTrain, manRtSp, { straightStep: 0.1 }));
}

// REV-12: Cambio de signo puro avance -> retroceso en línea recta en spline (sin cúspide > 105°)
{
  const wpsInline = [
    { x: 0, y: 0, direction: 1 },
    { x: 20, y: 0, direction: 1 },
    { x: 35, y: 0, direction: -1 },
    { x: 50, y: 0, direction: -1 }
  ];
  const manInline = buildSegmentsFromWaypoints(wpsInline, 12.5, 1, { mode: "spline", vehicle: vehT });
  reverseCampaign["REV-12_inline_dir_switch"] = packSim("REV-12", "Cambio de signo colineal en spline", vehT, manInline, simulateManeuver(vehT, manInline, { straightStep: 0.1 }), { waypoints: wpsInline });
}

// =========================================================================
// 5. FASE F: ENVOLVENTES, HUELLAS Y COLISIONES (GEO + COL)
// =========================================================================
let longEnvelopeStudy = null;
let longEnvelopePreview = null;
{
  const segs = [];
  for (let k = 0; k < 10; k++) {
    segs.push({ type: "arc", radius: 12.0, angle: k % 2 === 0 ? 120 : -120, direction: 1 });
  }
  const manLong = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: segs };
  const simLong = simulateManeuver(vehT, manLong, { straightStep: 0.1, arcStepDeg: 1.0 });
  const sampledFull = computeAdaptiveSampledIndices(simLong.states, { previewMode: false });
  const t0 = performance.now();
  const envFull = computeSweptEnvelope(simLong.states, vehT, 0.0, { previewMode: false });
  const envFullMs = performance.now() - t0;

  const sampledPrev = computeAdaptiveSampledIndices(simLong.states, { previewMode: true });
  const t1 = performance.now();
  const envPrev = computeSweptEnvelope(simLong.states, vehT, 0.0, { previewMode: true });
  const envPrevMs = performance.now() - t1;

  longEnvelopeStudy = {
    totalStates: simLong.states.length,
    totalDistanceM: simLong.summary.totalDistanceM,
    sampledIndices: sampledFull.length,
    computeMs: envFullMs,
    envelopePolygonPoints: envFull.envelopePolygon.length,
    states: simLong.states.map((s) => ({ x: s.x, y: s.y, heading: s.heading, tractorPolygon: s.tractorPolygon, trailerPolygon: s.trailerPolygon })),
    envelope: envFull.envelopePolygon,
    envelopeHoles: envFull.envelopeHoles
  };
  longEnvelopePreview = {
    sampledIndices: sampledPrev.length,
    computeMs: envPrevMs,
    envelopePolygonPoints: envPrev.envelopePolygon.length,
    envelope: envPrev.envelopePolygon,
    envelopeHoles: envPrev.envelopeHoles
  };
}

// Auditoría de huellas para tandem (axleCount === 2) y multicuerpo
const wheelTracesAudit = {};
{
  const manTrace = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 10, direction: 1 }, { type: "arc", radius: 12.5, angle: 90, direction: 1 }] };
  const resT = buildCompleteSimulationResult(vehT, manTrace, { straightStepM: 0.2, arcStepDeg: 1.0 });
  const resRT = buildCompleteSimulationResult(vehRoadTrain, manTrace, { straightStepM: 0.2, arcStepDeg: 1.0 });
  const resEMS = buildCompleteSimulationResult(vehEMS, manTrace, { straightStepM: 0.2, arcStepDeg: 1.0 });
  // Vehículo con semirremolque tandem (axleCount = 2)
  const vehTandem = cloneVehicleProfile("spain_camion_articulado_t");
  vehTandem.trailer.axleCount = 2;
  vehTandem.trailers = [vehTandem.trailer];
  const resTandem = buildCompleteSimulationResult(vehTandem, manTrace, { straightStepM: 0.2, arcStepDeg: 1.0 });

  const countNonEmpty = (w) => Object.fromEntries(Object.entries(w || {}).map(([k, v]) => [k, Array.isArray(v) ? v.length : 0]));
  wheelTracesAudit.tridem_T = countNonEmpty(resT.traces?.wheels);
  wheelTracesAudit.tandem_2axles = countNonEmpty(resTandem.traces?.wheels);
  wheelTracesAudit.roadTrain_1875 = {
    wheels: countNonEmpty(resRT.traces?.wheels),
    trailersCount: resRT.states[0].trailers.length,
    trailer0Axles: resRT.states[0].trailers[0].axles.length,
    trailer1Axles: resRT.states[0].trailers[1].axles.length
  };
  wheelTracesAudit.ems_2525 = {
    wheels: countNonEmpty(resEMS.traces?.wheels),
    trailersCount: resEMS.states[0].trailers.length,
    trailer0Axles: resEMS.states[0].trailers[0].axles.length,
    trailer1Axles: resEMS.states[0].trailers[1].axles.length
  };
}

// Pruebas de colisión COL-01..COL-12
const collisionTests = {};
{
  // COL-01..05: Pruebas unitarias exhaustivas de polygonToArcDistance
  const boxSecant = [[18, -1.275], [22, -1.275], [22, 1.275], [18, 1.275]]; // corta arco (15,0) r=5 [-80, 80] en x=20
  const boxDoubleSecant = [[18.5, -4], [20.5, -4], [20.5, 4], [18.5, 4]]; // corta 2 veces el arco r=5 en x=18.5? x=18.5 -> y=+-sqrt(25-12.25)=+-3.57
  const boxTangential = [[20, -2], [22, -2], [22, 2], [20, 2]]; // toca x=20 en (20,0)
  const boxInsideArc360 = [[10, -2], [20, -2], [20, 2], [10, 2]];
  const boxInsideCircle = [[14, -1], [16, -1], [16, 1], [14, 1]]; // dentro de círculo r=5 centrado en (15,0) (NO intersecta arco)
  const boxCrossZero = [[18, -1], [22, -1], [22, 1], [18, 1]]; // arco -20° a +20° (cruce 0/2pi)
  const boxNegAngles = [[10, -6], [14, -6], [14, -4], [10, -4]]; // arco -120° a -60° (corta en y=-5)
  const boxOutside = [[23, -1], [25, -1], [25, 1], [23, 1]]; // distancia exacta = 23 - 20 = 3.0 m

  collisionTests.unitArcTests = {
    COL01_singleSecant: { box: boxSecant, cx: 15, cy: 0, r: 5, startDeg: -80, endDeg: 80, res: polygonToArcDistance(boxSecant, 15, 0, 5, -80 * Math.PI / 180, 80 * Math.PI / 180) },
    COL01_doubleSecant: { box: boxDoubleSecant, cx: 15, cy: 0, r: 5, startDeg: -80, endDeg: 80, res: polygonToArcDistance(boxDoubleSecant, 15, 0, 5, -80 * Math.PI / 180, 80 * Math.PI / 180) },
    COL02_tangential: { box: boxTangential, cx: 15, cy: 0, r: 5, startDeg: -45, endDeg: 45, res: polygonToArcDistance(boxTangential, 15, 0, 5, -45 * Math.PI / 180, 45 * Math.PI / 180) },
    COL03_arc360_insidePoly: { box: boxInsideArc360, cx: 15, cy: 0, r: 0.8, startDeg: 0, endDeg: 360, res: polygonToArcDistance(boxInsideArc360, 15, 0, 0.8, 0, 2 * Math.PI) },
    COL03_polyInsideCircle: { box: boxInsideCircle, cx: 15, cy: 0, r: 5, startDeg: 0, endDeg: 360, res: polygonToArcDistance(boxInsideCircle, 15, 0, 5, 0, 2 * Math.PI) },
    COL04_crossZero: { box: boxCrossZero, cx: 15, cy: 0, r: 5, startDeg: 340, endDeg: 380, res: polygonToArcDistance(boxCrossZero, 15, 0, 5, 340 * Math.PI / 180, 380 * Math.PI / 180) },
    COL04_negAngles: { box: boxNegAngles, cx: 15, cy: 0, r: 5, startDeg: -120, endDeg: -60, res: polygonToArcDistance(boxNegAngles, 15, 0, 5, -120 * Math.PI / 180, -60 * Math.PI / 180) },
    COL05_outsideExact3m: { box: boxOutside, cx: 15, cy: 0, r: 5, startDeg: -45, endDeg: 45, res: polygonToArcDistance(boxOutside, 15, 0, 5, -45 * Math.PI / 180, 45 * Math.PI / 180) }
  };

  // COL-06: Tunelado CCD (poste fino 0.05m colocado en medio de un paso grande ds=1.0m)
  const vehStub = cloneVehicleProfile("standard_turismo_p");
  const manCCD = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 10, direction: 1 }] };
  const simCCD = simulateManeuver(vehStub, manCCD, { straightStep: 2.5 });
  // Estado 0: x=0 (turismo cubre [-0.95, 3.80]), Estado 1: x=2.5 (cubre [1.55, 6.30]). Probamos con un paso donde no haya solape entre caja 0 y caja 1? No, turismo mide 4.75m.
  // Para evitar solape entre cajas consecutivas, usamos straightStep = 6.0 m (0 -> 6.0 m): caja 0 en [-0.95, 3.80], caja 1 en [5.05, 9.80]. Hueco discreto entre x=3.80 y x=5.05!
  const simCCDGap = simulateManeuver(vehStub, { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: [{ type: "straight", length: 12, direction: 1 }] }, { straightStep: 6.0 });
  const obsTunnel = [{ id: "post_between_steps", name: "Poste en hueco discreto", type: "pillar", shape: "circle", x: 4.4, y: 0, radius: 0.05 }];
  collisionTests.COL06_ccdTunneling = {
    statesX: simCCDGap.states.map(s => s.x),
    interference: evaluateObstacleInterferences(simCCDGap, obsTunnel, { safetyMargin: 0.2 })
  };

  // COL-07: Contacto tangencial con margen de seguridad 0.30 m
  const manMarg = { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: [{ type: "straight", length: 10, direction: 1 }] };
  const simMarg = simulateManeuver(vehT, manMarg, { straightStep: 0.5 }); // ancho T = 2.55 -> borde y=+1.275
  const obsMarg = [
    { id: "obs_d_030", name: "Margen exacto 0.30m", type: "building", shape: "rect", x: 5, y: 1.275 + 0.30 + 1.0, length: 4, width: 2.0, headingDeg: 0 },
    { id: "obs_d_029", name: "Margen violado 0.29m", type: "building", shape: "rect", x: 5, y: 1.275 + 0.29 + 1.0, length: 4, width: 2.0, headingDeg: 0 }
  ];
  collisionTests.COL07_marginBoundary = {
    at030: evaluateObstacleInterferences(simMarg, [obsMarg[0]], { safetyMargin: 0.30 }),
    at029: evaluateObstacleInterferences(simMarg, [obsMarg[1]], { safetyMargin: 0.30 })
  };

  // COL-08: Autocolisión cabina-semirremolque (H-15) a 0°, 55°, 85°, 95° y en vehículo corto donde solapen antes de 85°
  const selfColAngles = {};
  for (const ang of [0, 55, 80, 85, 95, 110]) {
    const manAng = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: ang }, segments: [{ type: "straight", length: 1.0, direction: 1 }] };
    const simAng = simulateManeuver(vehT, manAng, { straightStep: 0.5 });
    const interfAng = evaluateObstacleInterferences(simAng, [], { safetyMargin: 0.3 });
    selfColAngles[`deg_${ang}`] = {
      globalStatus: interfAng.globalStatus,
      selfCollision: interfAng.selfCollision || null,
      tractorPolygon: simAng.states[0].tractorPolygon,
      trailerPolygon: simAng.states[0].trailerPolygon
    };
  }
  collisionTests.COL08_selfCollisionT = selfColAngles;

  // COL-09: Autocolisión en multicuerpo (road_train_1875 y ems_megatruck_2525) en recta 0° y giro cerrado
  const col09 = {};
  for (const [tag, v] of [["RT", vehRoadTrain], ["EMS", vehEMS]]) {
    const sim0 = simulateManeuver(v, { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 5, direction: 1 }] }, { straightStep: 0.5 });
    const int0 = evaluateObstacleInterferences(sim0, [], { safetyMargin: 0.3 });
    const simTurn = simulateManeuver(v, { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 7.0, angle: 90, direction: -1 }] }, { arcStepDeg: 1.0 });
    const intTurn = evaluateObstacleInterferences(simTurn, [], { safetyMargin: 0.3 });
    col09[tag] = {
      straight0: { globalStatus: int0.globalStatus, selfCollision: int0.selfCollision || null, state0: compactState(sim0.states[0]) },
      tightRevTurn: { globalStatus: intTurn.globalStatus, maxArticDeg: simTurn.summary.maxArticulationAngleDeg, selfCollision: intTurn.selfCollision || null, endState: compactState(simTurn.states[simTurn.states.length - 1]) }
    };
  }
  collisionTests.COL09_multibodySelfCollision = col09;

  // COL-10: Precedencia de estados (H-22) con y sin simResult.summary
  const manJk = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 35 }, segments: [{ type: "straight", length: 18, direction: -1 }] };
  const simJk = simulateManeuver(vehT, manJk, { straightStep: 0.1 });
  const obsMarginOnly = [{ id: "obs_m", name: "Margen", type: "building", shape: "rect", x: 0, y: 2.5, length: 4, width: 2.0, headingDeg: 0 }];
  const simNoSummary = { states: simJk.states }; // sin .summary
  collisionTests.COL10_statusPrecedence = {
    withSummaryAndMarginViolation: evaluateObstacleInterferences(simJk, obsMarginOnly, { safetyMargin: 0.5 }).globalStatus,
    withoutSummaryAndMarginViolation: evaluateObstacleInterferences(simNoSummary, obsMarginOnly, { safetyMargin: 0.5 }).globalStatus,
    withoutSummaryNoObstacles: evaluateObstacleInterferences(simNoSummary, [], { safetyMargin: 0.5 }).globalStatus
  };

  // COL-11: evaluateEURegulation1230Maneuverability con distintos stepSizeM y sobre EMS (H-16)
  collisionTests.COL11_eu1230 = {
    renault_step020: evaluateEURegulation1230Maneuverability(vehRenault, { stepSizeM: 0.20 }),
    renault_step005: evaluateEURegulation1230Maneuverability(vehRenault, { stepSizeM: 0.05 }),
    renault_step002: evaluateEURegulation1230Maneuverability(vehRenault, { stepSizeM: 0.02 }),
    ems_step005: evaluateEURegulation1230Maneuverability(vehEMS, { stepSizeM: 0.05 })
  };

  // COL-12: Obstáculos abiertos (boundary, road_edge, curb)
  const manOpen = { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: [{ type: "straight", length: 20, direction: 1 }] };
  const simOpen = simulateManeuver(vehT, manOpen, { straightStep: 0.5 });
  const obsPolyBoundary = {
    id: "obs_open_poly", name: "Borde calzada", type: "road_edge", shape: "polygon",
    points: [[5, -3], [15, -3], [15, 3], [5, 3]] // polilínea abierta: si fuera cerrada contendría al camión en x=10, y=0; como abierta solo tiene borde en x=5 y x=15 (donde SÍ cruza!) -> probemos paralelo sin cruzar!
  };
  const obsOpenParallel = {
    id: "obs_open_parallel", name: "Borde paralelo", type: "boundary", shape: "polygon",
    vertices: [[0, 2.0], [20, 2.0], [20, 5.0], [0, 5.0]]
  };
  collisionTests.COL12_openGeometry = {
    boundaryParallel: evaluateObstacleInterferences(simOpen, [obsOpenParallel], { safetyMargin: 0.3 })
  };
}

// =========================================================================
// 6. CATÁLOGO DE VEHÍCULOS + TOML (CAT-01)
// =========================================================================
const catalogAudit = {};
for (const [id, v] of Object.entries(VEHICLE_CATALOG)) {
  const manTest = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 1, direction: 1 }] };
  const sim0 = simulateManeuver(v, manTest, { straightStep: 0.5 });
  catalogAudit[id] = {
    id: v.id,
    name: v.name,
    verified: v.verified,
    hasTrailer: v.hasTrailer,
    isRigid: Boolean(v.isRigid || v.tractor?.isRigid || !v.hasTrailer),
    tractor: v.tractor,
    trailer: v.trailer,
    trailers: v.trailers || null,
    effectiveTrailerWheelbase: v.trailer ? computeEffectiveTrailerWheelbase(v.trailer) : 0,
    derivedMetrics: computeDerivedVehicleMetrics(v),
    validation: validateVehicleParams(v),
    initialState0: compactState(sim0.states[0])
  };
}
const combinedCheck = {
  rigidBuilt: buildCombinedVehicle("spain_camion_ligero_c", "none"),
  artBuilt: buildCombinedVehicle("renault_t_4x2", "schmitz_s_ko_cool"),
  effZeroWheelbase: computeEffectiveTrailerWheelbase({ wheelbase: 0, axleCount: 1 }),
  effPassiveSteer: computeEffectiveTrailerWheelbase({ wheelbase: 7.7, axleCount: 3, axleSpacing: 1.31, selfSteeringAxle: "axle3" })
};

// =========================================================================
// 7. FASE I: PRUEBAS DE ESTRÉS Y CASOS LÍMITE (STR-01..STR-12)
// =========================================================================
const stressTests = {};
{
  // STR-01: Radio igual al mínimo teórico exacto (R = minRefRadius)
  const metricsRen = computeDerivedVehicleMetrics(vehRenault);
  const rMin = metricsRen.minRefRadius;
  const manRmin = { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: [{ type: "arc", radius: rMin, angle: 180, direction: 1 }] };
  const simRmin = simulateManeuver(vehRenault, manRmin, { arcStepDeg: 0.5 });
  stressTests.STR01_exactRmin = { rMin, summary: simRmin.summary };

  // STR-02: Fuera de dominio documentado (R = 0.5 * R_min en arc rear_axle)
  const manOut = { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: [{ type: "arc", radius: 0.5 * rMin, angle: 90, direction: 1 }] };
  const simOut = simulateManeuver(vehRenault, manOut, { arcStepDeg: 0.5 });
  stressTests.STR02_outOfDomainHalfRmin = { rUsed: 0.5 * rMin, summary: simOut.summary };

  // STR-03: Articulación extrema próxima a 85° y > 120°
  const simArt84 = simulateManeuver(vehT, { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 84 }, segments: [{ type: "straight", length: 5, direction: -1 }] }, { straightStep: 0.05 });
  stressTests.STR03_articExtreme = { summary: simArt84.summary, maxArtic: simArt84.summary.maxArticulationAngleDeg };

  // STR-04: Maniobra muy larga (> 1.000 m, > 3.000 estados) midiendo tiempo y memoria sin techo 300
  const segsVeryLong = [];
  for (let k = 0; k < 20; k++) {
    segsVeryLong.push({ type: "straight", length: 20, direction: 1 });
    segsVeryLong.push({ type: "arc", radius: 15, angle: k % 2 === 0 ? 120 : -120, direction: 1 });
  }
  const manVeryLong = { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: segsVeryLong };
  const tStartVL = performance.now();
  const resVeryLong = buildCompleteSimulationResult(vehT, manVeryLong, { straightStepM: 0.1, arcStepDeg: 1.0, safetyMarginM: 0.3 });
  const vlMs = performance.now() - tStartVL;
  stressTests.STR04_veryLongOver1000m = {
    totalDistanceM: resVeryLong.summary.totalDistanceM,
    statesCount: resVeryLong.states.length,
    envelopePoints: resVeryLong.envelope.length,
    totalMs: vlMs,
    maxWidthM: resVeryLong.summary.maxSweptWidthM
  };

  // STR-05: Zig-zag 6 cambios frecuentes de dirección
  const wpsZig = [
    { x: 0, y: 0, direction: 1 },
    { x: 15, y: 0, direction: 1 },
    { x: 25, y: 8, direction: -1 },
    { x: 10, y: 12, direction: 1 },
    { x: 26, y: 18, direction: -1 },
    { x: 12, y: 24, direction: 1 },
    { x: 30, y: 26, direction: 1 }
  ];
  const manZig = buildSegmentsFromWaypoints(wpsZig, 12.5, 1, { mode: "spline", vehicle: vehT });
  const simZig = simulateManeuver(vehT, manZig, { straightStep: 0.1 });
  stressTests.STR05_zigzag6 = packSim("STR05", "Zig-zag 6 tramos", vehT, manZig, simZig, { waypoints: wpsZig });

  // STR-06: Obstáculo a 1 mm del barrido
  const sim1mm = simulateManeuver(vehT, { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: [{ type: "straight", length: 10, direction: 1 }] }, { straightStep: 0.5 });
  const obs1mm = [{ id: "obs_1mm", name: "Obstáculo 1mm", type: "building", shape: "rect", x: 5, y: 1.275 + 0.001 + 0.5, length: 2, width: 1.0, headingDeg: 0 }];
  stressTests.STR06_obstacle1mm = evaluateObstacleInterferences(sim1mm, obs1mm, { safetyMargin: 0.3 });

  // STR-07: Paso ultrafino (0.005 m) y paso grueso (1.0 m)
  const tFine = performance.now();
  const simFine = simulateManeuver(vehRenault, { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: [{ type: "clothoid", length: 20, kStart: 0, kEnd: 1 / 12.5, direction: 1 }] }, { straightStep: 0.005 });
  const fineMs = performance.now() - tFine;
  const simCoarse = simulateManeuver(vehRenault, { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: [{ type: "clothoid", length: 20, kStart: 0, kEnd: 1 / 12.5, direction: 1 }] }, { straightStep: 1.0 });
  stressTests.STR07_extremeSteps = {
    fine_0005: { states: simFine.states.length, ms: fineMs, endX: simFine.states[simFine.states.length - 1].x, endTy: simFine.states[simFine.states.length - 1].ty },
    coarse_10: { states: simCoarse.states.length, endX: simCoarse.states[simCoarse.states.length - 1].x, endTy: simCoarse.states[simCoarse.states.length - 1].ty }
  };

  // STR-08: Entradas degeneradas (1 waypoint, waypoints duplicados, 180° reversal colineal)
  let degErrs = [];
  let deg1Wp = null, degDup = null, deg180 = null;
  try { deg1Wp = buildSegmentsFromWaypoints([{ x: 0, y: 0 }], 12.5, 1, { mode: "spline", vehicle: vehT }); } catch (e) { degErrs.push("1wp:" + e.message); }
  try {
    const manDup = buildSegmentsFromWaypoints([{ x: 0, y: 0 }, { x: 0, y: 0 }, { x: 10, y: 0 }, { x: 10, y: 0 }, { x: 20, y: 5 }], 12.5, 1, { mode: "spline", vehicle: vehT });
    const simDup = simulateManeuver(vehT, manDup, { straightStep: 0.1 });
    degDup = { segments: manDup.segments.length, states: simDup.states.length, hasNaN: simDup.states.some(s => Number.isNaN(s.x) || Number.isNaN(s.y) || Number.isNaN(s.heading)) };
  } catch (e) { degErrs.push("dup:" + e.message); }
  try {
    const man180 = buildSegmentsFromWaypoints([{ x: 0, y: 0, direction: 1 }, { x: 20, y: 0, direction: 1 }, { x: 0, y: 0, direction: 1 }], 12.5, 1, { mode: "spline", vehicle: vehT });
    const sim180 = simulateManeuver(vehT, man180, { straightStep: 0.1 });
    deg180 = { segments: man180.segments.length, states: sim180.states.length, hasNaN: sim180.states.some(s => Number.isNaN(s.x) || Number.isNaN(s.y)), summary: sim180.summary };
  } catch (e) { degErrs.push("180:" + e.message); }
  stressTests.STR08_degenerateInputs = { degErrs, deg1Wp, degDup, deg180 };

  // STR-09: Valores extremos de configuración (vehículo límite máximo: Lwb=6.5, trailer L=12.0, width=3.20)
  const vehMax = cloneVehicleProfile("spain_camion_articulado_t");
  vehMax.tractor.wheelbase = 6.5;
  vehMax.tractor.width = 3.2;
  vehMax.trailer.wheelbase = 12.0;
  vehMax.trailer.rearOverhang = 6.0;
  vehMax.trailer.width = 3.2;
  vehMax.trailers = [vehMax.trailer];
  const simMax = buildCompleteSimulationResult(vehMax, { startPose: { x: 0, y: 0, headingDeg: 0 }, segments: [{ type: "arc", radius: 15, angle: 90, direction: 1 }] }, { straightStepM: 0.1, arcStepDeg: 1.0 });
  stressTests.STR09_extremeVehicleParams = {
    validation: validateVehicleParams(vehMax),
    metrics: computeDerivedVehicleMetrics(vehMax),
    maxSweptWidthM: simMax.summary.maxSweptWidthM,
    hasNaN: simMax.states.some(s => Number.isNaN(s.x) || Number.isNaN(s.tx))
  };
}

const outPath = path.join(__dirname, "turnsim_final_cases.json");
fs.writeFileSync(outPath, JSON.stringify({
  generatedAt: new Date().toISOString(),
  cases,
  kinematicsSuite,
  convergence,
  reverseCampaign,
  longEnvelopeStudy,
  longEnvelopePreview,
  wheelTracesAudit,
  collisionTests,
  catalogAudit,
  combinedCheck,
  stressTests
}, null, 2));

console.log("Exportado turnsim_final_cases.json correctamente.",
  "EXP:", Object.keys(cases).length,
  "KIN:", Object.keys(kinematicsSuite).length,
  "REV:", Object.keys(reverseCampaign).length,
  "CAT:", Object.keys(catalogAudit).length);
