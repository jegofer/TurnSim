/**
 * Script de exportación experimental (solo lectura del código fuente de TurnSim).
 * Ejecuta los 18 casos obligatorios (EXP-01..EXP-18), convergencia RK4 y maniobra larga >300 cápsulas,
 * exportando los resultados crudos a turnsim_results.json para contraste independiente en Python.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

import {
  VEHICLE_CATALOG,
  cloneVehicleProfile,
  computeDerivedVehicleMetrics,
  validateVehicleParams,
  computeEffectiveTrailerWheelbase
} from "../../web/js/models/vehicles.js";

import {
  simulateManeuver,
  buildSegmentsFromWaypoints,
  simulatePathFollowing
} from "../../web/js/engine/kinematics.js";

import {
  buildCompleteSimulationResult,
  computeSweptEnvelope,
  computeAdaptiveSampledIndices
} from "../../web/js/engine/envelope.js";

import {
  evaluateObstacleInterferences,
  evaluateEURegulation1230Maneuverability,
  polygonToArcDistance,
  polygonToCircleDistance,
  polygonToGeometryDistance,
  PRESET_SCENARIOS
} from "../../web/js/engine/collisions.js";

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
    tractorPolygon: s.tractorPolygon,
    trailerPolygon: s.trailerPolygon,
    trailers: (s.trailers || []).map((t) => ({
      index: t.index,
      tx: t.tx,
      ty: t.ty,
      theading: t.theading,
      hitch: t.hitch,
      articulationAngleDeg: t.articulationAngleDeg,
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
    states: simResult.states.map(compactState),
    ...extra
  };
}

const vehT = cloneVehicleProfile("spain_camion_articulado_t");
const vehRenault = cloneVehicleProfile("renault_t_4x2_sko");
const vehRigid = cloneVehicleProfile("spain_camion_ligero_c");
const vehTurismo = cloneVehicleProfile("standard_turismo_p");
const vehFurgon = cloneVehicleProfile("spain_furgon_f");
const vehBus15 = cloneVehicleProfile("coach_bus_15m");
const vehRoadTrain = cloneVehicleProfile("road_train_1875");
const vehEMS = cloneVehicleProfile("ems_megatruck_2525");

const cases = {};

// EXP-01: Movimiento rectilíneo (100 m)
{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 100, direction: 1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.1, safetyMarginM: 0.3 });
  cases["EXP-01"] = packSim("EXP-01", "Movimiento rectilíneo 100 m (Articulado T)", vehT, man, res);
}

// EXP-02: Giro circular constante R=12.5 m, 540°
{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 12.5, angle: 540, direction: 1 }] };
  const res = buildCompleteSimulationResult(vehRenault, man, { straightStepM: 0.05, arcStepDeg: 0.5, safetyMarginM: 0.3 });
  cases["EXP-02"] = packSim("EXP-02", "Giro circular constante R=12.5 m, 540° (Renault T480+S.KO)", vehRenault, man, res);
}

// EXP-03: Giro de 90° (recta 15 m + arco R=12.5 m 90° + recta 25 m)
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

// EXP-04: Giro de 180° en U (R=10.3 m, front_axle vs rear_axle)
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

// EXP-05: Maniobra en S (+45° / -45° arcos enlazados sin recta intermedia)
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

// EXP-06: Cambio continuo de curvatura (clotoide kStart=0 a kEnd=1/12.5, L=20 m)
{
  const man = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    segments: [{ type: "clothoid", length: 20, kStart: 0, kEnd: 1 / 12.5, direction: 1 }]
  };
  const res = buildCompleteSimulationResult(vehRenault, man, { straightStepM: 0.05, safetyMarginM: 0.3 });
  cases["EXP-06"] = packSim("EXP-06", "Clotoide de transición L=20 m (k: 0 -> 0.08 m^-1)", vehRenault, man, res);
}

// EXP-07: Giro cerrado con semirremolque (R_ref=6.5 m, próximo al límite de tractora)
{
  const man = {
    startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 },
    segments: [{ type: "arc", radius: 6.5, angle: 180, direction: 1 }]
  };
  const res = buildCompleteSimulationResult(vehRenault, man, { straightStepM: 0.05, arcStepDeg: 0.5 });
  // Adicionalmente, arco front_axle con radio imposible R_f = 2.0 m < L_wb para comprobar saturación vs flag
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

// EXP-08: Glorieta (corona UE y evaluación normativa 1230/2012)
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

// EXP-09: Marcha atrás en línea recta (nominal gamma_0=0° vs perturbación gamma_0=2°)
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

// EXP-10: Retroceso en curva circular (arc dir=-1 vs spline dir=-1)
{
  const manArcRev = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 14, angle: 60, direction: -1 }] };
  const resArcRev = buildCompleteSimulationResult(vehT, manArcRev, { straightStepM: 0.05, arcStepDeg: 0.5 });
  const wpsRev = [{ x: 0, y: 0, direction: -1 }, { x: -10, y: -2, direction: -1 }, { x: -20, y: -8, direction: -1 }, { x: -28, y: -18, direction: -1 }];
  const manSplineRev = buildSegmentsFromWaypoints(wpsRev, 12.5, -1, { mode: "spline", vehicle: vehT });
  const resSplineRev = buildCompleteSimulationResult(vehT, manSplineRev, { straightStepM: 0.1 });
  cases["EXP-10"] = packSim("EXP-10", "Retroceso en curva (arc RK4 dir=-1 vs spline trailer-first)", vehT, manArcRev, resArcRev, {
    splineReverseManeuver: manSplineRev,
    splineReverseStates: resSplineRev.states.map(compactState),
    splineReverseSummary: resSplineRev.summary
  });
}

// EXP-11: Retroceso hacia muelle de carga (avance + cúspide + retroceso L 90°, fillet vs spline)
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

// EXP-12: Maniobra próxima al límite de articulación
{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 5.5, angle: 90, direction: -1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.05, arcStepDeg: 0.5 });
  // También curva cerrada en spline dir=-1 para comprobar el clamp 0.82 * maxArticDeg
  const wpsTight = [{ x: 0, y: 0, direction: -1 }, { x: -6, y: 0, direction: -1 }, { x: -10, y: -6, direction: -1 }, { x: -10, y: -14, direction: -1 }];
  const manTightSp = buildSegmentsFromWaypoints(wpsTight, 12.5, -1, { mode: "spline", vehicle: vehT });
  const simTightSp = simulateManeuver(vehT, manTightSp, { straightStep: 0.1 });
  cases["EXP-12"] = packSim("EXP-12", "Maniobra próxima al límite de articulación (retroceso R=5.5 m)", vehT, man, res, {
    splineTightSummary: simTightSp.summary,
    splineTightMaxArticDeg: simTightSp.summary.maxArticulationAngleDeg
  });
}

// EXP-13: Situación de jackknifing (gamma > 85°)
{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 35 }, segments: [{ type: "straight", length: 18, direction: -1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.05 });
  cases["EXP-13"] = packSim("EXP-13", "Situación de jackknifing (retroceso 18 m desde gamma_0=35°)", vehT, man, res);
}

// EXP-14: Maniobra con obstáculo próximo (MARGIN_VIOLATION vs CLEAR)
{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 30, direction: 1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.1, safetyMarginM: 0.5 });
  // Ancho T = 2.55 -> borde lateral en y = +1.275. Obstáculo en y = 1.50..3.50 -> holgura real = 0.225 m < 0.50 m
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

// EXP-15: Colisión tangencial y corte secante con arc_curb (falso negativo)
{
  const man = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "straight", length: 30, direction: 1 }] };
  const res = buildCompleteSimulationResult(vehT, man, { straightStepM: 0.1, safetyMarginM: 0.3 });
  // Bordillo circular centrado en (15, 0) radio 5 m, ángulo [-90°, +90°]: cruza transversalmente el carril del camión (y in [-1.275, +1.275])
  const obsArcSecant = {
    id: "obs_arc_secant",
    name: "Bordillo en arco atravesado por camión",
    type: "curb",
    shape: "arc_curb",
    x: 15,
    y: 0,
    radius: 5.0,
    startAngleDeg: -80,
    endAngleDeg: 80
  };
  // Bordillo corto completamente contenido dentro de la carrocería del camión
  const obsArcInside = {
    id: "obs_arc_inside",
    name: "Bordillo en arco corto interior",
    type: "curb",
    shape: "arc_curb",
    x: 15,
    y: 0,
    radius: 0.8,
    startAngleDeg: -20,
    endAngleDeg: 20
  };
  // Obstáculo tangencial exacto (distancia = 0.0)
  const obsTangential = {
    id: "obs_tangential",
    name: "Muro tangencial exacto",
    type: "building",
    shape: "rect",
    x: 15,
    y: 2.275,
    length: 4,
    width: 2.0,
    headingDeg: 0
  };
  const interf = evaluateObstacleInterferences(res, [obsArcSecant, obsArcInside, obsTangential], { safetyMargin: 0.3 });
  // Además prueba directa unitaria de polygonToArcDistance
  const unitBox = [[18, -1.275], [22, -1.275], [22, 1.275], [18, 1.275]]; // cruza arco x=15, r=5 en x=20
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

// EXP-16: Comparación de tamaños de vehículo (Turismo P, Furgón F, Camión C, Autobús 15m, Articulado T)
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

// EXP-17: Combinaciones distintas y multicuerpo (Road Train 18.75 m y EMS 25.25 m)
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

// EXP-18: Transición avance -> retroceso (cúspide <= 105° vs > 105° teletransporte en spline)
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

// Estudio de convergencia RK4 (Agente 2): Arco circular (EXP-02) y Clotoide (EXP-06)
const convergence = { arc: [], clothoid: [] };
{
  const manArc = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "arc", radius: 12.5, angle: 180, direction: 1 }] };
  for (const arcStepDeg of [4.0, 2.0, 1.0, 0.5, 0.25, 0.125]) {
    const sim = simulateManeuver(vehRenault, manArc, { arcStepDeg, integrationMethod: "rk4" });
    const last = sim.states[sim.states.length - 1];
    convergence.arc.push({ arcStepDeg, x: last.x, y: last.y, heading: last.heading, tx: last.tx, ty: last.ty, theading: last.theading, statesCount: sim.states.length });
  }

  const manCloth = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: [{ type: "clothoid", length: 20, kStart: 0, kEnd: 1 / 12.5, direction: 1 }] };
  for (const straightStep of [0.40, 0.20, 0.10, 0.05, 0.025, 0.0125]) {
    const sim = simulateManeuver(vehRenault, manCloth, { straightStep, integrationMethod: "rk4" });
    const last = sim.states[sim.states.length - 1];
    convergence.clothoid.push({ straightStep, x: last.x, y: last.y, heading: last.heading, tx: last.tx, ty: last.ty, theading: last.theading, statesCount: sim.states.length });
  }
}

// Estudio de envolvente en maniobra larga (>300 cápsulas adaptativas -> thinning stride)
let longEnvelopeStudy = null;
{
  const segs = [];
  for (let k = 0; k < 10; k++) {
    segs.push({ type: "arc", radius: 12.0, angle: k % 2 === 0 ? 120 : -120, direction: 1 });
  }
  const manLong = { startPose: { x: 0, y: 0, headingDeg: 0, initialArticulationDeg: 0 }, segments: segs };
  const simLong = simulateManeuver(vehT, manLong, { straightStep: 0.1, arcStepDeg: 1.0 });
  const sampledThinned = computeAdaptiveSampledIndices(simLong.states);
  const envThinned = computeSweptEnvelope(simLong.states, vehT, 0.0);
  // Referencia con todos los estados sin thinning:
  // No modificamos envelope.js; calculamos un subconjunto denso pasando tramos de 100 estados
  longEnvelopeStudy = {
    totalStates: simLong.states.length,
    totalDistanceM: simLong.summary.totalDistanceM,
    sampledIndicesAfterThinning: sampledThinned.length,
    envelopePolygonPoints: envThinned.envelopePolygon.length,
    states: simLong.states.map((s) => ({ x: s.x, y: s.y, heading: s.heading, tractorPolygon: s.tractorPolygon, trailerPolygon: s.trailerPolygon })),
    envelope: envThinned.envelopePolygon,
    envelopeHoles: envThinned.envelopeHoles
  };
}

// Auditoría completa de los 18 vehículos del catálogo
const catalogAudit = {};
for (const [id, v] of Object.entries(VEHICLE_CATALOG)) {
  catalogAudit[id] = {
    id: v.id,
    name: v.name,
    verified: v.verified,
    hasTrailer: v.hasTrailer,
    isRigid: Boolean(v.tractor?.isRigid || !v.hasTrailer),
    tractor: v.tractor,
    trailer: v.trailer,
    trailers: v.trailers || null,
    effectiveTrailerWheelbase: v.trailer ? computeEffectiveTrailerWheelbase(v.trailer) : 0,
    derivedMetrics: computeDerivedVehicleMetrics(v),
    validation: validateVehicleParams(v)
  };
}

const outPath = path.join(__dirname, "turnsim_results.json");
fs.writeFileSync(outPath, JSON.stringify({
  generatedAt: new Date().toISOString(),
  cases,
  convergence,
  longEnvelopeStudy,
  catalogAudit
}, null, 2));

console.log("Exportado turnsim_results.json correctamente:", Object.keys(cases).length, "casos,", Object.keys(catalogAudit).length, "vehículos.");
