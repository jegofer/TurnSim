# 02. Registro de cambios realizados

## Línea base
- **Commit inicial:** `87bf10382b2676cdd58007b7e9962635225e25c1` (`main`)
- **Rama de trabajo:** `fix/auditoria-tecnica-turnsim`

## Fase 1 — Consolidación y planificación
- **Archivos de código fuente modificados:** Ninguno (regla de Fase 1 cumplida).
- **Documentación generada:**
  - `AUDITORIA_TECNICA/CORRECCIONES/01_PLAN_CORRECCIONES.md`
  - `AUDITORIA_TECNICA/CORRECCIONES/02_REGISTRO_CAMBIOS.md`
  - `AUDITORIA_TECNICA/CORRECCIONES/03_RESULTADOS_PRUEBAS.md`
  - `AUDITORIA_TECNICA/CORRECCIONES/04_HALLAZGOS_PENDIENTES.md`
  - `AUDITORIA_TECNICA/CORRECCIONES/05_RESUMEN_CORRECCIONES.md`

## Fase 2 — Correcciones matemáticas, cinemáticas y marcha atrás
- **Archivos de código fuente y pruebas modificados:**
  - `web/js/models/vehicles.js`:
    - Añadido `frontAxleCenterRadiusDeclared` a los 4 vehículos patrón de la Norma 3.1-IC (`spain_furgon_f`, `spain_camion_ligero_c`, `spain_autobus_rigido_a`, `spain_tractor_t`) y actualizado `computeDerivedVehicleMetrics` para no restar `trackFront / 2` dos veces (`C-06`).
    - Alineadas las etiquetas de `spain_semitrailer_t` y `spain_camion_articulado_t` a `12,60 m` / `15,80 m` (Fig. A3.5) y de `coach_bus_15m` a `13,70 m` para concordar con sus cotas reales (`C-06`, `C-13`).
    - Armonizado `maxSteerAngleDeg` en los 14 vehículos con déficit frente a `steerAngleEquivDeg` (`C-13`).
    - Reducido `rearOverhang` de `primary_semitrailer` en `ems_megatruck_2525` de `4.200` a `2.600` (holgura `0.200 m`, solape de cajas `0.000 m²`, manteniendo `25.250 m` totales) (`C-13`).
    - Extendidas métricas y validaciones (`trailerLength`, `kingpinToRear`, `frontSwingRadius`, regla `2,04 m`) a toda la cadena `trailersList` (`C-13`).
  - `web/js/engine/kinematics.js`:
    - `computeBodyPolygon`: anclaje invariante al *kingpin* mediante `effectiveWheelbase` en `lFront`/`lRear` (`C-13`).
    - `buildDetailedState` y `simulateManeuver`: evaluación de `exceedsMaxArticulation` y `maxArticulationAngleDeg` sobre toda la cadena `trailers[0..n-1]` (`C-02`).
    - `buildSegmentsFromSplineWaypoints`: uso de `trailers[0]` en retroceso y eliminación de `toFixed(4)` en `startPose` (`C-02`, `C-18`).
    - `sampleCatmullRomSpline`: eliminación de `toFixed(4)` en tramos rectos (`C-18`).
    - `splitWaypointsByDirection`, `_buildSingleFilletChain` y enlace de `spline`: umbral unificado a `120°` y reconstrucción exacta del arco inicial tras cúspide en `_buildSingleFilletChain` (`C-14`).
    - `simulateManeuver` y `simulatePathFollowing`: inicialización de `prevHitchX/Y` y `curHitchX/Y` en el enganche trasero con fallback `-rearOverhang`, más integración RK4 acoplada de 4.º orden en tramos rectos multicuerpo (`C-12`).
    - `simulateManeuver`: sustitución de `Math.round` por `Math.ceil` en `straight`, `arc` y `clothoid` (`C-18`).
    - `simulateManeuver` (`spline` avance `front_axle` / `rear_axle`): integración `updateTrailerRK4` sin saturar y avance circular no holónomo al saturar (`C-08`).
    - `simulateManeuver` (`spline` marcha atrás): remuestreo de `seg.samples` cuando `straightStep` difiera, lookahead direccional trasero, ganancia espacial independiente de `stepAbs` y retirada del techo artificial `0.65 * maxArticDeg` (`C-09`).
    - `simulatePathFollowing`: acumulación real de `anySteerExceeded` y `anyArticulationExceeded` y registro de `Math.tan(currentSteerRad) / Lwb` (`C-07`).
  - `tests/test_engine.mjs`:
    - Añadidos `TEST-50` a `TEST-55` cubriendo `C-02`, `C-06`, `C-07`, `C-08`, `C-09`, `C-12`, `C-13`, `C-14` y `C-18` (parte cinemática).

## Fase 3 — Geometría, envolventes barridas y colisiones
- **Archivos de código fuente y pruebas modificados:**
  - `web/js/engine/collisions.js`:
    - `evaluateEURegulation1230Maneuverability`: evaluación de `minR` contra todas las aristas (`pointToSeg`) y comprobación `pointInPolygon`, eliminando falsos positivos de `+1,470 m` (`C-01`).
    - `normalizeArcSpan`, `polygonToArcDistance` y `getObstacleVertices`: parametrización canónica compartida para `0/2π` y `endDeg < startDeg`, punto medio exacto y evaluación radial de vértices interiores (`C-03`).
    - `evaluateObstacleInterferences`: autocolisión compatible con `wb/fo/w` y `wheelbase/frontOverhang/width`, soporte de `options.vehicle`, retirada de umbral fijo `50°` y detección entre remolques adyacentes (`C-05`).
    - `evaluateObstacleInterferences`: subdivisión rígida de cápsulas CCD cuando $\Delta\theta > 0,30^\circ$ y distancia $< 0,15\text{ m}$ para evitar falsos positivos en bordes cóncavos (`C-10`).
    - `evaluateObstacleInterferences`: respaldo de `kinematicInvalid` sobre `states[]` crudo sin `.summary` y prioridad `NOT_EVALUABLE > MARGIN_VIOLATION` por obstáculo (`C-16`, `H-22`).
  - `web/js/engine/envelope.js`:
    - `buildAllOBBs`: indexado de `vehicle.trailers[j] || tr` para eliminar cajas fantasma en multicuerpo (`C-11`).
    - `computeAdaptiveSampledIndices`: acotación por defecto $\Delta\theta_{\max} = 0,25^\circ$ (umbral `0.98`) y $\Delta s_{\max} = 0,30\text{ m}$ para limitar la invasión lineal interior de `convexHull8` a $\le 15\text{ mm}$ (`C-10`).
    - `buildCompleteSimulationResult`: registro de huellas de ejes para todos los cuerpos remolcados `j >= 1` (`C-18`).
  - `tests/test_engine.mjs`:
    - Actualizado `TEST-25` (validando cumplimiento de `daf_xf_4x2_eu` y `city_bus_12m` y rechazo real de los 5 perfiles infractores de `C-01`).
    - Añadidos `TEST-56` a `TEST-60` cubriendo `C-01`, `C-03`, `C-05`, `C-10`, `C-11` y `C-16` (respaldo `states[]`).

## Fase 4 — Visualización 2D/3D, exportaciones e integración
- **Archivos modificados:**
  - `web/js/export/exporters.js`:
    - Exportado predicado compartido `isObstacleOpenGeometry` (`polyline`, `arc_curb`, `road_edge`, `boundary`, `isOpen`) (`C-15`).
    - `buildNormativeComplianceSummary`: `clearanceCompliant = clearanceStatus === "CLEAR"` (rechaza `MARGIN_VIOLATION`) (`C-04`).
    - `openStructuredTechnicalReport` y `generateMarkdownTechnicalReport`: lectura de `seg.length ?? seg.totalLength`, formato explícito para `seg.type === "clothoid"` sin `NaN`, protección contra `vehicle.trailer === null` en rígidos y soporte de `vehicle.trailers[]` (`C-04`).
    - `computeTrajectoryBbox` y `generateSVGDiagram`: inclusión de `s.trailers[]` y renderizado de todas las islas `envelopePolygons` / `marginEnvelopePolygons` + huellas dinámicas (`C-10`, `C-15`, `C-18`).
    - `generateDXFContent`: cabecera estándar con `$ACADVER`, `$INSUNITS = 6` y `$MEASUREMENT = 1`, `TABLES`, eliminación de vértice duplicado al cerrar polilíneas (`70 = 1`), capa `0_EJES_REFERENCIA` y soporte multi-isla (`C-15`, `C-10`).
  - `web/js/view3d/viewer3d.js`:
    - Priorización de `cfg?.centerLat` / `xyzConfig` sobre `pnoaConfig` en `_populateBasemapGroup3D` (`C-17`).
    - Soporte multi-isla en `_rebuildTrajectoryMeshes` (`envelopePolygons` / `marginEnvelopePolygons`) (`C-10`).
    - Uso de `isObstacleOpenGeometry` en `_rebuildObstacles` (`C-15`).
    - Enrasado del bloque frigorífico 3D dentro de `wheelbase + frontOverhang` (`C-16`).
  - `web/js/view2d/viewer2d.js`:
    - Invocación de `_drawInterferenceVectors(ctx)` en `render()`, soporte multi-isla `envelopePolygons`, huellas dinámicas multicuerpo, `fitToScene`, `_findSnapPoint` y `_drawSweptCorridor` extendidos a `trailers[]`, `isObstacleOpenGeometry` y prioridad `layerCfg/xyzConfig` (`C-10`, `C-15`, `C-16`, `C-17`).
  - `web/js/engine/worker_client.js`:
    - Aislamiento de canales `RECOMPUTE_ALL` y `RECOMPUTE_INTERFERENCES` y revocación de `_blobUrl` en `terminate()` (`C-16`).
  - `web/js/app.js`:
    - Unificación de pasos predeterminados (`0.05 m / 0.5°`), paso de `{ originOffset, referenceAxes }` a `generateDXFContent`, sincronización de `setFrameIndex` tras `_pending3DData`, corrección de tarjeta Etapa 2 en multicuerpo y `γ=N/A (Rígido)` en telemetría inline (`C-15`, `C-16`, `C-17`).
  - `web/js/i18n/locales.js`, `web/css/styles.css`, `models/daf_xf_4x2_eu.toml`, `package.json`, `tests/test_engine.mjs`:
    - Traducción completa de `LOCALES.en` y actualización de `TEST-40`; contraste modo claro en controles deshabilitados y `@media (max-height: 900px)` para evitar solape inferior; `daf_xf_4x2_eu.toml` a `7.630 m`; retirada de `polygon-clipping` sin uso (`C-17`, `C-18`).
    - Añadidos `TEST-61` a `TEST-64` cubriendo `C-04`, `C-10` (SVG/DXF), `C-15`, `C-16` y `C-17`.

## Fase 5 — Regresión global, estabilización JIT, compilación autónoma y versión candidata
- **Archivos de código fuente y compilación modificados:**
  - `web/js/engine/envelope.js`:
    - `createOBB`, `buildAllOBBs`, `intersectLineWithOBB` y `computeCrossSectionWidth`: normalización monomórfica y extracción del bucle de secciones transversales en `computeSweptCrossSections` (con cálculo directo de anchura sobre `p1/p2`), eliminando un fallo intermitente del compilador JIT de V8 (Node v24.13.1) en `TEST-45` (`5,703 m` vs `5,009 m`; `15/15` ejecuciones consecutivas deterministas).
  - `web/js/export/exporters.js`:
    - `openStructuredTechnicalReport` y `openGraphicalViewportPrint`: protección `typeof window !== "undefined"` y retorno explícito del HTML generado, eliminando `ReferenceError` en entornos Node sin DOM (`IND-14`).
  - `scripts/build_standalone_html.mjs`:
    - `RECOMPUTE_INTERFERENCES` en el Web Worker: paso de `{ safetyMargin: payload.safetyMarginM, vehicle: payload.vehicle }` para habilitar la detección de autocolisión incluso al recalcular sobre `states[]`.
  - Artefactos compilados (`npm run build`):
    - `web/js/engine/worker_source.js` (SHA-256 `88a9b168b60a133d22f8417ee0d0f9f735968c421d6811f2b02eaa09ce3dca84`).
    - `TurnSim_Standalone.html`, `index.html`, `simulacion_threejs.html`, `web/index.html`, `web/simulacion_threejs.html` (`1439.0 KB`, SHA-256 idéntico `13b7b65cafe63cbfd9c125fe8bc5c254f2e1c808e870cadd4ef3df7e89c6d7a7`).
- **Documentación actualizada:**
  - `AUDITORIA_TECNICA/CORRECCIONES/01_PLAN_CORRECCIONES.md` .. `05_RESUMEN_CORRECCIONES.md` (cierre de Fase 5 y preparación de versión candidata para reauditoría independiente).


