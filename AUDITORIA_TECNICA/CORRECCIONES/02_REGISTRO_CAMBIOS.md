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

