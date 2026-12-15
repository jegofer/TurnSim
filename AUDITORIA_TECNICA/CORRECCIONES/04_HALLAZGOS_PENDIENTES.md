# 04. Seguimiento de hallazgos pendientes

Actualizado al cierre de la **Fase 2**:

## Hallazgos verificados en Fase 2 (`VERIFICADO`)
- `C-02` (`H-02`, `R-01`): Flags `j >= 1` en `buildDetailedState`/`simulateManeuver` y uso de `trailers[0]` en `buildSegmentsFromSplineWaypoints` verificados en `TEST-50`. *(Nota: la estabilización activa de un 2.º remolque en marcha atrás por spline es una limitación física del guiado monocuerpo, pero su plegado ya se detecta y marca como `NOT_EVALUABLE`).*
- `C-06` (`H-17`): Doble resta de `trackFront / 2` corregida en Norma 3.1-IC y etiquetas alineadas; verificado en `TEST-51`.
- `C-07` (`H-09`, `R-04`): `simulatePathFollowing` reporta `anyArticulationExceeded` y curvatura ejecutada; verificado en `TEST-52`.
- `C-08` (`H-09`, `H-10`, `R-04`): *Spline* avance `front_axle` con RK4 y `front_axle`/`rear_axle` no holónomos al saturar; verificado en `TEST-53`.
- `C-09` (`H-02`, `R-03`, `R-09`): Controlador espacial de *spline* marcha atrás sin *bang-bang*, remuestreo de `straightStep` y detección de *jackknifing*; verificado en `TEST-50`.
- `C-12` (`H-11`, `H-12`, `R-06`): Inicialización `H-12` en enganche trasero, fallback `-rearOverhang` y RK4 acoplado en `straight` multicuerpo; verificado en `TEST-54`.
- `C-13` (`H-04`, `H-05`, `H-17`, `R-07`, `R-08`): Cero déficits de dirección en los 18 vehículos, solape cero en `ems_megatruck_2525`, anclaje al *kingpin* en `computeBodyPolygon` y métricas `trailersList`; verificado en `TEST-51`.
- `C-14` (`H-03`, `H-20`, `R-09`): Enlace de cúspide `_buildSingleFilletChain` exacto y umbrales unificados a `120°`; verificado en `TEST-55` y `TEST-49`.

## Hallazgos activos (`PENDIENTE`)
- **Fase 3 (Geometría, envolventes y colisiones):** `C-01` (Crítico), `C-03` (Crítico), `C-05` (Crítico), `C-10` (Alto, motor), `C-11` (Alto), `C-16` (parcial `states[]`), `C-18` (parte geométrica `maxSearchDist` / código muerto).
- **Fase 4 (Visualización, exportaciones e integración):** `C-04` (Crítico), `C-10` (consumidores multi-isla), `C-15` (Medio), `C-16` (Medio), `C-17` (Bajo), `C-18` (Ackermann / limpieza).

## Hallazgos previamente verificados (`VERIFICADO` en línea base `87bf103`)
- `H-07`, `H-08`, `H-21`, `H-27`, `H-30`.
