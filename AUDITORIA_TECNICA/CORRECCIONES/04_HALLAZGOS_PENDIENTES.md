# 04. Seguimiento de hallazgos pendientes

Actualizado al cierre de la **Fase 3**:

## Hallazgos verificados en Fase 3 (`VERIFICADO`)
- `C-01` (`H-16`): `evaluateEURegulation1230Maneuverability` mide pared lateral interior con error `1.43 mm` y rechaza los 5 vehículos infractores (`TEST-25`, `TEST-56`).
- `C-03` (`H-01`, `R-02`): `polygonToArcDistance` y `getObstacleVertices` exactos en `0/2π`, `end < start` e interior cóncavo (`TEST-57`).
- `C-05` (`H-15`, `R-05`): Autocolisión operativa sobre `wb/fo/w` y entre remolques (`TEST-58`).
- `C-10` (parte motor, `H-13`, `R-10`): Invasión interior de `convexHull8` reducida a `12.44 mm <= 15 mm` y CCD sin falsos positivos a `1.0°` (`TEST-59`). *(Pendiente propagar `envelopePolygons` multi-isla a consumidores en Fase 4).*
- `C-11` (`H-06`, `R-12`): `buildAllOBBs` multicuerpo exacto (`2.50 m` dolly, `10.10 m` 2.º semirremolque) (`TEST-60`).
- `C-16` (parcial respaldo `states[]` y prioridad `H-22`): Verificado en `TEST-60`.

## Hallazgos verificados en Fase 2 (`VERIFICADO`)
- `C-02`, `C-06`, `C-07`, `C-08`, `C-09`, `C-12`, `C-13`, `C-14`, `C-18` (parte cinemática).

## Hallazgos activos (`PENDIENTE`)
- **Fase 4 (Visualización 2D/3D, exportaciones e integración):** `C-04` (Crítico), `C-10` (consumidores multi-isla), `C-15` (Medio), `C-16` (Medio), `C-17` (Bajo), `C-18` (Ackermann / limpieza).

## Hallazgos previamente verificados (`VERIFICADO` en línea base `87bf103`)
- `H-07`, `H-08`, `H-21`, `H-27`, `H-30`.
