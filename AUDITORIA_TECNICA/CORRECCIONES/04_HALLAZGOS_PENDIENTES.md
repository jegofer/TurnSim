# 04. Seguimiento de hallazgos pendientes

Actualizado al cierre de la **Fase 4**:

## Hallazgos verificados en Fase 4 (`VERIFICADO`)
- `C-04` (`H-18`, `R-11`): `MARGIN_VIOLATION` rechazado en `buildNormativeComplianceSummary`, longitud real en *splines*, clotoides sin `NaN` y protección para vehículos rígidos (`TEST-61`).
- `C-10` (consumidores multi-isla): `envelopePolygons` y `marginEnvelopePolygons` propagados en 2D, 3D, SVG y DXF (`TEST-63`).
- `C-15` (`H-06`, `H-31`, `R-11`): DXF con `HEADER/$INSUNITS=6`, `0_EJES_REFERENCIA`, `originOffset` desde UI, sin vértice duplicado al cerrar polilíneas y predicado compartido `isObstacleOpenGeometry` (`TEST-62`).
- `C-16` (`H-19`, `H-24`, `H-26`, `R-11`, `R-13`, `R-16`): Equipo frigorífico 3D dentro de `frontOverhang`, `_drawInterferenceVectors` invocado en 2D, pasos unificados, canales aislados en `EngineWorkerClient` y sincronización `_pending3DData` (`TEST-63`).
- `C-17` (`H-29`, `H-33`, `H-36`, `R-17`): `LOCALES.en` traducido + `TEST-40`, `daf_xf_4x2_eu.toml` a `7.630 m`, prioridad `xyzConfig`, CSS modo claro y `@media (max-height: 900px)` (`TEST-64`). *(Nota: la reconstrucción de los HTML standalone mediante `npm run build` y la verificación global quedan para la Fase 5).*
- `C-18` (limpieza): Retirada dependencia sin uso `polygon-clipping` de `package.json`.

## Hallazgos verificados en Fases 2 y 3 (`VERIFICADO`)
- `C-01`, `C-02`, `C-03`, `C-05`, `C-06`, `C-07`, `C-08`, `C-09`, `C-10` (motor), `C-11`, `C-12`, `C-13`, `C-14`, `C-18` (cinemática/huellas).

## Hallazgos activos (`PENDIENTE`)
- **Fase 5 (Regresión global y versión candidata):** Reconstrucción `npm run build` (`worker_source.js` y HTML standalone), ejecución completa de regresión y documentación final de limitaciones físicas intrínsecas (`C-18`).

## Hallazgos previamente verificados (`VERIFICADO` en línea base `87bf103`)
- `H-07`, `H-08`, `H-21`, `H-27`, `H-30`.
