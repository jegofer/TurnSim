# 03. Resultados de pruebas por fase

## Fase 1 — Línea base (commit `87bf103` en rama `fix/auditoria-tecnica-turnsim`)

| Comando / Batería | Fecha | Resultado | Observaciones |
| :--- | :--- | :---: | :--- |
| `npm test` (`node tests/test_engine.mjs`) | 2026-12-15 | **67 superadas, 0 fallidas** | Incluye `TEST-40` con aserto bloqueante en español (`C-17`); carece aún de tests para `C-01`, `C-03`, `C-05`, `C-07`, `C-08`, `C-11`, `C-12`. |
| `node scripts/test_normativa_espanola.mjs` | 2026-12-15 | **20 superadas, 0 fallidas** | Usa diccionario local propio y tolerancia `±1.05 m` en línea 138; no detecta `C-06` ni `C-01`. |

## Fase 2 — Correcciones matemáticas, cinemáticas y marcha atrás

| Comando / Batería | Fecha | Resultado | Observaciones |
| :--- | :--- | :---: | :--- |
| `npm test` (`node tests/test_engine.mjs`) | 2026-12-15 | **73 superadas, 0 fallidas** | Incluye `TEST-00..TEST-49` (regresión) y `TEST-50..TEST-55` (nuevas pruebas Fase 2). |
| `node scripts/test_normativa_espanola.mjs` | 2026-12-15 | **20 superadas, 0 fallidas** | Sin regresiones tras cambios en `kinematics.js` y `vehicles.js`. |

## Fase 3 — Geometría, envolventes barridas y colisiones

| Comando / Batería | Fecha | Resultado | Observaciones |
| :--- | :--- | :---: | :--- |
| `npm test` (`node tests/test_engine.mjs`) | 2026-12-15 | **78 superadas, 0 fallidas** | Incluye `TEST-00..TEST-55` (regresión, con `TEST-25` actualizado a `C-01`) y `TEST-56..TEST-60` (nuevas pruebas Fase 3). |
| `node scripts/test_normativa_espanola.mjs` | 2026-12-15 | **20 superadas, 0 fallidas** | Diferencia Clipper vs Shapely reducida al `0,47%–0,69%` tras `C-10`. |

## Fase 4 — Visualización 2D/3D, exportaciones e integración

| Comando / Batería | Fecha | Resultado | Observaciones |
| :--- | :--- | :---: | :--- |
| `npm test` (`node tests/test_engine.mjs`) | 2026-12-15 | **82 superadas, 0 fallidas** | Incluye `TEST-00..TEST-60` (regresión, `TEST-40` actualizado) y `TEST-61..TEST-64` (Fase 4). |
| `node scripts/test_normativa_espanola.mjs` | 2026-12-15 | **20 superadas, 0 fallidas** | Sin regresiones tras cambios en visores, exportadores y UI. |

## Fase 5 — Regresión global y verificación independiente (versión candidata)

| Comando / Batería | Fecha | Resultado | Observaciones |
| :--- | :--- | :---: | :--- |
| `npm test` (`node tests/test_engine.mjs`) | 2026-12-16 | **82 superadas, 0 fallidas** | `TEST-00..TEST-64`. Determinismo JIT verificado en **15/15** ejecuciones consecutivas (`TEST-45`: `maxW = 5,009 m`, `preview = 5,006 m`). |
| `node scripts/test_normativa_espanola.mjs` | 2026-12-16 | **20 superadas, 0 fallidas** | Diferencia Clipper vs Shapely `0,47 %` (`0,58 m²` en `123,18 m²`); Pure Pursuit eje director `227` estados, `maxSteer = 40°`. |
| `npm run build` + validación `node:vm` | 2026-12-16 | **Superada** | 5 HTML autónomos idénticos (`1439,0 KB`, SHA-256 `13b7b65c...`), sintaxis JS válida (`vm.Script`) y `INLINE_WORKER_SOURCE` ejecutado en `vm` (`RECOMPUTE_ALL` y `RECOMPUTE_INTERFERENCES` con `minClearanceM = 1,052 m` coincidente). |
| Suite independiente **Carbon** (copia aislada en `scratch/carbon/`, SciPy `DOP853` + Weierstrass + Shapely) | 2026-12-16 | **Salida 0** | `IND-10` UE 1230/2012: **0 falsos positivos** (antes `5/18`); `IND-11` arcos: error `0,0 m` en los 4 casos; `IND-12` `kingpinBodyShift`: `0,0 m`, déficits de dirección `0/18`, solape EMS `0,0 m²`; `IND-14`: `rigidHtmlReportError = None`, `splineReportHasZeroLengthBug = False`, `clothoidReportHasNaNBug = False`, `clearanceCompliant = False` ante `MARGIN_VIOLATION`, DXF con `HEADER/$INSUNITS=6`, `0_EJES_REFERENCIA` y sin duplicado en polilínea cerrada. |
| Suite independiente **Neon** (copia aislada en `scratch/neon/`, integrador Python + auditoría visual/export) | 2026-12-16 | **Salida 0** | `EXP-02`: error $R_t = 2,25 \times 10^{-5}\text{ m}$, $\Delta\gamma = 0,00017^\circ$; `EXP-11`: slip tractora `3e-6`, remolque `5,8e-5`; `EXP-18` cúspide: salto `0,1123 m`, slip `1,6e-5`; `KIN-11` EMS `H-12`: slip `tr2 = 1e-6` (antes `34,95 %`); `LONG_FULL_NO_THINNING`: área subestimada `0,0001 m²`. |

> **Preservación de auditorías originales:** Las ejecuciones de contraste Carbon y Neon se realizaron sobre copias temporales fuera del repositorio; los directorios `AUDITORIA_TECNICA/01..13`, `VALIDACION_FINAL/` y `REVISION_INDEPENDIENTE_CARBON/` permanecen intactos.


