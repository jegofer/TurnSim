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

