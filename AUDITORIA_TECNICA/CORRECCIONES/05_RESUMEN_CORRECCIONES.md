# 05. Resumen ejecutivo de correcciones y versión candidata (Fase 5)

- **Estado del proyecto:** **Versión candidata (RC) preparada para auditoría independiente.** *(Este informe no declara el software definitivamente validado; dicha valoración corresponde exclusivamente a la reauditoría independiente).*
- **Rama de trabajo:** `fix/auditoria-tecnica-turnsim` (base `main` en `87bf10382b2676cdd58007b7e9962635225e25c1`).
- **Fases completadas:**
  - **Fase 1:** Consolidación de auditorías Neon y Carbon y plan secuencial (`3ba41dc`).
  - **Fase 2:** Correcciones matemáticas, cinemáticas, catálogo y marcha atrás (`0c85a71`, `737d811`).
  - **Fase 3:** Correcciones de geometría computacional, envolventes barridas y colisiones (`665ec46`).
  - **Fase 4:** Correcciones de visualización 2D/3D, exportaciones e integración (`8026b2b`).
  - **Fase 5:** Regresión global, estabilización determinista JIT, reconstrucción de bundles autónomos y cierre documental.

## Resumen de verificación global (Fase 5)

| Verificación | Resultado | Detalle |
| :--- | :---: | :--- |
| `npm test` (`tests/test_engine.mjs`) | **82/82 superadas** | `TEST-00..TEST-64` con determinismo verificado en `15/15` ejecuciones consecutivas. |
| `node scripts/test_normativa_espanola.mjs` | **20/20 superadas** | Coherencia Clipper vs Shapely (`0,47 %`) y Pure Pursuit por eje director. |
| `npm run build` + validación `node:vm` | **Superada** | 5 HTML autónomos idénticos (`1439,0 KB`, SHA-256 `13b7b65cafe63cbfd9c125fe8bc5c254f2e1c808e870cadd4ef3df7e89c6d7a7`) y `worker_source.js` validado en ejecución `vm`. |
| Contraste independiente **Carbon** (copia aislada) | **Salida 0** | `C-01` (`0` falsos positivos UE 1230/2012), `C-03` (`0,0 m` error en arcos), `C-04`/`C-15` (informes y DXF conformes, `rigidHtmlReportError = None`), `C-06`/`C-13` (`0/18` déficits, `0,0 m²` solape EMS, `kingpinBodyShift = 0,0 m`), `C-12` (orden $p \approx 4$). |
| Contraste independiente **Neon** (copia aislada) | **Salida 0** | `EXP-02` ($2,25 \times 10^{-5}\text{ m}$), `KIN-11` EMS (`slip = 1e-6`), `LONG_FULL_NO_THINNING` (`0,0001 m²` subestimación). |

## Trazabilidad documental
- Plan maestro: [01_PLAN_CORRECCIONES.md](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/CORRECCIONES/01_PLAN_CORRECCIONES.md)
- Registro de cambios: [02_REGISTRO_CAMBIOS.md](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/CORRECCIONES/02_REGISTRO_CAMBIOS.md)
- Resultados de pruebas: [03_RESULTADOS_PRUEBAS.md](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/CORRECCIONES/03_RESULTADOS_PRUEBAS.md)
- Limitaciones y hallazgos pendientes: [04_HALLAZGOS_PENDIENTES.md](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/CORRECCIONES/04_HALLAZGOS_PENDIENTES.md)
