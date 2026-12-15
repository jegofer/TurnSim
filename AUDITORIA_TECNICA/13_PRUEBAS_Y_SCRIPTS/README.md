# Scripts y Resultados de Validación Independiente (Auditoría Técnica TurnSim)

Este directorio contiene la batería experimental reproducible de la auditoría técnica (Sección 8, Fase 4 y Sección 11.13). Ninguno de estos scripts modifica el código fuente del proyecto; todos operan en **modo estricto de solo lectura** sobre `../../web/js/` y contrastan los resultados con modelos matemáticos y geométricos independientes en Python (`NumPy` + `Shapely`).

## Archivos incluidos

- `export_turnsim_cases.mjs`: Ejecuta los 18 casos de prueba obligatorios (`EXP-01` a `EXP-18`), las series de convergencia RK4 (arcos y clotoides), el estudio de envolvente larga (> 300 cápsulas) y la inspección completa de los 18 vehículos del catálogo (`VEHICLE_CATALOG`), guardando las salidas crudas en `turnsim_results.json`.
- `independent_validator.py`: Validador independiente en Python (`NumPy` + `Shapely 2.2.0`) que contrasta `turnsim_results.json` frente a:
  1. Soluciones analíticas exactas (régimen estacionario circular $R_t^*$, $\gamma^*$ y crecimiento exponencial en retroceso rectilíneo).
  2. Integrador ODE RK4 independiente de paso ultrafino ($\Delta s = 10^{-3}\text{ m}$).
  3. Auditoría física de deslizamiento lateral espurio (condición no holónoma en retroceso y avance).
  4. Unión booleana exacta de envolventes y distancias geométricas en Shapely (`unary_union`, `buffer`, `Polygon.distance(LineString)`), generando `validation_metrics.json`.
- `audit_visual_sync.mjs`: Verificación automatizada de invariancia métrica de polígonos, coherencia de articulación quinta rueda-kingpin, correspondencia 2D/3D y auditoría de exportadores DXF/SVG/normativa (`visual_sync_report.json`).
- `agents_audit_raw.json`: Dictámenes estructurados emitidos en paralelo por los 9 agentes especializados (`research`) antes de su contraste y consolidación.
- `chrome_standalone_check.png`: Captura *headless* de Chrome verificando la carga autónoma de `TurnSim_Standalone.html` en protocolo `file://`.

## Reproducción

```bash
# 1. Exportar casos de TurnSim
node AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/export_turnsim_cases.mjs

# 2. Ejecutar validador independiente en Python (.venv)
/home/jesus/Documentos/GIT/TurnSim/.venv/bin/python AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/independent_validator.py

# 3. Ejecutar auditoría de invariancia visual y exportación
node AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/audit_visual_sync.mjs
```
