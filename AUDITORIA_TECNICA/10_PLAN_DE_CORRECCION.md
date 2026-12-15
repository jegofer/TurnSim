# 10. Plan de corrección y criterios de aceptación

> **Estado:** Propuesta técnica lista para revisión. De acuerdo con los apartados 9.1 y 9.4 de la auditoría, **no se ha modificado ningún archivo del repositorio**; cualquier intervención sobre el código fuente queda supeditada a autorización expresa del usuario.

---

## 1. Priorización escalonada

Las correcciones se ordenan estrictamente por riesgo técnico sobre la seguridad geométrica y matemática de las maniobras:

1. **Fase P0 — Seguridad geométrica de colisiones y vehículos multicuerpo (`H-01`, `H-04`, `H-05`, `H-08`).**
2. **Fase P1 — Cinemática de *splines* en retroceso y avance (`H-02`, `H-03`, `H-09`, `H-10`).**
3. **Fase P2 — Coherencia multicuerpo en 2D, 3D, exportaciones y dictámenes (`H-06`, `H-07`, `H-14`, `H-18`, `H-20`).**
4. **Fase P3 — Precisión numérica, envolventes largas y robustez (`H-11`, `H-12`, `H-13`, `H-15`, `H-16`, `H-17`, `H-19`).**
5. **Fase P4 — Higiene de arquitectura, pruebas normativas y documentación (`H-21` a `H-36`).**

---

## 2. Especificación técnica por paquete de trabajo

### Paquete P0.1: Corrección analítica de `polygonToArcDistance` (`H-01`)
- **Archivos:** `web/js/engine/collisions.js`, `tests/test_engine.mjs`.
- **Causa raíz:** Ausencia de intersección cuadrática segmento-circunferencia, falta de test `pointInPolygon` y módulo destructivo en arcos $360^\circ$.
- **Cambio matemático:**
  1. Preservar el arco completo cuando `Math.abs(endAngleRad - startAngleRad) >= 2 * Math.PI - 1e-9` evitando la reducción módulo $2\pi$.
  2. Para cada arista $\mathbf{P}(t) = \mathbf{P}_1 + t(\mathbf{P}_2 - \mathbf{P}_1)$ ($t \in [0, 1]$), resolver $a t^2 + b t + c = 0$ con $a = \|\mathbf{d}\|^2$, $b = 2(\mathbf{P}_1 - \mathbf{C})\cdot\mathbf{d}$, $c = \|\mathbf{P}_1 - \mathbf{C}\|^2 - R^2$. Si $\Delta = b^2 - 4ac \ge 0$, comprobar para cada raíz $t \in [0, 1]$ si $\operatorname{atan2}(P_y(t)-c_y, P_x(t)-c_x)$ pertenece al arco; en caso afirmativo, retornar inmediatamente `distance: 0, intersects: true`.
  3. Tras recorrer todas las aristas, si `pointInPolygon(pStart, poly)` es cierto, retornar `distance: 0, intersects: true`.
- **Riesgos:** Ninguno si se verifican ángulos negativos y cruces por $0 / 2\pi$.
- **Criterio de aceptación:** `EXP-15` pasa de `1.740 m` / `1.726 m` a `0.000 m` (`intersects: true`) coincidiendo con Shapely ($\text{error} \le 10^{-9}\text{ m}$), manteniendo $\text{error} < 10^{-12}\text{ m}$ en el caso exterior `TEST-31` corregido a radianes (`Math.PI / 2`).

### Paquete P0.2: Corrección dimensional del Megacamión EMS 25,25 m y `trailers[]` (`H-04`, `H-05`)
- **Archivos:** `web/js/models/vehicles.js`, `tests/test_engine.mjs`.
- **Causa raíz:** `hitchOffset = +4.100` positivo sitúa el enganche secundario delante del trídem; `computeDerivedVehicleMetrics` y `validateVehicleParams` ignoran `vehicle.trailers[]`.
- **Cambio matemático y paramétrico:**
  1. En `ems_megatruck_2525`, ajustar la geometría real B-Double (por ejemplo, `primary_semitrailer` con bastidor portante trasero y `hitchOffset` negativo o acorde al eje real de quinta rueda trasera tras el trídem, y longitudes reales de plataforma primaria + secundaria que sumen exactamente `25,25 m` en línea recta sin solape poligonal).
  2. En `computeDerivedVehicleMetrics` y `validateVehicleParams`, propagar recursivamente la cadena de enganches `trailers[0..n-1]` para obtener `totalCoupledLength`, aplicar el límite específico de `25,25 m` (conjuntos euro-modulares) o `18,75 m` (tren de carretera) y validar anchuras, batallas y voladizos de todos los cuerpos.
- **Riesgos:** Cambio de dimensiones en `EXP-17` y `TEST-29`; debe regenerarse la línea base de comparación.
- **Criterio de aceptación:** Ningún solape entre `tractorPolygon`, `trailers[0].polygon` y `trailers[1].polygon` en posición inicial recta; `totalCoupledLength === 25.25 ± 0.05 m` para EMS.

### Paquete P1.1: Reemplazo del controlador *spline* marcha atrás (`H-02`, `H-03`, `H-09`, `H-10`)
- **Archivos:** `web/js/engine/kinematics.js`, `tests/test_engine.mjs`.
- **Causa raíz:** Heurística *trailer-first* posicional que viola $-\Delta x\sin\theta + \Delta y\cos\theta = 0$, PCHIP 1D por eje con tangente cero en extremos y ocultación de saturación de dirección.
- **Cambio matemático:**
  1. **Parametrización geométrica vectorial:** calcular tangentes sobre la polilínea usando diferenciación centrípeta vectorial normalizada (o arco-tangente $G^1$) para impedir tangentes nulas en vértices ortogonales.
  2. **Seguimiento no holónomo en retroceso:** sustituir `td0.x = s1.x` por un controlador de seguimiento de trayectoria inverso (por ejemplo, regulación en cascada de ángulo de articulación objetivo $\gamma_{\text{ref}}$ en función del error lateral del eje trasero del semirremolque sobre la referencia, mandando un ángulo de volante $\delta$ saturado en $[-\delta_{\max}, +\delta_{\max}]$ y avanzando la tractora únicamente mediante el paso cinemático exacto $\Delta\mathbf{r}_{\text{tractor}}$ con `updateTrailerRK4` acoplado).
  3. **Trazabilidad de saturación:** guardar `rawSteerDeg` antes de limitar $\delta$ y activar `exceedsMaxSteer = Math.abs(rawSteerDeg) > maxSteerDeg + 1e-3` en todas las ramas (`front_axle` arco, `rear_axle` *spline* y marcha atrás). Usar $\kappa = \tan(\delta) / L_{\text{wb}}$ en lugar de $\delta / L_{\text{wb}}$.
  4. **Inversiones de marcha:** rechazar cambios discontinuos $>105^\circ$ dentro de un mismo tramo continuo, dividiendo automáticamente la maniobra en subsegmentos avance/retroceso separados desde el estado de parada exacto del paso anterior sin teletransporte.
- **Riesgos:** Un trazado imposible en retroceso ya no "llegará" artificialmente al muelle; mostrará la trayectoria real alcanzable o alertará de `exceedsMaxArticulation` / desvío de seguimiento. Esto es deseable y necesario para la fiabilidad ingenieril, aunque requerirá ajustar `TEST-46` y `TEST-49` con trayectorias físicamente factibles.
- **Criterio de aceptación:** En todas las maniobras (`EXP-10`, `EXP-11`, `EXP-18`), el deslizamiento lateral normalizado debe cumplir $\eta_{\text{slip}} \le 10^{-4}$ tanto en tractora como en semirremolque, sin saltos de pose ($\|\Delta\mathbf{r}_t\| \le \Delta s_{\text{paso}} + 10^{-3}\text{ m}$).

### Paquete P2: Paridad multicuerpo 2D, 3D, exportaciones y normativa (`H-06`, `H-07`, `H-14`, `H-18`, `H-20`)
- **Archivos:** `web/js/view2d/viewer2d.js`, `web/js/view3d/viewer3d.js`, `web/js/export/exporters.js`, `web/js/models/vehicles.js`, `web/js/app.js`.
- **Cambio técnico:**
  1. Dibujar e instanciar dinámicamente `state.trailers[0..n-1]` en `_drawActiveVehicle`, fantasmas 2D, árbol 3D `trailerGroups[]`, DXF (`generateDXFContent`) y SVG (`generateSVGDiagram`).
  2. En `Viewer3D`, mapear cada `trailerGroups[j]` a `vehicle.trailers[j]`, soportar `axleCount === 2`, tomar `trackWidthRear / 2` y ocultar la quinta rueda en rígidos/lanzas.
  3. Propagar todos los ejes (incluidos `axleCount === 2` y `trailers[1]`) en `traces.wheels` y exportarlos en nueva capa DXF `0_HUELLA_NEUMATICO`.
  4. Exponer `isRigid` en `buildCombinedVehicle` y permitir `2,60 m` en `buildNormativeComplianceSummary` cuando exista etiqueta frigorífica ATP (`isReefer`).
- **Criterio de aceptación:** `audit_visual_sync.mjs` con `roadTrain2DOmitsSecondTrailer === false`, `ems2DOmitsSecondTrailer === false`, `dxfHasWheelTracesLayer === true` y `widthCompliant === true` en frigoríficos `2,60 m`.

### Paquete P3: Integrador RK4 acoplado, envolventes adaptativas y calibración del catálogo (`H-11`, `H-12`, `H-13`, `H-15`, `H-16`, `H-17`, `H-19`)
- **Archivos:** `web/js/engine/kinematics.js`, `web/js/engine/envelope.js`, `web/js/engine/collisions.js`, `web/js/models/vehicles.js`, `web/js/engine/worker_client.js`.
- **Cambio técnico:**
  1. Integrar mediante RK4 vectorial conjunto el sistema de tractora y `N` remolques cuando la curva sea clotoide o multicuerpo (`j >= 1`), alcanzando convergencia de 4.º orden uniforme.
  2. Sustituir el recorte de 300 cápsulas en `computeAdaptiveSampledIndices` por muestreo adaptativo dirigido por error sagital máximo permitido ($\le 0{,}015\text{ m}$), devolviendo todas las islas `exPolygons[]`.
  3. Añadir comprobación de autocolisión poligonal entre cabina/tractora y unidades remolcadas adyacentes en `evaluateObstacleInterferences`, corregir la firma `{ straightStep }` en `evaluateEURegulation1230Maneuverability`, deslindar $\delta_{\text{ext}}$ de $\delta_{\text{equiv}}$ en `vehicles.js` y actualizar `coach_bus_15m` a `15,00 m` reales.
- **Criterio de aceptación:** Orden empírico $p \ge 3{,}8$ en clotoide y `j=1`; Hausdorff $< 0{,}05\text{ m}$ en `LONG_THINNING_300`; autocolisión detectada antes de superposición física.

### Paquete P4: Saneamiento del empaquetador, pruebas normativas y documentación (`H-21` a `H-36`)
- **Archivos:** `scripts/build_standalone_html.mjs`, `scripts/test_normativa_espanola.mjs`, `README.md`, `web/js/i18n/locales.js`.
- **Cambio técnico:** Separar `TurnSim_Standalone.html` de `web/index.html` sin sobrescribir el HTML modular de desarrollo, corregir `segBMinX/MaxX` en `collisions.js:189-190`, arreglar la aserción `VAL-REG-CORONA-530` + `process.exit(1)` en `test_normativa_espanola.mjs`, sincronizar `models/*.toml` y actualizar `README.md`.
- **Criterio de aceptación:** Regresión completa `npm test`, `node scripts/test_normativa_espanola.mjs` y `node AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/independent_validator.py` con 0 fallos y ejecución limpia de `npm run build`.
