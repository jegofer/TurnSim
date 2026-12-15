# 11. Hallazgos residuales, regresiones y defectos nuevos

Este catálogo consolida todos los errores que permanecen sin corregir, las correcciones parciales con brechas verificadas y las regresiones o defectos nuevos detectados durante la validación independiente. Conforme a las reglas de esta fase, **no se ha aplicado ninguna modificación al código fuente**; para cada elemento se documenta su evidencia reproducible y la solución técnica propuesta.

---

## 1. Hallazgos de gravedad CRÍTICO

### R-01 — Descontrol y *jackknifing* oculto en *splines* en retroceso para conjuntos multicuerpo (`nTrailers > 1`)
- **Origen:** Parcial de `H-02` + nuevo fallo de extensión multicuerpo.
- **Archivo:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L275-L282), [L345](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L345), [L1460-L1472](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1460-L1472).
- **Evidencia:** En `REV-11_EMS_spline` y `REV-11_RT_spline`, el controlador solo observa `trailersData[0]`. El segundo remolque se pliega hasta **`+175.62°`** en `ems_megatruck_2525` y **`-174.61°`** (`7.73%` de deslizamiento) en `road_train_1875`, mientras `summary` reporta `maxArticulationAngleDeg = 29.55°` / `14.40°` y `anyArticulationExceeded = false`. Además, `buildSegmentsFromSplineWaypoints:697` usa `vehicle.trailer` (`4.80 m`) en vez de `trailers[0]` (`2.20 m`) para `road_train_1875`.
- **Propuesta de corrección:** Evaluar `Math.abs(articulationAngleDeg) > maxArticDeg` sobre todos los cuerpos `trailers[0..n-1]` en `buildDetailedState`, usar `trailers[0]` para la pose inicial inversa y diseñar un controlador en cascada sobre la cadena completa o bloquear el modo *spline* automático en retroceso para `nTrailers > 1`.

### R-02 — Falso positivo en `polygonToArcDistance` en cruces `0 / 2π` y error métrico en polígonos interiores al círculo
- **Origen:** Regresión / brecha residual de `H-01`.
- **Archivo:** [web/js/engine/collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L326-L345).
- **Evidencia:** (a) Para un arco de `350°` a `10°` frente a una caja en `180°` (`[-12,-8] x [-1,1]`), `midAngle = 180°` cae fuera del arco y devuelve **`distance: 0, intersects: true`** (falso positivo); (b) para `[0, 9.5] x [-3, 3]` dentro de círculo $R=10$ (`[-45°, 45°]`), omite las distancias radiales de los vértices y devuelve `0.500 m` en lugar de `0.0376 m` reales (y `4.0 m` frente a `3.5858 m` en `COL03_polyInsideCircle`).
- **Propuesta de corrección:** Evaluar también `Math.abs(Math.hypot(v[0] - cx, v[1] - cy) - radius)` para todos los vértices cuyo ángulo pertenezca al arco, y calcular `midAngle` respetando la envoltura `sRad > eRad` (`sRad + deltaWrap / 2`), además de normalizar la dirección cuando `endAngleRad < startAngleRad`.

---

## 2. Hallazgos de gravedad ALTO

### R-03 — Saturación *bang-bang* de dirección y ocultación de *jackknifing* en *spline* marcha atrás (`H-02`)
- **Archivo:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1468-L1477).
- **Evidencia:** La división por `Math.max(0.25, stepAbs)` con `kGamma = 1.8` dispara el volante a saturación máxima (`±40°`, `anySteerExceeded = true`) en maniobras suaves y rectas (`REV-04`, `REV-06`, `REV-12`). Al mismo tiempo, `maxCtrlArticRad = 0.65 * maxArticDeg` limita la articulación a `55.3°`, impide alcanzar muelles factibles (`2.70–3.87 m` de error en `REV-04` y `EXP-11`) y oculta el *jackknifing* en giros imposibles (`REV-05`, `EXP-12_splineTight`: `anyArticulationExceeded = false`).
- **Propuesta de corrección:** Formular la ley de control en curvatura espacial $\kappa_{\text{cmd}}$ independiente del paso $\Delta s$ (sin dividir por `stepAbs`), eliminar el recorte artificial `0.65 * maxArticDeg` dejando operar la física real hasta `maxArticDeg` y señalizar explícitamente divergencia cuando la trayectoria requiera $\gamma > \gamma_{\max}$.

### R-04 — Deslizamiento lateral del `47.97%` en *spline* avance `front_axle` e incumplimiento de saturación en `rear_axle` (`H-09`, `H-10`)
- **Archivo:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1532-L1563).
- **Evidencia:** En `KIN-08_spline_sat_front`, forzar `(targetFx, targetFy)` mientras el ángulo de dirección se recorta produce un deslizamiento lateral tractora de **`0.479738` (`47.97%`)**. En `KIN-08_spline_sat_rear`, la tractora se sitúa en `(s1.x, s1.y, s1.headingRad)` ignorando la saturación del volante en la trayectoria física. Asimismo, `simulatePathFollowing:1892` sigue sin flag de demanda bruta.
- **Propuesta de corrección:** Integrar la pose física de la tractora mediante arco/paso usando `steerAngleRad` saturado sin teletransportar el eje sobre `s1` ni `targetFx/y` cuando haya saturación, o implementar seguimiento Pure Pursuit no holónomo con aviso de desviación.

### R-05 — Autocolisión `H-15` inoperante y desalineada por desajuste de propiedades (`wb/fo/w` vs `wheelbase/frontOverhang/width`)
- **Archivo:** [web/js/engine/collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L796-L839) frente a [web/js/engine/envelope.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L928-L934).
- **Evidencia:** `collisions.js` lee `tvCab.wheelbase`, `tvCab.frontOverhang` y `tvCab.width`, ausentes en `buildCompleteSimulationResult` (`wb`, `fo`, `w`) y en `simulateManeuver` (`vehicle === undefined`). En pruebas directas (`COL-08`, `COL-09` y tractora corta a `75°`), `selfCollision` devolvió `undefined`/`null` incluso con solape de `11.26 m²` en `RT_tightRevTurn`.
- **Propuesta de corrección:** Leer `tvCab.wheelbase ?? tvCab.wb`, `tvCab.frontOverhang ?? tvCab.fo` y `tvCab.width ?? tvCab.w`, aceptar `options.vehicle`, retirar el filtro fijo de `50°` y evaluar también el solape entre `trailers[j]` y `trailers[j+1]` excluyendo la zona admisible de articulación.

### R-06 — Bug de inicialización `H-12` en paso 1 de `straight`/`spline` multicuerpo y riesgo en fallback `hOff` (`H-11`, `H-12`)
- **Archivo:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L994-L997), [L1040](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1040), [L1724-L1727](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1724-L1727).
- **Evidencia:** En `KIN-11_ems_h12_straight`, la inicialización de `curHitchX/Y` en la quinta rueda delantera en vez del enganche trasero provoca un deslizamiento del **`8.9332%`** en el paso 1 de `trailers[1]` (`1.96%` en `KIN-12`). Además, `spline` avance, `straight` `j>=1` y `simulatePathFollowing` siguen en orden $p=2$, y el fallback `tdJ.def.rearOverhang` positivo telescoparía cualquier remolque intermedio sin `hitchOffset`.
- **Propuesta de corrección:** Inicializar `prevHitchX/Y` y `curHitchX/Y` con la posición del enganche **trasero** de cada cuerpo `j`, usar `-tdJ.def.rearOverhang` como respaldo cuando `hitchOffset` falte y extender RK4 acoplado a *spline* en avance y `straight` `j>=1`.

### R-07 — Solape poligonal residual de `3.57 m²` en `ems_megatruck_2525` y omisiones en métricas `trailers[]` (`H-04`, `H-05`)
- **Archivo:** [web/js/models/vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L786-L809), [L883-L919](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L883-L919), [L1053-L1061](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L1053-L1061).
- **Evidencia:** Aunque `ems_megatruck_2525` suma `25.250 m`, las cajas de `trailers[0]` y `trailers[1]` solapan `1.400 m` (`3.57 m²`) en recta. `kingpinToRear`, `frontSwingRadius`, `trailerLength` y `effectiveTrailerWheelbase` siguen leyendo solo `vehicle.trailer`.
- **Propuesta de corrección:** Modelar la plataforma trasera portante del primer semirremolque (B-Link) con su longitud de carga efectiva separada de la cola de quinta rueda, e iterar `trailersList` para todas las métricas derivadas.

### R-08 — Incoherencias dimensionales de catálogo (`14/18` ángulos de dirección, autobuses y `computeBodyPolygon`) (`H-17`)
- **Archivo:** [web/js/models/vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L195-L629), [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L67-L87).
- **Evidencia:** `14` de `18` vehículos tienen $\delta_{\max} < \delta_{\text{equiv}}$ (`STR-01` falla en el radio oficial de `renault_t_4x2_sko`); `coach_bus_15m` suma `13.70 m` con etiqueta `"15,00 m"` en `VEHICLE_CATALOG`; `spain_autobus_rigido_a` suma `13.60 m`; y `computeBodyPolygon` desplaza el cajón respecto al *kingpin* cuando $L_{\text{eff}} \ne L_{\text{wb}}$.
- **Propuesta de corrección:** Separar explícitamente $\delta_{\text{ext}}$ de $\delta_{\text{equiv}}$ en la ficha, corregir las cotas de los autobuses de 15 m y referenciar el polígono del remolque directamente al *kingpin*.

### R-09 — Comportamiento de *splines* ante vértices antiparalelos, enlace *fillet* de cúspide y `straightStep` ignorado (`H-03`, `H-20`)
- **Archivo:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L479-L504), [L777-L798](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L777-L798), [L1380](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1380).
- **Evidencia:** (a) En `KIN-14`, un giro de `180°` sobrepasa `x = 21.34 m` y un giro de `175°` cae a `R = 2.22 m`; (b) en `dir > 0`, `rear_axle` sigue teletransportando si `diffFwd > 105°` o `jumpDist <= 0.35`; (c) en `KIN-13`, `_buildSingleFilletChain` con `initDelta = -30°` falla su objetivo por `15.78 m`; (d) en `REV-07`, `simulateManeuver` reutiliza `seg.samples` (`0.20 m`) e ignora `straightStep = 0.02, 0.05, 0.10`.
- **Propuesta de corrección:** Remuestrear la *spline* si el `straightStep` solicitado difiere del de `seg.samples`, unificar los umbrales de cúspide (`105°/110°/125°`), recortar el segmento previo en `_buildSingleFilletChain` y convertir giros $>125^\circ$ en maniobra de inversión en reposo.

### R-10 — Envolventes sin control sagital ni soporte multi-isla en consumidores (`H-13`)
- **Archivo:** [web/js/engine/envelope.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L312-L580).
- **Evidencia:** Aunque ya no recorta a 300 cápsulas en modo normal, Hausdorff frente a Shapely permanece entre `0.056` y `0.103 m` (> `0.05 m`) y todos los visores y exportadores siguen leyendo `envelopePolygon` (`exPolygons[0]`) ignorando `envelopePolygons`.
- **Propuesta de corrección:** Implementar subdivisión guiada por flecha sagital máxima ($\le 0.015\text{ m}$) y propagar `envelopePolygons` en 2D, 3D, DXF y SVG.

### R-11 — Regresiones de interfaz y exportación (`app.js`, `exporters.js`, `styles.css`, `worker_client.js`)
- **Evidencia:** (a) Pérdida de `originOffset` al exportar DXF desde `#btn-export-dxf` (`app.js:1973-1980`); (b) `TypeError` en `openStructuredTechnicalReport` (`exporters.js:978-983`) con vehículos rígidos y al exportar con visor inicial vacío; (c) fallos de contraste en Modo Claro (`styles.css:350-620`, `<select>` deshabilitados, modales DXF/GeoJSON y contorno tractora 2D `#f8fafc`); (d) desincronización de `currentFrameFloat`, capas base en `viewer3d` y bloqueo potencial de `#calculating-indicator` al compartir `activeRequestId` (`H-19`); (e) tarjeta de Etapa 2 muestra `✓ undefined` y `Fuente:` vacía para `ems_megatruck_2525` y `road_train_1875`, y la telemetría inline mantiene `γ=1.1°` en vehículos rígidos mientras el indicador derecho muestra `γ: N/A (Rígido)`.

---

## 3. Hallazgos de gravedad MEDIO y BAJO

| ID | Origen | Descripción resumida y archivo | Propuesta de corrección |
| :--- | :--- | :--- | :--- |
| `R-12` | `H-14` | `envelope.js:873-891` solo extrae 1 eje por cuerpo secundario y omite `trailers[1..n-2]` cuando `n >= 3` | Iterar todos los ejes portantes de todos los cuerpos `trailers[0..n-1]` |
| `R-13` | `H-06`, `H-26` | `viewer2d.js`: `fitToScene()`, `_findSnapPoint()` y `_drawSweptCorridor()` ignoran `trailers[1..n]`; `_drawInterferenceVectors` nunca se invoca | Generalizar a `s.trailers` e invocar `_drawInterferenceVectors` en `render()` |
| `R-14` | `H-22` | `collisions.js:450-456, 761-766`: sin recorrido de `states[]` si falta `.summary`; `MARGIN_VIOLATION` precede a `NOT_EVALUABLE` por obstáculo | Comprobar `states[]` ante ausencia de `.summary` y priorizar `kinematicInvalid` por obstáculo |
| `R-15` | `H-23`, `H-24`, `H-35` | Restan `toFixed(4)` (`kinematics.js:404, 708`), pasos por defecto divergentes (`0.05`/`0.1`/`0.15`), y `Math.round` (`1142, 1214, 1276`) | Eliminar `toFixed(4)` internos, centralizar constantes por defecto y usar `Math.ceil` |
| `R-16` | `H-25`, `H-32`, `H-31` | Sin ángulo Ackermann por rueda en 2D/3D; `maxSearchDist=16 m` en `computeCrossSectionWidth`; sin predicado compartido `isObstacleOpenGeometry` | Calcular $\delta_{\text{int}}/\delta_{\text{ext}}$ en dibujo, ampliar radio de sección y unificar predicado de apertura |
| `R-17` | `H-28`, `H-29`, `H-30`, `H-33`, `H-34`, `H-36` | `build_standalone_html.mjs` sobrescribe `web/index.html`; `daf_xf_4x2_eu.toml` (`7.70` vs `7.63`); `README.md:99` cita `18 pruebas`; `pnoaConfig ?? xyzConfig`; código muerto (`chainBoundarySegments`, `polygon-clipping`); claves en español bajo `EN` y solape inferior `1440x900` | Separar ruta de compilación en `dist/`, sincronizar TOML y README, limpiar código muerto, corregir `locales.js` y añadir `@media (max-height: 900px)` |
