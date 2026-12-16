# 01. Plan de correcciones técnicas de TurnSim (Fase 1)

## 1. Control de versiones y línea base

- **Repositorio:** `/home/emilio/Documentos/GIT/TurnSim`
- **Commit de referencia (`main`):** `87bf10382b2676cdd58007b7e9962635225e25c1` (`docs(readme): update capabilities, structure, test commands, and validation status`)
- **Rama de trabajo:** `fix/auditoria-tecnica-turnsim` (creada sobre `87bf103`)
- **Estado inicial del árbol:** Limpio respecto a archivos rastreados; conserva sin modificar ni eliminar los archivos sin seguimiento de la auditoría independiente (`AUDITORIA_TECNICA/REVISION_INDEPENDIENTE_CARBON/`).
- **Línea base de pruebas ejecutada en Fase 1:**
  - `npm test` (`tests/test_engine.mjs`): **67 superadas, 0 fallidas**
  - `node scripts/test_normativa_espanola.mjs`: **20 superadas, 0 fallidas**
- **Restricción de Fase 1 cumplida:** No se ha modificado ningún archivo del código fuente ni de pruebas.

---

## 2. Resolución de discrepancias entre Gemini Neon y Gemini Carbon

El contraste entre la auditoría inicial y validación final de **Gemini Neon** (`09_HALLAZGOS_Y_PRIORIDADES.md`, `VALIDACION_FINAL/`) y la segunda opinión independiente de **Gemini Carbon** (`REVISION_INDEPENDIENTE_CARBON/`) sobre el commit `87bf103` resuelve las siguientes discrepancias mediante evidencia directa en código:

| Tema | Postura Neon (`VALIDACION_FINAL`) | Postura Carbon (`REVISION_INDEPENDIENTE_CARBON`) | Resolución basada en evidencia (`87bf103`) |
| :--- | :--- | :--- | :--- |
| **Homologación UE 1230/2012 (`H-16` / `C-01`)** | Declarado `CORREGIDO Y VERIFICADO` tras comprobar que `stepSizeM` varía `statesCount`. | **Parcial / Crítico (`C-01`):** `evaluateEURegulation1230Maneuverability` (`collisions.js:1124-1130`) evalúa `minR` solo sobre los 4 vértices (`allPts`) e ignora las aristas laterales interiores, sobreestimando el radio interior hasta `+1,470 m` y aprobando `5/18` vehículos que invaden `5,30 m`. | **Prevalece Carbon.** El defecto es objetivo en `collisions.js:1124-1130`. Se reabre como `PENDIENTE` (Crítico). |
| **Informes normativos y PDF (`H-18` / `C-04`)** | Declarado `CORREGIDO Y VERIFICADO` (ancho `2,60 m` ATP e `isRigid`). | **Parcial / Crítico (`C-04`):** `buildNormativeComplianceSummary` (`exporters.js:651`) fija `clearanceCompliant = clearanceStatus === "CLEAR" \|\| clearanceStatus === "MARGIN_VIOLATION"` (`CONFORME` ante violación de margen), imprime `0.00 m` en *splines*, `NaN` en clotoides y lanza `TypeError` en rígidos. | **Prevalece Carbon.** Todos los defectos son reproducibles en `exporters.js`. Se reabre como `PENDIENTE` (Crítico). |
| **Norma 3.1-IC y `spain_camion_articulado_t` (`H-17` / `C-06`)** | Consideró coherentes los radios de giro de los perfiles españoles. | **Inédito / Alto (`C-06`):** Los 4 vehículos de la Norma 3.1-IC guardan el radio al centro del eje delantero (OC 32/2012) en `kerbTurningRadiusDeclared`, restando `trackFront/2` dos veces (`-0,954 m` en radio entre paredes). Además, `spain_camion_articulado_t` mide `15,80 m` frente a `16,50 m` rotulados. | **Prevalece Carbon.** Verificable en `vehicles.js:259-345` y `929-946`. Se incorpora como `PENDIENTE` (Alto). |
| **Causa de error `~10 cm` en envolventes y CCD (`R-10` / `C-10`)** | Atribuyó el error Hausdorff (`~0,10 m`) a la flecha sagital cuadrática y validó CCD (`COL-06`). | **Inédito / Alto (`C-10`):** La flecha sagital vale `0,06–1,76 mm`; el error de `103,2 mm` proviene del corte lineal $\mathcal{O}(\Delta\theta)$ de `convexHull8` sobre el borde interior cóncavo, lo que además genera falsos positivos en CCD al paso `1,0°` de la UI. | **Prevalece Carbon.** El control debe acotar $\Delta\theta_{\max}$ linealmente, no la flecha sagital, y unificar el paso angular de la UI/CCD. |
| **Convergencia `straight` multicuerpo y `spline` `front_axle` (`H-11`, `H-12` / `C-08`, `C-12`)** | Estimó orden $p=2$ en `straight` multicuerpo y `spline` avance. | **Orden degradado a $p=1,00$ (`C-08`, `C-12`):** El bug de inicialización `H-12` (`curHitchX/Y`) causa `34,95 %` de deslizamiento en el paso 1 y degrada `straight` multicuerpo a $p=0,998$; `spline` `front_axle` usa Euler explícito de orden $p=1,00$ (y `99,94 %` de slip al saturar). | **Prevalece Carbon.** Ambas degradaciones deben corregirse en Fase 2 llevando ambos integradores a orden superior no holónomo. |
| **Pure Pursuit (`R-04` / `C-07`)** | Solo señaló ausencia de flag de demanda bruta de dirección. | **Literal fijo (`C-07`):** `simulatePathFollowing` (`kinematics.js:1893`) devuelve `anyArticulationExceeded: false` fijo y guarda `desiredCurvature` sin saturar. | **Prevalece Carbon.** Se incorpora a Fase 2. |
| **KPI `maxSweptWidthM` en multicuerpo (`H-32` / `C-11`)** | Observó únicamente `maxSearchDist = 16 m`. | **Caja fantasma (`C-11`):** `buildAllOBBs` (`envelope.js:144`) evalúa `trState.def \|\| tr` con `trState.def === undefined`, asignando `8,20 m` al *dolly* y `13,50 m` al 2.º semirremolque. | **Prevalece Carbon.** Se prioriza en Fase 3. |
| **Causa bloqueante de `H-36` (`C-17`)** | Atribuyó `H-36` a claves olvidadas en `locales.js`. | **Aserto en `TEST-40`:** `tests/test_engine.mjs:1644, 1649` exige literalmente texto en español dentro de `LOCALES.en`, bloqueando la corrección. | **Prevalece Carbon.** Se coordinará la actualización de `locales.js` y `TEST-40` en Fase 4. |
| **Veredicto global** | `VALIDADO CON LIMITACIONES` | `VALIDADO PARCIALMENTE` (5 críticos activos). | **Se adopta la línea base de 18 hallazgos activos (`C-01`..`C-18`) + trazabilidad completa `H-01`..`H-36` / `R-01`..`R-17`.** |

---

## 3. Matriz consolidada de hallazgos y estado inicial

### 3.1. Hallazgos ya superados y verificados en `87bf103` (sin intervención requerida salvo regresión)

| ID Original (Neon) | Descripción | Estado | Evidencia |
| :--- | :--- | :--- | :--- |
| `H-07` | Malla 3D diferenciada (`isDolly`) en `road_train_1875` | **VERIFICADO** | Confirmado por Neon y Carbon (`viewer3d.js:730-742, 1212-1273`). |
| `H-08` | Asertos de `TEST-29` (longitud `25,25 m`) y `TEST-31` (radianes) | **VERIFICADO** | Confirmado en `npm test` (`67/67`), aunque se ampliará la batería con casos frontera de `C-01` y `C-03`. |
| `H-21` | Poda AABB en `polygonToGeometryDistance` (`segBMaxX < segAMinX`) | **VERIFICADO** | Confirmado por Neon y Carbon (`collisions.js:189-190`). |
| `H-27` | Ocultación de quinta rueda 3D en vehículos rígidos y autobuses | **VERIFICADO** | Confirmado por Neon y Carbon (`viewer3d.js:1179-1186`). |
| `H-30` | Actualización de `README.md` y `exit(1)` en `test_normativa_espanola.mjs` | **VERIFICADO** | Confirmado en `87bf103` y ejecución `20/20`. (Queda mejora menor de tolerancia en Fase 5). |

### 3.2. Hallazgos activos consolidados (`C-01` a `C-18`) con trazabilidad a Neon (`H-*` / `R-*`)

| ID Carbon | IDs Neon (`H-*` / `R-*`) | Severidad | Fase asignada | Estado actual | Resumen técnico y archivos principales |
| :--- | :--- | :---: | :---: | :---: | :--- |
| `C-01` | `H-16` (parcial) | **Crítico** | **Fase 3** | `PENDIENTE` | `evaluateEURegulation1230Maneuverability` (`collisions.js:1124-1130`) solo mide vértices e ignora paredes laterales (`+1,470 m` de error, `5/18` falsos positivos). |
| `C-02` | `H-02`, `R-01` | **Crítico** | **Fase 2** | `PENDIENTE` | Plegado oculto a `180°` de `trailers[1]` en *spline* marcha atrás y omisión de `j >= 1` en `buildDetailedState` / `kinematics.js:697`. |
| `C-03` | `H-01`, `R-02` | **Crítico** | **Fase 3** | `PENDIENTE` | `polygonToArcDistance` (`collisions.js:256-348`) y `getObstacleVertices` (`372-385`): error `0/2π`, `endDeg < startDeg` invertido y omisión de vértices interiores. |
| `C-04` | `H-18` (parcial), `R-11` | **Crítico** | **Fase 4** | `PENDIENTE` | `exporters.js`: `MARGIN_VIOLATION` como `CONFORME` (`L651`), `0.00 m` en *splines*, `NaN` en clotoides, `TypeError` en `openStructuredTechnicalReport` para rígidos. |
| `C-05` | `H-15`, `R-05` | **Crítico** | **Fase 3** | `PENDIENTE` | Autocolisión inoperante en `collisions.js:796-839` por lectura de `wheelbase/frontOverhang/width` frente a `wb/fo/w` de `envelope.js`, falta de `options.vehicle` y omisión entre remolques. |
| `C-06` | `H-17` (ampliado) | **Alto** | **Fase 2** | `PENDIENTE` | Doble resta de `trackFront/2` en los 4 vehículos de la Norma 3.1-IC (`vehicles.js:259-345, 929-946`) y longitud `15,80 m` vs `16,50 m` en `spain_camion_articulado_t`. |
| `C-07` | `H-09`, `R-04` | **Alto** | **Fase 2** | `PENDIENTE` | `simulatePathFollowing` (`kinematics.js:1864, 1892-1893`): `anyArticulationExceeded: false` fijo, recorte previo de `maxSteerAbsDeg` y `desiredCurvature` sin saturar. |
| `C-08` | `H-09`, `H-10`, `R-04` | **Alto** | **Fase 2** | `PENDIENTE` | *Spline* avance (`kinematics.js:1532-1563`): Euler $p=1$ y `99,94 %` de slip en `front_axle` saturado; `rear_axle` ignora `maxSteerRad` en la pose física. |
| `C-09` | `H-02`, `R-03`, `R-09` | **Alto** | **Fase 2** | `PENDIENTE` | *Spline* marcha atrás (`kinematics.js:1380, 1468-1479`): oscilación *bang-bang* por `1/stepAbs`, techo `0.65 * maxArticDeg` que oculta *jackknifing*, `straightStep` ignorado. |
| `C-10` | `H-13`, `R-10` | **Alto** | **Fase 3** | `PENDIENTE` | Error lineal $\mathcal{O}(\Delta\theta)$ (`~103 mm`) de `convexHull8` en borde interior cóncavo, falsas colisiones CCD a `1,0°` y pérdida de islas `envelopePolygons[1..k]` en consumidores (Fase 4). |
| `C-11` | `H-06`, `R-12` | **Alto** | **Fase 3** | `PENDIENTE` | `buildAllOBBs` (`envelope.js:141-149`) lee `trState.def \|\| tr` (`undefined`), asignando cajas fantasma en multicuerpo y falseando `maxSweptWidthM`. |
| `C-12` | `H-11`, `H-12`, `R-06` | **Alto** | **Fase 2** | `PENDIENTE` | `kinematics.js:994-997, 1040, 1724-1727`: `curHitchX/Y` inicializado en enganche delantero (`34,95 %` slip paso 1 y $p=1,00$), fallback `+rearOverhang` positivo, `straight` `j>=1` sin RK4. |
| `C-13` | `H-04`, `H-05`, `H-17`, `R-07`, `R-08` | **Alto** | **Fase 2** | `PENDIENTE` | `14/18` vehículos con $\delta_{\max} < \delta_{\text{equiv}}$, solape `3,57 m²` en `ems_megatruck_2525`, cotas de autobuses de 15 m, desplazamiento `+0,655 m` en `computeBodyPolygon` y métricas de `trailers[]`. |
| `C-14` | `H-03`, `H-20`, `R-09` | **Medio** | **Fase 2** | `PENDIENTE` | `_buildSingleFilletChain` (`kinematics.js:778-804`) con error `3,35–15,78 m` en cúspides, lazos `175°–180°` en *splines* y umbrales dispares (`105°/110°/125°`). |
| `C-15` | `H-06`, `H-31`, `R-11` | **Medio** | **Fase 4** | `PENDIENTE` | Exportación DXF sin `HEADER`/`$INSUNITS=6`, vértice duplicado en polilíneas cerradas, sin `referenceAxes`, pérdida de `originOffset` desde UI, `boundary` cerrado y `computeTrajectoryBbox` sin `trailers[]`. |
| `C-16` | `H-19`, `H-24`, `H-26`, `H-22`, `R-11`, `R-13`, `R-14`, `R-16` | **Medio** | **Fase 4** *(y respaldo `states[]` en Fase 3)* | `PENDIENTE` | Bloque frigorífico 3D `+0,445 m` fuera de caja (`viewer3d.js:1250`), pasos por defecto divergentes, `_drawInterferenceVectors` sin llamar, `fitToScene` sin `trailers[]`, `_blobUrl`/`_pending3DData`, respaldo `states[]` en `collisions.js:455`. |
| `C-17` | `H-28`, `H-29`, `H-33`, `H-36`, `R-17` | **Bajo** | **Fase 4** | `PENDIENTE` | `build_standalone_html.mjs` pisa `web/index.html`, `daf_xf_4x2_eu.toml` (`7.70` vs `7.63`), `TEST-40` bloquea `locales.js`, `pnoaConfig ?? xyzConfig`, solape UI `1440x900` y contraste modo claro. |
| `C-18` | `H-14`, `H-23`, `H-25`, `H-32`, `H-34`, `H-35`, `R-12`, `R-15`, `R-16`, `R-17` | **Observación** | **Fase 2 / 3 / 4** *(repartido por módulo)* | `PENDIENTE` | `Math.round` -> `Math.ceil` (`kinematics.js`, F2); `toFixed(4)` (`kinematics.js`, F2); `maxSearchDist` `16 -> 26 m` y código muerto `chainBoundarySegments` (`envelope.js`, F3); huellas multi-eje (`envelope.js`, F3); Ackermann visual, `polygon-clipping` y documentación de límites (F4/F5). |

---

## 4. Plan de correcciones ordenado por fases y dependencias

### Reglas de dependencia entre fases
- **Fase 2 -> Fase 3:** La precisión de `envelope.js` y `collisions.js` depende de que `kinematics.js` y `vehicles.js` generen poses sin deslizamiento espurio, con polígonos anclados al *kingpin*, dimensiones exactas y banderas `exceedsMaxArticulation` / `exceedsMaxSteer` fiables en todos los cuerpos `trailers[0..n-1]`.
- **Fase 3 -> Fase 4:** Los visores 2D/3D y exportadores DXF/SVG/PDF consumen `envelopePolygons[]`, `obbs`, `dimensions`, `interferenceVectors`, `selfCollision` y `evaluateEURegulation1230Maneuverability`. No deben modificarse antes de estabilizar el motor geométrico.
- **Fase 4 -> Fase 5:** La compilación de `TurnSim_Standalone.html` / `index.html` y la validación global requieren todas las correcciones de visualización, exportación e i18n cerradas.

---

### FASE 2. CORRECCIONES MATEMÁTICAS, CINEMÁTICAS Y CATÁLOGO DE VEHÍCULOS

**Alcance exclusivo:** `web/js/engine/kinematics.js`, `web/js/models/vehicles.js`, y sus pruebas unitarias en `tests/test_engine.mjs`.

**Orden de ejecución dentro de la Fase 2:**
1. **Bloque 2.1 — Catálogo, geometría de vehículos y anclaje al *kingpin* (`C-06`, `C-13`):**
   - Introducir `frontAxleCenterRadiusDeclared` en los 4 vehículos de la Norma 3.1-IC (`vehicles.js`) para evitar la doble resta de `trackFront / 2` en `computeDerivedVehicleMetrics` ($R_{\text{ref}} = \sqrt{R_{f,\text{centro}}^2 - L_{\text{wb}}^2}$).
   - Alinear `spain_camion_articulado_t` (cotas vs etiqueta `15,80 m` / `16,50 m`) y las cotas de `coach_bus_15m` / `spain_autobus_rigido_a` a `15,00 m`.
   - Armonizar `maxSteerAngleDeg` en los 14 vehículos afectados para eliminar déficits $\delta_{\max} < \delta_{\text{equiv}}$.
   - Eliminar el solape de `3,57 m²` entre cajas de `ems_megatruck_2525` (`trailers[0]` y `trailers[1]`).
   - Extender `computeDerivedVehicleMetrics` y `validateVehicleParams` a toda la cadena `trailersList` (`trailerLength`, `effectiveTrailerWheelbase`, `kingpinToRear`, `frontSwingRadius`, regla `2,04 m`).
   - Corregir `computeBodyPolygon` (`kinematics.js:67-87`) para anclar la carrocería del remolque directamente a `[td.hx, td.hy]` (invariante al desplazamiento de $L_{\text{eff}}$ por eje autodireccional).
2. **Bloque 2.2 — Banderas de articulación multicuerpo e inicialización `H-12` (`C-02` flags, `C-12`, `C-18` `Math.ceil`/`toFixed`):**
   - En `buildDetailedState` (`kinematics.js:275-345`), evaluar `exceedsMaxArticulation` y `maxArticulationAngleDeg` sobre todos los cuerpos `trailers[0..n-1]`.
   - En `buildSegmentsFromSplineWaypoints` (`kinematics.js:697`), inicializar desde `trailers[0]` en lugar de `vehicle.trailer`.
   - Corregir la inicialización de `prevHitchX/Y` y `curHitchX/Y` (`kinematics.js:994-997, 1724-1727`) con el enganche **trasero** de cada cuerpo `j` (y fallback `-rearOverhang` negativo).
   - Usar `evalClothoidRK4` con `k0 = kSlope = 0` en tramos `straight` multicuerpo (`j >= 1`) para restaurar orden $p = 4$.
   - Sustituir `Math.round` por `Math.ceil` en `1142, 1214, 1276` y eliminar los `toFixed(4)` residuales en `404-405, 708`.
3. **Bloque 2.3 — Integración en *spline* avance y Pure Pursuit (`C-07`, `C-08`):**
   - En `spline` avance `front_axle`: usar tractriz exacta `updateTrailerRK4` cuando no haya saturación, y avance no holónomo de radio `Lwb / tan(steerAngleRad)` cuando sature.
   - En `spline` avance `rear_axle`: respetar `maxSteerRad` en el avance físico sin teletransportar la tractora sobre `s1`.
   - En `simulatePathFollowing`: acumular `exceedsMaxArticulation` real en `anyArticulationExceeded`, evaluar exceso de dirección sobre demanda bruta y registrar `Math.tan(currentSteerRad) / Lwb`.
4. **Bloque 2.4 — Controlador *spline* en marcha atrás y enlace de cúspides (`C-02` controlador, `C-09`, `C-14`):**
   - Remuestrear `seg.samples` cuando `options.straightStep` difiera del paso precalculado.
   - Reformular la ganancia espacial de marcha atrás independiente de `stepAbs`, eliminar el techo artificial `0.65 * maxArticDeg` que oculta *jackknifing* y señalizar desviación/inviabilidad cuando el atraque supere tolerancia o `nTrailers > 1` sin estabilización.
   - Corregir `_buildSingleFilletChain` (`kinematics.js:778-804`), unificar umbrales de cúspide (`120°`) y evitar lazos imposibles en vértices antiparalelos de *spline*.

**Criterios de aceptación de Fase 2:**
- `npm test` y `test_normativa_espanola.mjs` al 100 % más nuevos tests específicos para `C-02`, `C-06`, `C-07`, `C-08`, `C-09`, `C-12`, `C-13`, `C-14`.
- Orden $p \ge 3,95$ en `straight` multicuerpo (`step1_tr1_latSlipRatio < 1e-5`) y $p \ge 2$ sin slip en `spline` `front_axle`.
- Cero falsos negativos de `anyArticulationExceeded` en `trailers[1]` y en `simulatePathFollowing`.

---

### FASE 3. GEOMETRÍA, ENVOLVENTES BARRIDAS Y COLISIONES

**Alcance exclusivo:** `web/js/engine/envelope.js`, `web/js/engine/collisions.js`, y pruebas asociadas.

**Orden de ejecución dentro de la Fase 3:**
1. **Bloque 3.1 — Homologación UE 1230/2012 (`C-01`):**
   - En `evaluateEURegulation1230Maneuverability` (`collisions.js:1124-1130`), medir `minR` contra las **4 aristas** de cada polígono mediante `pointToSeg` (y comprobar `!pointInPolygon`).
2. **Bloque 3.2 — Arcos y bordillos curvos (`C-03`):**
   - Unificar la parametrización angular entre `getObstacleVertices` y `polygonToArcDistance` (cruces `0/2π` y `endDeg < startDeg`) e incluir la distancia radial de los vértices dentro del arco.
3. **Bloque 3.3 — Autocolisión y precedencia de estados (`C-05`, `C-16` respaldo `states[]`):**
   - Compatibilizar `wb/fo/w` y `wheelbase/frontOverhang/width` en `collisions.js:796-839`, aceptar `options.vehicle`, retirar el umbral fijo de `50°`, evaluar intersección exacta cabina-remolque y entre remolques adyacentes.
   - Añadir respaldo sobre `states[]` en `evaluateObstacleInterferences` cuando falte `.summary` y priorizar `NOT_EVALUABLE` por obstáculo.
4. **Bloque 3.4 — Envolventes, CCD, `buildAllOBBs` y huellas (`C-10`, `C-11`, `C-18`):**
   - En `buildAllOBBs` (`envelope.js:144`), indexar `vehicle.trailers[j] || tr` para eliminar cajas fantasma en multicuerpo y corregir `maxSweptWidthM`.
   - En `computeAdaptiveSampledIndices` (`envelope.js:312-359`), acotar $\Delta\theta_{\max}$ por el error lineal interior de `convexHull8` ($\le 10\text{–}15\text{ mm}$) y refinar/subdividir CCD cuando la distancia a obstáculos sea baja (`C-10`).
   - Elevar `maxSearchDist` en `computeCrossSectionWidth` de `16,0 m` a `26,0 m`, completar extracción de huellas multi-eje/multi-cuerpo y retirar `chainBoundarySegments` muerto (`C-18`).

**Criterios de aceptación de Fase 3:**
- `rInnerMeasuredM` dentro de `±2 mm` de la solución analítica en los 18 vehículos (`compliant: false` en los 5 infractores de `C-01`).
- Error $\le 10^{-9}\text{ m}$ en todos los casos de `polygonToArcDistance` (`0/2π`, `end < start`, vértices interiores).
- Autocolisión detectada en tractora corta, `IND-11D` y multicuerpo.
- Invasión interior de envolvente $\le 15\text{ mm}$ y ausencia de falsos positivos CCD en `IND-11C`.
- `buildAllOBBs` con dimensiones exactas en `road_train_1875` (`2,50 m` dolly) y `ems_megatruck_2525` (`10,10 m`).

---

### FASE 4. VISUALIZACIÓN 2D/3D, EXPORTACIONES E INTEGRACIÓN

**Alcance exclusivo:** `web/js/export/exporters.js`, `web/js/view2d/viewer2d.js`, `web/js/view3d/viewer3d.js`, `web/js/app.js`, `web/js/engine/worker_client.js`, `web/js/i18n/locales.js`, `web/css/styles.css`, `scripts/build_standalone_html.mjs`, `models/daf_xf_4x2_eu.toml`, `package.json` y pruebas de UI/exportación (`TEST-40`).

**Orden de ejecución dentro de la Fase 4:**
1. **Bloque 4.1 — Informes normativos, PDF y DXF/SVG (`C-04`, `C-15`):**
   - Corregir `clearanceCompliant = clearanceStatus === "CLEAR"` (`exporters.js:651`).
   - Corregir longitud en *splines* (`seg.length ?? seg.totalLength ?? 0`), añadir rama `clothoid` sin `NaN`, proteger `vehicle.trailer === null` en `openStructuredTechnicalReport` e incluir `trailers[]` en `computeTrajectoryBbox` y `generateSVGDiagram`.
   - Añadir `HEADER` (`$INSUNITS = 6`, `$MEASUREMENT = 1`) y `TABLES` al DXF, eliminar vértices duplicados al cerrar polilíneas (`70 = 1`), exportar `0_EJES_REFERENCIA`, pasar `{ originOffset, referenceAxes }` desde `app.js` y unificar el predicado `isObstacleOpenGeometry(obs)` para `type: "boundary"` en visores y exportadores.
2. **Bloque 4.2 — Sincronización 2D/3D, islas de envolvente y mallas (`C-10` consumidores, `C-16`, `C-18` Ackermann):**
   - Integrar el equipo frigorífico 3D dentro de `wheelbase + frontOverhang` (`viewer3d.js:1250`).
   - Propagar `envelopePolygons` (multi-isla) en 2D, 3D, DXF y SVG.
   - Invocar `_drawInterferenceVectors(ctx)` en `Viewer2D.render()`, extender `fitToScene`, `_findSnapPoint` y `_drawSweptCorridor` a `trailers[1..n]`.
   - Unificar pasos predeterminados entre `kinematics.js`, `envelope.js` y `app.js` (e.g. `arcStepDeg = 0.25°` o `0.5°` coherente con CCD).
   - Corregir `_blobUrl` en `worker_client.js`, `activeRequestId` por canal y `_pending3DData` en `app.js`.
3. **Bloque 4.3 — Empaquetado, i18n, CSS y limpieza (`C-17`, `C-18`):**
   - Separar plantilla fuente en `scripts/build_standalone_html.mjs` para no pisar `web/index.html`.
   - Corregir `TEST-40` en `tests/test_engine.mjs` y completar traducciones `en` en `locales.js`.
   - Corregir prioridad `xyzConfig` vs `pnoaConfig`, contraste modo claro, tarjeta de Etapa 2 para multicuerpo, telemetría `γ` en rígidos y solape inferior a `1440x900`.
   - Sincronizar `models/daf_xf_4x2_eu.toml` (`7.630`) y limpiar `polygon-clipping` de `package.json`.

---

### FASE 5. REGRESIÓN GLOBAL Y VERSIÓN CANDIDATA

- Reconstrucción de distribuciones HTML mediante `npm run build`.
- Ejecución completa de `npm test`, `node scripts/test_normativa_espanola.mjs` (unificando diccionario o ajustando tolerancia excesiva en línea 138) y batería de verificación independiente (equivalente a `carbon_turnsim_probe.mjs` / `carbon_independent_audit.py` + verificación visual en navegador).
- Actualización final de `02_REGISTRO_CAMBIOS.md`, `03_RESULTADOS_PRUEBAS.md`, `04_HALLAZGOS_PENDIENTES.md` y `05_RESUMEN_CORRECCIONES.md`.
- Preparación de versión candidata sin declarar validación definitiva.

---

## 5. Estado de ejecución del plan (Cierre 2026-12-16)

- **Fase 1:** Completada (`3ba41dc`).
- **Fase 2:** Completada y verificada (`0c85a71`, `737d811`).
- **Fase 3:** Completada y verificada (`665ec46`).
- **Fase 4:** Completada y verificada (`8026b2b`).
- **Fase 5:** Completada (regresión global `82/82` + `20/20`, estabilización JIT `15/15`, reconstrucción `npm run build` y contraste independiente Carbon/Neon). El estado final de cada hallazgo y las limitaciones vigentes se detallan en `04_HALLAZGOS_PENDIENTES.md` y `05_RESUMEN_CORRECCIONES.md`.

