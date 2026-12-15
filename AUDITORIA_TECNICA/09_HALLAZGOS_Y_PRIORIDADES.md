# 09. Hallazgos y prioridades de corrección

De acuerdo con la clasificación de gravedad de la auditoría, los hallazgos se dividen en cuatro niveles: **CRÍTICO**, **ALTO**, **MEDIO** y **BAJO**, distinguiendo en cada caso su naturaleza (*Error demostrado*, *Riesgo técnico* o *Mejora recomendable*) y aportando los nueve atributos obligatorios de trazabilidad.

---

## 1. Hallazgos CRÍTICO

### H-01 — Falsos negativos en `polygonToArcDistance` ante cortes secantes, inclusión interior y arco completo 360°
1. **Identificador:** `H-01` (*Error demostrado*)
2. **Nivel de gravedad:** **CRÍTICO**
3. **Descripción:** La función `polygonToArcDistance` no calcula la intersección analítica segmento-círculo ni comprueba inclusión interior `pointInPolygon`, y colapsa ángulos `360°` a `0°` mediante módulo `2π`.
4. **Evidencia:** En `EXP-15` (`validation_metrics.json`), una caja que corta secantemente un arco $R=5\text{ m}$ obtiene `distance = 1.740303 m` (`intersects: false`) frente a `0.0 m` (`intersects: true`) en Shapely; un arco interior obtiene `1.726384 m` frente a `0.0 m`. En línea 289, `2π % (2π) = 0`.
5. **Archivo y función afectados:** [web/js/engine/collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L256-L310) (`polygonToArcDistance`) y [líneas 510-513](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L510-L513).
6. **Fundamento técnico:** La distancia mínima de una arista a un arco de radio $R$ exige resolver la cuadrática $\|\mathbf{P}_1 + t(\mathbf{P}_2 - \mathbf{P}_1) - \mathbf{C}\|^2 = R^2$ para $t \in [0, 1]$ y verificar si el ángulo de las raíces cae dentro del intervalo del arco, además de evaluar `pointInPolygon(pStart, poly)` cuando no existen cortes en frontera.
7. **Consecuencia:** Un ingeniero puede dar por válida una maniobra en la que el vehículo invade o destruye un bordillo circular o isleta curva.
8. **Propuesta de solución:** Añadir resolución exacta cuadrática segmento-circunferencia con filtro angular seguro (preservando arcos $\Delta\theta \ge 2\pi$ sin módulo destructivo) más comprobación `pointInPolygon`.
9. **Prueba necesaria para verificar la corrección:** Batería en `tests/test_engine.mjs` cubriendo corte secante simple, doble corte secante, arco completo $360^\circ$, arco totalmente interior al polígono y ángulo en radianes correcto en `TEST-31`.

### H-02 — Violación no holónoma severa, signo invertido y ocultación de *jackknifing* en *spline* marcha atrás (`trailer-first`)
1. **Identificador:** `H-02` (*Error demostrado*)
2. **Nivel de gravedad:** **CRÍTICO**
3. **Descripción:** El seguimiento de *spline* en retroceso (`dir < 0`) fuerza al semirremolque sobre la polilínea, calcula la curvatura con signo opuesto (`effCurvature`), limita el ángulo de articulación al $82\,\%$ de $\gamma_{\max}$ (`maxSafeArticRad`) y reubica la tractora mediante desplazamiento lateral no físico.
4. **Evidencia:** `validation_metrics.json -> slip_audit`: `EXP-11_dock_spline` exhibe deslizamiento lateral de tractora del **87,80 %** (`0,1572 m`/paso) y de remolque del **10,04 %**, con `anyArticulationExceeded = false` (`23,12°`), mientras la maniobra real es imposible sin acodalamiento; `EXP-10_rev_spline_trailer_first` alcanza **31,75 %** (`0,0655 m`/paso).
5. **Archivo y función afectados:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1258-L1415) (`simulateManeuver`, rama `isSpline && dir < 0`).
6. **Fundamento técnico:** Todo cuerpo rígido con eje sin deslizamiento debe satisfacer $-\Delta x\sin\theta + \Delta y\cos\theta = 0$ en cada paso; el remolque solo puede gobernarse integrando la ODE de la tractriz a partir de la quinta rueda movida por la tractora con dirección acotada $[-\delta_{\max}, +\delta_{\max}]$.
7. **Consecuencia:** Aprueba visualmente maniobras de atraque a muelle físicamente imposibles y oculta tanto el acodalamiento real como la saturación del volante.
8. **Propuesta de solución:** Sustituir el reajuste posicional directo por un controlador en lazo cerrado sobre el modelo RK4 directo de la tractora (seguimiento de ángulo de articulación objetivo $\gamma_{\text{ref}}$ con retroceso del semirremolque sujeto a saturación real $\pm\delta_{\max}$ y comprobación de divergencia).
9. **Prueba necesaria para verificar la corrección:** Verificar $\eta_{\text{slip}} < 10^{-4}$ en `EXP-10` y `EXP-11` sobre *spline*, activación real de `exceedsMaxSteer`/`exceedsMaxArticulation` ante radios inviables y trazabilidad en muelle estándar factible.

### H-03 — Colapso de tangentes PCHIP ($C^0$) y teletransporte en cúspides $>105^\circ$
1. **Identificador:** `H-03` (*Error demostrado*)
2. **Nivel de gravedad:** **CRÍTICO**
3. **Descripción:** `sampleCatmullRomSpline` aplica interpolación PCHIP 1D independiente a $X(u)$ y $Y(u)$, anulando las tangentes cuando una coordenada alcanza un extremo local, y la rama de inversión en `simulateManeuver` teletransporta tractora y remolque si el cambio angular supera $105^\circ$, generando además bucles imposibles de $R=0{,}36\text{ m}$ en segmentos de 2 nodos.
4. **Evidencia:** En `EXP-18` (`turnsim_results.json` y `validation_metrics.json`), waypoints ortogonales `(0,0)->(20,0)->(20,20)` generan tangente nula y un salto instantáneo de $90^\circ$ en rumbo tractor y `0,6617 m` en el eje del remolque en un único paso (`maxLateralSlipTrailerRatio = 0.999967`), mientras el tramo de vuelta cae en `R = 0.36 m`.
5. **Archivo y función afectados:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L412-L550) (`sampleCatmullRomSpline`, `calcPchipTangents`), [679-683](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L679-L683) y [1291-1337](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1291-L1337).
6. **Fundamento técnico:** Una trayectoria vehicular $G^1$/$G^2$ no puede formularse como dos funciones escalares independientes de un parámetro arbitrario sin vector tangente unitario continuo ni limitador de curvatura mínima $R_{\min}$.
7. **Consecuencia:** Saltos espaciales de carrocería, envolventes rotas o desconectadas y ángulos ficticios en cúspides de maniobras combinadas.
8. **Propuesta de solución:** Calcular tangentes vectoriales continuas por longitud de cuerda (Catmull-Rom centrípeta vectorial o clotoides/arcos tangentes con enlace $G^1$) y suprimir cualquier teletransporte discontinuo de estados, exigiendo maniobra de inversión en reposo desde un punto de retroceso válido.
9. **Prueba necesaria para verificar la corrección:** Comprobar continuidad de posición ($\Delta p \approx \Delta s$), continuidad de rumbo en marcha continua y ausencia de bucles por debajo de $R_{\min,\text{vehículo}}$ en `EXP-18`.

### H-04 — Signo invertido de `hitchOffset` (`+4.100`) en `ems_megatruck_2525` (telescopaje físico)
1. **Identificador:** `H-04` (*Error demostrado*)
2. **Nivel de gravedad:** **CRÍTICO**
3. **Descripción:** En `ems_megatruck_2525`, `trailers[0]` (`primary_semitrailer`) define `hitchOffset = +4.100`, lo que sitúa la segunda quinta rueda `4,10 m` por delante del trídem en lugar de detrás de la plataforma, empotrando al segundo semirremolque dentro del primero.
4. **Evidencia:** `turnsim_results.json -> EXP-17.ems.states[0].trailers`: `trailers[0]` cubre `X = [-11.35, +2.15]`, su enganche sale en `X = -3.05 m` y `trailers[1]` cubre `X = [-10.35, -1.75]`, íntegramente dentro del primario.
5. **Archivo y función afectados:** [web/js/models/vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L785-L809) y [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L980-L1003).
6. **Fundamento técnico:** En un B-Double real, la segunda quinta rueda se ubica sobre el voladizo trasero extendido tras el trídem del link primario (en torno a `X_tridem - 4.10 m` o coherente con `rearOverhang` para alcanzar `25,25 m` totales sin superposición de carrocerías).
7. **Consecuencia:** El megacamión de 25,25 m se simula con una longitud total de apenas `16,55 m`, invalidando cualquier estudio de glorieta o muelle para EMS.
8. **Propuesta de solución:** Corregir el signo y la geometría exacta de `primary_semitrailer` (`hitchOffset` negativo tras el eje de giro B-Link) de manera que la suma longitudinal acoplada alcance los `25,25 m` reglamentarios sin solape poligonal.
9. **Prueba necesaria para verificar la corrección:** Test en `EXP-17` verificando longitud física acoplada $\approx 25{,}25\text{ m}$ y distancia positiva sin solape entre envolventes en recta entre cabina, primer y segundo semirremolque.

### H-05 — Omisión de `vehicle.trailers[]` en `computeDerivedVehicleMetrics` y `validateVehicleParams`
1. **Identificador:** `H-05` (*Error demostrado*)
2. **Nivel de gravedad:** **CRÍTICO**
3. **Descripción:** Las funciones de métricas y validación dimensional solo leen `vehicle.trailer` y prescinden de iterar por `vehicle.trailers[]`.
4. **Evidencia:** `turnsim_results.json -> catalogAudit.ems_megatruck_2525` reporta `totalCoupledLength: 16.55 m` y emite advertencia contra el límite general de `16,50 m`; `road_train_1875` reporta `15,30 m` en vez de su geometría real.
5. **Archivo y función afectados:** [web/js/models/vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L876-L1045) (`computeDerivedVehicleMetrics`, `validateVehicleParams`).
6. **Fundamento técnico:** La longitud total acoplada de una cadena de $N$ cuerpos con enganches $h_k$ es la envolvente acumulada desde la defensa delantera hasta el voladizo trasero del último cuerpo acoplado $k=N-1$.
7. **Consecuencia:** Informes dimensionales falsos y validaciones normativas inválidas para trenes de carretera y megacamiones.
8. **Propuesta de solución:** Iterar sobre `vehicle.trailers` para acumular la longitud exacta en línea recta y validar límites específicos de `25,25 m` (EMS) y `18,75 m` (tren de carretera).
9. **Prueba necesaria para verificar la corrección:** Asertos dimensionales exactos sobre `road_train_1875` y `ems_megatruck_2525` en `TEST-28` y `TEST-29`.

### H-06 — Omisión completa de `trailers[1..n]` en visores 2D/3D, exportadores CAD/SVG e informes
1. **Identificador:** `H-06` (*Error demostrado*)
2. **Nivel de gravedad:** **CRÍTICO**
3. **Descripción:** `Viewer2D`, `Viewer3D`, `generateDXFContent` y `generateSVGDiagram` solo consumen `state.trailerPolygon` y `state.trailerAxles`, descartando cualquier unidad a partir de `trailers[1]`.
4. **Evidencia:** `visual_sync_report.json`: `emsStatesTrailersCount = 2`, `roadTrain2DOmitsSecondTrailer = true`, `ems2DOmitsSecondTrailer = true`, `svgEmsTrailerPolygonsPerGhost = "solo trailerPolygon (trailers[0])"`.
5. **Archivo y función afectados:** [web/js/view2d/viewer2d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view2d/viewer2d.js#L1967-L1987), [web/js/view3d/viewer3d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view3d/viewer3d.js#L1186-L1226), [web/js/export/exporters.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/export/exporters.js#L260-L487).
6. **Fundamento técnico:** La representación gráfica y la exportación CAD deben proyectar de forma idéntica todos los polígonos y ejes contenidos en `state.trailers[]`.
7. **Consecuencia:** Aunque el motor físico calcule el segundo cuerpo, el usuario y los planos entregables no lo ven en pantalla ni en AutoCAD/PDF.
8. **Propuesta de solución:** Reemplazar referencias singulares `trailerPolygon`/`trailerGroup` por iteradores sobre `state.trailers[]` en renderizado 2D, árbol de grupos Three.js 3D, bloques SVG y polilíneas DXF.
9. **Prueba necesaria para verificar la corrección:** Actualizar `audit_visual_sync.mjs` para exigir renderizado y exportación de los `N` polígonos acoplados.

### H-07 — Asignación errónea de malla en `road_train_1875` en el visor 3D
1. **Identificador:** `H-07` (*Error demostrado*)
2. **Nivel de gravedad:** **CRÍTICO**
3. **Descripción:** `Viewer3D` construye la malla del remolque usando `this.vehicle.trailer` (la caja trasera de `8,20 m`) pero la posiciona en cada fotograma usando `s.theading` y el pivote de `trailers[0]` (el dolly giratorio de `2,20 m`).
4. **Evidencia:** `viewer3d.js:724-727, 1186-1226` frente a `vehicles.js:731-761`.
5. **Archivo y función afectados:** [web/js/view3d/viewer3d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view3d/viewer3d.js#L724-L727) y [1186-1226](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view3d/viewer3d.js#L1186-L1226).
6. **Fundamento técnico:** Cada malla $j$ en escena 3D debe construirse con las cotas de `vehicle.trailers[j]` y transformarse con su pose `(trailers[j].hitch, trailers[j].heading)`.
7. **Consecuencia:** Falsa geometría 3D incoherente con la física calculada en el tren de carretera.
8. **Propuesta de solución:** Instanciar un array de grupos 3D `this.trailerGroups[j]` ligado 1 a 1 con `vehicle.trailers[j]`, diferenciando el dolly de la caja de carga.
9. **Prueba necesaria para verificar la corrección:** Verificar en `audit_visual_sync.mjs` correspondencia exacta de dimensiones de caja y pivote por unidad $j$.

### H-08 — Cobertura ilusoria en `TEST-29` y error de unidad angular en `TEST-31`
1. **Identificador:** `H-08` (*Error demostrado*)
2. **Nivel de gravedad:** **CRÍTICO**
3. **Descripción:** `TEST-29` solo comprueba que `trailers.length === 2` sin verificar ausencia de telescopaje ni longitud `25,25 m`, y `TEST-31` pasa `90.0` (grados) en un argumento en radianes (`endAngleRad`) probando únicamente un caso exterior trivial sin corte secante.
4. **Evidencia:** [tests/test_engine.mjs](file:///home/jesus/Documentos/GIT/TurnSim/tests/test_engine.mjs#L1191-L1268).
5. **Archivo y función afectados:** [tests/test_engine.mjs](file:///home/jesus/Documentos/GIT/TurnSim/tests/test_engine.mjs#L1191-L1268).
6. **Fundamento técnico:** Las pruebas de regresión deben validar magnitudes físicas invariantes, unidades SI consistentes y casos geométricos frontera.
7. **Consecuencia:** La batería existente pasa `67/67` ocultando errores críticos en producción.
8. **Propuesta de solución:** Reescribir `TEST-29` con asertos de distancia entre cajas y longitud total, y ampliar `TEST-31` con cortes secantes, arco completo $2\pi$ e inclusión interior usando `Math.PI / 2`.
9. **Prueba necesaria para verificar la corrección:** Ejecución de `npm test` verificando fallo previo sobre el código actual y éxito tras el parche de `H-01` y `H-04`.

---

## 2. Hallazgos ALTO

### H-09 — Saturación silenciosa de dirección en arcos `front_axle` y *splines* en retroceso
1. **Identificador:** `H-09` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** Al recortar `radius` a `minRearRadius` en `front_axle` (`kinematics.js:1147-1158`) o recortar `steerAngleRad` en *spline* marcha atrás (`1398, 1424`), `steerAngleDeg === maxSteerDeg` no supera el umbral `> maxSteerDeg + 1e-3` de `buildDetailedState`, marcando `exceedsMaxSteer: false` aunque la trayectoria solicitada excediera la capacidad de dirección.
4. **Evidencia:** `turnsim_results.json -> EXP-07.frontAxleUnderMinRadiusSummary` (`R_f=2.0 m < Lwb=3.8 m`: `maxSteerAngleDeg=36.2`, `anySteerExceeded=false`) y `EXP-11` / `EXP-18`.
5. **Archivo y función afectados:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L342) (`buildDetailedState`), [1147-1171](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1147-L1171), [1398](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1398), [1424](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1424).
6. **Fundamento técnico:** Debe conservarse el ángulo de dirección demandado o un indicador `steerDemandExceeded` independiente del ángulo físicamente saturado.
7. **Consecuencia:** Oculta radios de giro irrealizables en planos con `front_axle`.
8. **Propuesta de solución:** Registrar `rawSteerDeg` frente a `maxSteerDeg` antes del recorte para activar `exceedsMaxSteer = true` cuando el trazado demande más giro que el mecánico.
9. **Prueba necesaria para verificar la corrección:** Verificar `anySteerExceeded === true` en `EXP-07` (`R_f = 2,0 m`).

### H-10 — Ausencia de límite de dirección y error `delta/L` vs `tan(delta)/L` en *splines* en avance
1. **Identificador:** `H-10` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** En `spline` avance (`rear_axle`), no se verifica el límite mecánico frente al cambio real de rumbo $\Delta\theta/\Delta s$, y en `front_axle` / retroceso se asigna `curvature = steerAngleRad / Lwb` (aproximación lineal de ángulo pequeño) en vez de `Math.tan(steerAngleRad) / Lwb`.
4. **Evidencia:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1399), [1437-1453](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1437-L1453).
5. **Archivo y función afectados:** `web/js/engine/kinematics.js`.
6. **Fundamento técnico:** En el modelo bicicleta, $\kappa_{\text{rear}} = \tan\delta / L_{\text{wb}}$ es exacto para todo $|\delta| < \pi/2$.
7. **Consecuencia:** Error superior al $12\,\%$ en la curvatura reportada en telemetría a $\delta = 40^\circ$ y falta de control de cambio angular en esquinas cerradas.
8. **Propuesta de solución:** Corregir a `Math.tan(steerAngleRad) / Lwb` y evaluar la curvatura discreta efectiva de cada paso frente a `1 / minRearRadius`.
9. **Prueba necesaria para verificar la corrección:** Comprobación unitaria $\kappa \cdot L_{\text{wb}} = \tan\delta$ a $\delta = 35^\circ$.

### H-11 — Degradación numérica a orden $p=2$ en `updateTrailerRK4` y exclusión de `j >= 1` en `updateTrailerArcRK4`
1. **Identificador:** `H-11` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** Solo `j === 0` sobre arcos circulares recibe velocidades tangentes exactas (`updateTrailerArcRK4`); clotoides, *splines* y remolques secundarios `j >= 1` usan `updateTrailerRK4` con velocidad cordal constante.
4. **Evidencia:** `validation_metrics.json -> convergence`: `arc` alcanza $p \approx 4{,}05$ y error $6\times 10^{-11}\text{ m}$; `clothoid` da $p = 2{,}0000$ exacto y `EXP-17` `trailerIdx=1` presenta error $1{,}33\times 10^{-5}\text{ m}$ frente a $1{,}61\times 10^{-10}\text{ m}$ en `trailerIdx=0`.
5. **Archivo y función afectados:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L114-L132) y [1019-1046](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1019-L1046).
6. **Fundamento técnico:** Para alcanzar $\mathcal{O}(\Delta s^4)$, las subetapas RK4 $k_2, k_3, k_4$ deben evaluar la velocidad real $\mathbf{v}_h(t)$ acoplada dentro del integrador conjunto del tren articulado.
7. **Consecuencia:** Convergencia cuadrática en clotoides y unidades traseras de trenes largos si se incrementan los pasos.
8. **Propuesta de solución:** Integrar el sistema acoplado completo $[x, y, \theta, \theta_{t,0}, \dots, \theta_{t,N-1}]$ en un vector de estado RK4 conjunto para todo el paso $\Delta s$.
9. **Prueba necesaria para verificar la corrección:** Estudio de convergencia mostrando $p \ge 3{,}9$ tanto en clotoide como en `trailers[1]` de `EXP-17`.

### H-12 — Inicialización asimétrica de enganches previos en sistemas multicuerpo (`nTrailers > 1`)
1. **Identificador:** `H-12` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** `prevHitchX/Y` y `curHitchX/Y` en `trailersData[j]` no se actualizan en todos los flujos de marcha atrás combinada en el mismo orden causal que la unidad primaria.
4. **Evidencia:** [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L993-L996), [1401-1415](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1401-L1415).
5. **Archivo y función afectados:** `web/js/engine/kinematics.js`.
6. **Fundamento técnico:** La consistencia temporal exige que cada subetapa del remolque `j` use el desplazamiento de su enganche delantero entre exactamente el mismo instante $t_n$ y $t_{n+1}$.
7. **Consecuencia:** Desfase discreto de un paso en la articulación trasera tras cúspides de maniobra multicuerpo.
8. **Propuesta de solución:** Unificar la actualización de poses e hitches dentro de un único vector de estado por paso.
9. **Prueba necesaria para verificar la corrección:** Comparativa de `EXP-17` con cambio de sentido verificando $\le 10^{-4}\text{ m}$ respecto a ODE acoplada.

### H-13 — Degradación de envolvente por diezmado uniforme $>300$ cápsulas y descarte de `exPolygons[1..k]`
1. **Identificador:** `H-13` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** `computeAdaptiveSampledIndices` aplica un salto uniforme al superar 300 muestras (`envelope.js:312-380`), y `computeSweptEnvelope` descarta todos los componentes de `exPolygons` distintos de `[0]`.
4. **Evidencia:** `validation_metrics.json -> envelope_audit.LONG_THINNING_300`: `relAreaDiffPct = 3.6957%`, `+45.9895 m²` de sobreestimación, `0.3352 m²` de subestimación y `hausdorffM = 0.29848 m`.
5. **Archivo y función afectados:** [web/js/engine/envelope.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L312-L380) y [510-514](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L510-L514).
6. **Fundamento técnico:** El error sagital de una cuerda sobre una curva de radio $R$ crece cuadráticamente con $\Delta\theta$: $e \approx R(1-\cos(\Delta\theta/2))$; reducir uniformemente a `300` puntos en rutas largas dispara el error métrico.
7. **Consecuencia:** Sobredimensionamiento falso de hasta `30 cm` en curvas largas que puede impedir aprobar accesos estrechos reales, o pérdida de tramos si la envolvente se divide.
8. **Propuesta de solución:** Mantener unión jerárquica completa controlada por tolerancia sagital ($\le 2\text{ cm}$) sin techo fijo de 300 cápsulas y retornar todas las islas `exPolygons[]`.
9. **Prueba necesaria para verificar la corrección:** Verificar en `LONG_THINNING_300` distancia Hausdorff $< 0{,}05\text{ m}$ frente a Shapely.

### H-14 — Omisión de huellas de neumáticos para `axleCount === 2` y `trailers[1]`
1. **Identificador:** `H-14` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** Las huellas de neumáticos ignoran semirremolques de 2 ejes y la totalidad del segundo cuerpo acoplado, y no se exportan al DXF.
4. **Evidencia:** `envelope.js:836-876`; `visual_sync_report.json`: `dxfHasWheelTracesLayer = false`.
5. **Archivo y función afectados:** [web/js/engine/envelope.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L836-L876), [web/js/export/exporters.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/export/exporters.js#L474-L480).
6. **Fundamento técnico:** Las huellas de borde de pavimento deben incluir todos los ejes portantes de todas las unidades del conjunto.
7. **Consecuencia:** Ausencia de trazas de ruedas traseras en vehículos tándem, trenes de carretera y megacamiones, e inexistencia de dicha capa en planos DXF.
8. **Propuesta de solución:** Generalizar la extracción de huellas sobre `state.trailers[j].axles` sin filtrar por `axleCount === 3` y añadir la capa `0_HUELLA_NEUMATICO` en `generateDXFContent`.
9. **Prueba necesaria para verificar la corrección:** Comprobar generación de 4 huellas de remolque en `road_train_1875` y presencia en el archivo DXF exportado.

### H-15 — Ausencia de detección geométrica de autocolisión tractor-semirremolque
1. **Identificador:** `H-15` (*Riesgo técnico demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** `evaluateObstacleInterferences` no evalúa el contacto entre los polígonos de la tractora y del semirremolque ni entre unidades sucesivas.
4. **Evidencia:** [web/js/engine/collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L399-L775) y `EXP-10`, `EXP-12`, `EXP-13` con $\gamma > 130^\circ$.
5. **Archivo y función afectados:** `web/js/engine/collisions.js`.
6. **Fundamento técnico:** El contacto estructural cabina-caja depende de las dimensiones concretas de voladizo delantero del semirremolque y trasero de la cabina, pudiendo producirse antes de los $85^\circ$ nominales.
7. **Consecuencia:** Posible rotura mecánica en obra real sin alerta de colisión geométrica si el umbral escalar de $85^\circ$ es excesivo para una combinación corta.
8. **Propuesta de solución:** Calcular la distancia mínima entre `tractorPolygon` (zona trasera de cabina/quinta rueda) y `trailers[0].polygon`, y entre unidades consecutivas, generando estado específico si hay contacto.
9. **Prueba necesaria para verificar la corrección:** Ensayo de giro cerrado comprobando detección geométrica al solaparse polígonos adyacentes.

### H-16 — Parámetro `stepSizeM` ignorado en ensayo normativo UE 1230/2012
1. **Identificador:** `H-16` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** `evaluateEURegulation1230Maneuverability` lee `options.stepSizeM` y lo pasa como `{ stepSizeM }` a `simulateManeuver`, pero `simulateManeuver` espera `{ straightStep, arcStepDeg }`.
4. **Evidencia:** `collisions.js:1020-1021` frente a `kinematics.js:945-946`.
5. **Archivo y función afectados:** [web/js/engine/collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L1020-L1021).
6. **Fundamento técnico:** Inconsistencia en firma de API entre módulos del mismo motor.
7. **Consecuencia:** Cualquier llamada que intente refinar la precisión del ensayo normativo mediante `stepSizeM` ejecuta siempre el paso por defecto (`0,5°`).
8. **Propuesta de solución:** Pasar `{ straightStep: stepSizeM, arcStepDeg: options.arcStepDeg || 0.25 }` a `simulateManeuver` e incluir los polígonos `trailers[j]`.
9. **Prueba necesaria para verificar la corrección:** Comprobar variación proporcional de `sim.states.length` al variar `options.stepSizeM`.

### H-17 — Inconsistencias dimensionales del catálogo de vehículos (14/18 ángulos de dirección, autobuses y `computeEffectiveTrailerWheelbase`)
1. **Identificador:** `H-17` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** (a) 14 de los 18 vehículos tienen `maxSteerAngleDeg < steerAngleEquivDeg` calculado desde su propio `kerbTurningRadiusDeclared`; (b) `coach_bus_15m` suma `13,70 m` (faltan `1,30 m`) y `spain_autobus_rigido_a` suma `13,60 m`; (c) `computeEffectiveTrailerWheelbase` convierte `wheelbase = 0` en `7,70 m` y cuando `L_eff != L_wb` desplaza longitudinalmente el cajón de carrocería respecto al *kingpin*.
4. **Evidencia:** `turnsim_results.json -> catalogAudit`; `vehicles.js:193-214, 303-325, 828-859, 909-926`.
5. **Archivo y función afectados:** [web/js/models/vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js).
6. **Fundamento técnico:** El parámetro `maxSteerAngleDeg` usado en el modelo bicicleta debe corresponder al ángulo equivalente central $\delta_{\text{equiv}} = \arctan(L_{\text{wb}}/R_{\min,\text{ref}})$ (no al ángulo de rueda exterior $\delta_{\text{ext}}$), y el origen geométrico de carrocería debe referenciarse al *kingpin* invariante.
7. **Consecuencia:** Falsas alertas de dirección excedida al trazar radios oficiales de ficha técnica y subestimación de barrido de autobuses de 15 m.
8. **Propuesta de solución:** Separar en ficha `maxSteerOuterDeg` de `maxSteerEquivDeg`, ajustar cotas de `coach_bus_15m` a 15,00 m y referenciar `computeBodyPolygon` al pivote del *kingpin*.
9. **Prueba necesaria para verificar la corrección:** Verificar $\delta_{\max} \ge \delta_{\text{equiv}}$ en todo el catálogo y suma longitudinal exacta en autobuses.

### H-18 — Propiedad `vehicle?.isRigid` perdida y falso rechazo a frigoríficos ATP (`2,60 m`)
1. **Identificador:** `H-18` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** `buildCombinedVehicle` no emite `isRigid`, haciendo que `buildNormativeComplianceSummary` falle para rígidos comerciales; además, fija `maxPermissibleWidth = 2.55 m` sin excepción para furgones/semirremolques frigoríficos ATP (`2,60 m`).
4. **Evidencia:** `visual_sync_report.json -> normativeBugReeferWidth`: `reeferActualWidthM = 2.6`, `widthCompliant = false`; `vehicles.js:476-530` frente a `exporters.js:539, 557, 585`.
5. **Archivo y función afectados:** [web/js/models/vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L476-L530), [web/js/export/exporters.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/export/exporters.js#L530-L610).
6. **Fundamento técnico:** RD 2822/1998 Anexo IX y Directiva 96/53/CE autorizan `2,60 m` para superestructuras acondicionadas isotermas/frigoríficas y `12,00 m` para rígidos de mercancías.
7. **Consecuencia:** Dictámenes normativos incorrectos en memorias técnicas e informes PDF generados para camiones rígidos y frigoríficos estándar europeos.
8. **Propuesta de solución:** Incluir `isRigid: !hasTrailer` en `buildCombinedVehicle` y fijar `maxPermissibleWidth = isReefer ? 2.60 : 2.55` considerando también `trailers[]`.
9. **Prueba necesaria para verificar la corrección:** Comprobar `widthCompliant === true` en `renault_t_4x2_sko` y `maxPermissibleLength === 12.00` en `rigid_truck_2axle`.

### H-19 — Condición de carrera en `EngineWorkerClient` y desincronización de fotograma 2D/3D tras diferimiento
1. **Identificador:** `H-19` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** Cuando se trabaja en vista 2D, `app.js` difiere el cálculo hacia `Viewer3D` en `_pending3DData` pero sigue sincronizando `setStateIndex()` sobre datos obsoletos; y `EngineWorkerClient` deja entradas en `_callbacks` ante cancelaciones rápidas o fallos.
4. **Evidencia:** `app.js:2914-2926, 3025-3029`; `worker_client.js:36, 50-66`.
5. **Archivo y función afectados:** [web/js/app.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/app.js), [web/js/engine/worker_client.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/worker_client.js).
6. **Fundamento técnico:** Los visores deben permanecer deterministamente ligados a la misma revisión (`simVersion`) del estado computado.
7. **Consecuencia:** Desfases temporales transitorios al cambiar de 2D a 3D y acumulación menor de memoria/callbacks.
8. **Propuesta de solución:** Limpiar `_callbacks` de peticiones obsoletas al asignar nuevo `activeRequestId`, revocar `blobUrl` y forzar sincronización de datos pendientes antes de ejecutar `setStateIndex`.
9. **Prueba necesaria para verificar la corrección:** Prueba de integración verificando paridad de versión y frame tras alternar 2D $\leftrightarrow$ 3D después de editar waypoints.

### H-20 — Colapso de 2 ejes a 1 eje y vía trasera fija (`±1.12 m`) en `Viewer3D`, más fallo en enlace `_buildSingleFilletChain`
1. **Identificador:** `H-20` (*Error demostrado*)
2. **Nivel de gravedad:** **ALTO**
3. **Descripción:** `viewer3d.js` colapsa remolques tándem (`axleCount === 2`) a 1 eje central y fija `±1.12 m` de vía trasera; simultáneamente, `_buildSingleFilletChain` muestra discrepancias de umbral de inversión (`105°`, `110°`, `125°`) entre los tres constructores de trayectorias.
4. **Evidencia:** `viewer3d.js:1168-1181, 1215-1223`; `kinematics.js:572, 780, 1301`.
5. **Archivo y función afectados:** [web/js/view3d/viewer3d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view3d/viewer3d.js), [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js).
6. **Fundamento técnico:** Coherencia geométrica entre modelo de ejes (`[spacing/2, -spacing/2]`) y representación tridimensional, así como criterio único de cúspide.
7. **Consecuencia:** Imágenes 3D incoherentes con el trazado de ejes en 2D y transiciones dispares al alternar entre modo polilínea y *spline*.
8. **Propuesta de solución:** Replicar en 3D la lógica de ejes de `buildDetailedState`, usar `trackWidthRear / 2` y unificar el umbral de inversión angular.
9. **Prueba necesaria para verificar la corrección:** Verificación de número de ruedas/ejes 3D frente a `axleCount` y consistencia del umbral angular en los tres modos.

---

## 3. Hallazgos MEDIO y BAJO (síntesis consolidada con trazabilidad completa)

| ID | Gravedad | Tipo | Archivo y ubicación | Descripción breve y fundamento | Solución y prueba |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `H-21` | **MEDIO** | Error demostrado | `collisions.js:189-190` | Error tipográfico `segAMaxX < segAMinX` en poda AABB segmento-segmento (anula la segunda rama de poda, sin causar falsos negativos). | Corregir a `segAMaxX < segBMinX ? ... : segBMaxX < segAMinX ? segAMinX - segBMaxX : 0` y verificar con prueba de tiempo. |
| `H-22` | **MEDIO** | Error demostrado | `collisions.js:417-431, 715-729` | Precedencia `MARGIN_VIOLATION` por delante de `kinematicInvalid` y ausencia de fallback por estado si falta `simResult.summary`. | Priorizar `COLLISION > KINEMATIC_INVALID > NOT_EVALUABLE > MARGIN_VIOLATION > CLEAR` y recorrer `states[]`. |
| `H-23` | **MEDIO** | Error demostrado | `kinematics.js:402, 449, 549, 707` | Truncamiento `toFixed(4)` en `sampleCatmullRomSpline` que introduce ruido al diferenciar curvaturas finas. | Eliminar el truncamiento interno y formatear solo en exportación visual. |
| `H-24` | **MEDIO** | Error demostrado | `kinematics.js:23`, `envelope.js:800`, `app.js:133` | Pasos por defecto distintos (`0.05/0.5`, `0.10/1.0`, `0.15/1.0`) según módulo llamador. | Centralizar constantes predeterminadas únicas en `kinematics.js`. |
| `H-25` | **MEDIO** | Mejora | `view2d.js:2016`, `viewer3d.js:719` | Ruedas delanteras giran igual ángulo $\delta$ sin distinguir geometría Ackermann interior/exterior. | Aplicar $\delta_{\text{int}}$ y $\delta_{\text{ext}}$ en el dibujado de ruedas 2D y 3D. |
| `H-26` | **MEDIO** | Error demostrado | `view2d.js:1144-1314, 1912` | `_drawInterferenceVectors` definido pero nunca invocado desde `render()`; en 3D faltan huellas traseras de tractora. | Invocar `_drawInterferenceVectors` tras colisiones y añadir líneas traseras 3D. |
| `H-27` | **MEDIO** | Error demostrado | `view3d.js:1140-1161` | Cabina corta y quinta rueda se dibujan en 3D incluso en rígidos y autobuses. | Condicionar la quinta rueda a `!isRigid && hitchOffset >= 0`. |
| `H-28` | **MEDIO** | Error demostrado | `scripts/build_standalone_html.mjs` | Sobrescribe `web/index.html` con el bundle monolítico y duplica `414 KB` de motor con `worker_source.js`. | Separar salida compilada de `web/index.html` y verificar que `npm run build` no pise el fuente modular. |
| `H-29` | **MEDIO** | Error demostrado | `models/*.toml` vs `vehicles.js` | Los 4 `.toml` están desconectados del JS y presentan cotas divergentes (`daf_xf`: `7.70` vs `7.63 m`). | Sincronizar cotas entre TOML y `vehicles.js` o documentar el origen único. |
| `H-30` | **MEDIO** | Error demostrado | `README.md` y `test_normativa_espanola.mjs` | `README.md` cita "Liang-Barsky" y "18 pruebas"; `test_normativa` valida `5.288 >= 5.30` sin `process.exit(1)`. | Actualizar documentación técnica y corregir aserciones tautológicas + código de salida. |
| `H-31` | **MEDIO** | Error demostrado | `collisions.js:477`, `exporters.js:288,494` | Divergencia en detección `isOpen` (`boundary`/`road_edge`) entre colisiones y exportadores/visores. | Extraer predicado compartido `isObstacleOpenGeometry(obs)`. |
| `H-32` | **MEDIO** | Error demostrado | `envelope.js:12-49, 165-229` | Rechazo de OBBs fuera de `maxSearchDist` en secciones y esquinas angulosas en `marginObbs`. | Ampliar radio de búsqueda en giros articulados y usar ancho mínimo exacto sobre unión. |
| `H-33` | **BAJO** | Error demostrado | `view2d.js:1446`, `viewer3d.js:583` | `pnoaConfig?.centerLat ?? xyzConfig?.centerLat` bloquea centro XYZ al existir valores PNOA por defecto. | Comprobar `xyzConfig?.enabled && !pnoaConfig?.enabled` antes de elegir centro. |
| `H-34` | **BAJO** | Riesgo técnico | `envelope.js`, `vehicles.js` | Código muerto (`chainBoundarySegments`, rama inalcanzable `vehicles.js:960`) y `polygon-clipping` sin usar en `package.json`. | Limpiar código muerto y dependencias no utilizadas en mantenimiento futuro. |
| `H-35` | **BAJO** | Mejora | `kinematics.js:1163`, `collisions.js:35` | `Math.round` puede agrandar el paso ligeramente sobre `arcStepDeg`; `orient2d` sin expansión exacta ante colinealidad límite. | Usar `Math.ceil` para garantizar paso máximo solicitado y predicado Shewchuk completo si se requiere robustez extrema. |
| `H-36` | **BAJO** | Error demostrado | `locales.js`, `chrome_standalone_check.png` | Claves residuales en español en diccionario inglés y leve solape visual en barra inferior a `1440x900`. | Completar traducciones `en` y ajustar media query CSS de altura inferior. |
