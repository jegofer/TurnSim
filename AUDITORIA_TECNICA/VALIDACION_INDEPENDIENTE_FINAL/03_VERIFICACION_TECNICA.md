# 03. Verificación técnica independiente

## 1. Comprobación de áreas técnicas prioritarias

### 1.1. Cinemática de vehículos articulados

El motor cinemático implementado en [kinematics.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/kinematics.js) resuelve el modelo diferencial plano de bicicleta con enganches rígidos en cascada. La posición de la quinta rueda o enganche del cuerpo padre $(x_p, y_p, \theta_p)$ con avance longitudinal $h_p$ viene dada por:

$$x_h = x_p + h_p \cos\theta_p, \qquad y_h = y_p + h_p \sin\theta_p$$

La orientación $\theta_{t,j}$ de cada unidad remolcada $j$ evoluciona bajo la condición exacta de rodadura sin deslizamiento lateral en su eje equivalente de batalla efectiva $L_{\text{eff},j}$:

$$\frac{d\theta_{t,j}}{ds} = \frac{v_{hy,j}\cos\theta_{t,j} - v_{hx,j}\sin\theta_{t,j}}{L_{\text{eff},j}}, \qquad (x_{t,j}, y_{t,j}) = (x_{h,j} - L_{\text{eff},j}\cos\theta_{t,j},\; y_{h,j} - L_{\text{eff},j}\sin\theta_{t,j})$$

Las pruebas `PI-01`, `PI-02` y `PI-03` confirman el cumplimiento estricto de los invariantes geométricos en todos los estados integrados: el error de rigidez del enganche tractora-quinta rueda es $\le 8,88 \times 10^{-16}\text{ m}$ y el error de longitud de barra $\|H_j - T_j\| - L_{\text{eff},j}$ es $\le 4,44 \times 10^{-15}\text{ m}$ tanto en conjuntos simples como en el megacamión Euro-Modular de tres cuerpos (`ems_megatruck_2525`). En `computeBodyPolygon` ([kinematics.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L67-L88)), la carrocería queda anclada invariablemente al *kingpin* (`lFront + lRear = wheelbase + frontOverhang + rearOverhang`), aunque dicho ajuste falta aún en `createOBB` y en el visor 3D cuando se activa manualmente un tercer eje autodireccional (`NF-05`).

### 1.2. Marcha atrás

La marcha atrás constituye el régimen dinámico más crítico por su inestabilidad exponencial intrínseca. La auditoría distingue dos modos operativos con fiabilidad diferenciada:

1. **Marcha atrás paramétrica (`straight`, `arc`, `clothoid` y polilínea con empalmes `fillet`):** El signo negativo de avance (`dir = -1`) invierte exactamente el campo vectorial $(v_x, v_y, \omega)$ sin introducir amortiguamiento artificial alguno. En `PI-04a` (retroceso recto de `20 m` con perturbación inicial $\gamma_0 = 5^\circ$), el ángulo de articulación crece hasta `60,76743899°` y coincide con la solución analítica cerrada exacta con un error máximo de $1,70 \times 10^{-9}\text{ grados}$. En `PI-04b` (arco marcha atrás $R = 25\text{ m}, 45^\circ$), la discrepancia frente a `SciPy DOP853` es de $5,97 \times 10^{-9}\text{ m}$. En `PI-05` (maniobra en K con dos inversiones de sentido en modo `fillet`), no existe salto espacial en las cúspides ($\Delta s \le 0,0628\text{ m}$) y el error frente a `DOP853` es de $1,33 \times 10^{-10}\text{ m}$.
2. **Marcha atrás guiada por curva *spline* CAD:** El controlador en lazo cerrado ([kinematics.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1556-L1605)) integra la tractora sin deslizamiento lateral ($\eta_{\text{slip}} = 8,85 \times 10^{-12}$) y empuja al semirremolque mediante la ecuación diferencial real `advanceTrailers` ($\eta_{\text{slip}} = 6,74 \times 10^{-6}$, sin suavizado cinemático ficticio). Se ha eliminado la oscilación *bang-bang* previa y ya detecta tanto el acodalamiento en horquillas imposibles (`87,75° > 85°`, `anyArticulationExceeded: true`) como el plegado del segundo remolque en conjuntos multicuerpo (`154,91°`, `anyArticulationExceeded: true` y autocolisión `COLLISION`). Persiste, no obstante, el defecto `NF-01`: al truncar `findReverseLookahead` sobre el punto final de la *spline*, un error transversal residual moderado (`0,33 m`) dispara el ángulo de volante hasta el tope mecánico en los últimos `0,15 m`, marcando `anySteerExceeded: true`.

### 1.3. Métodos numéricos y convergencia

El refinamiento sistemático de paso en `PI-08` ($\Delta s \in \{0,40;\; 0,20;\; 0,10;\; 0,05;\; 0,025\}\text{ m}$) frente a `SciPy DOP853` demuestra:

- **Orden $p = 4,00$ en clotoides y arcos multicuerpo (`clothoidS_EMS`):** Órdenes empíricos `[3,9990; 3,9995; 3,9999]`, alcanzando un error de posición en el segundo remolque de $5,40 \times 10^{-11}\text{ m}$ al paso predeterminado de la interfaz (`0,05 m`).
- **Restauración del orden $p = 4,00$ en rectas multicuerpo con articulación inicial (`straightPert20_EMS`, corrección de `C-12`):** Órdenes empíricos `[4,067; 4,034; 4,017]` y reducción del deslizamiento lateral del paso 1 desde `34,95 %` hasta $3,38 \times 10^{-6}$ a `0,05 m`.
- **Orden $p = 2,00$ en *spline* en avance `front_axle` factible (`splineFrontAxleCircle_Rf13`, corrección de `C-08`):** Órdenes empíricos `[2,0010; 2,0002; 2,0001; 2,0035]` con error de $16,66\;\mu\text{m}$ a `0,05 m`.

### 1.4. Geometría computacional y envolventes barridas

La envolvente barrida se construye en [envelope.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/envelope.js) mediante la unión booleana exacta de cápsulas convexas consecutivas $\text{Conv}(B_k \cup B_{k+1})$ con `ClipperLib` (escala entera $10^4$, resolución `0,1 mm`) y desplazamiento de Minkowski con uniones redondeadas (`jtRound`) para el margen de seguridad.

En `PI-01` y `PI-02`, todas las envolventes generadas son polígonos simples válidos (`is_valid = true` en `Shapely`, cero autointersecciones), con diferencias relativas de área respecto a la unión continua de referencia entre `0,039 %` y `0,069 %` y distancias de Hausdorff de `12,1 mm` a `27,6 mm`. En el giro estacionario de $540^\circ$ (`PI-03`), el muestreo adaptativo $\Delta\theta_{\max} = 0,25^\circ$ limita la invasión lineal de las cuerdas interiores a `11,16 mm` (frente a los `103,22 mm` medidos antes de las correcciones).

### 1.5. Detección de colisiones

El módulo [collisions.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/collisions.js) combina evaluación exacta en estados discretos con cápsulas convexas entre pasos consecutivos (`enableCCD: true`) y subdivisión rígida `evalCapsuleRefined` cuando $\Delta\theta > 0,30^\circ$ y $d < 0,15\text{ m}$.

- **Ausencia de falsos negativos entre pasos (`PI-07`):** Con un furgón de `6,00 m` integrado a paso grueso extremo de `10,50 m` y un bolardo de `0,10 m` de radio situado en el hueco intermedio (`x = 6,50 m`), la evaluación discreta sin CCD falla (`CLEAR`, `1,450 m`), mientras que el modo por defecto con CCD detecta la colisión exacta (`COLLISION`, `0,000 m`).
- **Supresión de falsos positivos interiores (`PI-07`):** Un bolardo interior situado a `+40,0 mm` de la envolvente real en un giro de $R = 12,50\text{ m}$ se clasifica como `CLEAR` en todos los pasos angulares ensayados (`2,0°`, `1,0°`, `0,5°`, `0,25°` y `0,1°`), con holguras medidas entre `0,047 m` y `0,056 m`.
- **Geometría de arcos y ensayo UE 1230/2012:** `polygonToArcDistance` arroja error `0,000000 m` frente a `Shapely` en los cuatro casos frontera (`PI-07`), y `evaluateEURegulation1230Maneuverability` rechaza los seis vehículos del catálogo que invaden el círculo interior de `5,30 m` (`0/18` falsos positivos), con la salvedad `NF-03` para topes de dirección personalizados.

### 1.6. Visualización 2D/3D y exportaciones

Ambos visores ([viewer2d.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/view2d/viewer2d.js) y [viewer3d.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/view3d/viewer3d.js)) leen directamente `simResult.states[idx]` sin interpolar poses intermedias, aplican el mismo predicado `isObstacleOpenGeometry` para obstáculos abiertos (`boundary`, `road_edge`, `polyline`, `arc_curb`), representan todas las islas de `envelopePolygons` y enrasan el equipo frigorífico 3D dentro de `frontOverhang`. La sincronización diferida al conmutar de 2D a 3D restaura el fotograma activo tras volcar `_pending3DData`, y `EngineWorkerClient` aísla los canales de `RECOMPUTE_ALL` y `RECOMPUTE_INTERFERENCES`.

En exportaciones ([exporters.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/export/exporters.js)), los diagramas SVG mantienen escala métrica `1:1`, orientación Norte arriba y recorte `evenodd` de huecos; los informes HTML/PDF y Markdown reflejan fielmente el incumplimiento de margen (`clearanceCompliant: false`), las longitudes de *spline* y los parámetros de clotoide. En DXF se verifican las unidades `$INSUNITS = 6`, la restitución de coordenadas UTM `originOffset`, la capa `0_EJES_REFERENCIA` y la ausencia de vértices duplicados de cierre, quedando pendiente corregir la combinación de cabecera `$ACADVER = AC1015` con entidades R12 sin marcas `100` (`NF-02`).

---

## 2. Registro detallado de pruebas independientes (`PI-01` a `PI-08`)

Todas las pruebas son reproducibles ejecutando [phase6_turnsim_probe.mjs](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/scripts_y_evidencias/phase6_turnsim_probe.mjs) seguido de [phase6_independent_verifier.py](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/scripts_y_evidencias/phase6_independent_verifier.py).

### Prueba `PI-01`: Giro de 90° en intersección

- **Datos de entrada:** Vehículos `spain_camion_articulado_t` (`15,80 m`) y `daf_xf_4x2_eu` (`16,50 m`); pose inicial `(0, 0, 0°)`; recta `15,0 m` + arco a izquierda $R = 12,50\text{ m}, \Delta\theta = 90^\circ$ + recta `15,0 m`; pasos `0,05 m / 0,5°`.
- **Resultado esperado o referencia:** Integración `SciPy DOP853` (`tol = 1e-13`) y unión exacta de cápsulas `Shapely` (`225,8213 m²` para `spain_camion_articulado_t` y `235,6909 m²` para `daf_xf_4x2_eu`).
- **Resultado obtenido:** Errores finales de tractora y semirremolque en TurnSim del orden de $10^{-13}\text{ m}$ y $10^{-11}\text{ m}$; áreas Clipper `225,9760 m²` y `235,8446 m²` (`is_valid = true`).
- **Error cuantificado:** Posición remolque `1,12e-11 m` (`spain_t`) y `1,73e-11 m` (`daf`); articulación `1,30e-10°`; diferencia de área `0,0685 %` y `0,0652 %`; distancia Hausdorff `12,11 mm` y `12,51 mm`.
- **Tolerancia aplicada y justificación:** Error cinemático $\le 1\text{ mm}$ y discrepancia de envolvente Hausdorff $\le 25\text{ mm}$ (resolución propia del muestreo adaptativo $\Delta\theta \le 0,25^\circ$ para ingeniería viaria).
- **Conclusión:** **SUPERADA.**

### Prueba `PI-02`: Giro de 180° (cambio de sentido con semirremolque y megacamión EMS)

- **Datos de entrada:** `renault_t_4x2_sko` (`16,495 m`, 1 remolque) y `ems_megatruck_2525` (`25,250 m`, 2 remolques acoplados); recta `10,0 m` + arco $R = 12,50\text{ m}, \Delta\theta = 180^\circ$ + recta `12,0 m`; pasos `0,05 m / 0,5°`.
- **Resultado esperado o referencia:** Sistema diferencial acoplado de 2 y 3 cuerpos en `SciPy DOP853` y unión `Shapely` (`329,8857 m²` y `371,6888 m²`).
- **Resultado obtenido:** Áreas TurnSim `330,0143 m²` y `371,9345 m²`; invariancia de barras rígidas `2,66e-15 m` en ambos remolques del EMS.
- **Error cuantificado:** Posición final remolques EMS `[1,10e-11 m, 6,50e-11 m]`; diferencia de área `0,0390 %` (`renault`) y `0,0661 %` (`ems`); distancia Hausdorff `20,30 mm` y `27,56 mm`.
- **Tolerancia aplicada y justificación:** Error cinemático $\le 1\text{ mm}$; diferencia de área $\le 0,25 %$ y Hausdorff $\le 35\text{ mm}$ en conjuntos de `25,25 m`.
- **Conclusión:** **SUPERADA.**

### Prueba `PI-03`: Curva de radio constante (`540°`) y corona reglamentaria UE 1230/2012

- **Datos de entrada:** (a) `daf_xf_4x2_eu` en giro circular continuo $R = 10,00\text{ m}, \Delta\theta = 540^\circ$ (`arcStepDeg = 0,25°`); (b) los 18 vehículos de `VEHICLE_CATALOG` más un perfil personalizado con `maxSteerAngleDeg = 18,0°` en `evaluateEURegulation1230Maneuverability` ($R_{\text{ext}} = 12,50\text{ m}, R_{\text{int}} = 5,30\text{ m}$).
- **Resultado esperado o referencia:** (a) Radio interior analítico exacto $R_{\text{int,exacto}} = \sqrt{R_{\text{ref}}^2 + h^2 - L_t^2} - W_t/2 = 5,21150\text{ m}$; (b) `12` vehículos conformes y `6` no conformes según geometría estacionaria analítica, y rechazo del perfil personalizado por incapacidad mecánica de dirección (`18,0° < 20,61°`).
- **Resultado obtenido:** (a) Radio mínimo del hueco interior de envolvente `5,20034 m`; (b) `0/18` falsos positivos en el catálogo (`renault_t_4x2_sko` `5,2729 m`, `scania_r_sko` `5,2911 m`, `coach_bus_15m` `5,0815 m`, `spain_autobus_rigido_a` `4,8148 m`, `generic_schlepp_1650` `5,2572 m` y `ems_megatruck_2525` `3,6172 m` rechazados), pero `compliant: true` en el perfil personalizado de `18,0°` (`NF-03`).
- **Error cuantificado:** Error ODE `8,69e-13 m`; invasión cordal interior `11,16 mm`; error máximo de radio interior UE 1230/2012 en rígidos/1 remolque `1,53 mm`.
- **Tolerancia aplicada y justificación:** Invasión cordal interior $\le 15\text{ mm}$ y tolerancia normativa reglamentaria `5 mm` en `evaluateEURegulation1230Maneuverability`.
- **Conclusión:** **SUPERADA EN CATÁLOGO / CON LIMITACIÓN `NF-03` EN PERFILES PERSONALIZADOS.**

### Prueba `PI-04`: Maniobra de marcha atrás (inestabilidad exponencial, curva y *spline*)

- **Datos de entrada:** `renault_t_4x2_sko` en: (a) retroceso recto `20,0 m` con $\gamma_0 = 5,0^\circ$ (`ds = 0,05 m`); (b) arco marcha atrás $R = 25,0\text{ m}, \Delta\theta = 45^\circ$; (c) *spline* atrás suave de `48 m`, horquilla imposible y `ems_megatruck_2525` en *spline* atrás.
- **Resultado esperado o referencia:** (a) Ley cerrada $\gamma(20) = 2\arctan(\tan(2,5^\circ)e^{20/7,70}) = 60,76743899^\circ$ y `signedDist = -20,000 m`; (b) `SciPy DOP853`; (c) rodadura sin deslizamiento ($\eta_{\text{slip}} \le 10^{-4}$) y detección `anyArticulationExceeded: true` en horquilla y EMS.
- **Resultado obtenido:** (a) `60,76743899°` y `signedDist = -20,000 m`; (b) coincidencia con `DOP853`; (c) $\eta_{\text{slip}} = 6,74 \times 10^{-6}$ y detección efectiva de tijera en horquilla (`87,75°`) y EMS (`154,91°`), pero saturación terminal del volante (`39,5°`, `anySteerExceeded: true`) en los últimos `0,15 m` de la *spline* suave (`NF-01`).
- **Error cuantificado:** (a) `1,70e-9°` frente a fórmula cerrada; (b) `5,97e-9 m` frente a `DOP853`; (c) error final al punto de atraque `0,380 m` en *spline* suave (`0,327 m` transversales).
- **Tolerancia aplicada y justificación:** Error angular $\le 0,01^\circ$ en ODE paramétrica y deslizamiento lateral relativo $\eta_{\text{slip}} \le 10^{-3}$.
- **Conclusión:** **SUPERADA EN PRIMITIVAS PARAMÉTRICAS / CON LIMITACIÓN `NF-01` EN SPLINE MARCHA ATRÁS.**

### Prueba `PI-05`: Marcha atrás con cambio de dirección (maniobra en K con dos cúspides)

- **Datos de entrada:** `spain_camion_articulado_t` sobre 5 vértices con dos inversiones explícitas de sentido (`(0,0) -> (18,0) -> (28,7) [atrás] -> (15,12) [avance] -> (32,18)`), evaluada en modo `fillet` ($R = 10\text{ m}$) y en modo `spline` (`stepM = 0,05 m`).
- **Resultado esperado o referencia:** Continuidad posicional C⁰ estricta en ambas cúspides (salto entre estados consecutivos $\le 1,5\,\Delta s = 0,075\text{ m}$, sin teletransporte), error frente a `DOP853` $\le 1\text{ mm}$ en `fillet` y llegada próxima a `(32, 18)`.
- **Resultado obtenido:** En `fillet`, saltos en cúspide `[0,0496 m; 0,0628 m]` y distancia final a `(32, 18)` de `0,1306 m`. En `spline`, saltos en cúspide `[0,0495 m; 0,0499 m]` y deslizamiento lateral de tractora `3,04e-6`.
- **Error cuantificado:** Error final `fillet` frente a `DOP853`: `1,63e-13 m` (tractora) y `1,33e-10 m` (semirremolque).
- **Tolerancia aplicada y justificación:** Salto en inversión $\le 0,075\text{ m}$ y desvío de tangencia final $\le 0,25\text{ m}$.
- **Conclusión:** **SUPERADA.**

### Prueba `PI-06`: Maniobra en espacio reducido y autocolisión

- **Datos de entrada:** (a) Escenario `loading_dock_reverse` con `daf_xf_4x2_eu` entre dos camiones estacionados y muro de muelle (`safetyMarginM = 0,20 m`); (b) retroceso hasta plegado extremo con tractora corta (`3,20 m`) y estándar (`3,80 m`), más EMS multicuerpo.
- **Resultado esperado o referencia:** Distancias euclídeas exactas de la unión barrida `Shapely` a cada obstáculo (`8,1349 m` al muro, `0,0000 m` a camiones laterales) y activación de `__self_collision__` (`COLLISION`).
- **Resultado obtenido:** TurnSim mide `8,135 m` al muro y `0,000 m` (`COLLISION`) en ambos camiones estacionados; detecta `hasSelfCollision: true` en tractora corta, tractora estándar a `132,93°` y EMS (cuando se pasa `simResult` o `options.vehicle`; omitido si se pasa `states[]` crudo sin `vehicle`, `NF-06`).
- **Error cuantificado:** Discrepancia máxima de holgura frente a `Shapely`: `0,12 mm` (`0,00012 m`).
- **Tolerancia aplicada y justificación:** Error de distancia mínima vehículo-obstáculo $\le 5\text{ mm}$.
- **Conclusión:** **SUPERADA (CON OBSERVACIÓN DE API `NF-06`).**

### Prueba `PI-07`: Detección de obstáculos próximos, arcos circulares frontera y CCD

- **Datos de entrada:** (a) Cuatro configuraciones frontera de `polygonToArcDistance` (`350°..10°`, `45°..-45°`, vértice cóncavo interior `-30°..30°` y arco descendente positivo `120°..30°`); (b) bolardo `r = 0,10 m` entre estados separados `10,5 m`; (c) bolardo interior a `+40,0 mm` en curva $R = 12,50\text{ m}$ para $\Delta\theta \in [0,1^\circ;\; 2,0^\circ]$.
- **Resultado esperado o referencia:** (a) Distancias `Shapely` `17,863266 m`, `16,247921 m`, `0,283519 m` y `4,000000 m`; (b) `COLLISION` con CCD activo; (c) `CLEAR` sin falsos positivos en todos los pasos angulares.
- **Resultado obtenido:** (a) Coincidencia en las 6 cifras decimales en los cuatro arcos; (b) `COLLISION` (`0,000 m`) con CCD activo frente a falso negativo `CLEAR` (`1,450 m`) con CCD desactivado; (c) `CLEAR` en los cinco pasos angulares (`0,047 m` a `0,056 m`).
- **Error cuantificado:** Error analítico en arcos $\le 10^{-7}\text{ m}$; desviación por cápsula subdividida en bolardo interior $+7\text{ a }+16\text{ mm}$ (siempre del lado libre, cero falsas colisiones).
- **Tolerancia aplicada y justificación:** Error en primitivas analíticas $\le 0,1\text{ mm}$ y ausencia estricta de falsos negativos/positivos de estado.
- **Conclusión:** **SUPERADA.**

### Prueba `PI-08`: Comparación de resultados con diferentes pasos de integración

- **Datos de entrada:** Cinco niveles de refinamiento $\Delta s \in \{0,40;\; 0,20;\; 0,10;\; 0,05;\; 0,025\}\text{ m}$ sobre: (a) clotoide en S con `ems_megatruck_2525`; (b) recta con $\gamma_0 = 20^\circ$ en `ems_megatruck_2525`; (c) cuarto de circunferencia exacto $R_f = 13,0\text{ m}$ en *spline* `front_axle` con `renault_t_4x2_sko`.
- **Resultado esperado o referencia:** Convergencia monótona hacia `SciPy DOP853` con orden teórico $p = 4$ en integradores RK4 paramétricos y $p = 2$ en tractriz sobre muestras discretas de *spline*.
- **Resultado obtenido:** Errores a $\Delta s = 0,05\text{ m}$: `5,40e-11 m` en clotoide EMS, `2,14e-11 m` en recta EMS y `1,67e-5 m` en *spline* `front_axle`.
- **Error cuantificado:** Órdenes empíricos medios $p = 3,9994$ (clotoide EMS), $p = 4,0391$ (recta EMS) y $p = 2,0012$ (*spline* `front_axle`).
- **Tolerancia aplicada y justificación:** Orden empírico $p \ge 3,85$ en RK4 acoplado y $p \ge 1,90$ en *spline* discretizada, con error absoluto a paso nominal $\le 0,5\text{ mm}$.
- **Conclusión:** **SUPERADA.**
