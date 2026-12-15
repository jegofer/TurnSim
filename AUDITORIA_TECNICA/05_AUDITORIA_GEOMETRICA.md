# 05. Auditoría geométrica: envolventes, huellas y detección de colisiones

## 1. Representación geométrica de carrocerías y rigidez

TurnSim representa cada unidad rígida o articulada mediante un rectángulo orientado (OBB, *Oriented Bounding Box*) de cuatro vértices calculado por `computeBodyPolygon` (`kinematics.js:67-87`) a partir del centro del eje trasero de referencia $(r_x, r_y)$, la orientación $\theta$, la longitud delantera $L_{\text{wb}} + L_{\text{fo}}$ y el voladizo trasero $L_{\text{ro}}$.

La auditoría métrica automatizada (`audit_visual_sync.mjs`, 291 estados evaluados) confirmó que las transformaciones conservan las dimensiones longitudinales y transversales y la ortogonalidad local hasta la precisión de coma flotante IEEE-754:

- Error máximo en longitud de tractora: `4.44e-15 m`
- Error máximo en anchura de tractora: `3.55e-15 m`
- Error máximo en longitud de semirremolque: `7.11e-15 m`
- Error máximo de ortogonalidad ($\cos(\Delta\alpha)$): `1.22e-15`

No obstante, cuando el perfil del semirremolque activa ajustes de batalla efectiva (`computeEffectiveTrailerWheelbase` en `vehicles.js:828-859` con `passiveSteeringLastAxle = true` o `isRigidGroup`), `kinematics.js:982` sitúa el eje trasero cinemático a $L_{\text{eff}}$ del *kingpin*, pero `computeBodyPolygon` (`kinematics.js:68`) mide el voladizo delantero desde `(tX, tY)` usando la batalla nominal $L_{\text{wb}}$, desplazando longitudinalmente todo el cajón de carrocería respecto al pivote físico de la quinta rueda por una magnitud $L_{\text{wb}} - L_{\text{eff}}$.

## 2. Cálculo de envolventes de barrido y comparación con Shapely

### 2.1. Método real frente a la documentación

Contrariamente a lo que afirma [README.md](file:///home/jesus/Documentos/GIT/TurnSim/README.md#L61) («OBB Liang-Barsky»), [web/js/engine/envelope.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js) no genera la envolvente mediante recorte de Liang-Barsky sino mediante:

1. Generación de cápsulas convexas de hasta 8 vértices (`convexHull8`) por pares de polígonos consecutivos $(P_i, P_{i+1})$ en el muestreo seleccionado.
2. Escalamado entero a resolución de décima de milímetro (`10000` unidades/m) y unión booleana jerárquica *Divide & Conquer* mediante el **algoritmo de Vatti** (`ClipperLib` en `web/js/vendor/clipper.js`).
3. Cálculo del margen de seguridad perimetral mediante desplazamiento de Minkowski con uniones circulares (`ClipperOffset` con `jtRound`).

Asimismo, `envelope.js` conserva la función muerta `chainBoundarySegments` sin uso efectivo en la tubería de producción actual.

### 2.2. Validación cuantificada de área y distancia de Hausdorff

El script [independent_validator.py](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/independent_validator.py) generó una envolvente de referencia de alta densidad uniendo todos los polígonos paso a paso sin diezmado con `shapely.unary_union` ($\Delta s = 0{,}05\text{ m}$ y $\Delta\theta = 0{,}5^\circ$). La comparativa con la envolvente devuelta por TurnSim arrojó los siguientes resultados:

| Caso | Descripción | Diferencia rel. área (\%) | Área sobreestimada ($\text{m}^2$) | Área subestimada ($\text{m}^2$) | Distancia Hausdorff (m) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| `EXP-02` | Giro estacionario $540^\circ$ (cuerpo) | `+1,5023 %` | `+6,8838` | `0,0022` | `0,10328` |
| `EXP-02` | Giro estacionario $540^\circ$ (margen $0{,}5\text{ m}$) | `+1,0034 %` | `+6,1331` | `0,0345` | `0,10331` |
| `EXP-03` | Giro $90^\circ$ ($R = 12{,}5\text{ m}$) | `+0,9003 %` | `+3,3728` | `0,0065` | `0,10218` |
| `EXP-05` | Maniobra en S | `+0,9727 %` | `+1,5999` | `0,0912` | `0,04837` |
| `EXP-06` | Clotoide de transición $20\text{ m}$ | `+0,8183 %` | `+1,1327` | `0,0047` | `0,06417` |
| `EXP-08` | Glorieta $R = 18\text{ m}$ | `+1,0019 %` | `+3,6486` | `0,0799` | `0,10308` |
| `LONG_THINNING_300` | Maniobra larga ($1.201$ estados $\to 201$ cápsulas) | **`+3,6957 %`** | **`+45,9895`** | **`0,3352`** | **`0,29848`** |

De la tabla se desprenden tres defectos geométricos verificados:

1. **Degradación severa por diezmado uniforme por encima de 300 cápsulas (`envelope.js:312-380`):** cuando la maniobra supera las 300 muestras tras el filtro angular ($\Delta\theta = 3^\circ$), `computeAdaptiveSampledIndices` aplica un *stride* uniforme que en el ensayo `LONG_THINNING_300` redujo $1.201$ estados a solo $201$ cápsulas ($\Delta\theta \approx 6^\circ$). Como la envolvente une los polígonos extremos de cada segmento de $6^\circ$ mediante su envolvente convexa `convexHull8`, el polígono resultante abomba artificialmente las cuerdas exteriores (sobreestimación de `45,99 m²` y error geométrico de Hausdorff de casi `30 cm`), mientras que en los bordes interiores cóncavos subestima `0,335 m²`.
2. **Descarte de islas secundarias `exPolygons[1..k]` (`envelope.js:510-514`):** `computeSweptEnvelope` solo conserva el primer `ExPolygon` retornado por `Clipper.PolyTreeToExPolygons`. Si una maniobra desconectada o con cambio de escala fragmenta la unión en dos o más polígonos exteriores, los componentes secundarios se pierden silenciosamente.
3. **Omisión sistemática de huellas de neumáticos (`envelope.js:836-876`):** las huellas de ruedas se generan para eje único y trídem (`axleCount === 3`), pero se omiten cuando un semirremolque tiene **dos ejes** (`axleCount === 2`, como el `schmitz` tándem o la caja trasera de `road_train_1875`) y tampoco incluyen las trazas del segundo remolque `trailers[1]` en vehículos combinados.

Además, el uso exclusivo del primer remolque en los cálculos de envolvente cuando faltan datos, o la falta de propagación en ciertos resúmenes, exige tratar `trailers[]` de forma uniforme en todos los bloques de `envelope.js`. En cuanto a `computeCrossSectionWidth`, el algoritmo interseca rayos perpendiculares con los polígonos, pero rechaza OBBs fuera de `maxSearchDist` con riesgo de truncamiento en giros cerrados donde el semirremolque se desplaza mucho lateralmente.

## 3. Auditoría del motor de detección de colisiones (`collisions.js`)

El módulo [web/js/engine/collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js) evalúa cinco estados posibles (`CLEAR`, `MARGIN_VIOLATION`, `COLLISION`, `KINEMATIC_INVALID`, `NOT_EVALUABLE`) e incorpora detección continua por cápsulas CCD y poda espacial por cajas envolventes (AABB). Sin embargo, la auditoría descubrió un fallo crítico y dos deficiencias relevantes:

### 3.1. Hallazgo CRÍTICO: falso negativo en `polygonToArcDistance` (líneas 256-310)

La función calcula la distancia mínima entre el polígono del vehículo y un obstáculo tipo bordillo circular (`arc_curb`) comprobando únicamente:
1. La distancia de los dos extremos del arco (`pStart`, `pEnd`) a los lados del polígono.
2. La proyección del centro $(c_x, c_y)$ del arco sobre cada arista `p1-p2` (`resC = pointToSeg(cx, cy, ...)`), tomando `Math.abs(resC.dist - radius)` si el ángulo cae dentro del intervalo del arco.

La implementación **nunca resuelve la ecuación cuadrática de intersección segmento-círculo** $\|\mathbf{P}(t) - \mathbf{C}\|^2 = R^2$ y **nunca comprueba `pointInPolygon`** por si un arco corto queda enteramente dentro del vehículo. Cuando una arista del vehículo corta secantemente al arco (`resC.dist < radius`), el algoritmo mide la distancia desde el punto medio proyectado hasta la circunferencia en lugar de reconocer el corte (`distance = 0`).

La verificación independiente en `EXP-15` (`validation_metrics.json`) demostró el error con precisión analítica frente a `shapely.Polygon.distance(LineString)`:

- **Prueba de corte secante (`box [18..22] x [-1.275..1.275]` vs arco $R=5\text{ m}$ centrado en $(15, 0)$):**
  - TurnSim `polygonToArcDistance`: `distance = 1.740303 m`, `intersects = false` (**FALSO NEGATIVO**)
  - Referencia independiente Shapely: `distance = 0.000000 m`, `intersects = true`
- **Prueba de arco contenido en el interior del polígono (`box [10..20] x [-2..2]` vs arco $R=0.8\text{ m}$ en $(15, 0)$):**
  - TurnSim `polygonToArcDistance`: `distance = 1.726384 m`, `intersects = false` (**FALSO NEGATIVO**)
  - Referencia independiente Shapely: `distance = 0.000000 m`, `intersects = true`
- **Error de envoltura angular $2\pi$:** si un obstáculo `arc_curb` se define de $0^\circ$ a $360^\circ$, `endAngleRad % (2*PI)` colapsa a `0.0`, reduciendo todo el círculo a un único punto angular en $0^\circ$.

### 3.2. Otras deficiencias de seguridad en `collisions.js`

- **Ausencia de detección de autocolisión (`collisions.js:399-775`):** `evaluateObstacleInterferences` evalúa tractora y remolques contra la lista externa `obstacles`, pero nunca comprueba la distancia geométrica ni la intersección entre `tractorPolygon` y `trailerPolygon` (o entre `trailers[0]` y `trailers[1]`). Incluso en ángulos extremos de acodalamiento (`131,71°` en `EXP-10`, `179,95°` en `EXP-11 fillet`), solo interviene la bandera angular de $85^\circ$.
- **Error tipográfico en la poda AABB segmento-segmento (`collisions.js:189-190`):** la condición `segAMaxX < segAMinX` compara la caja del segmento `A` consigo misma en lugar de con `segBMinX`, anulando la segunda rama de poda lateral (aunque sin producir falsos negativos porque devuelve `dx = 0`, evaluando simplemente más pares de segmentos de los necesarios).
- **Precedencia de estados y pérdida de `kinematicInvalid`:** en `evaluateObstacleInterferences` (`715-729`), `MARGIN_VIOLATION` precede a `kinematicInvalid`, y si el usuario pasa un array directo de estados sin objeto resumen `simResult.summary`, no se inspeccionan los campos por estado (`exceedsMaxSteer` / `exceedsMaxArticulation`). Además, `evaluateEURegulation1230Maneuverability` (`1020-1021`) calcula `stepSizeM` y lo pasa como `{ stepSizeM }` a `simulateManeuver`, clave que esta última función ignora por esperar `{ straightStep, arcStepDeg }`.
