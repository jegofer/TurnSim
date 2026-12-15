# 07. Validación de detección de colisiones (Fase F)

Las pruebas de detección de interferencias (`EXP-14`, `EXP-15` y `COL-01` a `COL-12`) contrastan las funciones de [collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js) frente a intersecciones y distancias calculadas independientemente en `Shapely 2.2.0`.

## 1. Bordillos circulares y `polygonToArcDistance` (`H-01`, `EXP-15`, `COL-01..05`)

La incorporación de la intersección cuadrática segmento-circunferencia, `isFullCircle`, `wrap2Pi` y `pointInPolygon` ([collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L256-L348)) resuelve los falsos negativos graves de la versión anterior, aunque presenta dos defectos nuevos o residuales en casos límite:

| Prueba | Escenario geométrico | TurnSim (`dist` / `intersects`) | Shapely 2.2.0 (`dist` / `intersects`) | Resultado |
| :--- | :--- | :---: | :---: | :--- |
| `EXP-15` (escenario completo) | Camión frente a arco secante, arco interior y muro tangencial | `0.0 / true` en los 3 obstáculos | `0.0 / true` | **SUPERADO** (antes `1.740 m` / `false`) |
| `COL01_singleSecant` | Caja corta arco `R=5`, `[-80°, 80°]` en un borde | `0.0 / true` | `0.0 / true` | **SUPERADO** |
| `COL01_doubleSecant` | Caja corta dos veces arco `R=5`, `[-80°, 80°]` | `0.0 / true` | `0.0 / true` | **SUPERADO** |
| `COL02_tangential` | Caja tangente exacta en `(20, 0)` | `0.0 / true` | `1.2e-5 / false` *(discretización arco en Python)* | **SUPERADO** (exacto analítico) |
| `COL03_arc360_insidePoly` | Arco completo `360°`, `R=0.8` dentro de caja | `0.0 / true` | `0.0 / true` | **SUPERADO** |
| `COL04_crossZero` | Arco cruzando `0°` (`340°..380°`) con corte | `0.0 / true` | `0.0 / true` | **SUPERADO** |
| `COL04_negAngles` | Arco con ángulos negativos (`-120°..-60°`) con corte | `0.0 / true` | `0.0 / true` | **SUPERADO** |
| `COL05_outsideExact3m` | Caja exterior a `3.000 m` del arco | `3.0 / false` | `3.000012 / false` | **SUPERADO** |
| `COL03_polyInsideCircle` | Caja `[14, 16] x [-1, 1]` dentro de círculo `R=5` (`[0, 360°]`) | **`4.0 / false`** | **`3.585775 / false`** | **FALLO MÉTRICO** (`err = 0.414 m`) |
| Caso interior `R=10` | Caja `[0, 9.5] x [-3, 3]` dentro de círculo `R=10` (`[-45°, 45°]`) | **`0.500 / false`** | `0.0376 / false` *(esquinas `[9.5, ±3]`)* | **FALLO MÉTRICO** (falso `CLEAR` con margen `0.30 m`) |
| Caso cruce `0/2π` (`midAngle`) | Arco `350°..10°` frente a caja en `180°` (`[-12, -8] x [-1, 1]`) | **`0.0 / true`** | `20.0 / false` (opuesto al arco) | **FALSO POSITIVO CRÍTICO** |

**Causa raíz de los dos fallos detectados en `polygonToArcDistance`:**

1. En las líneas `326-336`, la distancia al arco desde el interior solo evalúa la proyección ortogonal `pointToSeg(cx, cy, p1, p2)` (`|resC.dist - radius|`), ignorando la distancia radial `|hypot(vx - cx, vy - cy) - radius|` de los vértices `poly[i]`. Cuando un polígono se encuentra dentro del círculo de radio $R$, los puntos más cercanos a la circunferencia son siempre los vértices, nunca la proyección perpendicular de la arista (`0.500 m` frente a `0.0376 m` reales).
2. En la línea `341`, `const midAngle = 0.5 * (startAngleRad + endAngleRad)` falla cuando el intervalo cruza la discontinuidad `0 / 2π` (`350°` a `10°`), situando `pMid` a `180°` en el lado opuesto al arco y provocando falsos positivos (`intersects: true`) si el polígono contiene ese punto externo al arco. Además, si `endAngleRad < startAngleRad` (p. ej. `90° -> 0°`), `isAngleOnArc` evalúa el arco complementario mientras `getObstacleVertices` dibuja el intervalo directo.

## 2. Detección continua CCD, márgenes y precedencia (`EXP-14`, `COL-06`, `COL-07`, `COL-10`, `COL-12`, `STR-06`)

- **CCD sin tunelado (`COL-06`):** Al colocar un poste circular fino de radio `0.05 m` en `x = 4.4 m`, en el hueco discreto entre el paso 0 (`x = 0`, defensa delantera en `x = 3.80 m`) y el paso 1 (`x = 6.0`, trasera en `x = 5.05 m`), el evaluador detecta exactamente **`COLLISION` (`minDistanceM = 0`, `stepIndex = 0`, `pointOnVehicle = [4.4, 0]`)** gracias a las cápsulas convexas entre estados consecutivos.
- **Márgenes de seguridad y contactos tangenciales (`EXP-14`, `COL-07`, `STR-06`):** Con margen `0.30 m`, un obstáculo a `0.300 m` reporta `CLEAR` (`minClearanceM = 0.30`), un obstáculo a `0.290 m` reporta `MARGIN_VIOLATION` (`minClearanceM = 0.29`), y a `1 mm` (`STR-06`) reporta `MARGIN_VIOLATION` (`minDistanceM = 0.001`). La poda AABB segmento-segmento (`H-21`) quedó corregida en [collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L189-L190).
- **Precedencia de estados (`H-22`, `COL-10`):** En `COL-10`, al combinar `kinematicInvalid` con un obstáculo próximo dentro del margen, `globalStatus` reporta `COLLISION` porque la maniobra analizada (`EXP-13` con `states[0]` sobre `x=0`) intersecta inicialmente el obstáculo en `x=0`. Sin embargo, la inspección de código confirma que si se pasa `states[]` sin `.summary` cuando no existe intersección directa (`kinematicInvalid + MARGIN_VIOLATION`), `collisions.js:450-456` no recorre `states[]` buscando `exceedsMaxSteer || exceedsMaxArticulation`, y a nivel de cada obstáculo (`761-766`) `MARGIN_VIOLATION` sigue precediendo a `NOT_EVALUABLE`.
- **Obstáculos abiertos (`H-31`, `COL-12`):** Un obstáculo con `type: "boundary"` paralelo en `y = 2.0` (`vertices: [[0, 2], [20, 2], [20, 5], [0, 5]]`) retorna correctamente `CLEAR` (`0.725 m`) en `collisions.js:515`, pero los visores 2D/3D y los exportadores DXF/SVG continúan cerrando la arista `[0, 5] -> [0, 2]` al no compartir predicado de apertura.

## 3. Autocolisión cabina-semirremolque (`H-15`, `COL-08`, `COL-09`)

El bloque `selfCollision` añadido en [collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L796-L839) **no es operativo en condiciones reales** debido a un error de interfaz entre módulos:

1. `collisions.js:799-801` lee las propiedades `tvCab.wheelbase`, `tvCab.frontOverhang` y `tvCab.width`. Sin embargo, `simulateManeuver` no incluye el objeto `vehicle` en su retorno (por lo que al llamarse sobre su salida directa `selfCollision` jamás se ejecuta), y `buildCompleteSimulationResult` ([envelope.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L928-L934)) empaqueta `vehicle.tractor` con las claves **`wb`, `fo`, `ro`, `w`**.
2. En la comprobación directa sobre un vehículo corto (`wb = 3.0 m, fo = 1.0 m`, semirremolque `fo = 2.0 m` a `75°`), `evaluateObstacleInterferences` usó los respaldos fijos `3.8 / 1.4 / 2.55` y devolvió `selfCollision: undefined`.
3. Tampoco evalúa interferencia entre `trailers[0]` y `trailers[1]` ni considera márgenes de seguridad frente al mamparo frontal del semirremolque, y el umbral `Math.abs(artic) <= 50°` excluye geometrías cortas que puedan contactar por debajo de `50°`. En `COL-08` (`deg_55`..`deg_110`) y `COL-09` (`RT_tightRevTurn` y `EMS_tightRevTurn`), `selfCollision` devolvió `null` en todos los casos, incluso cuando en `RT_tightRevTurn` la caja trasera y la tractora se solaparon `11.258 m²` en Shapely.

## 4. Ensayo normativo UE 1230/2012 (`H-16`, `COL-11`)

La corrección en [collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L1103-L1117) resuelve la firma hacia `simulateManeuver` y la iteración sobre `s.trailers`: al variar `stepSizeM` en `renault_t_4x2_sko` entre `0.20 m`, `0.05 m` y `0.02 m`, `statesCount` escala correctamente a `1081`, `1906` y `4764` estados (`rOuter = 12.5 m`, `rInner = 6.7419 m`, `tailSwing = 0.4251 m`, `compliant: true`). En `ems_megatruck_2525`, el ensayo evalúa ambos remolques y dicta `compliant: false` con `rInner = 4.5862 m < 5.30 m`.
