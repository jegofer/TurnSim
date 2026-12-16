# 04. Regresiones, nuevos hallazgos y limitaciones pendientes

## 1. Clasificación rigurosa de hallazgos

Siguiendo el apartado 6 del pliego de auditoría, se separan de forma estricta tres categorías distintas:

1. **Defectos reales y regresiones (`NF-01` a `NF-07`)** identificados de forma independiente sobre el commit candidato `8ec7a4ac877831d4d7c78b29bc026e239ad8c66e`, documentando causa en código, evidencia cuantitativa, gravedad y solución técnica concreta.
2. **Mejoras arquitectónicas o estéticas opcionales** que no comprometen la fiabilidad numérica ni geométrica de los resultados.
3. **Limitaciones matemáticas y físicas inherentes** al modelo cinemático plano de baja velocidad.

No se ha detectado ningún defecto nuevo ni regresión de severidad **Crítica**. Se han detectado **una regresión de severidad Media** en compatibilidad CAD (`NF-02`), **dos defectos residuales de severidad Media** (`NF-01` y `NF-03`) y **cuatro defectos residuales de severidad Media-Baja o Baja** (`NF-04` a `NF-07`).

---

## 2. Regresiones y defectos reales detectados (`NF-01` a `NF-07`)

### `NF-01` — Saturación terminal espuria del volante en los últimos centímetros de *splines* suaves en marcha atrás

- **Tipo y gravedad:** Defecto residual en controlador de marcha atrás (`C-09` parcial) · **Gravedad: Media**.
- **Localización exacta:** [kinematics.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1519-L1525) y [kinematics.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1563-L1583).
- **Causa raíz:** `findReverseLookahead` busca sobre el array finito `splineSamples` un punto cuya proyección trasera supere `lookDist = max(4.0, 0.7 * Lt)` (`~5,39 m`). Cuando el semirremolque se encuentra a menos de `5,39 m` del final de la maniobra, el bucle alcanza `idx = splineSamples.length - 1` y devuelve siempre el último punto `(x_fin, y_fin)`. Si el semirremolque llega al tramo final con un pequeño error lateral estacionario (por ejemplo, `0,33 m`), a medida que la distancia longitudinal `projBack` desciende desde `1,0 m` hasta el umbral `0,25 m` de la línea `1567`, el ángulo `Math.atan2(dyLook, dxLook)` crece bruscamente hasta `~50°`, saturando el volante a tope (`39,5°`) en los últimos `0,15 m` y activando `exceedsMaxSteer = true` (`summary.anySteerExceeded = true`).
- **Evidencia reproducible (`PI-04`, `reverseSplineGentleDockS`):** En una maniobra de atraque suave en S de `48,15 m` de longitud y solo `3,0 m` de desplazamiento lateral con `renault_t_4x2_sko`, el ángulo máximo de dirección durante los primeros `45,0 m` (`900` estados) es de tan solo `9,75°`. Sin embargo, entre `47,35 m` y `48,15 m`, el volante sube de `15,29°` a `39,50°` y activa `exceedsMaxSteer: true` en los tres últimos estados (`964`, `965` y `966`), lo que obliga a `evaluateObstacleInterferences` a declarar toda la maniobra `NOT_EVALUABLE` (rechazo falso conservador).
- **Propuesta de solución:** Cuando `findReverseLookahead` alcance el último elemento `sLast = splineSamples[last]` con `proj < lookDist`, extrapolar virtualmente el punto de mira la distancia restante `(lookDist - proj)` a lo largo de la tangente final de retroceso de la curva (`normalizeAngle(sLast.headingRad + Math.PI)`), evitando el colapso del denominador geométrico de `atan2`.

---

### `NF-02` — Declaración de cabecera DXF `$ACADVER = AC1015` sobre entidades `POLYLINE / VERTEX` en formato R12 sin marcas de subclase

- **Tipo y gravedad:** **Regresión de compatibilidad CAD** introducida en Fase 4 al resolver `C-15` · **Gravedad: Media**.
- **Localización exacta:** [exporters.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/export/exporters.js#L491-L508) y [exporters.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/export/exporters.js#L608-L626).
- **Causa raíz:** En `87bf103`, `generateDXFContent` omitía la sección `HEADER`, por lo que los programas CAD interpretaban el archivo en modo heredado DXF R12 (`AC1009`), donde las entidades `POLYLINE`, `VERTEX`, `SEQEND` y `TEXT` no llevan identificador hexadecimal (`5`) ni marcadores de subclase ObjectARX (`100 / AcDbEntity`, `100 / AcDb2dPolyline`). Al añadir la cabecera en Fase 4 para incluir `$INSUNITS = 6`, se escribió `$ACADVER = AC1015` (AutoCAD 2000) con una sección `TABLES` vacía y manteniendo intacta la escritura de entidades R12 sin códigos `5` ni `100`. Según la especificación oficial DXF de Autodesk para `AC1015`, el comando `DXFIN` / `OPEN` de AutoCAD y Civil 3D exige identificadores `5`, subclases `100` y diccionario raíz `OBJECTS`, descartando el dibujo si faltan.
- **Evidencia reproducible (`bundleAndExportsVerification`):** `dxfHasAc1015Header: true`, `dxfHasHeaderInsunits6: true` y `dxfHasSubclassMarkers100: false`. El importador propio `parseDXF` recupera las `102` entidades sin pérdida y visores tolerantes (`QGIS/GDAL`, `LibreCAD`) leen las coordenadas correctamente, pero la estructura incumple la gramática estricta `AC1015` de Autodesk.
- **Propuesta de solución:** Cambiar `$ACADVER` a `AC1009` (manteniendo `$INSUNITS = 6` como variable opcional ignorada sin error en R12 y leída por importadores modernos) o bien emitir `LWPOLYLINE` conforme a `AC1015` completo incluyendo handles `5`, subclases `100`, tablas mínimas (`LTYPE`, `LAYER`, `STYLE`, `BLOCK_RECORD`) y sección `OBJECTS`.

---

### `NF-03` — `evaluateEURegulation1230Maneuverability` no comprueba el límite mecánico de dirección en vehículos personalizados

- **Tipo y gravedad:** Defecto residual en función de homologación (`C-01` parcial) · **Gravedad: Media**.
- **Localización exacta:** [collisions.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L1195-L1262).
- **Causa raíz:** La función calcula geométricamente `Rref` para inscribir el vértice delantero exterior en `12,50 m` y ejecuta `simulateManeuver` con un segmento `arc` referenciado a `rear_axle` (que registra `exceedsMaxSteer: true` pero no limita el radio físico a `Lwb / tan(maxSteerRad)`). En la línea `1261`, `compliant` se evalúa como `rOuterPass && rInnerPass && tailSwingPass`, omitiendo `!sim.summary.anySteerExceeded`.
- **Evidencia reproducible (`N01_eu1230IgnoresMaxSteerLimit`):** En los 18 vehículos del catálogo oficial no produce ningún falso positivo (`0/18`) porque todos disponen de `maxSteerAngleDeg >= steerAngleEquivDeg`. En cambio, al clonar `daf_xf_4x2_eu` y fijar un tope mecánico restringido `maxSteerAngleDeg = 18,0°` (inferior a los `20,61°` necesarios para describir `Rref = 10,1057 m`), la función devuelve `compliant: true`.
- **Propuesta de solución:** Añadir `const steerPass = !sim.summary.anySteerExceeded;` en [collisions.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L1261), incluir `steerPass` en `compliant = rOuterPass && rInnerPass && tailSwingPass && steerPass` y exponer `steerPass` en el objeto devuelto.

---

### `NF-04` — Salto espacial de reenganche tras saturación de dirección en curvas *spline* en avance físicamente inviables

- **Tipo y gravedad:** Defecto cinemático residual fuera del dominio factible (`C-08` parcial) · **Gravedad: Media-Baja**.
- **Localización exacta:** [kinematics.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1643-L1703).
- **Causa raíz:** Cuando una *spline* en avance contiene un giro de radio inferior al mínimo mecánico ($R < R_{\min}$), la rama saturada avanza correctamente sobre el arco de radio mínimo y el vehículo se separa varios metros de las muestras `(s1.x, s1.y)`. Sin embargo: (a) en modo `rear_axle`, en cuanto la *spline* recupera baja curvatura (`|rawSteerAngleRad| <= maxSteerRad`, línea `1679`), las líneas `1680-1682` asignan directamente `x = s1.x; y = s1.y`, teletransportando la tractora de vuelta a la curva; (b) en modo `front_axle`, `frontStep = Math.hypot(s1.x - currentFx, s1.y - currentFy)` (línea `1643`) mide la cuerda acumulada de desvío en lugar del paso `stepAbs`, provocando un giro brusco y un salto al reenganchar.
- **Evidencia reproducible (`N02_saturatedSplineRecovery_*`):** Sobre un cambio de sentido de $R = 2,5\text{ m}$ seguido de recta a paso nominal `0,15 m`, el salto máximo en un único paso alcanza `1,7599 m` en `rear_axle` (paso `71`) y `6,9573 m` en `front_axle` (paso `124`). En ambos casos `anySteerExceeded` vale `true` y el evaluador de colisiones bloquea la aprobación (`NOT_EVALUABLE` / `COLLISION`), por lo que no genera falsos dictámenes de viabilidad, pero deforma la envolvente mostrada.
- **Propuesta de solución:** Una vez producida una desviación respecto a `s1` (`hypot(ref - s1) > 2 * stepAbs`), guiar la recuperación en lazo cerrado con avance `stepAbs` constante (tipo Pure Pursuit limitado por `maxSteerRad`) en lugar de reasignar `(s1.x, s1.y)` o usar `frontStep` no acotado.

---

### `NF-05` — Desfase longitudinal de `+0,655 m` en cajas OBB y malla 3D al activar manualmente eje autodireccional pasivo

- **Tipo y gravedad:** Inconsistencia entre módulos en opción avanzada (`C-13` parcial) · **Gravedad: Baja-Media**.
- **Localización exacta:** [envelope.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L12-L35), [envelope.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L155-L161) y [viewer3d.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/view3d/viewer3d.js#L1240-L1270).
- **Causa raíz:** En Fase 2 se corrigió `computeBodyPolygon` para usar `lFront = lEff + frontOverhang` y `lRear = (wheelbase - lEff) + rearOverhang`, manteniendo la caja anclada al *kingpin* cuando `lEff !== wheelbase`. Sin embargo, `createOBB` en `envelope.js` (empleada para las secciones transversales `maxSweptWidthM` y `leftBoundary/rightBoundary`) y `_rebuildVehicleMeshes` en `viewer3d.js` siguen sumando `segment.wheelbase + segment.frontOverhang` desde la posición del eje equivalente `(tx, ty)`.
- **Evidencia reproducible (`N03_selfSteeringOBBAnd3DShift`):** Ninguno de los 18 vehículos por defecto del catálogo activa `hasSelfSteeringAxle` ni `applyTireScrubCorrection`, por lo que en todo el catálogo `lEff === wheelbase` y el error es `0,0000 m`. Al habilitar `hasSelfSteeringAxle: true` sobre `daf_xf_4x2_eu`, el frente del polígono 2D/Clipper/colisiones permanece exacto en `x = 2,1400 m` (`0,540 + 1,600`), mientras que el frente del OBB y de la malla 3D se desplaza a `x = 2,7950 m` (`+0,6550 m`).
- **Propuesta de solución:** Pasar `computeEffectiveTrailerWheelbase(defJ)` a `createOBB` y utilizar `lEff` para calcular `bodyCenterRelX` y la posición del equipo frigorífico en `viewer3d.js`.

---

### `NF-06` — Omisión de autocolisión entre remolques cuando se invoca `evaluateObstacleInterferences` con `states[]` crudo sin `options.vehicle`

- **Tipo y gravedad:** Condición de contorno en API interna (`C-05` parcial) · **Gravedad: Baja**.
- **Localización exacta:** [collisions.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/collisions.js#L858-L948).
- **Causa raíz:** El bucle de comprobación de intersección `polygonToGeometryDistance(s.trailers[j].polygon, s.trailers[j+1].polygon)` (líneas `913-946`) no necesita datos de la tractora `tvCab`, pero se encuentra anidado dentro del bloque `if (tvCab && nStates > 0)` (línea `859`).
- **Evidencia reproducible (`N04_rawStatesSelfCollisionBypass`):** En plegado marcha atrás de `ems_megatruck_2525`, `evaluateObstacleInterferences(states, [], { vehicle })` devuelve `COLLISION` (`hasSelfCol: true`), mientras que `evaluateObstacleInterferences(states, [])` devuelve `NOT_EVALUABLE` (`hasSelfCol: false`). En la aplicación web y en el Web Worker siempre se pasa `simResult` u `options.vehicle`.
- **Propuesta de solución:** Extraer el bloque `if (s.trailers && s.trailers.length > 1)` fuera de `if (tvCab && nStates > 0)` para que se ejecute siempre que `nStates > 0`.

---

### `NF-07` — Inconsistencias menores residuales en fallback de clotoide, huellas DXF multicuerpo y exportación SVG

- **Tipo y gravedad:** Defectos menores de borde e higiene de exportación · **Gravedad: Baja**.
- **Detalle y evidencia reproducible:**
  1. **Signo positivo en fallback de `hitchOffset` en clotoides (`N05_clothoidMissingHitchOffsetFallback`):** En [kinematics.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1179), `L1396` y `L1428`, la expresión `td.def.hitchOffset !== undefined ? td.def.hitchOffset : (td.def.rearOverhang || 0)` conserva signo positivo, a diferencia de `-(td.def.rearOverhang || 0)` aplicado en `init`, `straight`, `arc` y Pure Pursuit. No afecta a ningún vehículo del catálogo (todos definen `hitchOffset`), pero provoca un salto de `5,70 m` en el paso 1 de una clotoide si un JSON externo multicuerpo omite `hitchOffset`.
  2. **Duplicación de 2 polilíneas de neumáticos en DXF multicuerpo (`N06_duplicateSecondaryAndTrailer2WheelTrace`):** [envelope.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L904-L914) rellena tanto `secondary_left/right` como `trailer_2_left/right` con idénticas coordenadas, generando `10` entidades `POLYLINE` en `0_HUELLA_NEUMATICO` en lugar de `8` para vehículos de dos remolques.
  3. **Omisión de `referenceAxes` en el botón `#btn-export-svg`:** En [app.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/app.js#L1990-L1996), la llamada a `generateSVGDiagram` no pasa `{ referenceAxes: this.referenceAxes }` como sexto argumento (sí se pasa en DXF y en el informe técnico HTML).
  4. **Huecos interiores en islas desconectadas secundarias:** En [envelope.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L527), `envelopeHoles` extrae únicamente `exPolygons[0].holes`.

---

## 3. Mejoras opcionales (no computables como defectos de fiabilidad)

- **`H-25` (ángulo diferencial Ackermann en mallas visuales de ruedas 2D/3D):** Representación cosmética de las ruedas delanteras con el ángulo central equivalente $\delta$; carece de efecto sobre ecuaciones cinemáticas, envolventes o distancias a obstáculos.
- **`H-28` (plantilla de compilación en `build_standalone_html.mjs`):** El script sobrescribe `web/index.html` con el paquete autónomo para mantener idénticos los cinco archivos HTML del repositorio (`1.477.220` bytes). Es una decisión de distribución válida que solo afecta a la comodidad de edición modular.
- **Unificación del diccionario local en `scripts/test_normativa_espanola.mjs` (`H-30`):** Script auxiliar de validación que mantiene sus propias constantes y una tolerancia amplia en su línea 138, sin formar parte del motor en producción.

---

## 4. Rendimiento y estabilidad en ejecución

La extracción de `computeSweptCrossSections` en [envelope.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L396-L464) ha eliminado por completo la inestabilidad no determinista del compilador JIT de V8 observada antes del cierre de la Fase 5 en `TEST-45` (`15/15` ejecuciones consecutivas estables con `maxSweptWidthM = 5,009 m`, tiempo completo `~175–235 ms` y modo vista previa `~21–27 ms` para `1.741` estados con margen de seguridad y evaluación de obstáculos). No se aprecian degradaciones de rendimiento ni fugas de memoria en el cliente de Web Worker.
