# 01. Resumen ejecutivo de la auditoría técnica integral de TurnSim

## 1. Propósito, alcance y metodología

Esta auditoría evalúa el rigor matemático, la validez cinemática, la precisión numérica, la geometría computacional de barrido y colisiones, la coherencia dimensional del catálogo de vehículos, la fidelidad visual en 2D y 3D y la arquitectura de software de TurnSim (`/home/jesus/Documentos/GIT/TurnSim`, repositorio `https://github.com/jegofer/TurnSim`).

El trabajo se ejecutó mediante una arquitectura coordinada de dirección técnica y nueve agentes especializados de investigación (`Agente 1` a `Agente 9`), en modo estricto de solo lectura sobre el código fuente original. Ningún archivo del proyecto fue alterado. Todas las conclusiones se respaldan en la inspección directa del código fuente, en ensayos reproducibles desarrollados de forma independiente en Python (NumPy 2.5.4 y Shapely 2.2.0) y Node.js (`AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/`), y en la verificación experimental de los 18 escenarios obligatorios (`EXP-01` a `EXP-18`).

## 2. Respuesta a la pregunta fundamental de ingeniería

> **Pregunta fundamental:** ¿Podría un ingeniero utilizar los resultados de TurnSim para estudiar la viabilidad geométrica de una maniobra real de un vehículo pesado articulado sin que errores del simulador induzcan a conclusiones incorrectas?

**Respuesta fundamentada: NO de forma general e incondicional.** En la versión auditada coexisten dos realidades técnicas contrapuestas:

1. **Núcleo cinemático directo altamente riguroso:** Cuando se simulan vehículos rígidos o conjuntos simples tractor-semirremolque sobre tramos geométricos paramétricos (`straight`, `arc`, `clothoid`) o en avance por *spline* (`rear_axle`), la integración de la tractriz mediante `updateTrailerArcRK4` y `updateTrailerRK4`, el cálculo de polígonos rígidos OBB y las uniones booleanas mediante el algoritmo de Vatti (Clipper) presentan errores numéricos despreciables para ingeniería vial (orden de $10^{-11}\text{ m}$ a $10^{-5}\text{ m}$ en trayectorias y $\sim 0.002\text{–}0.09\text{ m}^2$ de subestimación marginal en envolventes cortas).
2. **Fallos críticos capaces de aprobar maniobras físicamente inviables:** Se han demostrado cinco errores de gravedad `CRÍTICO` (además de múltiples errores `ALTO`) que pueden inducir a un técnico a dar por viable una maniobra imposible o con colisión en obra real:
   - El trazado interactivo mediante *spline* en marcha atrás (`kinematics.js:1258-1415`) utiliza una heurística *trailer-first* que fuerza al semirremolque sobre la línea deseada mientras desliza lateralmente la tractora (deslizamiento lateral espurio medido de hasta el **87,8 %** en `EXP-11` y el **99,997 %** en `EXP-18`), satura la dirección en $\pm\delta_{\max}$ sin activar el indicador `exceedsMaxSteer`, limita artificialmente la articulación al $82\,\%$ de su máximo ocultando el *jackknifing* y produce teletransportes instantáneos de pose en cúspides mayores de $105^\circ$ (salto de `0,6617 m` en el eje del semirremolque en `EXP-18`).
   - La función de colisión contra bordillos curvos `polygonToArcDistance` (`collisions.js:256-310`) omite la intersección segmento-círculo y el test de inclusión `pointInPolygon`, generando **falsos negativos críticos**: un semirremolque que corta secantemente un bordillo en arco recibe una holgura libre de `1,740 m` (`intersects: false`) cuando la distancia real es `0,000 m` (`EXP-15`).
   - El perfil `ems_megatruck_2525` (`vehicles.js:792`) define un signo positivo invertido (`hitchOffset: +4.100`) que sitúa la segunda quinta rueda por delante del trídem y encastra físicamente el segundo semirremolque dentro del primero (`16,55 m` de longitud acoplada real frente a `25,25 m` declarados). Además, los visores 2D y 3D y los exportadores DXF/SVG omiten por completo el segundo remolque (`trailers[1]`).
   - En vehículos combinados de 2 unidades en visor 3D (`road_train_1875`), la malla de la caja trasera se dibuja sobre el pivote de la lanza (`trailers[0]`) y se descarta la caja secundaria.
   - En *splines* con cambios bruscos de tangente (vértices a $90^\circ$ en PCHIP 1D independiente por coordenadas), las derivadas colapsan a tangente nula, provocando discontinuidades angulares instantáneas en vehículos reales (`EXP-18`).

## 3. Valoración global

**Dictamen global:** **VALIDADO CON LIMITACIONES** (no validado para uso general sin restricciones).

| Ámbito de aplicación | Estado de validación | Condiciones e hipótesis de validez |
| :--- | :--- | :--- |
| Vehículos rígidos y tractor-semirremolque simple en avance (`straight`, `arc`, `clothoid`, `fillet`) con obstáculos poligonales o circulares | **Validado para el ámbito especificado** | Paso $\Delta s \le 0{,}05\text{ m}$ y $\Delta\theta \le 0{,}5^\circ$, número de cápsulas $\le 300$, sin obstáculos tipo `arc_curb` secantes ni saturación silenciosa en `front_axle`. |
| Maniobras marcha atrás sobre geometrías exactas (`straight`, `arc`, `fillet` directo con RK4) | **Validado parcialmente** | Cinemática exacta comprobada frente a solución analítica ($\Delta\gamma \le 2\times 10^{-9\circ}$), pero carece de comprobación geométrica de autocolisión tractor-semirremolque al superar $|\gamma_{\max}|$. |
| Maniobras marcha atrás trazadas por *spline* CAD (`buildSegmentsFromSplineWaypoints` con `dir = -1`) | **No validado** | Invalidado por deslizamiento lateral no holónomo de la tractora, ocultación de saturación de dirección y *jackknifing*, y saltos en cúspides. |
| Conjuntos multicuerpo de más de un remolque (`road_train_1875`, `ems_megatruck_2525`) | **No validado** | Invalidado por telescopaje geométrico del megacamión EMS, omisión de `trailers[1]` en 2D/3D/DXF/SVG/validación y orden numérico degradado ($p=2$) desde `j >= 1`. |
| Detección de interferencias con bordillos en arco (`arc_curb`) y autocolisiones | **No validado** | Invalidado por falsos negativos secantes e interiores en `polygonToArcDistance` y ausencia de colisión interna tractor-cabina frente a esquina del semirremolque. |

## 4. Respuestas fundamentadas a las 12 preguntas de la auditoría (Sección 13)

1. **¿Las ecuaciones implementadas representan correctamente el movimiento de una tractora y un semirremolque?**  
   Sí en el integrador directo RK4 de la tractriz (`updateTrailerArcRK4` y `updateTrailerRK4` con `h > 0` o `h < 0`), que reproduce el modelo bicicleta con dirección Ackermann equivalente ($R_{\text{rear}} = L/\tan\delta$) y la evolución angular exacta del semirremolque enganchado a la quinta rueda. No en la rama heurística *trailer-first* de *splines* en retroceso ni en los remolques secundarios `trailers[j]` cuando existe telescopaje por configuración de enganche (`ems_megatruck_2525`).

2. **¿La integración RK4 está correctamente implementada y ofrece precisión suficiente?**  
   `updateTrailerArcRK4` implementa correctamente las etapas $k_1\dots k_4$ evaluando el movimiento exacto del *kingpin* sobre arco circular, logrando orden empírico de convergencia $p \approx 4{,}05$ y errores de $10^{-11}\text{ m}$ frente a una referencia independiente con $\Delta s = 2\text{ mm}$. En cambio, `updateTrailerRK4` (usado en clotoides, *splines* y segundo remolque `j >= 1`) asume movimiento rectilíneo cordal del enganche dentro del paso, reduciendo la convergencia global a orden $p = 2{,}00$ (error típico $\sim 2\times 10^{-5}\text{ m}$ en clotoides con $\Delta s = 0{,}05\text{ m}$), suficiente para trazados suaves siempre que el paso no se eleve ni se superen 300 cápsulas en la envolvente.

3. **¿La articulación mediante quinta rueda reproduce el comportamiento geométrico real?**  
   Para el primer semirremolque en modo directo, sí: la distancia entre el pivote de la quinta rueda y el eje efectivo del semirremolque se conserva en todo instante con error de precisión máquina ($\le 7{,}1\times 10^{-15}\text{ m}$). Existen dos excepciones: el error de signo de `hitchOffset = +4.100` en `ems_megatruck_2525` (B-Double invertido hacia delante) y el desplazamiento longitudinal del polígono de carrocería respecto al *kingpin* cuando se activa `passiveSteeringLastAxle` o `isRigidGroup` en `computeEffectiveTrailerWheelbase`.

4. **¿Las maniobras en marcha atrás son matemáticamente coherentes?**  
   Depende estrictamente del modo de entrada. Las maniobras marcha atrás definidas mediante `straight`, `arc` o `fillet` directo integran la ecuación diferencial de la tractriz con $\mathrm{d}s < 0$ de forma exacta (error $1{,}94\times 10^{-9\circ}$ tras $25\text{ m}$ en `EXP-09`), mostrando la inestabilidad exponencial física del retroceso y la aparición de *jackknifing*. Por el contrario, las maniobras marcha atrás definidas sobre *splines* (`trailer-first`) no son matemáticamente coherentes: inducen desplazamientos laterales transversales a los ejes de la tractora de hasta el $87{,}8\text{–}99{,}9\,\%$ del avance por paso.

5. **¿Las envolventes de barrido representan realmente el espacio ocupado por el vehículo?**  
   Con $\le 300$ estados muestreados, la unión booleana exacta mediante Clipper (algoritmo de Vatti) de las cápsulas convexas de 8 vértices (`convexHull8`) cubre prácticamente la totalidad del barrido, con sobreestimaciones geométricas leves ($+0{,}82\,\%$ a $+1{,}50\,\%$) y subestimaciones secantes minúsculas ($0{,}0022\text{ a }0{,}0912\text{ m}^2$). Sin embargo, si la maniobra supera las 300 cápsulas tras el filtrado angular (`LONG_THINNING_300`), `computeAdaptiveSampledIndices` aplica un diezmado uniforme que alcanza desviaciones del $3{,}70\,\%$ ($+45{,}99\text{ m}^2$ de sobreestimación, $0{,}335\text{ m}^2$ de subestimación y distancia de Hausdorff de `0,298 m`), además de descartar polígonos isla secundarios (`exPolygons[1..k]`).

6. **¿Las huellas de los neumáticos son correctas?**  
   Son precisas en anchura y orientación para ejes individuales y trídem del primer cuerpo, pero están incompletas en tres situaciones: se omiten por completo cuando un semirremolque tiene `axleCount === 2` (por ejemplo, tándem o caja secundaria de tren de carretera), se ignoran todos los ejes del segundo cuerpo `trailers[1]`, y no se exportan al DXF ni se dibujan las huellas traseras de la tractora en el visor 3D.

7. **¿La detección de colisiones es suficientemente robusta?**  
   Es robusta para obstáculos poligonales, polilíneas de contorno y círculos, donde el muestreo continuo CCD por cápsulas evita el tunelado en esquinas. No es suficientemente robusta de forma global por dos defectos graves: el falso negativo demostrado en `polygonToArcDistance` ante cortes secantes o inclusiones interiores (`EXP-15`) y la inexistencia de detección geométrica de autocolisión entre esquina delantera del semirremolque y cabina de la tractora.

8. **¿La representación 2D y 3D corresponde al movimiento calculado?**  
   Para tractoras simples o conjuntos con un único semirremolque sin saturación visual de ángulo Ackermann ni diferimiento entre pestañas, sí: la rigidez poligonal coincide en $10^{-15}\text{ m}$ y la transformación 2D a 3D $(x, y) \mapsto (x, z_{\text{elev}}, -y)$ preserva el pivote de la quinta rueda. Para conjuntos multicuerpo (`road_train_1875`, `ems_megatruck_2525`), la correspondencia se rompe por completo al omitir `trailers[1]` en 2D y 3D, colocar la caja errónea sobre el dolly en 3D y diferir actualizaciones de `Viewer3D` en modo 2D.

9. **¿Existen errores que puedan inducir a un técnico a aceptar una maniobra que realmente no es viable?**  
   **Sí.** El falso negativo de `polygonToArcDistance` ante bordillos `arc_curb`, el enmascaramiento de saturación de dirección y *jackknifing* en *splines* marcha atrás (junto al deslizamiento lateral irreal de la tractora), la saturación silenciosa de radio imposible en `front_axle` sin activar `exceedsMaxSteer`, la falta de límite de giro en *splines* en avance `rear_axle` y el acortamiento artificial de `ems_megatruck_2525` a `16,55 m` pueden hacer que una maniobra inviable figure como libre de interferencias o dentro de los límites mecánicos.

10. **¿Qué modificaciones son necesarias para alcanzar una fiabilidad técnica adecuada?**  
    Se requiere un plan estructurado por prioridades descrito en [10_PLAN_DE_CORRECCION.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/10_PLAN_DE_CORRECCION.md): (1) corregir `polygonToArcDistance` añadiendo intersección exacta segmento-círculo y `pointInPolygon`; (2) reemplazar la cinemática *trailer-first* marcha atrás por un controlador de seguimiento de camino no holónomo que avance el sistema por la ODE exacta del conjunto (`LQR` o *lookahead* inverso con signo de saturación explícito); (3) corregir `hitchOffset` en `ems_megatruck_2525`, propagar `trailers[]` en `vehicles.js`, `viewer2d.js`, `viewer3d.js` y `exporters.js`; (4) propagar las advertencias de saturación real de dirección sin silenciamiento y las de PCHIP parametrizado por longitud de arco; y (5) sustituir el diezmado uniforme de envolventes por subdivisión adaptativa con tolerancia sagital garantizada.

11. **¿Qué limitaciones teóricas tiene el modelo actual?**  
    TurnSim implementa exclusivamente un **modelo cinemático de baja velocidad** (hipótesis de rodadura pura sin deslizamiento lateral en ejes equivalentes, neumáticos rígidos e isotrópicos). No modela dinámica vehicular de media o alta velocidad, fuerzas laterales de Pacejka, transferencia longitudinal ni lateral de cargas, vuelco por aceleración centrífuga, comba o elasticidad de suspensión, fricción de neumático sobre calzada húmeda o pendiente transversal (peralte), ni arrastre diferencial real de ejes múltiples mediante modelo dinámico de neumático-pavimento.

12. **¿Qué nivel de confianza puede atribuirse a los resultados y bajo qué condiciones?**  
    Confianza **alta** en el núcleo geométrico-cinemático básico (tractriz RK4 de 1 remolque y uniones Clipper $\le 300$ cápsulas sobre trayectorias paramétricas limpias sin obstáculos `arc_curb`). Confianza **baja o nula** en *splines* marcha atrás (`trailer-first`), configuraciones multicuerpo `nTrailers >= 2`, maniobras largas diezmadas por encima de 300 cápsulas y comprobación de bordillos circulares secantes.

## 5. Resumen de hallazgos por gravedad

El catálogo completo con sus 9 campos de trazabilidad figura en [09_HALLAZGOS_Y_PRIORIDADES.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/09_HALLAZGOS_Y_PRIORIDADES.md). En síntesis se consolidan:

- **CRÍTICO (8 hallazgos consolidados):**
  - `H-01`: Falso negativo por corte secante, inclusión interior y colapso $2\pi$ en `polygonToArcDistance` (`collisions.js:256-310`).
  - `H-02`: Violación no holónoma severa (deslizamiento lateral hasta `87,8–99,9 %`), enmascaramiento de *jackknifing* y signo invertido en curvatura efectiva dentro del controlador *trailer-first* de *splines* marcha atrás (`kinematics.js:1258-1415`).
  - `H-03`: Colapso a tangente nula ($C^0$) en PCHIP 1D independiente y teletransporte de pose en cúspides $>105^\circ$ (`kinematics.js:477-498, 1291-1337`).
  - `H-04`: Signo invertido de `hitchOffset` (`+4.100`) en `ems_megatruck_2525`, provocando telescopaje del segundo semirremolque (`vehicles.js:785-809`).
  - `H-05`: Omisión de `vehicle.trailers[]` en `validateVehicleParams` y `computeDerivedVehicleMetrics`, reportando `16,55 m` para el megacamión EMS (`vehicles.js:876-1045`).
  - `H-06`: Omisión de `trailers[1]` en el renderizado 2D, 3D, exportaciones DXF/SVG e informes (`viewer2d.js`, `viewer3d.js`, `exporters.js`).
  - `H-07`: Asignación errónea de malla del tren de carretera (`road_train_1875`) en el visor 3D sobre el dolly (`viewer3d.js:1186-1226`).
  - `H-08`: Cobertura ilusoria en `TEST-29` y `TEST-31` (`tests/test_engine.mjs`), incluyendo argumento en grados enviado a un parámetro en radianes (`90.0` rad).
- **ALTO (12 hallazgos consolidados):** saturación silenciosa de dirección en `front_axle` y *spline* inverso; ausencia de límite de dirección en *spline* `rear_axle` en avance; convergencia degradada a orden $p=2$ en `updateTrailerRK4` y remolques `j >= 1`; error en inicialización de enganches previos para `nTrailers > 1`; diezmado uniforme $>300$ cápsulas en `envelope.js`; descarte de islas `exPolygons[1..k]`; omisión de huellas de neumáticos para `axleCount === 2` y `trailers[1]`; ausencia de detección de autocolisión; parámetro `stepSizeM` ignorado en `evaluateEURegulation1230Maneuverability`; incoherencias entre `maxSteerAngleDeg` y `kerbTurningRadiusDeclared` en 14/18 vehículos junto a déficit de longitud en `coach_bus_15m` y `spain_autobus_rigido_a`; `vehicle?.isRigid` siempre `undefined` en `buildNormativeComplianceSummary` y falso rechazo a frigoríficos ATP (`2,60 m`); condición de carrera en `EngineWorkerClient` y desincronización 2D/3D tras diferimiento.
- **MEDIO (12 hallazgos)** y **BAJO (6 hallazgos)** detallados en los informes sectoriales y consolidados.
