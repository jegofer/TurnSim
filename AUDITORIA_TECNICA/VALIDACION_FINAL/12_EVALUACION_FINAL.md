# 12. Evaluación final y dictamen de validación

## 1. Dictamen global

**Categoría asignada:** **VALIDADO CON LIMITACIONES**

La versión corregida de TurnSim representa un avance técnico significativo frente al código de la auditoría inicial: elimina el deslizamiento lateral espurio del controlador *trailer-first* en *splines* de retroceso de un remolque (`87.80% -> 0.0012%`), corrige el falso negativo secante en bordillos `arc_curb` (`EXP-15`: `1.740 m -> 0.000 m`), restaura la longitud física acoplada de `25.250 m` en `ems_megatruck_2525`, incorpora la integración RK4 acoplada de 4.º orden en clotoides y unidades secundarias (`p ~ 4.00`), suprime el diezmado destructivo de 300 cápsulas en envolventes largas (`0.3352 m² -> 0.0041 m²`), resuelve la paridad multicuerpo en visores 2D/3D y exportaciones DXF/SVG, y corrige el dictamen normativo para vehículos rígidos y frigoríficos ATP (`2.60 m`).

Sin embargo, el software **no puede declararse validado para el ámbito general sin restricciones** debido a errores remanentes de gravedad crítica y alta demostrados de forma reproducible en este ciclo: el descontrol y *jackknifing* no notificado (`±175°`) de remolques secundarios en *splines* de retroceso (`R-01`), la ocultación de *jackknifing* y saturación *bang-bang* en *splines* inversos por la cota `0.65 * maxArticDeg` y la ganancia escalada (`R-03`), el falso positivo de `polygonToArcDistance` en cruces `0/2π` y error métrico en polígonos interiores (`R-02`), la inoperancia de la autocolisión cabina-semirremolque por desajuste de propiedades (`R-05`), el deslizamiento del `47.97%` en *spline* avance `front_axle` saturado (`R-04`) y el salto de inicialización `H-12` en el paso 1 multicuerpo (`8.93%`).

## 2. Evaluación cuantitativa frente a los criterios de aceptación

| Tipo de error | Criterio establecido | Resultados observados | Veredicto |
| :--- | :--- | :--- | :---: |
| **Error matemático / cinemático** | Fidelidad de ecuaciones $R = L/\tan\delta$, tractriz sin deriva ($\eta_{\text{slip}} \le 10^{-3}$) y detección real de límites | Exacto en paramétricos directos (`EXP-02`: `0.000168°`, `EXP-09`: `1.94e-9°`, `REV-02`: `2.09e-9°`). Falla en *spline* avance `front_axle` saturado (`47.97%` slip), `rear_axle` saturado, *spline* retroceso multicuerpo (`±175°` ocultos) y enlace *fillet* `KIN-13` (`15.78 m`) | **PARCIAL** |
| **Error numérico** | Orden RK4 $p \ge 3.8$; error de trayectoria $\le 10^{-3}\text{ m}$ y $\le 0.01^\circ$ en paso estándar | `arc` y `clothoid` (`j=0, 1`) alcanzan $p \approx 4.00$ y `1e-10`–`1e-11 m`. Falla en paso 1 multicuerpo de `straight`/`spline` por bug `H-12` (`8.93%` slip en `KIN-11`) y mantiene orden $p=2$ en *spline* avance | **PARCIAL** |
| **Error geométrico** | Área envolvente $\le 2.0\%$, subestimación $\le 0.15\text{ m}^2$, Hausdorff $\le 0.05\text{ m}$; colisiones sin falsos negativos ni positivos y precisión $\le 10^{-6}\text{ m}$ | Área (`0.82%`–`1.96%`) y subestimación (`0.0022`–`0.0912 m²`) cumplen, pero Hausdorff oscila entre `0.056` y `0.103 m`. `COL-01..07` superados salvo polígono interior al círculo (`0.50 vs 0.0376 m`), falso positivo `midAngle` (`0/2π`), `H-15` inoperante, `14/18` ángulos $\delta_{\max}$ y solape EMS `3.57 m²` | **PARCIAL** |
| **Error visual (2D y 3D)** | Correspondencia métrica $\le 10^{-4}\text{ m}$, paridad multicuerpo y sincronización temporal sin errores WebGL | Rigidez medida $\le 7.11\times 10^{-15}\text{ m}$; paridad multicuerpo verificada en `2D+3D` en vivo sin errores de consola; persisten solape inferior a `1440x900`, texto `undefined` en ficha EMS/RT, falta de llamada a `_drawInterferenceVectors` y ausencia de Ackermann | **ACEPTABLE CON RESERVAS** |
| **Error de integración** | Escala `1:1` en DXF/SVG, dictamen normativo correcto, construcción aislada limpia y compatibilidad entre versiones | DXF (`0.0 m` error en envolvente, capa `0_HUELLA_NEUMATICO`), SVG y normativa `H-18` verificados; persisten sobrescritura `web/index.html` (`H-28`), pérdida de `originOffset` DXF en UI y `TypeError` en informe HTML con rígidos | **PARCIAL** |

## 3. Desglose expreso requerido

### 3.1. Errores solucionados y verificados (`6` totales + parciales sustanciales)

- **Solucionados completamente (`6`):** `H-07` (malla diferenciada de *dolly* y caja en 3D para `road_train_1875`), `H-08` (`TEST-29` y `TEST-31` con unidades en radianes y cortes secantes), `H-16` (`stepSizeM` efectivo en UE 1230/2012), `H-18` (`isRigid` y anchura `2.60 m` ATP), `H-21` (poda AABB segmento-segmento) y `H-27` (ocultación de quinta rueda en rígidos 3D).
- **Avances sustanciales parciales:** eliminación del deslizamiento lateral en *spline* inverso de 1 remolque (`H-02`), supresión del colapso a tangente nula ortogonal en *splines* (`H-03`), intersección secante/360°/interior en `polygonToArcDistance` (`H-01`), longitud `25.250 m` en `ems_megatruck_2525` (`H-04`), orden RK4 $p=4$ en `arc` `j>=1` y `clothoid` (`H-11`), supresión del techo de 300 cápsulas (`H-13`), huellas tándem y capa `0_HUELLA_NEUMATICO` DXF (`H-14`), y renderizado/exportación de `trailers[1]` en 2D/3D/DXF/SVG (`H-06`).

### 3.2. Errores que permanecen sin corregir o parciales

- **No corregidos (`11`):** `H-15` (autocolisión inoperante por desajuste `wb/fo/w`), `H-24` (pasos por defecto), `H-25` (Ackermann visual), `H-28` (sobrescritura `web/index.html` y duplicación `worker_source.js`), `H-29` (`daf_xf_4x2_eu.toml` `7.70` vs `7.63`), `H-31` (predicado `isOpen`), `H-32` (`maxSearchDist=16 m`), `H-33` (`pnoaConfig ?? xyzConfig`), `H-34` (código muerto), `H-35` (`Math.round` / `orient2d`) y `H-36` (idioma `EN` incompleto y solape a `1440x900`).
- **Parciales con brechas relevantes (`19`, incluido `H-30`):** `H-01` (interior círculo y `0/2π`), `H-02` (saturación *bang-bang*, cota `0.65 * maxArticDeg` y `nTrailers > 1`), `H-03` (antiparalelas $180^\circ$ y teletransporte residual en `dir>0`), `H-04` (solape `3.57 m²` entre cajas EMS), `H-05` (`kingpinToRear` parcial), `H-06` (omisiones en `fitToScene` 2D y tablas de informe), `H-09`/`H-10` (*spline* avance `front_axle`/`rear_axle`), `H-11` (`spline` avance en $p=2$ y fallback `+rearOverhang`), `H-12` (bug de inicialización en paso 1), `H-13` (Hausdorff $>0.05\text{ m}$ e islas `exPolygons[1..k]`), `H-14` (`trailers.length >= 3`), `H-17` (`14/18` ángulos $\delta_{\max}$, autobuses y `computeBodyPolygon`), `H-19` (revocación y `activeRequestId`), `H-20` (umbrales `105°/110°/125°` y error en `_buildSingleFilletChain`), `H-22` (fallback sin `.summary`), `H-23` (`toFixed(4)` restante), `H-26` (`_drawInterferenceVectors` 2D) y `H-30` (`README.md:99`).

### 3.3. Regresiones y defectos nuevos detectados

1. Falso positivo en `polygonToArcDistance` para arcos que cruzan `0 / 2π` (`350°..10°`) debido al cálculo lineal de `midAngle` (`R-02`).
2. Saturación *bang-bang* de la dirección en *splines* de retroceso suaves por la división por `Math.max(0.25, stepAbs)` (`R-03`), y descontrol silencioso hasta `±175°` del segundo cuerpo en conjuntos multicuerpo sobre *spline* en retroceso (`R-01`).
3. Desfase de propiedad `wb/fo/w` frente a `wheelbase/frontOverhang/width` que inutiliza la nueva comprobación de autocolisión `H-15` (`R-05`).
4. Defectos de UI/exportación en código nuevo (`R-11`): pérdida de `originOffset` al exportar DXF desde la interfaz, `TypeError` en informe HTML con rígidos y visor vacío, textos `undefined` en ficha de Etapa 2 para `ems_megatruck_2525` y `road_train_1875`, y bajo contraste en Modo Claro.

### 3.4. Pruebas superadas y pruebas no ejecutadas

- **Pruebas superadas:** `67/67` en `tests/test_engine.mjs`, `20/20` en `scripts/test_normativa_espanola.mjs`, `EXP-01..09`, `EXP-12..16` (escenario completo), `KIN-01..06`, `KIN-09..10`, `NUM-01..06` (en `arc` y `clothoid`), `REV-01..03`, `REV-10`, `REV-11` (`arc`), `COL-01..02`, `COL-04..07`, `COL-11..12`, `STR-02..09`, `audit_visual_and_exports.mjs` (rigidez, DXF, SVG, compilación aislada) y la validación visual en navegador `2D+3D`.
- **Pruebas no ejecutadas:** En la sesión actual se ejecutaron **todas** las fases planificadas (A a I, incluyendo navegador real 2D+3D). Como única limitación operativa no ensayada en navegador en vivo queda la carga interactiva de ortofotos externas PNOA/WMS y archivos `.dxf`/`.geojson` reales mediante cuadro de diálogo del sistema, aunque la lógica de importación fue verificada por código y en `TEST-47`.

### 3.5. Limitaciones del modelo y ámbito de validez recomendado

1. **Hipótesis cinemática de baja velocidad:** El motor asume rodadura pura sin deslizamiento lateral de neumáticos, sin dinámica lateral/inercial, sin transferencia de carga ni peralte, y con eje único equivalente (sin reparto real de esfuerzos entre ejes de un trídem ni pendiente longitudinal).
2. **Ámbito válido actual:** Estudios de viabilidad en **avance o retroceso directo** mediante tramos paramétricos (`straight`, `arc`, `clothoid`, `fillet` sin enlace angular en cúspide $> 2^\circ$) para vehículos rígidos y conjuntos de uno o dos remolques (excluyendo evaluación automatizada de autocolisión física y arcos `arc_curb` que rodeen un polígono o crucen `0/2π`), así como maniobras en *spline* únicamente para **un semirremolque** verificando manualmente que no exista saturación del volante ni bloqueo en `55°` de articulación.

### 3.6. Mejoras adicionales prioritarias recomendadas

1. Corregir los hallazgos críticos `R-01` (evaluación de articulación multicuerpo y bloqueo/control en cascada en *spline* inverso) y `R-02` (`midAngle` en cruce `0/2π` y distancias radiales de vértices interiores en `polygonToArcDistance`).
2. Corregir `R-03` (ley de curvatura espacial independiente de `stepAbs` sin tope `0.65 * maxArticDeg`), `R-04` (integración no holónoma estricta en *spline* avance saturado), `R-05` (claves `wb/fo/w` en autocolisión) y `R-06` (inicialización de `curHitchX/Y` en el enganche trasero y fallback `-rearOverhang`).
3. Completar el saneamiento geométrico y de interfaz (`R-07` a `R-11`, `H-17`, `H-28`, `H-31` y `H-36`) antes de emitir una versión validada para uso general sin restricciones.
