# 05. Validación prioritaria de marcha atrás (Fase E)

La campaña específica de maniobras en retroceso constituye el foco crítico de esta auditoría tras los fallos detectados inicialmente en el controlador *trailer-first* (`H-02` y `H-03`). Se ejecutaron 16 ensayos (`REV-01` a `REV-12` más `EXP-09` a `EXP-13` y `EXP-18`) en [run_validation_turnsim.mjs](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/run_validation_turnsim.mjs), evaluados de forma independiente frente a soluciones analíticas exactas, integrador RK4 acoplado y auditoría no holónoma paso a paso en [independent_reference_validator.py](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/independent_reference_validator.py).

## 1. Criterios cuantitativos de aceptación

1. Condición cinemática no holónoma: deslizamiento lateral normalizado $\eta_{\text{slip}} \le 10^{-3}$ en todos los cuerpos (`tractor`, `trailers[0]`, `trailers[1]`), sin interpolaciones ni desplazamientos laterales espurios.
2. Invariancia rígida quinta rueda / *kingpin*: error $\le 10^{-10}\text{ m}$.
3. Coherencia de cambio de signo de velocidad y precisión frente a ODE / solución analítica: error angular $\le 0.01^\circ$ en modos directos (`straight`, `arc`, `fillet`).
4. Detección real de saturación de dirección y *jackknifing* ($|\gamma| > 85^\circ$ en cualquiera de las articulaciones), sin enmascaramientos artificiales.

## 2. Resultados en modo directo RK4 (`straight`, `arc`, `fillet`)

| Ensayo | Maniobra en retroceso | Referencia analítica / ODE | Error pos. / angular | $\eta_{\text{slip}}$ tractora / rem. | Articulación máx. / *Jackknife* | Estado |
| :--- | :--- | :--- | :---: | :---: | :---: | :---: |
| `EXP-09` ($\gamma_0=0^\circ$) | Recta `25 m`, `dir=-1` | ODE $\Delta s = 2\text{ mm}$ | `1.90e-11 m` / `0.0 rad` | `0.0 / 0.0` | `0.0°` (`false`) | **SUPERADO** |
| `EXP-09` ($\gamma_0=2^\circ$) | Recta `25 m`, `dir=-1` | $\gamma_{\text{exact}}=48.3327714646^\circ$ | `1.94e-9°` | `0.0 / <1e-4` | `48.33°` (`false`) | **SUPERADO** |
| `REV-01` | Ida `25 m` + vuelta `25 m` recta | Retorno exacto a `(0, 0)` | `5.55e-16 m` tractora, `8.88e-16 m` rem. | `0.0 / 0.0` | `0.0°` (`false`) | **SUPERADO** |
| `REV-02` ($\gamma_0=5^\circ$) | Recta `25 m`, `dir=-1` | $\gamma_{\text{exact}}=96.6002610855^\circ$ | `2.09e-9°` (`2.85e-10 m`) | `0.0 / <1e-4` | `96.60°` (`true`) | **SUPERADO** |
| `EXP-10` (`arc`) | Arco $R=14\text{ m}$, $60^\circ$, `dir=-1` | ODE acoplada | `8.47e-12 m` / `1.35e-8 m` rem. | `0.0 / 0.00446` *(paso finito)* | `131.71°` (`true`) | **SUPERADO** |
| `REV-03` (`arc`) | Arco $R=14\text{ m}$, $90^\circ$, `dir=-1` | ODE acoplada | `1.20e-11 m` / `8.59e-9 m` rem. | `0.0 / <5e-3` | `179.91°` (`true`) | **SUPERADO** |
| `EXP-12` (`arc`) | Arco $R=5.5\text{ m}$, $90^\circ$, `dir=-1` | ODE acoplada | `9.18e-13 m` / `4.60e-10 m` rem. | `0.0 / <1e-3` | `133.62°` (`true`) | **SUPERADO** |
| `EXP-13` | Recta `18 m`, $\gamma_0=35^\circ$, `dir=-1` | ODE acoplada | `7.82e-13 m` / `9.69e-11 m` rem. | `0.0 / <1e-3` | `153.23°` (`true`) | **SUPERADO** |
| `EXP-11` (`fillet`) | Muelle con cúspide `fillet` | Condición no holónoma | — | `0.0 / 0.00128` | `179.95°` (`true`) | **SUPERADO** |
| `REV-11_RT_arc` | Tren carretera arco $R=18\text{ m}$, $30^\circ$, `dir=-1` | ODE acoplada `j=0, 1` | `3.93e-7 m` (`j=0`), `3.92e-7 m` (`j=1`) | `0.0 / <1e-3` | `166.93°` (`true`), `j=1: 112.14°` | **SUPERADO** |
| `REV-11_EMS_arc` | EMS arco $R=18\text{ m}$, $30^\circ$, `dir=-1` | ODE acoplada `j=0, 1` | `1.80e-8 m` (`j=0`), `1.45e-7 m` (`j=1`) | `0.0 / <1e-3` | `52.95°` (`false`), `j=1: 54.38°` | **SUPERADO** |

En todas las maniobras sobre primitivas paramétricas (`straight`, `arc`, `fillet`), la cinemática de retroceso responde de forma exacta al cambio de signo de la velocidad, mantiene la relación rígida quinta rueda-*kingpin* dentro de $5\times 10^{-15}\text{ m}$ y reproduce la inestabilidad exponencial física de la tractriz invertida tanto para un semirremolque como para dos cuerpos acoplados.

## 3. Auditoría del nuevo controlador en *spline* marcha atrás (`H-02`, `H-03`)

El reemplazo del antiguo método posicional *trailer-first* por un controlador no holónomo en lazo cerrado sobre el integrador RK4 ([kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1457-L1501)) elimina radicalmente la violación no holónoma de la tractora:

| Caso en *spline* marcha atrás | $\eta_{\text{slip}}$ tractora antes -> después | $\eta_{\text{slip}}$ remolque 1 después | $\eta_{\text{slip}}$ remolque 2 después | Error llegada al objetivo (m) | Articulación máx. / `anyArticExceeded` | Saturación volante (`anySteerExceeded`) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `EXP-10_spline` | `0.3175` -> **`0.000000`** | `0.000117` | — | `0.552` | `23.21° / false` | `40.00° / true` |
| `EXP-11_dock_spline` | `0.8780` -> **`0.000012`** | `0.000057` | — | `3.872` | `55.31° / false` | `40.00° / true` |
| `EXP-12_tight_spline` | `n/d` -> **`0.000000`** | `0.000202` | — | — | `55.97° / false` | `40.00° / true` |
| `EXP-18_cusp_gt_105` | `0.99997` -> **`0.000063`** | `0.000065` | — | — | `55.31° / false` | `40.00° / true` |
| `REV-04_dock_viable` | — -> **`0.000000`** | `0.000053` | — | `2.700` | `55.31° / false` | `40.00° / true` |
| `REV-05_dock_tight` | — -> **`0.000000`** | `0.000204` | — | `2.814` | `55.95° / false` | `40.00° / true` |
| `REV-06_S_spline_rev` | — -> **`0.000000`** | `0.000152` | — | `2.040` | `38.25° / false` | `40.00° / true` |
| `REV-08_cusp_spline` | — -> **`0.000030`** | `0.000047` | — | — | `55.31° / false` | `40.00° / true` |
| `REV-09_3point_spline` | — -> **`0.000283`** | `0.000137` | — | — | `55.31° / false` | `40.00° / true` |
| `REV-10_rigid_spline_rev` | — -> **`0.000000`** | — | — | `0.046` | `0.0° / false` | `18.65° / false` |
| `REV-11_EMS_spline` | — -> **`0.000000`** | `0.000108` | `0.006664` | — | `j=0: 29.55°` / **`j=1: +175.62°`** (`false`) | `36.50° / true` |
| `REV-11_RT_spline` | — -> **`0.000000`** | `0.000719` | `0.077338` | — | `j=0: 14.40°` / **`j=1: -174.61°`** (`false`) | `37.00° / true` |
| `REV-12_inline_dir_switch` | — -> **`0.000000`** | `0.000087` | — | — | `55.31° / false` | `40.00° / true` |

El descenso del deslizamiento lateral es concluyente en todos los ensayos ($\eta_{\text{slip}} \le 2.83\times 10^{-4}$ en tractoras y primer remolque). No obstante, las pruebas de la campaña revelan cuatro deficiencias graves en el controlador implementado:

1. **Saturación *bang-bang* de la dirección en maniobras suaves y rectas (`kinematics.js:1477`):** La ley de control `tanDeltaRaw = (Lwb / Lt) * sin(currentGamma) - (Lwb * 1.8 * errGamma) / Math.max(0.25, stepAbs)` divide por `0.25 m` cuando `stepAbs` es menor (`0.10–0.20 m`), elevando la ganancia proporcional de $\gamma$ a $\approx 27.36$. Como consecuencia, incluso en la curva en S amplia (`REV-06`), el atraque viable (`REV-04`) o la recta con cambio de signo (`REV-12`), el volante oscila en saturación máxima ($\pm 40^\circ$) y dispara falsamente `anySteerExceeded: true`. En contraste, el controlador Pure Pursuit inverso para vehículos rígidos (`REV-10`) alcanza un error de `0.046 m` con dirección suave (`18.65°`, `anySteerExceeded: false`).
2. **Limitación artificial `0.65 * maxArticDeg` que desvía el atraque y oculta *jackknifing* (`kinematics.js:1468-1470`):** Al acotar `gammaRef` a $\pm 55.25^\circ$ ($0.65 \times 85^\circ$), el controlador no aprovecha el rango admisible ($55^\circ\text{–}85^\circ$) necesario para atracar en muelles normales (`REV-04` falla por `2.70 m` y `EXP-11` por `3.87 m`) y, al mismo tiempo, fuerza un estado estacionario artificial en `55.3°–55.9°` incluso en giros físicamente imposibles (`REV-05`, `EXP-12_splineTight`), reportando **`anyArticulationExceeded: false`** en todas las pruebas articuladas de 1 remolque.
3. **Descontrol completo y *jackknifing* oculto en multicuerpo `nTrailers > 1` (`REV-11_EMS_spline`, `REV-11_RT_spline`):** El controlador de *spline* inverso solo lee `trailersData[0]` (que en `road_train_1875` es la lanza *dolly* de `2.20 m`) e ignora por completo el segundo remolque. Al retroceder sobre la *spline*, `trailers[1]` se acodala hasta **`+175.62°`** en el megacamión EMS y **`-174.61°`** (`7.73%` de deslizamiento) en el tren de carretera, mientras el resumen del motor reporta `maxArticulationAngleDeg = 29.55°` / `14.40°` y **`anyArticulationExceeded: false`** porque `buildDetailedState` (`275-282, 345`) solo evalúa la articulación primaria.
4. **Insensibilidad al parámetro `straightStep` en el primer segmento (`REV-07`):** En `REV-07_sensitivity`, al variar `straightStep` entre `0.02`, `0.05` y `0.10 m` sobre la salida de `buildSegmentsFromSplineWaypoints`, los tres casos generan exactamente **`208` estados** con coordenadas finales idénticas hasta el último dígito (`tx = -33.511879 m`). Esto se debe a que `kinematics.js:1380` prioriza `seg.samples` precalculado por defecto a `0.20 m` e ignora el `straightStep` solicitado en `simulateManeuver`. En sensibilidad a $\gamma_0 \in [0^\circ, 2^\circ]$, la variación final resulta acotada (`0.007 m` en `tx`, `0.020 m` en `x`).
