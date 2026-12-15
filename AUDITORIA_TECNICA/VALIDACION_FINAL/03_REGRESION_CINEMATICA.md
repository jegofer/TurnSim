# 03. Regresión matemática y cinemática (Fase C)

Este informe recoge los resultados de la campaña de regresión cinemática ejecutada mediante [run_validation_turnsim.mjs](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/run_validation_turnsim.mjs) y contrastada por el validador independiente [independent_reference_validator.py](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/independent_reference_validator.py) (`NumPy 2.5.4`, integrador ODE RK4 acoplado con paso $\Delta s = 2\text{ mm}$ y soluciones analíticas exactas).

## 1. Criterios cuantitativos de aceptación

1. Error matemático / cinemático frente a ODE independiente ($\Delta s = 2\text{ mm}$) en trayectorias paramétricas estándar ($\Delta s = 0.05\text{ m}$, $\Delta\theta = 0.5^\circ$): $\le 10^{-3}\text{ m}$ en posición y $\le 0.01^\circ$ en orientación.
2. Invariancia geométrica rígida (quinta rueda y batalla): $\le 10^{-10}\text{ m}$.
3. Condición no holónoma de rodadura sin deslizamiento lateral ($\eta_{\text{slip}}$): $\le 10^{-3}$ en pasos discretos estándar ($\le 10^{-4}$ en movimiento continuo sin curvaturas extremas).
4. Trazabilidad de saturación: activación obligatoria de `exceedsMaxSteer` cuando la demanda bruta excede $\delta_{\max}$, manteniendo coherencia entre curvatura reportada y trayectoria ejecutada.

## 2. Resultados en maniobras paramétricas (`EXP-01..08`, `KIN-01..10`)

| Caso | Escenario | Error pos. tractora (m) | Error pos. remolque (m) | Error rumbo rem. (rad) | $\eta_{\text{slip}}$ tractora / rem. | Estado |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: |
| `EXP-01` | Recta `100 m` (Articulado T) | `5.02e-11` | `5.02e-11` | `0.0` | `0.0 / 0.0` | **SUPERADO** |
| `EXP-02` | Giro circular `540°`, $R=12.5\text{ m}$ | `1.20e-10` | `7.59e-11` | `8.25e-12` | `0.0 / <1e-5` | **SUPERADO** |
| `EXP-03` | Giro `90°` (`15m + R=12.5/90° + 25m`) | `5.51e-11` | `4.57e-11` | `1.30e-12` | `0.0 / 1.0e-5` | **SUPERADO** |
| `EXP-04` | Giro `180°` ref. `front_axle` ($R_f=10.3\text{ m}$) | `6.36e-11` | `2.00e-11` | `6.74e-12` | `0.0 / <1e-5` | **SUPERADO** |
| `EXP-05` | Maniobra en S ($\pm 45^\circ$, $R=14\text{ m}$) | `6.32e-12` | `1.26e-9` | `1.83e-10` | `0.0 / <1e-4` | **SUPERADO** |
| `EXP-06` | Clotoide $L=20\text{ m}$ ($0 \to 0.08\text{ m}^{-1}$) | `1.15e-11` | `1.28e-11` | `7.35e-13` | `0.0 / <1e-5` | **SUPERADO** |
| `EXP-07` | Giro cerrado $R=6.5\text{ m}$ (`rear_axle`) | `2.43e-11` | `1.29e-11` | `2.88e-12` | `0.0 / <1e-4` | **SUPERADO** |
| `EXP-08` | Glorieta (`roundabout_standard`) | `4.90e-11` | `1.08e-10` | `2.27e-11` | `0.0 / <1e-4` | **SUPERADO** |
| `KIN-01_fwd` | Recta avance `40 m` | `3.06e-12` | `3.06e-12` | `0.0` | `0.0 / 0.0` | **SUPERADO** |
| `KIN-01_rev` | Recta retroceso `40 m` | `3.05e-12` | `3.05e-12` | `0.0` | `0.0 / 0.0` | **SUPERADO** |
| `KIN-02_R10` | Giro `360°`, $R=10.0\text{ m}$ | `1.43e-12` | `4.47e-12` | `7.19e-13` | `0.0 / <1e-5` | **SUPERADO** |
| `KIN-02_R12.5` | Giro `360°`, $R=12.5\text{ m}$ | `7.22e-11` | `6.43e-11` | `4.76e-12` | `0.0 / <1e-5` | **SUPERADO** |
| `KIN-02_R15` | Giro `360°`, $R=15.0\text{ m}$ | `2.10e-12` | `1.89e-12` | `1.89e-13` | `0.0 / <1e-5` | **SUPERADO** |
| `KIN-03_90` | Giro `90°`, $R=12.5\text{ m}$ | `1.00e-11` | `2.41e-10` | `3.61e-11` | `0.0 / <1e-5` | **SUPERADO** |
| `KIN-03_180` | Giro `180°`, $R=12.5\text{ m}$ | `5.05e-11` | `7.19e-11` | `3.10e-12` | `0.0 / <1e-5` | **SUPERADO** |
| `KIN-04_S_clothoid` | Maniobra en S $G^2$ con 4 clotoides | `6.35e-11` | `4.32e-11` | `8.49e-12` | `0.0 / <1e-5` | **SUPERADO** |
| `KIN-05_step_curvature` | Cambio de curvatura en escalón | `9.56e-12` | `1.55e-10` | `2.36e-11` | `0.0 / <1e-5` | **SUPERADO** |
| `KIN-06_tight_turn` | Giro cerrado $R=5.8\text{ m}$ | `4.70e-13` | `8.33e-12` | `1.14e-12` | `0.0 / <1e-4` | **SUPERADO** |
| `KIN-09_jackknife_arc` | Arco cerrado atrás $R=5.5\text{ m}$ (`120°`) | `1.56e-12` | `4.67e-10` | `6.70e-11` | `maxArtic=175.78°` (`true`) | **SUPERADO** |

Los resultados de `EXP-06` y `KIN-04_S_clothoid` confirman una mejora sustancial respecto a la versión auditada anteriormente: al introducir `evalClothoidRK4` en [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1297-L1352), el error de posición del semirremolque en `EXP-06` desciende desde `2.21e-5 m` hasta `1.28e-11 m` (seis órdenes de magnitud). Asimismo, la solución analítica estacionaria en `EXP-02` coincide en $R_t = 9.862198\text{ m}$ (error `2.25e-5 m`) y $\gamma = 35.46177^\circ$ (error `0.000168°`), y la simetría especular `KIN-10` izquierda frente a derecha presenta error exactamente nulo (`0.0 m`, `0.0 rad`).

## 3. Límites de dirección, *splines* en avance y enlaces compuestos

Frente a la solidez de los tramos paramétricos (`straight`, `arc`, `clothoid`), las pruebas sobre *splines*, saturación y enlaces de cúspide revelan fallos cinemáticos relevantes.

### 3.1. Saturación `front_axle` en arco (`EXP-07`) frente a *spline* en avance (`KIN-08`)

- **Arco `front_axle` (`EXP-07`, $R_f = 2.0\text{ m} < L_{\text{wb}}$):** La corrección en [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1195-L1260) conserva `rawSteerFromRef` antes de limitar el radio a `minRearRadius`. La prueba reporta correctamente `maxSteerAngleDeg: 36.2°`, `anySteerExceeded: true` y trayectoria física coherente sin deslizamiento lateral (`H-09` corregido en arcos).
- **Spline `front_axle` (`KIN-08_spline_sat_front`):** El paso en [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1532-L1552) satura `steerAngleRad` a $\pm 36.2^\circ$ y avanza el rumbo con el ángulo limitado, pero impone a continuación `x = targetFx - Lwb * cos(heading)` sobre la *spline*. Al forzar el eje delantero sobre una curva imposible para el volante saturado, el eje trasero sufre un deslizamiento lateral severo medido de **`maxLateralSlipTractorRatio = 0.479738` (`47.97%`, `0.0548 m` por paso)**.
- **Spline `rear_axle` (`KIN-08_spline_sat_rear`):** El bloque [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1553-L1563) calcula correctamente `rawSteerAngleRad` y activa `anySteerExceeded: true`, pero sigue ejecutando `x = s1.x; y = s1.y; heading = s1.headingRad` sin restringir el movimiento físico por `maxSteerRad`. Como resultado, la tractora recorre una trayectoria de radio inferior al mínimo mecánico (`2.64 m` frente a `4.53 m`) mientras registra en telemetría una curvatura saturada incompatible con la geometría recorrida.

### 3.2. Tangentes vectoriales en *splines* (`H-03`, `KIN-14`)

La sustitución de PCHIP 1D independiente por tangentes vectoriales continuas ponderadas por cuerda ([kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L479-L504)) resuelve el colapso a tangente nula en vértices ortogonales (`EXP-18`, reduciendo el salto de `0.6617 m` a `0.2245 m` y el deslizamiento de `99.997%` a `6.3e-5`). Sin embargo, ante vértices antiparalelos o casi antiparalelos (`KIN-14`):

- Con puntos `[[0,0], [20,0], [0,0]]` ($180^\circ$), la curva de Hermite sobrepasa el vértice hasta `x = 21.3418 m` y regresa sobre sí misma con cúspide $dx = dy = 0$ y radio reportado `minR = 99999`.
- Con ángulo de `175°` (`[[0,0], [20,0], [0, 1.75]]`), la tangente transversal produce un bucle estrecho con radio mínimo `minR = 2.22 m`, muy por debajo del radio mínimo del vehículo.

### 3.3. Enlace de cúspide en modo *fillet* (`KIN-13`, `H-20`)

En `_buildSingleFilletChain` ([kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L777-L798)), cuando una cúspide presenta un desfase angular `initDelta` no nulo, la función recorta el primer tramo tras el vértice sin haber recortado el tramo previo al vértice. En `KIN-13` (vértice con desviación de `-30°` y destino `(0, -15)`), el semirremolque finaliza en `(6.421, -0.586)`, acumulando un desvío geométrico de **`15.78 m`** respecto al punto objetivo. Además, persisten tres umbrales distintos de inversión entre constructores: `125°` (`splitWaypointsByDirection:573`), `110°` (`_buildSingleFilletChain:781`) y `105°` (`simulateManeuver:1399, 1413`).
