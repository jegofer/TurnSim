# 04. Regresión numérica e integración RK4 (Fase D)

La auditoría numérica evalúa el integrador espacial RK4 de [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js) mediante barridos sistemáticos de tamaño de paso (`NUM-01` a `NUM-06` en [run_validation_turnsim.mjs](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/run_validation_turnsim.mjs)) contrastados contra una referencia independiente ODE RK4 acoplada de paso $\Delta s = 0.0005\text{ m}$ ([independent_reference_validator.py](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/independent_reference_validator.py)).

## 1. Criterios cuantitativos de aceptación

1. Orden empírico de convergencia global $p = \log_2(e(h) / e(h/2)) \ge 3.8$ en el régimen asintótico previo al suelo de redondeo IEEE-754 ($\sim 10^{-11}\text{–}10^{-13}$).
2. Error de posición $\le 10^{-3}\text{ m}$ y error angular $\le 0.01^\circ$ ($\approx 1.75\times 10^{-4}\text{ rad}$) con el paso estándar ($\Delta s = 0.05\text{ m}$, $\Delta\theta = 0.5^\circ$).
3. Estabilidad numérica y ausencia de discontinuidades entre subetapas RK4 para todos los cuerpos `j = 0..N-1`.

## 2. Estudio de convergencia por tipo de segmento y cuerpo

### 2.1. Arco circular simple y multicuerpo (`arc_renault_j0`, `arc_roadtrain_j1`, `arc_ems_j1`)

La corrección de `H-11` extendió el esquema acoplado `evalChainDerivs` ([kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1020-L1075)) a todos los cuerpos `j = 0..nTr-1` sobre arcos circulares ($R = 12.5\text{ m}$, $180^\circ$).

| Paso $\Delta\theta$ (°) | Err. pos. `renault j=0` (m) | Orden $p$ (`j=0`) | Err. pos. `roadtrain j=1` (m) | Orden $p$ (`RT j=1`) | Err. pos. `ems j=1` (m) | Orden $p$ (`EMS j=1`) |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| `4.0` | `2.161e-7` | — | `1.421e-7` | — | `5.834e-7` | — |
| `2.0` | `1.287e-8` | `4.07` | `8.175e-9` | `4.12` | `3.569e-8` | `4.03` |
| `1.0` | `6.840e-10` | `4.23` | `4.112e-10` | `4.31` | `2.142e-9` | `4.06` |
| `0.5` | `1.006e-10` | `2.77` *(suelo)* | `1.086e-10` | `1.92` *(suelo)* | `6.953e-11` | `4.94` |
| `0.25` | `1.358e-10` | *suelo ~1e-10* | `1.281e-10` | *suelo ~1e-10* | `6.595e-11` | *suelo ~1e-11* |

En `arc_roadtrain_j0` el error ya nace en `1.431e-10 m` a `4.0°` por lo pequeño del *dolly* (`2.20 m`) frente a la longitud del paso, estabilizándose inmediatamente en el suelo numérico de `1.7e-10 m`. Para `j = 1` en ambos vehículos multicuerpo, el orden de convergencia sube de $p = 2.00$ (auditoría inicial) a **$p \approx 4.0\text{–}4.3$**, alcanzando precisión del orden de $10^{-10}\text{–}10^{-11}\text{ m}$ en el paso estándar `0.5°`.

### 2.2. Clotoide simple y multicuerpo (`clothoid_renault_j0`, `clothoid_ems_j0`, `clothoid_ems_j1`)

La implementación de `evalClothoidRK4` ([kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1297-L1352)) integra el vector de estado conjunto `[x, y, heading, th_0..th_{n-1}]` en cuatro etapas RK4.

| Paso $\Delta s$ (m) | Err. pos. `renault j=0` (m) | Orden $p$ (`j=0`) | Err. rumbo `j=0` (rad) | Err. pos. `ems j=1` (m) | Orden $p$ (`EMS j=1`) |
| :---: | :---: | :---: | :---: | :---: | :---: |
| `0.40` | `5.260e-8` | — | `3.091e-9` | `6.391e-8` | — |
| `0.20` | `3.276e-9` | `4.005` | `1.898e-10` | `3.976e-9` | `4.007` |
| `0.10` | `2.046e-10` | `4.001` | `1.170e-11` | `2.480e-10` | `4.003` |
| `0.05` | `1.301e-11` | `3.976` | `6.728e-13` | `1.551e-11` | `3.999` |
| `0.025` | `1.073e-12` | `3.599` | `1.377e-14` | `1.014e-12` | `3.935` |
| `0.0125` | `4.356e-13` | `1.301` *(suelo)* | `5.596e-14` | `2.442e-13` | `2.055` *(suelo)* |

El orden empírico se sitúa exactamente en **$p = 4.00$** tanto en `j = 0` como en `j = 1`, corrigiendo completamente el orden $p = 2.00$ previo de `clothoid` en la auditoría inicial.

### 2.3. Giro cerrado ($R = 7.5\text{ m}$) y marcha atrás con perturbación ($\gamma_0 = 5^\circ$)

| Caso | Paso de referencia | Err. pos. (m) | Err. rumbo (rad) | Orden $p$ observado (régimen asintótico) |
| :--- | :--- | :---: | :---: | :---: |
| `tight_arc_j0` ($R=7.5\text{ m}$, $180^\circ$) | $\Delta\theta = 0.5^\circ$ | `2.173e-11` | `2.916e-12` | `4.017` (`4->2°`), `4.010` (`2->1°`), `4.010` (`1->0.5°`), `4.177` (`0.5->0.25°`) |
| `rev_perturbed_5deg_j0` (recta atrás `15 m`) | $\Delta s = 0.05\text{ m}$ | `1.150e-10` | `1.541e-11` | `3.895` (`0.4->0.2`), `3.988` (`0.2->0.1`), `4.036` (`0.1->0.05`), `4.124` (`0.05->0.025`) |

## 3. Deficiencias numéricas residuales verificadas

A pesar de la mejora de `arc` y `clothoid`, persisten cuatro deficiencias concretas en [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js):

1. **Bug de inicialización `H-12` en paso 1 de `straight` y `spline` multicuerpo (`KIN-11`, `KIN-12`):** En [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L994-L997), el bucle inicial asigna a `trailersData[0].curHitchX/Y` la quinta rueda delantera de la tractora en lugar del enganche trasero del primer remolque. Al iniciar `straight` con $\gamma_0 = 5^\circ$ sobre `ems_megatruck_2525` (`KIN-11`, $\Delta s = 0.05\text{ m}$), el primer paso de `trailers[1]` recibe un vector `dhx` espurio desde la quinta rueda delantera hasta el enganche trasero, generando un **deslizamiento lateral espurio del `8.9332%` (`0.004468 m` en un paso de `0.05 m`)** y un error de `8.506e-4 m` (`1.418e-4 rad`) respecto a la ODE. En `KIN-12` (*spline* avance), el deslizamiento en el paso 1 de `trailers[1]` alcanza el **`1.96%` (`0.00392 m`)**. El mismo defecto se repite en `simulatePathFollowing` ([kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1724-L1727)).
2. **Ramas aún en orden $p = 2$ (`H-11` parcial):** Los tramos `spline` en avance, `straight` para `j >= 1` cuando el cuerpo anterior entra articulado, y `simulatePathFollowing` siguen llamando a `advanceTrailers(false, ...)` (`updateTrailerRK4` con incremento cordal lineal).
3. **Riesgo latente de signo en el fallback de `hOff`:** Las líneas `1003, 1040, 1065, 1097, 1314, 1346` de [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L1040) usan `tdJ.def.hitchOffset !== undefined ? tdJ.def.hitchOffset : (tdJ.def.rearOverhang || 0)`. Si un remolque del catálogo sin `hitchOffset` explícito se emplea como cuerpo intermedio, el signo positivo `+rearOverhang` sitúa el enganche por delante del eje trasero en vez de hacerlo detrás, telescopando el remolque siguiente e invirtiendo el brazo `arm = hOff - L_eff`.
4. **Discrepancias menores (`H-23`, `H-24`, `H-35`):** Persiste `toFixed(4)` en el tramo recto 2 puntos (`404-405`) y `startPose` (`708`) de *splines*; los pasos predeterminados siguen sin centralizarse entre `kinematics.js` (`0.05 m / 0.5°`), `envelope.js` (`0.1 m / 1.0°`) y `app.js` (`0.15 m / 1.0°`); y `simulateManeuver` continúa usando `Math.round` en lugar de `Math.ceil` en `straight` (`1142`), `arc` (`1214`) y `clothoid` (`1276`).
