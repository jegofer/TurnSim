# 04. Auditoría numérica e integración Runge-Kutta de cuarto orden

## 1. Análisis de los integradores implementados en `kinematics.js`

TurnSim no emplea un único esquema RK4 uniforme, sino dos funciones de integración en [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js) con propiedades numéricas radicalmente distintas:

### 1.1. `updateTrailerArcRK4` (líneas 142-174)

Diseñada específicamente para pasos sobre arcos circulares del primer remolque (`j === 0 && isArc`). Dado el centro de giro instantáneo $(c_x, c_y)$ de la quinta rueda y el barrido angular $\Delta\phi$ en un paso, el vector desde el centro hasta la quinta rueda gira de forma analítica exacta en cada subetapa $t \in \{0,\, 0{,}5,\, 1\}$:

$$\mathbf{r}_h(t) = \mathbf{C} + \mathbf{R}(t\Delta\phi)\big(\mathbf{r}_h(0) - \mathbf{C}\big), \qquad \mathbf{v}_h(t) = \Delta\phi \cdot \big(-(y_h(t)-c_y),\; x_h(t)-c_x\big)$$

Al evaluar exactamente la posición y velocidad tangente $\mathbf{v}_h$ en $t=0$, $t=0{,}5$ y $t=1$, las pendientes:

$$k_m = \frac{1}{L_t}\left(v_{h,y}(t_m)\cos(\theta_t + \alpha_m k_{m-1}) - v_{h,x}(t_m)\sin(\theta_t + \alpha_m k_{m-1})\right)$$

con pesos estándar $\frac{1}{6}(k_1 + 2k_2 + 2k_3 + k_4)$ constituyen un método **RK4 clásico auténtico de cuarto orden** ($\mathcal{O}(\Delta\theta^4)$ global). La renormalización posterior proyecta el eje al radio rígido exacto $\mathbf{r}_t = \mathbf{r}_h(1) - L_t(\cos\theta_{t,n+1}, \sin\theta_{t,n+1})$ preservando la longitud invariante hasta la precisión en coma flotante IEEE-754.

### 1.2. `updateTrailerRK4` (líneas 114-132)

Se utiliza en segmentos `straight`, `clothoid`, `spline` y para todos los remolques secundarios `j >= 1` (incluidos los pasos sobre arcos circulares de trenes de carretera y megacamiones). En ella se conoce únicamente la posición inicial $\mathbf{r}_h(0)$ y final $\mathbf{r}_h(1)$ de la quinta rueda, aproximando la trayectoria intermedia mediante una interpolación lineal cordal:

$$\mathbf{r}_h^{\text{aprox}}(t) = \mathbf{r}_h(0) + t\big(\mathbf{r}_h(1) - \mathbf{r}_h(0)\big), \qquad \mathbf{v}_h^{\text{aprox}}(t) = \Delta\mathbf{r}_h = \text{cte}$$

Aunque formalmente evalúa cuatro etapas $k_1\dots k_4$ sobre la ODE con $\mathbf{v}_h$ constante, **el reemplazo de la trayectoria curva real de la quinta rueda por su secante introduce un error de truncamiento local $\mathcal{O}(\Delta s^3)$ en la fuerza directriz curva y un error global $\mathcal{O}(\Delta s^2)$ de segundo orden**. Esto coincide con la regla del punto medio empleada en la integración de la tractora sobre clotoides (`kinematics.js:1246-1248`, con $\kappa_{\text{mid}}$).

## 2. Estudio independiente de convergencia

El script [independent_validator.py](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/independent_validator.py) comparó TurnSim frente a una integración RK4 independiente continua con $\Delta s = 0{,}001\text{ m}$ (`clothoid`) y $\Delta s = 0{,}002\text{ m}$ (`arc` y resto de casos) variando sistemáticamente la resolución. Los resultados cuantificados en `validation_metrics.json` demuestran la teoría anterior con exactitud:

### 2.1. Convergencia en arco circular ($R = 8{,}0\text{ m}$, $180^\circ$) mediante `updateTrailerArcRK4`

| Paso angular $\Delta\theta$ ($^\circ$) | Estados totales | Error pos. tractora (m) | Error pos. remolque (m) | Error rumbo remolque (rad) | Orden empírico $p$ (remolque) |
| :---: | ---: | ---: | ---: | ---: | :---: |
| `4.0` | 46 | $4{,}093\times 10^{-12}$ | $1{,}016\times 10^{-7}$ | $1{,}464\times 10^{-8}$ | — |
| `2.0` | 91 | $1{,}240\times 10^{-11}$ | $6{,}145\times 10^{-9}$ | $8{,}875\times 10^{-10}$ | **`4,048`** |
| `1.0` | 181 | $1{,}776\times 10^{-11}$ | $4{,}130\times 10^{-10}$ | $5{,}958\times 10^{-11}$ | **`3,895`** |
| `0.5` | 361 | $4{,}766\times 10^{-11}$ | $6{,}193\times 10^{-11}$ | $9{,}029\times 10^{-12}$ | `2,737` (piso numérico) |

Al reducir el paso de $4^\circ$ a $1^\circ$, el error desciende a razón $2^4 = 16$ por cada división a la mitad ($p \approx 4{,}0$), alcanzando en el paso `0.5°` (valor por defecto) el piso del error acumulado de comparación numérica ($\sim 6\times 10^{-11}\text{ m}$).

### 2.2. Convergencia en clotoide ($R = \infty \to 12{,}5\text{ m}$, $L = 20\text{ m}$) mediante `updateTrailerRK4`

| Paso longitudinal $\Delta s$ (m) | Estados totales | Error pos. tractora (m) | Error pos. remolque (m) | Error rumbo remolque (rad) | Orden empírico $p$ (remolque) |
| :---: | ---: | ---: | ---: | ---: | :---: |
| `0.4000` | 51 | $1{,}130\times 10^{-3}$ | $1{,}416\times 10^{-3}$ | $3{,}993\times 10^{-5}$ | — |
| `0.2000` | 101 | $2{,}826\times 10^{-4}$ | $3{,}541\times 10^{-4}$ | $9{,}979\times 10^{-6}$ | **`2,0000`** |
| `0.1000` | 201 | $7{,}065\times 10^{-5}$ | $8{,}851\times 10^{-5}$ | $2{,}493\times 10^{-6}$ | **`2,0000`** |
| `0.0500` | 401 | $1{,}765\times 10^{-5}$ | $2{,}213\times 10^{-5}$ | $6{,}230\times 10^{-7}$ | **`2,0001`** |
| `0.0250` | 801 | $4{,}405\times 10^{-6}$ | $5{,}524\times 10^{-6}$ | $1{,}555\times 10^{-7}$ | **`2,0019`** |
| `0.0125` | 1.601 | $1{,}094\times 10^{-6}$ | $1{,}378\times 10^{-6}$ | $3{,}874\times 10^{-8}$ | **`2,0036`** |

El orden empírico es **exactamente $p = 2{,}0000$** en todo el intervalo de refinamiento, demostrando el efecto de la interpolación cordal de la quinta rueda y la integración de segundo orden de la clotoide. Asimismo, en `EXP-17` (arco circular de $90^\circ$ con $R = 12{,}5\text{ m}$), el primer remolque (`j = 0`, integrado con `updateTrailerArcRK4`) logra un error de $3{,}02\times 10^{-11}\text{ m}$ en `roadTrain` y $1{,}61\times 10^{-10}\text{ m}$ en `ems`, mientras el segundo cuerpo (`j = 1`, derivado con la aproximación cordal `updateTrailerRK4`) presenta errores cinco órdenes de magnitud mayores ($7{,}56\times 10^{-6}\text{ m}$ y $1{,}33\times 10^{-5}\text{ m}$).

## 3. Estabilidad en retroceso y maniobras largas

En maniobras continuas sin discontinuidad de *spline*, el integrador RK4 mantiene una estabilidad numérica sobresaliente incluso frente al crecimiento exponencial físico de la articulación en marcha atrás:

- **`EXP-09` (25 m recto en retroceso desde $\gamma_0 = 2^\circ$):** el error final respecto a la solución analítica $\theta_t$ y $\gamma(s)$ fue de `1.942e-9°` (menos de dos milmillonésimas de grado).
- **`EXP-10`, `EXP-12` y `EXP-13` (curvas cerradas y *jackknife* en retroceso):** errores frente a ODE de referencia inferiores a `1.35e-8 m` (`EXP-10`) y `9.69e-11 m` (`EXP-13`).
- **`EXP-02` (540° acumulados, 117,81 m):** error acumulado final de `1.20e-10 m` en tractora y `7.59e-11 m` en remolque.

## 4. Discrepancias en pasos por defecto, redondeos y paso adaptativo

Se identificaron tres deficiencias de consistencia numérica de impacto medio/bajo:

1. **Discrepancia entre los valores por defecto declarados en cada capa:**
   - `kinematics.js:23-24`: `DEFAULT_STRAIGHT_STEP_M = 0.05` y `DEFAULT_ARC_STEP_DEG = 0.5`.
   - `envelope.js:800-801` (`buildCompleteSimulationResult`): usa `0.10 m` y `1.0°` por defecto si no se especifican opciones.
   - `app.js:133-134` (y controles de interfaz): configura por defecto `0.15 m` y `1.0°`.
   - `collisions.js:1020-1021` (`evaluateEURegulation1230Maneuverability`): declara `stepSizeM = 0.05` y pasa `{ stepSizeM }` a `simulateManeuver`, pero esta última lee `options.straightStep` y `options.arcStepDeg`, por lo que **ignora silenciosamente** `stepSizeM`.
2. **Truncamiento de precisión en `sampleCatmullRomSpline` (`kinematics.js:402-403, 449-450, 549-550`) y `buildSegmentsFromWaypoints` (`707`):** las coordenadas se redondean mediante `Number(x.toFixed(4))` (`1e-4 m`). En sistemas de coordenadas proyectadas grandes (ETRS89 UTM con $X \approx 400.000\text{ m}$, $Y \approx 4.700.000\text{ m}$), aunque las traslaciones recientes preservan tolerancia submilimétrica, el redondeo a `0,1 mm` antes del cálculo de curvaturas por diferencias discretas inyecta ruido numérico en la estimación de segunda derivada $\kappa = (\mathbf{r}' \times \mathbf{r}'')/\|\mathbf{r}'\|^3$ cuando el usuario reduce el paso por debajo de `0,05 m`.
3. **Ausencia de paso adaptativo por curvatura o proximidad a $\gamma_{\max}$:** La longitud de paso angular se fija únicamente para arcos circulares, mientras que en clotoides y *splines* de curvatura elevada ($\kappa \to 0{,}2\text{–}2{,}78\text{ m}^{-1}$ en segmentos cortos como `EXP-18`) o en retroceso cercano a $90^\circ$ el paso longitudinal $\Delta s$ permanece fijo; además el redondeo por `Math.round(arcAngle / arcStep)` (`kinematics.js:1163`) puede aumentar ligeramente el paso real frente al solicitado. Con todo, en los casos válidos (`EXP-01..EXP-09`), los pasos vigentes (`0,05 m` y `0,5°`) ofrecen sobrada precisión cinemática (submilimétrica), siendo el cuello de botella real la aproximación de envolvente (>300 cápsulas) y el controlador de *splines*.
