# 03. Auditoría cinemática y dinámica vehicular

## 1. Fundamento teórico y sistemas de referencia

TurnSim adopta un sistema cartesiano plano global $(X, Y)$ en metros, con orientación $\theta \in (-\pi, \pi]$ medida en radianes respecto al semieje positivo $+X$ y sentido positivo de giro antihorario (giro a la izquierda). Los ángulos internos de usuario se convierten entre grados y radianes en las fronteras de entrada y salida.

Toda la cinemática implementada corresponde a un **modelo de baja velocidad sin deslizamiento lateral** (restricción no holónoma de rodadura pura en el punto medio de cada eje):

$$-\dot{x}\sin\theta + \dot{y}\cos\theta = 0$$

Bajo esta hipótesis se desprecian la rigidez de deriva de los neumáticos, las fuerzas laterales dinámicas, la transferencia de pesos y la inclinación transversal del chasis.

## 2. Modelo cinemático de la cabeza tractora

### 2.1. Relación de dirección y puntos de referencia

Para una batalla $L_{\text{wb}}$ entre el eje delantero directriz y el eje motriz trasero (o centro equivalente del tándem motriz), el radio instantáneo de giro en el centro del eje trasero $R_{\text{rear}}$ se relaciona con el ángulo equivalente de dirección $\delta$ mediante la ecuación cinemática del modelo bicicleta:

$$R_{\text{rear}} = \frac{L_{\text{wb}}}{\tan\delta} \quad \Longleftrightarrow \quad \delta = \arctan\left(\frac{L_{\text{wb}}}{R_{\text{rear}}}\right) = \arctan(L_{\text{wb}} \cdot \kappa_{\text{rear}})$$

TurnSim admite dos referencias de trazado (`steeringReferencePoint`):

1. **`rear_axle` (por defecto):** la trayectoria especificada sigue el centro del eje motriz trasero. El radio coincide con $R_{\text{rear}}$ y el ángulo de dirección se deduce directamente de la curvatura local $\kappa = 1/R_{\text{rear}}$.
2. **`front_axle`:** el eje directriz delantero recorre la trayectoria de radio $R_{\text{front}}$. En tramos circulares (`kinematics.js:1147-1158`), el módulo transforma el radio al eje trasero mediante la relación pitagórica exacta del modelo rígido:

$$R_{\text{rear}} = \sqrt{R_{\text{front}}^2 - L_{\text{wb}}^2}, \quad \text{si } R_{\text{front}} > L_{\text{wb}}$$

Sin embargo, el examen detallado de esa rama y de las ramas *spline* detectó tres desviaciones relevantes:

- **Saturación silenciosa en arcos `front_axle` (`kinematics.js:1147-1158`):** si el usuario introduce un radio delantero imposible ($R_{\text{front}} \le L_{\text{wb}}$) o tal que $\sqrt{R_{\text{front}}^2 - L_{\text{wb}}^2} < R_{\min,\text{rear}} = L_{\text{wb}}/\tan(\delta_{\max})$, el código recorta automáticamente el radio a $R_{\min,\text{rear}}$. Debido a ese recorte, `steerAngleDeg` toma exactamente el valor $\pm\delta_{\max}$ (`36.2°` en `EXP-07`), y como `buildDetailedState` (`kinematics.js:342`) exige `Math.abs(steerAngleDeg) > maxSteerDeg + 1e-3`, la bandera `exceedsMaxSteer` queda en **`false`**, ocultando que la maniobra era geométricamente irrealizable al radio solicitado.
- **Ausencia de límite de dirección en *spline* avance `rear_axle` (`kinematics.js:1445-1453`):** `heading` se impone directamente como `s1.headingRad` y `steerAngleRad` se calcula por `atan(Lwb * curvature)`, sin comprobar la variación angular discreta $\Delta\theta/\Delta s$ ni limitar la curvatura frente al radio mínimo mecánico.
- **Linealización en cálculo de curvatura de *spline* `front_axle` y marcha atrás (`kinematics.js:1399, 1442`):** se asigna `curvature = steerAngleRad / Lwb` en lugar de $\tan(\text{steerAngleRad}) / L_{\text{wb}}$, introduciendo errores de segundo orden crecientes en giros cerrados ($\delta \approx 35^\circ\text{–}45^\circ$, error relativo superior al $12\,\%$). Además, en `front_axle` por *spline* (`kinematics.js:1437`), la rotación avanza usando la longitud de paso de la polilínea en vez de la distancia real al punto objetivo delantero $\text{hypot}(\Delta x_f, \Delta y_f)$.

### 2.2. Geometría de Ackermann

TurnSim calcula en `vehicles.js:920-924` los ángulos máximos de la rueda exterior e interior a partir de la vía delantera $T_f$ conforme a la condición geométrica de Ackermann:

$$\delta_{\text{ext}} = \arctan\left(\frac{L_{\text{wb}}}{R_{\min,\text{rear}} + T_f/2}\right), \qquad \delta_{\text{int}} = \arctan\left(\frac{L_{\text{wb}}}{R_{\min,\text{rear}} - T_f/2}\right)$$

No obstante, esas ecuaciones solo se emplean con fines informativos en las métricas derivadas; la simulación cinemática utiliza el ángulo equivalente central $\delta$, y tanto el visor 2D como el visor 3D aplican idéntico ángulo $\delta$ a ambas ruedas delanteras en lugar de $\delta_{\text{int}}$ y $\delta_{\text{ext}}$.

## 3. Modelo de articulación tractor-semirremolque y tractriz generalizada

### 3.1. Geometría de la quinta rueda y ecuación diferencial

Sea $(x_h, y_h)$ la posición de la quinta rueda situada a una distancia longitudinal $h$ del eje motriz trasero del tractor ($h > 0$ delante del eje motriz, habitual en cabezas tractoras de quinta rueda; $h < 0$ detrás del eje motriz, típico de enganches de remolque de lanza):

$$x_h(s) = x(s) + h\cos\theta(s), \qquad y_h(s) = y(s) + h\sin\theta(s)$$

El semirremolque (o unidad acoplada $j$) de longitud efectiva $L_t$ entre el *kingpin* y el centro equivalente de sus ejes satisface en todo instante la ligadura rígida:

$$x_t(s) = x_h(s) - L_t\cos\theta_t(s), \qquad y_t(s) = y_h(s) - L_t\sin\theta_t(s)$$

Imponiendo la condición de rodadura pura en el eje equivalente del semirremolque ($\dot{\mathbf{r}}_t \parallel (\cos\theta_t, \sin\theta_t)$) respecto al desplazamiento del pivote $\mathrm{d}\mathbf{r}_h = (\mathrm{d}x_h, \mathrm{d}y_h)$, se obtiene la ecuación diferencial ordinaria exacta de la **tractriz generalizada**:

$$\frac{\mathrm{d}\theta_t}{\mathrm{d}s} = \frac{1}{L_t}\left(\frac{\mathrm{d}y_h}{\mathrm{d}s}\cos\theta_t - \frac{\mathrm{d}x_h}{\mathrm{d}s}\sin\theta_t\right)$$

En avance por un arco circular donde el eje motriz recorre un radio $R_1$ con $\mathrm{d}s > 0$, la trayectoria de la quinta rueda describe una circunferencia de radio $R_h = \sqrt{R_1^2 + h^2}$, y para la orientación $\theta_t$ respecto a la tractora (ángulo de articulación $\gamma = \theta - \theta_t$), el equilibrio asintótico exacto cuando $\mathrm{d}\gamma/\mathrm{d}s = 0$ existe siempre que $L_t \le R_h$ y vale:

$$\gamma^* = \arcsin\left(\frac{L_t}{\sqrt{R_1^2 + h^2}}\right) - \arctan\left(\frac{h}{R_1}\right)$$

En el ensayo `EXP-02` ($R_1 = 12{,}5\text{ m}$, $h = 0{,}55\text{ m}$, $L_t = 7{,}70\text{ m}$), el valor analítico estacionario es $\gamma^* = 35{,}46160^\circ$. Tras $540^\circ$ de giro, TurnSim alcanza $\gamma = 35{,}46177^\circ$ (diferencia residual transitoria de apenas $0{,}00017^\circ$), y la comparación instante a instante contra la ODE continua independiente con $\Delta s = 2\text{ mm}$ muestra errores de posición del orden de $7{,}59\times 10^{-11}\text{ m}$ y $8{,}25\times 10^{-12}\text{ rad}$ en rumbo.

### 3.2. Error de inicialización de enganches previos en sistemas multicuerpo

Para conjuntos con $n > 1$ cuerpos articulados (`road_train_1875`, `ems_megatruck_2525`), el código de `simulateManeuver` (`kinematics.js:993-996, 1011-1014, 1401-1415`) mantiene `prevHitchX` y `curHitchX` sobre cada objeto `trailersData[j]`. Al iniciar la integración de `j = 1`, `trailersData[0]` no actualiza su enganche trasero tras el primer paso de `advanceTrailers` de la forma simétrica esperada cuando se combinan segmentos `spline` marcha atrás, y los remolques `j >= 1` no utilizan la rutina exacta circular `updateTrailerArcRK4` sino la aproximación cordal `updateTrailerRK4`.

## 4. Prioridad especial: cinemática en marcha atrás y *jackknifing*

La auditoría ha demostrado una fractura radical entre dos implementaciones completamente distintas del retroceso dentro del mismo motor:

### 4.1. Retroceso directo mediante segmentos geométricos (`straight`, `arc`, `fillet`)

En esta vía (`kinematics.js:1006-1255`), el desplazamiento elemental de la tractora se integra con $\mathrm{d}s < 0$ (retrocediendo sobre la dirección del chasis $\theta$). Al invertir el signo de $\mathrm{d}\mathbf{r}_h$ en la ecuación de la tractriz, la derivada de $\gamma$ respecto a $|\mathrm{d}s|$ cambia de signo, convirtiendo la configuración alineada en un equilibrio **inestable**: cualquier perturbación o curvatura crece exponencialmente hasta el acodalamiento.

La validación experimental confirma el rigor físico y matemático de esta rama:

- **Recta marcha atrás con $\gamma_0 = 2^\circ$ (`EXP-09`):** tras $25\text{ m}$ de retroceso, la solución analítica $\tan(\gamma/2)$ de la ecuación hiperbólica exacta predice $\gamma = 48{,}3327714646^\circ$; TurnSim calcula $48{,}3327714626^\circ$ (error de $1{,}94\times 10^{-9\circ}$).
- **Curva marcha atrás (`EXP-10`, `EXP-12`, `EXP-13`) y enlace *fillet* (`EXP-11`):** el deslizamiento lateral transversal de tractora y semirremolque es exactamente **cero** (`0.000 m`), y el vehículo alcanza el límite de articulación real hasta activar `anyArticulationExceeded = true` (`131,71°` en `EXP-10`, `133,62°` en `EXP-12`, `153,23°` en `EXP-13`, `179,95°` en `EXP-11 fillet`).

### 4.2. Retroceso interactivo mediante *spline* (`trailer-first`, `kinematics.js:1258-1415`)

Cuando el usuario traza waypoints en el visor utilizando la herramienta interactiva de *spline* CAD y cambia a marcha atrás, TurnSim abandona el modelo de la tractriz impulsado por la tractora y ejecuta un algoritmo heurístico inverso denominado *trailer-first*:

1. Fuerza directamente el centro del trídem del semirremolque sobre el punto objetivo de la *spline*: `td0.x = s1.x; td0.y = s1.y` (`kinematics.js:1366-1367`).
2. Recorta el incremento angular del semirremolque según `maxTrStepRad` e introduce un signo invertido en el cálculo de curvatura efectiva (`effCurvature = dTrHeading / (-stepAbs)` en línea 1380 frente al cambio de dirección de avance).
3. Calcula un ángulo de articulación objetivo proporcional, lo limita a un tope artificial `maxSafeArticRad = 0.82 * maxArticRad` (línea 1289, unos $69{,}7^\circ$ para un límite de $85^\circ$), y recoloca posteriormente el eje motriz de la tractora proyectando desde la quinta rueda (`x = hx - effectiveHitch * cos(heading)` en líneas 1393-1394).
4. En puntos de inversión con ángulo superior a $105^\circ$ (líneas 1301-1337), sobreescribe de forma discontinua las poses de tractora y semirremolque.

La auditoría numérica cuantificó la invalidez física de este controlador mediante el índice normalizado de deslizamiento lateral por paso $\eta_{\text{slip}} = |-\Delta x\sin\theta + \Delta y\cos\theta| / \Delta s$:

| Ensayo | Desliz. lateral tractora ($\eta_{\text{slip}}$) | Desplaz. transversal/paso (tractora) | Desliz. lateral remolque ($\eta_{\text{slip}}$) | Salto máximo eje remolque | `anyArticulationExceeded` |
| :--- | ---: | ---: | ---: | ---: | :---: |
| `EXP-10` RK4 arco (`dir=-1`) | `0,000000` | `0,0000 m` | `0,000000` | `0,0500 m` | `true` ($131{,}71^\circ$) |
| `EXP-10` *spline* `trailer-first` | **`0,317478`** (31,7 %) | `0,0655 m` | `0,000000` | `0,1000 m` | `false` |
| `EXP-11` *fillet* directo | `0,000000` | `0,0000 m` | `0,000000` | `0,1000 m` | `true` ($179{,}95^\circ$) |
| `EXP-11` *spline* muelle (`dir=-1`) | **`0,878023`** (87,8 %) | `0,1572 m` | **`0,100394`** (10,0 %) | `0,1000 m` | **`false`** ($23{,}12^\circ$) |
| `EXP-18` cúspide $>105^\circ$ *spline* | **`0,993931`** (99,4 %) | `0,1109 m` | **`0,999967`** (99,99 %) | **`0,6617 m`** | `false` ($83{,}91^\circ$) |

En términos de ingeniería, esta rama permite que un camión "cangrejee" lateralmente para encajar en un muelle estrecho en pantalla aunque la maniobra sea mecánicamente imposible, ocultando tanto la saturación del volante (`anySteerExceeded = false` al recortar `steerAngleRad` en línea 1398) como el *jackknifing* real.

## 5. Detección de *jackknifing* y límites del modelo

- **Cálculo y umbral de articulación:** $\gamma = \operatorname{wrap}(\theta - \theta_t)$ es correcto y distingue bien el signo izquierda/derecha. El umbral predeterminado es `85°` en `buildDetailedState` (`kinematics.js:321`). Sin embargo, al tratarse de una mera bandera booleana posterior al paso, la simulación no detiene ni bloquea físicamente el movimiento al producirse el contacto estructural entre la esquina posterior de la cabina tractora y el mamparo frontal del semirremolque (que en tractores cortos de $L_{\text{wb}} = 3{,}80\text{ m}$ con semirremolques de voladizo delantero $1{,}60\text{ m}$ y ancho $2{,}55\text{ m}$ ocurre con frecuencia antes de los $85^\circ$, típicamente entre $65^\circ$ y $78^\circ$ según geometría de cabina y caja).
- **Frontera frente a dinámica vehicular:** TurnSim no calcula derivas de neumático, ni subviraje/sobreviraje dinámico, ni resistencia al giro en ejes tándem/trídem por fricción lateral (`scrubbing`), aunque incluye un ajuste nominal inactivo en el catálogo (`passiveSteeringLastAxle` en `vehicles.js:849-858`). En consecuencia, todos sus resultados presuponen velocidades muy bajas ($\le 10\text{–}15\text{ km/h}$), pavimento horizontal y adherencia suficiente para girar sin patinamiento.
