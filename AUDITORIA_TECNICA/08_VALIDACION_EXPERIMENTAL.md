# 08. Validación experimental independiente y ensayos

## 1. Auditoría crítica de las pruebas existentes en el repositorio

Antes de ejecutar los ensayos independientes se corrieron las dos baterías propias de TurnSim sobre la línea base sin modificaciones:

- `node tests/test_engine.mjs`: **67 comprobaciones superadas, 0 fallidas**.
- `node scripts/test_normativa_espanola.mjs`: **20 comprobaciones superadas, 0 fallidas**.

El análisis detallado de ambas baterías explica por qué pasaron con cero fallos a pesar de contener errores críticos en el código de producción:

1. **`TEST-29` (`tests/test_engine.mjs:1191-1219`):** evalúa `ems_megatruck_2525`, pero únicamente afirma que `s.trailers.length === 2`, que no existen `NaN` y que hay más de 300 estados. Nunca comprueba la longitud total acoplada (`16,55 m` reales frente a `25,25 m`) ni que `trailers[1]` esté encastrado dentro de `trailers[0]`.
2. **`TEST-31` (`tests/test_engine.mjs:1246-1268`):** comprueba `polygonToArcDistance` con un cuadrado colocado exteriormente en $X \in [17, 18]$ respecto a un arco de $R = 15\text{ m}$ (sin corte secante ni inclusión) y además pasa `90.0` (grados) a un parámetro `endAngleRad` que espera radianes.
3. **`TEST-46` y `TEST-49` (`tests/test_engine.mjs:1944-2063, 2263-2291`):** validan inversiones suaves y un enlace *fillet* con tolerancia laxa (`errFillet < 2.0 m`), sin medir jamás el deslizamiento lateral no holonómico $\eta_{\text{slip}}$ en ramas `spline` marcha atrás ni probar cúspides mayores de $105^\circ$.
4. **Tests desconectados de producción (`TEST-12`, `TEST-15`, `TEST-39`, `TEST-41`):** implementan fórmulas locales auxiliares dentro del propio test en lugar de invocar las funciones reales de `viewer2d.js` o `app.js`.
5. **`scripts/test_normativa_espanola.mjs`:** usa un diccionario propio `NORMATIVE_VEHICLES` distinto de `web/js/models/vehicles.js`, incluye una aserción tautológica en `VAL-REG-CORONA-530` (valida `rIntRuedas ≈ 5.288 m` como conforme al límite `>= 5.30 m`), acepta una holgura de `±1.05 m` para longitudes de semirremolque y no retorna código de salida de error si falla (`totalFailed` solo se imprime).

## 2. Batería experimental independiente (`EXP-01` a `EXP-18`)

Mediante [export_turnsim_cases.mjs](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/export_turnsim_cases.mjs) e [independent_validator.py](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/independent_validator.py) (ODE RK4 independiente en Python con $\Delta s = 1\text{–}2\text{ mm}$, soluciones analíticas cerradas y Shapely 2.2.0) se ejecutaron los 18 casos obligatorios de ensayo. Todos los datos brutos y métricas permanecen almacenados de forma reproducible en [turnsim_results.json](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/turnsim_results.json) y [validation_metrics.json](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/validation_metrics.json).

### 2.1. Resumen cuantificado de resultados (`EXP-01` a `EXP-18`)

| Caso | Escenario y configuración | Referencia independiente | Valor TurnSim | Error pos. / geom. máximo | Criterio y resultado |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `EXP-01` | Recta `100 m`, `dir=+1`, $\gamma_0=0^\circ$, $\Delta s=0{,}1\text{ m}$ | ODE RK4 $\Delta s=2\text{ mm}$ ($x=100{,}000\text{ m}$) | `totalDistance=100.0`, `maxWidth=2.55 m` | `5.025e-11 m` | **APROBADO** ($\le 1\text{ mm}$) |
| `EXP-02` | Giro circular $540^\circ$, $R=12{,}5\text{ m}$, Renault T + SKO | $\gamma^*=35{,}46160^\circ$, $R_t^*=9{,}862175\text{ m}$, ODE | $\gamma=35{,}46177^\circ$, $R_t=9{,}862198\text{ m}$ | `7.59e-11 m` (ODE), `+1,50%` área | **APROBADO** (cinemática/env.) |
| `EXP-03` | Giro $90^\circ$ ($15\text{ m}+90^\circ R=12{,}5+15\text{ m}$) | ODE RK4 + Shapely | `maxWidth=5.691 m`, $\eta_{\text{slip}}=0$ | `5.51e-11 m`, `+0,90%` área | **APROBADO** |
| `EXP-04` | Giro $180^\circ$ ref. `front_axle` ($R_f=10{,}5\text{ m}$) | ODE RK4 $R_r=\sqrt{R_f^2-L^2}$ | `maxSteer=22.25°`, `maxArtic=40.79°` | `6.36e-11 m` tractora, `2.00e-11 m` rem. | **APROBADO** |
| `EXP-05` | Maniobra en S ($\pm 45^\circ$, $R=14{,}0\text{ m}$) | ODE RK4 + Shapely | `maxWidth=4.724 m`, `maxArtic=20.59°` | `1.26e-9 m` remolque, `+0,97%` área | **APROBADO** |
| `EXP-06` | Clotoide $R=\infty\to 12{,}5\text{ m}$ ($L=20\text{ m}$) | ODE RK4 ($\Delta s=1\text{ mm}$, $p=2$) | `maxArtic=21.32°`, `maxWidth=4.303 m` | `2.21e-5 m` remolque, `+0,82%` área | **APROBADO** ($\le 1\text{ mm}$) |
| `EXP-07` | Giro cerrado ($R=6{,}5\text{ m}$ / `front_axle` $R_f=2\text{ m}$) | ODE RK4 y límite $R_{\min}$ | En `front_axle`: recorta sin avisar (`36.2°`) | `2.43e-11 m` ($R=6{,}5$), silencio de límite | **APROBADO RK4 / FALLO `front_axle`** |
| `EXP-08` | Entrada y salida de glorieta ($R=18\text{ m}$, $\pm 25^\circ, 90^\circ$) | ODE RK4 + Shapely | `maxWidth=4.895 m`, `maxArtic=23.03°` | `1.08e-10 m`, `+1,00%` área | **APROBADO** |
| `EXP-09` | Recta marcha atrás `25 m` ($\gamma_0=0^\circ$ y $\gamma_0=2^\circ$) | $\gamma_{\text{analítico}}(25\text{ m})=48{,}3327714646^\circ$ | $\gamma=48{,}3327714626^\circ$ | `1.94e-9°` ($\gamma$), `1.90e-11 m` ($\gamma_0=0$) | **APROBADO** (campaña retroceso) |
| `EXP-10` | Retroceso en curva (`arc` RK4 vs `spline trailer-first`) | ODE RK4, $\eta_{\text{slip}}=0$ | RK4: $\gamma=131{,}71^\circ$, $\eta_{\text{slip}}=0$; Spline: $\eta_{\text{slip}}=0{,}3175$ | `1.35e-8 m` (RK4) vs `0,0655 m`/paso (Spline) | **APROBADO RK4 / RECHAZADO Spline** |
| `EXP-11` | Retroceso hacia muelle (`fillet` directo vs `spline`) | Condición $\eta_{\text{slip}}=0$ y detección *jackknife* | Fillet: $\eta_{\text{slip}}=0$, $\gamma=179{,}95^\circ$; Spline: $\eta_{\text{slip}}=0{,}8780$, $\gamma=23{,}12^\circ$ | `0,1572 m`/paso desliz. lateral en Spline | **APROBADO Fillet / RECHAZADO Spline** |
| `EXP-12` | Maniobra próxima al límite ($R=5{,}5\text{ m}$ atrás, $90^\circ$) | ODE RK4 + detección $\gamma > 85^\circ$ | `maxArtic=133.62°`, `anyArticExceeded=true` | `4.60e-10 m` remolque | **APROBADO** (sin autocolisión) |
| `EXP-13` | Inducción de *jackknifing* atrás ($\gamma_0=5^\circ$, recta `18 m`) | ODE RK4 | `maxArtic=153.23°`, `anyArticExceeded=true` | `9.69e-11 m` remolque | **APROBADO** (detección angular) |
| `EXP-14` | Maniobra junto a muro y pilar circular próximos | Dist. analítica `0,225 m < 0,50 m` | `minClearance=0.225 m` (`MARGIN_VIOLATION`) | `0.000 m` (exacto) | **APROBADO** |
| `EXP-15` | Colisión contra bordillo circular en arco (`arc_curb`) | Shapely: corte `0,000 m` e interior `0,000 m` | `1.740303 m` (`false`) y `1.726384 m` (`false`) | **`+1,740 m` falso negativo** | **RECHAZADO (CRÍTICO)** |
| `EXP-16` | Flota de 5 tipologías (turismo a camión articulado T) | Cotas y barrido proporcionales | Barridos `2,425` / `3,021` / `4,716` / `6,022` / `5,550 m` | `coach_bus_15m` mide `13,70 m` (`-1,30 m`) | **APROBADO PARCIAL** (cotas bus) |
| `EXP-17` | Multicuerpo (`road_train_1875` y `ems_megatruck_2525`) | ODE `j=0,1` y acoplamiento físico `25,25 m` | `ems`: `L_tot=16,55 m`, `trailers[1]` dentro de `[0]` | Error `j=1` hasta `1.33e-5 m`, telescopaje EMS | **RECHAZADO (CRÍTICO)** |
| `EXP-18` | Transición avance $\leftrightarrow$ retroceso con cúspide $>105^\circ$ (*spline*) | Continuidad $C^0/G^1$ y $\eta_{\text{slip}}=0$ | Salto `0.6617 m`, $\eta_{\text{slip}}=0{,}99997$, bucle $R=0{,}36\text{ m}$ | `0,6617 m` salto de eje en 1 paso | **RECHAZADO (CRÍTICO)** |

## 3. Conclusión de la campaña prioritaria de marcha atrás

La campaña específica sobre maniobras en retroceso (`EXP-09` a `EXP-13` y `EXP-18`) demuestra que la ecuación cinemática base de TurnSim en modo RK4 directo (`straight`, `arc` y `fillet` con inversión explícita) reproduce el comportamiento físico de la tractriz invertida con exactitud casi analítica ($10^{-9\circ}$ a $10^{-10}\text{ m}$), sin deslizamiento transversal y detectando el crecimiento exponencial de $\gamma$ hasta el *jackknifing*. Por el contrario, el flujo interactivo por *spline* (`trailer-first`, que se activa al trazar puntos marcha atrás en la interfaz) invalida las hipótesis no holónomas del simulador al deslizar lateralmente la tractora, suprimir avisos de saturación y telescopar poses en cúspides.
