# 11. Bibliografía y referencias normativas y científicas

Esta relación recoge exclusivamente las fuentes científicas, técnicas y normativas contrastadas y aplicables a los modelos evaluados en esta auditoría, delimitando sus variables, hipótesis y ámbito de validez respecto al alcance real de TurnSim.

---

## 1. Cinemática y dinámica vehicular

1. **Gillespie, T. D.** (1992). *Fundamentals of Vehicle Dynamics*. Society of Automotive Engineers (SAE), Warrendale, PA.
   - *Aplicación en la auditoría:* Modelo bicicleta de Ackermann a baja velocidad ($R = L/\tan\delta$, capítulo 6), geometría de giro diferencial entre rueda interior y exterior y contraste entre cinemática pura ($\alpha_{\text{deriva}} \approx 0$) y régimen dinámico lateral.
   - *Ámbito de validez:* Aplicable directamente al modelo de TurnSim bajo hipótesis de velocidad reducida ($V \le 15\text{ km/h}$), sin aceleración lateral significativa ni deformación elástica de neumáticos.

2. **Wong, J. Y.** (2008). *Theory of Ground Vehicles* (4.ª ed.). John Wiley & Sons, Hoboken, NJ.
   - *Aplicación en la auditoría:* Cinemática de conjuntos tractor-semirremolque, trayectoria transitoria de la tractriz, desplazamiento de quinta rueda respecto al eje motriz ($h$) y análisis geométrico de anchuras barridas.
   - *Ámbito de validez:* Fundamenta las ecuaciones diferenciales de articulación auditadas en `kinematics.js` y la fórmula estacionaria $\gamma^*$.

3. **Pacejka, H. B.** (2012). *Tire and Vehicle Dynamics* (3.ª ed.). Butterworth-Heinemann / SAE.
   - *Aplicación en la auditoría:* Referencia de frontera para establecer explícitamente lo que **no** está modelado en TurnSim: rigidez de deriva (*cornering stiffness*), saturación no lineal de adherencia (*Magic Formula*), transferencia de pesos y fricción de arrastre transversal (*scrubbing*) en ejes múltiples tándem o trídem.

4. **Altafini, C., Speranzon, A. & Wahlberg, B.** (2001). *A feedback control scheme for reversing a truck and trailer vehicle*. IEEE Transactions on Robotics and Automation, 17(6), 915-922.
   - *Aplicación en la auditoría:* Marco de referencia teórico para el control estabilizante en marcha atrás respetando la restricción no holónoma $-\dot{x}\sin\theta + \dot{y}\cos\theta = 0$, contrastado frente a la heurística inversa *trailer-first* implementada en `kinematics.js:1258-1415`.

## 2. Normativa técnica de maniobrabilidad, diseño viario y pesos y dimensiones

5. **SAE International — Norma SAE J695** (*Turning Ability and Off Tracking — Motor Vehicles*).
   - *Aplicación en la auditoría:* Definición normalizada de radios de giro exteriores (*curb-to-curb* y *wall-to-wall*), desplazamiento transversal (*off-tracking*) en estado estacionario y transitorio, y referencia metodológica para diferencia entre centro de eje y esquina delantera exterior.

6. **ISO 14791** (*Road vehicles — Heavy commercial vehicle combinations — Lateral stability test methods*).
   - *Aplicación en la auditoría:* Referencia metodológica citada en el alcance general para deslindar maniobras dinámicas de alta velocidad (fuera del alcance de TurnSim) de los ensayos geométricos de baja velocidad que TurnSim sí pretende resolver.

7. **Reglamento (UE) n.º 1230/2012 de la Comisión** (Anexo I y Anexo XIII) y **Directiva 96/53/CE del Consejo** (modificada por Directiva (UE) 2015/719).
   - *Aplicación en la auditoría:* Ensayo de corona circular normativa de entrada en tangencia sobre circunferencia exterior $R_{\text{ext}} = 12{,}50\text{ m}$ y corona interior $R_{\text{int}} = 5{,}30\text{ m}$, límite de barrido trasero (*tail swing*) de `0,80 m` en vehículos de mercancías (`1,20 m` en autobuses), ancho máximo general de `2,55 m` con excepción de `2,60 m` para carrocerías acondicionadas ATP, longitud máxima articulada de `16,50 m` y conjuntos modulares EMS (`25,25 m`).
   - *Hipótesis:* Se aplica en `evaluateEURegulation1230Maneuverability` (`collisions.js:982`) y `validateVehicleParams` (`vehicles.js:950`).

8. **Ministerio de Fomento / Dirección General de Carreteras (España) — Norma 3.1-IC «Trazado»** (Orden FOM/273/2016, Anexo 3, Tabla A3.1) y **Guía de Nudos Viarios (Orden Circular 32/2012)**.
   - *Aplicación en la auditoría:* Vehículos patrón españoles `F`, `C`, `A` y `T`, radios mínimos de giro en trayectoria delantera y contraste con los valores definidos en `vehicles.js` y `scripts/test_normativa_espanola.mjs`.

9. **Reglamento General de Vehículos (España) — Real Decreto 2822/1998, Anexo IX**.
   - *Aplicación en la auditoría:* Cotas reglamentarias de longitud (`12,00 m` rígidos, `16,50 m` articulados, `18,75 m` trenes de carretera) y anchura (`2,55 m` / `2,60 m` superestructuras frigoríficas), usadas como criterio de contraste para los fallos de `buildNormativeComplianceSummary`.

## 3. Métodos numéricos y geometría computacional

10. **Hairer, E., Nørsett, S. P. & Wanner, G.** (1993). *Solving Ordinary Differential Equations I: Nonstiff Problems* (2.ª ed.). Springer.
    - *Aplicación en la auditoría:* Propiedades de convergencia de orden 4 del método clásico Runge-Kutta (`updateTrailerArcRK4`) frente a la degradación a orden 2 cuando la función forzadora se aproxima por secante cordal o regla del punto medio (`updateTrailerRK4`).

11. **Vatti, B. R.** (1992). *A generic solution to polygon clipping*. Communications of the ACM, 35(7), 56-63.
    - *Aplicación en la auditoría:* Fundamento algorítmico real de la biblioteca ClipperLib (`web/js/vendor/clipper.js`) utilizada por TurnSim para la unión de envolventes de barrido y el desplazamiento perimetral *offset* de Minkowski (en contraste con el recorte lineal de Liang-Barsky erróneamente mencionado en `README.md`).
