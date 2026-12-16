# 05. Veredicto técnico independiente final

## 1. Dictamen oficial

**Categoría del veredicto:** **VALIDADO CON LIMITACIONES**

Tras auditar de forma independiente el código fuente, los paquetes autónomos compilados y el comportamiento numérico y geométrico del commit candidato `8ec7a4ac877831d4d7c78b29bc026e239ad8c66e` (rama `fix/auditoria-tecnica-turnsim`), se concluye que TurnSim ha resuelto de manera efectiva y demostrable los cinco errores críticos y los ocho errores altos que invalidaban flujos principales en la versión previa `87bf103`. Las funcionalidades nucleares del simulador operan con precisión verificada dentro del ámbito de diseño geométrico viario a baja velocidad, sujetas a las limitaciones físicas del modelo y a siete defectos residuales acotados de severidad baja a media (`NF-01` a `NF-07`).

---

## 2. Delimitación expresa del alcance validado

### 2.1. Funcionalidades verificadas

- **Integración cinemática directa e inversa sobre primitivas paramétricas (`straight`, `arc` y `clothoid`):** Verificada con orden empírico $p \approx 4,00$ y errores frente a `SciPy DOP853` inferiores a $10^{-8}\text{ m}$ (habitualmente $10^{-13}\text{ a }10^{-10}\text{ m}$) para vehículos rígidos, articulados de un semirremolque y conjuntos multicuerpo de dos remolques (`road_train_1875` y `ems_megatruck_2525`), tanto en avance como en marcha atrás y desde configuraciones inicialmente acodadas.
- **Maniobras combinadas con inversión de marcha en modo polilínea (`fillet`) y *spline* con cúspides explícitas:** Verificada la continuidad espacial sin teletransporte en los puntos de cambio de sentido (`PI-05`, saltos $\le 0,063\text{ m}$) y la alineación tangencial tras cúspides con desvío angular (`C-14`).
- **Seguimiento automático de ruta en avance (`simulatePathFollowing`, Pure Pursuit) y *splines* en avance factibles ($R \ge R_{\min}$):** Verificado orden $p = 2,00$ en guiado por eje director delantero (`16,7\;\mu\text{m}` de error a paso `0,05 m`), ausencia de deslizamiento lateral no holónomo y activación fiel de banderas `anySteerExceeded` y `anyArticulationExceeded`.
- **Generación de envolventes barridas y márgenes de seguridad (`computeSweptEnvelope`):** Verificada la validez topológica de los polígonos de Jordan generados por `ClipperLib`, discrepancia de área inferior al `0,07 %` frente a `Shapely`, reducción de la invasión cordal interior a `~11 mm` ($\Delta\theta_{\max} = 0,25^\circ$), propagación de múltiples islas `envelopePolygons` y cálculo correcto de cajas OBB en trenes multicuerpo (`C-11`).
- **Detección continua y discreta de colisiones (`evaluateObstacleInterferences`):** Verificada contra polígonos cerrados, polilíneas abiertas (`boundary`, `road_edge`), círculos y bordillos en arco circular (`polygonToArcDistance` con error `0,000000 m` en cruces `0/2\pi`, ángulos invertidos y concavidades interiores), captura CCD de obstáculos finos entre estados consecutivos sin falsos positivos a paso `0,5°–2,0°`, y precedencia `COLLISION > RESTRICTED_INVASION > NOT_EVALUABLE > MARGIN_VIOLATION > CLEAR`.
- **Ensayo reglamentario europeo UE 1230/2012 / 2021/535 sobre el catálogo incorporado:** Verificada la medición exacta sobre las cuatro aristas de cada carrocería con `0/18` falsos positivos y precisión $\le 1,53\text{ mm}$ respecto a la corona analítica estacionaria en rígidos y articulados simples.
- **Catálogo de 18 vehículos, Norma 3.1-IC e informes técnicos HTML/PDF, Markdown y SVG:** Verificados los radios entre paredes de los cuatro vehículos patrón españoles (`C-06`), ausencia de déficits de dirección (`0/18`), ausencia de solapes en `ems_megatruck_2525`, rechazo normativo ante `MARGIN_VIOLATION`, longitudes reales de *spline*, formato de clotoides sin `NaN`, generación limpia de informes en vehículos rígidos y ejecución del Web Worker empaquetado.

### 2.2. Funcionalidades no verificadas en esta auditoría

- **Renderizado visual interactivo en navegador real (Canvas 2D, contexto WebGL Three.js y maquetación CSS a `1440x900`):** La auditoría ha verificado estáticamente el código de [viewer2d.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/view2d/viewer2d.js), [viewer3d.js](file:///home/emilio/Documentos/GIT/TurnSim/web/js/view3d/viewer3d.js), [styles.css](file:///home/emilio/Documentos/GIT/TurnSim/web/css/styles.css) y la ejecución del paquete en `node:vm`, pero no se ha ejecutado una sesión gráfica interactiva en navegador con GPU/WebGL ni teselas remotas PNOA/XYZ en vivo.
- **Apertura directa del archivo DXF exportado en una instalación comercial de Autodesk AutoCAD / Civil 3D:** La verificación detectó por inspección normativa del formato el desajuste `$ACADVER = AC1015` frente a entidades R12 (`NF-02`), comprobando con éxito la lectura de `102` entidades en el importador propio `parseDXF`, sin disponer del binario privativo de AutoCAD en el entorno de pruebas.

### 2.3. Errores pendientes identificados

Quedan documentados en [04_REGRESIONES_Y_NUEVOS_HALLAZGOS.md](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/04_REGRESIONES_Y_NUEVOS_HALLAZGOS.md) siete defectos acotados:

1. `NF-01` (Medio): Pico terminal de dirección en los últimos `0,15 m` de *splines* en marcha atrás con error transversal residual (`> 0,25 m`), que activa conservadoramente `anySteerExceeded: true` (`NOT_EVALUABLE`).
2. `NF-02` (Medio, regresión CAD): Cabecera DXF `$ACADVER = AC1015` combinada con entidades `POLYLINE / VERTEX` R12 sin códigos `5` ni `100`.
3. `NF-03` (Medio): Falta de comprobación `!sim.summary.anySteerExceeded` en `evaluateEURegulation1230Maneuverability` para vehículos personalizados con ángulo máximo de giro restringido.
4. `NF-04` (Medio-Bajo): Salto espacial de reenganche (`1,76–6,96 m`) al salir de una saturación mecánica en *splines* en avance físicamente inviables (ya marcadas como `NOT_EVALUABLE`).
5. `NF-05` (Bajo-Medio): Desfase longitudinal de `+0,655 m` en `createOBB` y malla 3D únicamente cuando el usuario habilita de forma manual `hasSelfSteeringAxle: true` (o `-0,120 m` con `applyTireScrubCorrection: true`).
6. `NF-06` (Bajo): Omisión de autocolisión entre remolques cuando se llama directamente por código a `evaluateObstacleInterferences(states, obstacles)` sin pasar `simResult` ni `options.vehicle`.
7. `NF-07` (Bajo): Fallback positivo `+(rearOverhang || 0)` en clotoides de multicuerpos personalizados sin `hitchOffset`, duplicidad de `2` polilíneas de huella en DXF multicuerpo, omisión de `referenceAxes` en `#btn-export-svg` y `envelopeHoles` restringido a la isla principal.

### 2.4. Limitaciones matemáticas y físicas del modelo

- **Cinemática puramente geométrica a muy baja velocidad ($v \le 15\text{ km/h}$):** No contempla fuerzas laterales neumático-calzada, ángulos de deriva dinámica, transferencia de carga, peralte, rozamiento húmedo/hielo ni riesgo de vuelco.
- **Modelización de ejes múltiples mediante eje único equivalente ($L_{\text{eff}}$):** Los bogies tándem y trídem se reducen a su centro efectivo de rotación; no se calcula el arrastre transversal neumático a neumático ni sistemas de dirección trasera activa gobernada electrónicamente.
- **Análisis bidimensional en planta (2D):** Las envolventes y distancias a obstáculos carecen de comprobación volumétrica 3D de gálibos verticales, pendientes longitudinales, cambios de rasante, panza del semirremolque en rampas o vuelco de voladizos sobre obstáculos de altura intermedia.
- **Estabilización en marcha atrás limitada a un único punto de articulación:** En conjuntos de dos o más remolques (`road_train_1875`, `ems_megatruck_2525`), el controlador automático de *spline* en retroceso no estabiliza activamente el segundo cuerpo remolcado, aunque detecta y rechaza cualquier exceso de articulación o autocolisión resultante.

### 2.5. Escenarios de uso considerados fiables

- Estudios de barrido en planta a velocidad de maniobra ($v \le 15\text{ km/h}$) en intersecciones urbanas, glorietas, accesos industriales, viales logísticos y muelles de carga mediante secuencias paramétricas (`straight`, `arc`, `clothoid`), polilíneas con radios de acuerdo (`fillet`, incluidas maniobras en K con inversión de marcha), seguimiento Pure Pursuit y *splines* en avance dentro de los radios mínimos mecánicos del vehículo.
- Maniobras marcha atrás definidas por tramos paramétricos (`straight`, `arc`, `clothoid`) o empalmes `fillet` en vehículos rígidos y articulados de un semirremolque, así como *splines* en marcha atrás cuyo tramo final concluya alineado dentro de `0,20 m` del eje objetivo.
- Verificación de holguras horizontales y márgenes de seguridad frente a bordillos rectos o curvos, isletas, muros, pilares y vehículos estacionados con cualquiera de los 18 perfiles del catálogo oficial.
- Evaluación reglamentaria UE 1230/2012 sobre los 18 vehículos del catálogo, generación de informes técnicos HTML/PDF y Markdown, exportación vectorial SVG e intercambio DXF con herramientas GIS/CAD tolerantes (`QGIS`, `LibreCAD` y flujo de ida y vuelta en TurnSim).

### 2.6. Escenarios que quedan fuera del ámbito validado

- Circulación a media o alta velocidad ($v > 15\text{ km/h}$), maniobras evasivas o análisis dinámico de estabilidad lateral.
- Verificación de pasos inferiores, marquesinas, rampas con cambio brusco de pendiente o cualquier escenario gobernado por gálibo vertical tridimensional.
- Maniobras automáticas marcha atrás por *spline* en trenes de carretera o megacamiones de múltiples articulaciones (`trailers.length >= 2`).
- Homologación UE 1230/2012 de vehículos personalizados con topes de dirección reducidos manualmente por debajo del ángulo requerido por la corona de `12,50 m` mientras no se aplique la corrección `NF-03`.
- Uso directo de la anchura transversal OBB (`maxSweptWidthM`) o de la posición visual de la caja 3D en perfiles personalizados que activen `hasSelfSteeringAxle: true` mientras no se aplique `NF-05` (la envolvente poligonal Clipper 2D y las colisiones sí son válidas en dicho caso).
- Importación directa sin conversión previa de archivos DXF en versiones estrictas de Autodesk AutoCAD / Civil 3D mientras se mantenga la cabecera `$ACADVER = AC1015` sobre entidades R12 (`NF-02`).

---

## 3. Reproducibilidad de las evidencias

Para reproducir íntegramente las comprobaciones de esta auditoría desde la raíz del repositorio `/home/emilio/Documentos/GIT/TurnSim` sin alterar ningún archivo del proyecto:

```bash
node AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/scripts_y_evidencias/phase6_turnsim_probe.mjs
python3 AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/scripts_y_evidencias/phase6_independent_verifier.py
```

Archivos de soporte generados en `AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/scripts_y_evidencias/`:

- [phase6_turnsim_probe.mjs](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/scripts_y_evidencias/phase6_turnsim_probe.mjs): Sondeo de solo lectura sobre el motor, detector de colisiones, envolventes, exportadores y Worker en `node:vm`.
- [phase6_independent_verifier.py](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/scripts_y_evidencias/phase6_independent_verifier.py): Verificador matemático y geométrico externo con `SciPy DOP853`, soluciones analíticas cerradas y `Shapely`.
- [phase6_turnsim_probe_outputs.json](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/scripts_y_evidencias/phase6_turnsim_probe_outputs.json) y [phase6_verification_results.json](file:///home/emilio/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_INDEPENDIENTE_FINAL/scripts_y_evidencias/phase6_verification_results.json): Resultados numéricos completos y hashes SHA-256 de los artefactos auditados.
