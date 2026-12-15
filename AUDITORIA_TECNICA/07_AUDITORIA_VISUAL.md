# 07. Auditoría de visualización 2D y 3D

## 1. Correspondencia de coordenadas y transformación 2D $\leftrightarrow$ 3D

El visor plano [web/js/view2d/viewer2d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view2d/viewer2d.js) dibuja en metros mediante una transformación afín de cámara sobre HTML5 Canvas, respetando las coordenadas absolutas de `simResult.states[k]` y la escala métrica del plano.

Por su parte, el visor espacial [web/js/view3d/viewer3d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view3d/viewer3d.js) utiliza Three.js con el eje vertical en $+Y_{\text{3D}}$ y realiza la proyección isométrica estándar desde el plano de planta $(x_{\text{2D}}, y_{\text{2D}})$ mediante `to3D`:

$$(x_{\text{3D}},\, y_{\text{3D}},\, z_{\text{3D}}) = (x_{\text{2D}},\, \text{elev},\, -y_{\text{2D}})$$

Esta inversión de signo en el tercer eje mantiene el sistema dextrógiro de Three.js, de modo que un giro antihorario positivo $\theta$ en 2D corresponde correctamente a una rotación `rotation.y = +theta` en 3D. Para conjuntos tractor-semirremolque simples de un único cuerpo acoplado (`nTrailers = 1`), `viewer3d.js` posiciona el origen local del grupo `trailer` sobre la quinta rueda $(h_x, 0, -h_y)$ con rotación independiente `this.trailerGroup.rotation.y = s.theading`, garantizando visualmente el pivote real en quinta rueda sin arrastre rígido con la tractora.

## 2. Desviaciones críticas entre el estado calculado y los visores

Pese a la correcta transformación de ejes para conjuntos simples, la auditoría conjunta mediante inspección de código y `audit_visual_sync.mjs` demostró discrepancias críticas en vehículos multicuerpo y en sincronización:

### 2.1. Omisión completa de `trailers[1]` en 2D y 3D (`CRÍTICO`)

Tanto en `viewer2d.js` (fantasmas, polígonos activos en `_drawActiveVehicle` líneas 1967-1987, ejes y trazas) como en `viewer3d.js` (`_rebuildVehicleMeshes` líneas 1186-1226 y actualización de fotograma 724-727), ambos visores leen exclusivamente los campos simples heredados `s.trailerPolygon`, `s.trailerAxles` y `s.theading` (`trailers[0]`) e **ignoran el arreglo `s.trailers[1..n]`**. Como demostró [visual_sync_report.json](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/visual_sync_report.json):

- En `ems_megatruck_2525` y `road_train_1875`, el motor calcula `states[k].trailers.length === 2`, pero tanto la planta 2D como la vista 3D omiten por completo la existencia visual de la segunda unidad articulada.

### 2.2. Asignación errónea de malla en `road_train_1875` en 3D (`CRÍTICO`)

En `road_train_1875`, el parámetro heredado `vehicle.trailer` apunta a la caja secundaria de `8,20 m` (`wheelbase = 4.80 m`), mientras `trailers[0]` corresponde a la lanza del dolly (`drawbar_dolly`, `wheelbase = 2.20 m`). Como `_rebuildVehicleMeshes` en `viewer3d.js:1186-1226` construye la malla única usando `this.vehicle.trailer` (`8,20 m`) pero en cada fotograma (`724-727`) la sitúa en las coordenadas y orientación `s.theading` del dolly (`trailers[0]`), la escena 3D superpone visualmente un remolque completo de `8,20 m` directamente sobre el eje delantero de la lanza giratoria, contradiciendo las posiciones calculadas por el motor.

### 2.3. Desincronización temporal por diferimiento en `app.js` y geometrías simplificadas (`ALTO` / `MEDIO`)

- **Diferimiento de carga 3D (`app.js:2914-2926, 3025-3029`):** cuando la interfaz está en modo `"Planta 2D"`, `recomputeAll()` almacena el nuevo resultado en `this._pending3DData` sin invocar inmediatamente `viewer3D.setData()`, pero acto seguido ejecuta `_syncFrameToViewers()` llamando a `viewer3D.setStateIndex()` sobre el estado de la simulación anterior, produciendo incoherencias de índice temporal y pérdida de capas al alternar vistas sin recálculo posterior.
- **Colapso de 2 ejes a 1 eje y vía trasera fija en 3D (`viewer3d.js:1168-1181, 1215-1223`):** la construcción de ruedas en el semirremolque 3D solo distingue `axleCount === 3` frente a `[0]`, colapsando cualquier remolque de 2 ejes (`axleCount === 2`) a un único eje central, mientras la vía de las ruedas traseras de la tractora permanece hardcodeada en `±1.12 m` en vez de utilizar `tractor.trackWidthRear / 2`.
- **Ausencia de giro Ackermann en ruedas delanteras 2D/3D (`viewer2d.js:2016-2018`, `viewer3d.js:719-722`):** ambos visores rotan las dos ruedas delanteras exactamente el ángulo equivalente central `s.steerAngleRad`, sin distinguir rueda interior y exterior.
- **Huellas y vectores de interferencia:** `_drawInterferenceVectors` está definido en `viewer2d.js:1912-1965` pero nunca es invocado desde `render()`; igualmente, `viewer3d.js:1006-1011` omite las líneas 3D de huellas del eje motriz trasero de la tractora.
- **Malla 3D de quinta rueda fija (`viewer3d.js:1140-1161`):** la cabina corta de tractocamión y la plataforma de quinta rueda se renderizan incluso en vehículos rígidos y trenes de carretera de lanza.
- **Precedencia de centro de teselas (`viewer2d.js:1446-1447`, `viewer3d.js:583-584`):** dado que `pnoaConfig.centerLat/Lon` se inicializan con valores numéricos finitos por defecto (`40.3872, -3.8785`), el operador `this.pnoaConfig?.centerLat ?? this.xyzConfig?.centerLat` impide que `xyzConfig` prevalezca automáticamente cuando PNOA está desactivado pero inicializado.

## 3. Verificación en navegador *headless* (`TurnSim_Standalone.html`)

La ejecución directa mediante `google-chrome --headless --enable-unsafe-swiftshader --no-sandbox --window-size=1440,900 --screenshot=... file:///.../TurnSim_Standalone.html` confirmó la carga íntegra del punto de entrada autónomo (`chrome_dom_check.txt` de `1.412.543` bytes, salida `0`) y su renderizado visual (`chrome_standalone_check.png`), evidenciando adicionalmente que en portátiles `1440x900` la barra inferior de control de reproducción y la caja de mapas base colisionan ligeramente en el borde inferior con la barra de coordenadas y escala. Por limitaciones de GPU virtualizada del entorno *headless* (`SwiftShader`), la renderización interactiva WebGL en tiempo real del visor 3D bajo carga dinámica continua quedó verificada en código y sincronización de estado más no mediante captura interactiva multi-frame WebGL.
