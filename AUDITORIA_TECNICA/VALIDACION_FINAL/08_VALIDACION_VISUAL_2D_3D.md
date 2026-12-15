# 08. Validación visual 2D y 3D en navegador (Fase G)

La validación visual se ejecutó simultáneamente mediante métricas de rigidez e invariancia en [audit_visual_and_exports.mjs](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/audit_visual_and_exports.mjs) y pruebas reales en navegador WebView/Chromium sobre el servidor local `http://127.0.0.1:8765` (resolución `1440x900`). Todas las capturas verificadas se archivan en [evidencias/](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias).

## 1. Coherencia geométrica métrica entre motor y visores

| Vehículo | Estados | Error máx. longitud tractora (m) | Error máx. anchura tractora (m) | Error máx. longitud remolques (m) | Error máx. anchura remolques (m) | Ortogonalidad |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| `spain_camion_articulado_t` | `291` | `4.44e-15` | `3.55e-15` | `5.33e-15` | `4.00e-15` | `1.22e-15` |
| `ems_megatruck_2525` | `191` | `4.44e-15` | `4.44e-15` | `7.11e-15` (`j=0`), `3.55e-15` (`j=1`) | `4.44e-15` (`j=0`), `3.55e-15` (`j=1`) | `1.23e-15` |
| `road_train_1875` | `191` | `5.33e-15` | `4.00e-15` | `3.11e-15` (`j=0`), `5.33e-15` (`j=1`) | `3.55e-15` (`j=0`), `4.00e-15` (`j=1`) | `2.82e-15` |

La invariancia rígida de todos los polígonos y la correspondencia de ejes entre los estados calculados por el motor y los grupos 2D/3D se mantiene dentro de la precisión máquina ($\le 7.11\times 10^{-15}\text{ m}$).

## 2. Verificación simultánea 2D+3D en navegador real

Los tres puntos de entrada HTML ([index.html](file:///home/jesus/Documentos/GIT/TurnSim/index.html), [simulacion_threejs.html](file:///home/jesus/Documentos/GIT/TurnSim/simulacion_threejs.html) y [TurnSim_Standalone.html](file:///home/jesus/Documentos/GIT/TurnSim/TurnSim_Standalone.html)) cargaron con respuesta HTTP `200` y **cero errores de consola o WebGL**.

| Comprobación visual | Evidencia archivada | Resultado observado |
| :--- | :--- | :--- |
| Carga inicial `1440x900` y solape de barra inferior (`H-36`) | [01_initial_1440x900.png](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias/01_initial_1440x900.png) | Solapamiento vertical confirmado (`~12 px`): `.bottom-timeline-bar` (`y=840..888`) cubre parcialmente el borde superior de `.cad-statusbar` (`y=876..900`); `📍 Ir al PK crítico` se divide en 3 líneas y `📘` desborda en cabecera |
| Vista `Dividida 2D+3D` al 50% con `spain_camion_articulado_t` (`PK 24.82 m`) | [02_articulated_T_2d3d_50pct.png](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias/02_articulated_T_2d3d_50pct.png) | Correspondencia geométrica y temporal exacta entre 2D y 3D: tractora, quinta rueda, trídem (3 ejes), huellas, envolvente (`5.29 m`) y obstáculos coinciden sin desfase. La barra flotante `Planta 2D / Visor 3D / Dividida 2D+3D` solapa `Trazar/Editar ruta` |
| Megacamión EMS 25,25 m en `2D+3D` al 55% (`PK 28.09 m`, `H-06`) | [03_ems_2525_2d3d_55pct.png](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias/03_ems_2525_2d3d_55pct.png) | Ambos semirremolques (`trailers[0]` trídem y `trailers[1]` tándem, franja verde en 3D) se renderizan y articulan coherentemente en 2D y 3D (`L_total: 25.250 m`, barrido `6.44 m`). Defecto UI en tarjeta lateral: muestra `✓ undefined` y `Fuente:` vacía |
| Tren de carretera 18,75 m en `2D+3D` al 70% (`PK 36.58 m`, `H-07`) | [04_road_train_1875_2d3d_70pct.png](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias/04_road_train_1875_2d3d_70pct.png) | En 3D se diferencia con claridad el camión rígido 3 ejes, el *dolly* bajo gris de 1 eje (`trailers[0]`) y la caja trasera blanca con franja cian de 2 ejes (`trailers[1]`), en plena coherencia con el 2D (`L_total: 17.500 m`). Mismo texto `undefined` en ficha lateral |
| Sincronización `2D -> 3D` (`H-19`) y ocultación de quinta rueda (`H-27`) con rígido al 80% (`PK 40.93 m`) | [05_rigid_2axle_3d_80pct.png](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias/05_rigid_2axle_3d_80pct.png) | Al editar vehículo y avanzar el deslizador en 2D y pasar a `Visor 3D`, la escena 3D muestra `rigid_truck_2axle` exactamente en `PK 40.93 m` sin quinta rueda. Discrepancia menor: la etiqueta inline izquierda mantiene `γ=1.1°` mientras el indicador derecho muestra `γ: N/A (Rígido)` |
| Idioma `EN` (`#btn-lang-toggle`) y tema claro (`#btn-theme-toggle`) | [06_lang_en_toggle.png](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias/06_lang_en_toggle.png), [07_light_theme_2d3d.png](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias/07_light_theme_2d3d.png) | Al cambiar a `EN`, solo cambia el título de la etapa lateral (`2. Vehicle Selection & Dimensions`) y `XYZ Service`, quedando el resto en español. En modo claro las escenas 2D y 3D se leen bien, pero los `<select>` deshabilitados tienen bajo contraste gris sobre gris |
| Carga independiente de `simulacion_threejs.html` y `TurnSim_Standalone.html` | [08_simulacion_threejs.png](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias/08_simulacion_threejs.png), [09_TurnSim_Standalone.png](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/evidencias/09_TurnSim_Standalone.png) | Carga limpia, cero errores de consola, 2 `<canvas>` operativos y paridad visual completa con `index.html` |

## 3. Omisiones y detalles visuales pendientes

Aunque la paridad multicuerpo `trailers[]` en escena 2D/3D activa quedó resuelta, la inspección del código y de la interfaz confirma cuatro omisiones pendientes:

1. En [viewer2d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view2d/viewer2d.js), `fitToScene()` (`981-990`), `_findSnapPoint()` (`938-946`) y `_drawSweptCorridor()` (`1737-1764`) continúan leyendo únicamente `s.trailerPolygon` e ignorando `trailers[1..n]`.
2. `_drawInterferenceVectors()` ([viewer2d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view2d/viewer2d.js#L1924-L1977)) sigue sin invocarse desde `render()` (`H-26` en 2D).
3. Ningún visor aplica geometría Ackermann diferenciada ($\delta_{\text{int}} \neq \delta_{\text{ext}}$) en el giro visual de las ruedas directrices (`H-25`).
4. Las rutas de sincronización diferida en [app.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/app.js#L2149-L2156) no restauran `currentFrameFloat` al alternar vista y `_syncFrameToViewers` sigue invocando `viewer3D.setFrameIndex` aunque `_pending3DData` esté pendiente (`H-19`).
