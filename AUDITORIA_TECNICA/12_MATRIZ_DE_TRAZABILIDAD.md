# 12. Matriz de aceptación técnica y trazabilidad

## 1. Evaluación expresa de la Matriz de Aceptación Técnica (Sección 12)

Ningún requisito se da por superado por la mera existencia de una función o prueba nominal en el repositorio. El estado de cada requisito deriva exclusivamente de las pruebas independientes ejecutadas y del análisis del código real.

| Requisito | Criterio de aceptación | Estado auditado | Evidencia objetiva y alcance exacto |
| :--- | :--- | :---: | :--- |
| **Cinemática de la tractora** | Ecuaciones correctas y verificadas | **PARCIAL** | Modelo bicicleta $R=L/\tan\delta$ verificado en avance/retroceso directo (`EXP-01..09`, err $\le 1{,}2\times 10^{-10}\text{ m}$). Falla por saturación silenciosa en `front_axle` (`EXP-07`), linealización $\delta/L$ y falta de límite en *spline* avance (`H-09`, `H-10`). |
| **Articulación** | Restricciones geométricas respetadas | **RECHAZADO (PARCIAL)** | Conservación rígida $\le 7{,}1\times 10^{-15}\text{ m}$ en 1 semirremolque (`EXP-02`, `EXP-03`). Invalidado en `ems_megatruck_2525` por telescopaje de `hitchOffset = +4.100` (`H-04`) y desplazamiento por `computeEffectiveTrailerWheelbase` (`H-17`). |
| **Marcha atrás** | Modelo y comportamiento coherentes | **RECHAZADO (PARCIAL)** | Coherencia exacta en RK4 directo (`EXP-09`: $1{,}94\times 10^{-9\circ}$, `EXP-10..13`: $\eta_{\text{slip}}=0$). Invalidado en trazado interactivo por *spline* `trailer-first` con deslizamiento lateral hasta $87{,}8\text{–}99{,}99\,\%$ y teletransporte (`H-02`, `H-03`). |
| **Integración RK4** | Implementación y convergencia verificadas | **PARCIAL** | `updateTrailerArcRK4` logra orden empírico $p \approx 4{,}05$ en arcos (`EXP-02`); `updateTrailerRK4` (clotoides, *splines* y `j >= 1`) converge a orden $p = 2{,}00$ por velocidad cordal (`H-11`). |
| **Dirección** | Relación geométrica correcta | **RECHAZADO** | Incoherencia $\delta_{\max} < \delta_{\text{equiv}}$ en 14 de 18 vehículos del catálogo (`H-17`) y silenciamiento de `exceedsMaxSteer` tras recorte en `front_axle` y *spline* inverso (`H-09`). |
| **Jackknifing** | Detección contrastada | **PARCIAL** | Detectado correctamente en RK4 directo a $>85^\circ$ (`EXP-10`, `EXP-12`, `EXP-13`). Ocultado en *spline* marcha atrás por tope `0.82 * maxArticDeg` (`EXP-11`: $23{,}12^\circ$ falsos, `H-02`) y sin autocolisión física previa a $85^\circ$ (`H-15`). |
| **Envolvente** | Cobertura geométrica completa dentro de tolerancia | **PARCIAL** | Error $< 1{,}5\,\%$ y subestimación $\le 0{,}09\text{ m}^2$ por debajo de 300 cápsulas (`EXP-02..08`). Se degrada al $3{,}70\,\%$ ($0{,}30\text{ m}$ Hausdorff) sobre 300 cápsulas (`LONG_THINNING_300`) y descarta `exPolygons[1..k]` (`H-13`). |
| **Huellas** | Trayectorias de ruedas coherentes | **RECHAZADO** | Faltan por completo en ejes tándem (`axleCount === 2`), en `trailers[1]` de multicuerpo, en capas DXF y en ruedas traseras del visor 3D (`H-14`). |
| **Colisiones** | Sin falsos negativos en casos de prueba | **RECHAZADO** | Robusto en polígonos/círculos con CCD (`EXP-14`: $0{,}000\text{ m}$ error), pero sufre **falso negativo crítico** (`1.740 m` vs `0.000 m`) ante bordillos `arc_curb` secantes o interiores (`EXP-15`, `H-01`) y carece de autocolisión (`H-15`). |
| **Visor 2D** | Correspondencia con el motor | **PARCIAL** | Exacto en rigidez ($\le 7{,}1\times 10^{-15}\text{ m}$) para 0 o 1 remolque. Omite por completo `trailers[1]` (`H-06`) y `_drawInterferenceVectors` nunca se llama (`H-26`). |
| **Visor 3D** | Correspondencia con el motor | **RECHAZADO** | Pivote quinta rueda verificado en 1 semirremolque, pero omite `trailers[1]` (`H-06`), asigna malla errónea en `road_train_1875` (`H-07`), colapsa 2 ejes a 1 eje (`H-20`) y renderizado WebGL dinámico en navegador queda **pendiente de validación en hardware con GPU**. |
| **Sincronización** | Mismo estado y mismo instante | **PARCIAL** | Paridad nominal en vista dual activa; desfase posible al recalcular en vista 2D por diferimiento de `_pending3DData` antes de `_syncFrameToViewers` (`H-19`). |
| **Exportaciones** | Geometría y escala verificadas | **RECHAZADO** | Escala correcta en vehículo simple, pero omiten `trailers[1]` en DXF/SVG/PDF (`H-06`), omiten huellas en DXF (`H-14`), pierden `isRigid` y rechazan frigoríficos `2,60 m` (`H-18`). |
| **Reproducibilidad** | Resultados deterministas | **APROBADO** | Mismos parámetros producen salida bit a bit reproducible en `export_turnsim_cases.mjs` y `TurnSim_Standalone.html`; las 5 versiones HTML comparten SHA-256 `d8eb3e1d1a...` (`H-28`). |

---

## 2. Matriz de trazabilidad cruzada (módulos $\leftrightarrow$ ensayos $\leftrightarrow$ hallazgos $\leftrightarrow$ informes)

| Dominio técnico | Módulos fuente | Ensayos reproducibles | Hallazgos asociados | Informe principal |
| :--- | :--- | :--- | :--- | :--- |
| Cinemática bicicleta y tractriz | `kinematics.js`, `vehicles.js` | `EXP-01`..`EXP-13`, `EXP-18` | `H-02`, `H-03`, `H-09`, `H-10`, `H-12` | [03_AUDITORIA_CINEMATICA.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/03_AUDITORIA_CINEMATICA.md) |
| Integración RK4 y convergencia | `kinematics.js`, `envelope.js` | Series `arc` y `clothoid`, `EXP-09`, `EXP-17` | `H-11`, `H-23`, `H-24`, `H-35` | [04_AUDITORIA_NUMERICA.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/04_AUDITORIA_NUMERICA.md) |
| Envolventes Clipper y huellas | `envelope.js`, `vendor/clipper.js` | `EXP-02`, `EXP-03`, `EXP-05`, `EXP-06`, `EXP-08`, `LONG_THINNING_300` | `H-13`, `H-14`, `H-32`, `H-34` | [05_AUDITORIA_GEOMETRICA.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/05_AUDITORIA_GEOMETRICA.md) |
| Detección de colisiones y UE 1230/2012 | `collisions.js` | `EXP-14`, `EXP-15` | `H-01`, `H-15`, `H-16`, `H-21`, `H-22`, `H-31` | [05_AUDITORIA_GEOMETRICA.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/05_AUDITORIA_GEOMETRICA.md) |
| Catálogo, TOML y dimensiones | `vehicles.js`, `models/*.toml` | `catalogAudit` (18 vehículos), `EXP-16`, `EXP-17` | `H-04`, `H-05`, `H-17`, `H-29` | [06_AUDITORIA_VEHICULOS.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/06_AUDITORIA_VEHICULOS.md) |
| Visores 2D / 3D y navegación | `viewer2d.js`, `viewer3d.js`, `app.js` | `visual_sync_report.json`, `chrome_standalone_check.png` | `H-06`, `H-07`, `H-19`, `H-20`, `H-25`, `H-26`, `H-27`, `H-33` | [07_AUDITORIA_VISUAL.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/07_AUDITORIA_VISUAL.md) |
| Exportación CAD/SVG e informes | `exporters.js` | `audit_visual_sync.mjs` | `H-06`, `H-14`, `H-18`, `H-31` | [02_ARQUITECTURA.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/02_ARQUITECTURA.md) |
| Baterías de regresión e integración | `tests/test_engine.mjs`, `scripts/*` | `67/67` + `20/20` + `EXP-01..18` | `H-08`, `H-28`, `H-30`, `H-36` | [08_VALIDACION_EXPERIMENTAL.md](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/08_VALIDACION_EXPERIMENTAL.md) |
