# 09. Compatibilidad, exportaciones e integración (Fase H)

Este informe verifica la coherencia entre las versiones distribuidas de TurnSim, el proceso de construcción en entorno aislado, las dependencias, la persistencia y las exportaciones técnicas (`DXF`, `SVG`, `HTML/PDF` y `Markdown`), apoyándose en los datos medidos por [audit_visual_and_exports.mjs](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/audit_visual_and_exports.mjs) y la inspección directa de los módulos de interfaz y exportación.

## 1. Versiones HTML y proceso de construcción (`H-28`)

| Archivo HTML | Tamaño (bytes) | SHA-256 | Scripts `<script type="module">` | URLs externas |
| :--- | :---: | :--- | :---: | :---: |
| [index.html](file:///home/jesus/Documentos/GIT/TurnSim/index.html) | `1.433.088` | `81026fa8224ee1be5a435b3c68afce02ca0c067ba0a123a661dcaa05d4284c58` | No (monolítico IIFE) | `37` |
| [simulacion_threejs.html](file:///home/jesus/Documentos/GIT/TurnSim/simulacion_threejs.html) | `1.433.088` | `81026fa8224ee1be5a435b3c68afce02ca0c067ba0a123a661dcaa05d4284c58` | No | `37` |
| [TurnSim_Standalone.html](file:///home/jesus/Documentos/GIT/TurnSim/TurnSim_Standalone.html) | `1.433.088` | `81026fa8224ee1be5a435b3c68afce02ca0c067ba0a123a661dcaa05d4284c58` | No | `37` |
| [web/index.html](file:///home/jesus/Documentos/GIT/TurnSim/web/index.html) | `1.433.088` | `81026fa8224ee1be5a435b3c68afce02ca0c067ba0a123a661dcaa05d4284c58` | No | `37` |
| [web/simulacion_threejs.html](file:///home/jesus/Documentos/GIT/TurnSim/web/simulacion_threejs.html) | `1.433.088` | `81026fa8224ee1be5a435b3c68afce02ca0c067ba0a123a661dcaa05d4284c58` | No | `37` |

La ejecución de [build_standalone_html.mjs](file:///home/jesus/Documentos/GIT/TurnSim/scripts/build_standalone_html.mjs) en un directorio temporal aislado (`/tmp/turnsim_build_check`) confirma dos hechos:

1. La compilación es **determinista al bit** (`SHA-256 = 81026fa8...`, `1.433.088` bytes, idéntica a la del repositorio).
2. El defecto `H-28` **permanece sin corregir**: el empaquetador sigue sobrescribiendo [web/index.html](file:///home/jesus/Documentos/GIT/TurnSim/web/index.html) y [web/simulacion_threejs.html](file:///home/jesus/Documentos/GIT/TurnSim/web/simulacion_threejs.html) con el HTML compilado, e incluye [worker_source.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/worker_source.js) en `MODULE_ORDER` junto a los 5 módulos fuente (`414 KB` duplicados dentro del bundle). Además, [package.json](file:///home/jesus/Documentos/GIT/TurnSim/package.json#L27) conserva la dependencia sin uso `polygon-clipping`.

## 2. Exportaciones CAD/SVG, informes y normativa (`H-06`, `H-14`, `H-18`, `H-31`)

### 2.1. Paridad multicuerpo y huellas en DXF, SVG y Markdown

| Magnitud verificada | Articulado T (1 rem.) | Megacamión EMS (2 rem.) | Tren de carretera RT (2 rem.) | Estado |
| :--- | :---: | :---: | :---: | :--- |
| Error máx. de coordenadas en envolvente DXF (`0_BARRIDO_ENVOLVENTE`) | `0.0 m` | — | — | **VERIFICADO** (escala 1:1 en m) |
| Polilíneas de siluetas en DXF (`0_SILUETAS_VEHICULO`) | `36` (`18x2`) | `51` (`17x3`) | `51` (`17x3`) | **CORREGIDO** |
| Polilíneas en capa `0_HUELLA_NEUMATICO` (DXF) | `6` | `8` | `8` | **CORREGIDO** |
| Polígonos en diagrama SVG | `36` | `51` | `51` | **CORREGIDO** |
| Polilíneas de huellas de rueda en SVG | `10` | `12` | `12` | **CORREGIDO** |
| Inclusión de longitud `25,25 m` en informe Markdown EMS | — | `true` | — | **CORREGIDO** |

Subsisten las siguientes lagunas en [exporters.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/export/exporters.js):

- **Omisión de `trailers[1..n]` en cajas delimitadoras y tablas de cotas:** `computeTrajectoryBbox` (`39-42`) y el cálculo de encuadre en `generateSVGDiagram` (`105-108`) solo recorren `s.trailerPolygon` e ignoran `s.trailers`. De igual modo, `openStructuredTechnicalReport` (`975-984`) y `generateMarkdownTechnicalReport` (`1235-1242`) solo tabulan las dimensiones de `vehicle.trailer`.
- **Fallo en informe HTML/PDF con vehículos rígidos (`exporters.js:978-983`):** `openStructuredTechnicalReport` accede a `vehicle.trailer.wheelbase.toFixed(3)` sin comprobar si `vehicle.trailer` es nulo, lanzando `TypeError` al exportar un camión rígido o autobús.
- **Pérdida de georreferenciación UTM al exportar DXF desde la interfaz (`app.js:1973-1980`):** El botón `#btn-export-dxf` invoca `generateDXFContent` sin pasar `options.originOffset`, y `buildCompleteSimulationResult` no adjunta `originOffset` a `simResult`, de modo que los planos DXF exportados tras importar cartografía UTM regresan en coordenadas locales en lugar de UTM. Asimismo, `#btn-export-svg` (`1982-1989`) omite `referenceAxes`, y los botones de exportación lanzan `TypeError` si se pulsan con el visor inicial vacío (`simResult = null`).
- **Divergencia de obstáculos abiertos (`H-31`):** La exportación DXF (`535`) y SVG (`296`) no consideran abiertos los obstáculos con `type: "boundary"` ni `isOpen: true`.

### 2.2. Dictamen normativo (`H-18`)

Las pruebas de `normativeAudit` en [audit_visual_and_exports.mjs](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/audit_visual_and_exports.mjs) confirman la corrección de `H-18`:

- **Vehículo rígido (`spain_camion_ligero_c`):** Tanto el perfil directo de catálogo como el generado mediante `buildCombinedVehicle` emiten `isRigid = true` y reciben `maxPermissibleLength = 12 m` (`lengthCompliant: true`).
- **Semirremolque frigorífico ATP (`renault_t_4x2_sko`):** Tanto desde catálogo como vía `buildCombinedVehicle`, la anchura de `2.60 m` obtiene `maxPermissibleWidth = 2.60 m` y `widthCompliant: true`.
- **Multicuerpo (`ems_megatruck_2525` y `road_train_1875`):** Reportan `25.25 m / 25.25 m` y `17.50 m / 18.75 m` (`lengthCompliant: true`).

## 3. Concurrencia del *worker*, pruebas normativas, idioma y estilos (`H-19`, `H-30`, `H-33`, `H-36`)

- **`EngineWorkerClient` (`H-19`):** El borrado previo de `_callbacks` en `_handleMessage` (`worker_client.js:58-65`) y la limpieza en `onerror` (`42-46`) resuelven la acumulación ante respuestas obsoletas, pero `terminate()` (`120-127`) no revoca `_blobUrl` y `recomputeAll` / `recomputeInterferences` comparten el mismo `activeRequestId`.
- **Pruebas automatizadas (`H-30`):** `npm test` supera `67/67` pruebas y `node scripts/test_normativa_espanola.mjs` supera `20/20` (ya con `process.exit(1)` en caso de fallo y descripción corregida en `VAL-REG-CORONA-530`). Sin embargo, [README.md](file:///home/jesus/Documentos/GIT/TurnSim/README.md#L99) sigue mencionando 18 pruebas.
- **Modo claro e internacionalización (`H-36`):** En [locales.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/i18n/locales.js#L302-L333) permanecen cadenas en español dentro del diccionario inglés (`btn_clear_path`, `dialog_pnoa_title`, `placeholder_toponym_search`, `curves_*`). Adicionalmente, la nueva temática clara (`body[data-theme="light"]`) presenta defectos de contraste en `.btn-outline:hover` (texto `#fff` sobre fondo claro), `.badge-verified`, `.validation-error`/`warn`, los modales dinámicos DXF/GeoJSON (`color:#e2e8f0` en línea) y el borde blanco `#f8fafc` de la tractora en 2D.
