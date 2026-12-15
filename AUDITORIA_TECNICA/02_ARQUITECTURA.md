# 02. Arquitectura real, dependencias y calidad del software

## 1. Inventario real del repositorio

La inspección directa del árbol de archivos en `/home/jesus/Documentos/GIT/TurnSim` revela la siguiente distribución modular por responsabilidades y volumen de código:

| Módulo / Archivo | Líneas | Responsabilidad verificada |
| :--- | ---: | :--- |
| [web/js/engine/kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js) | 1.797 | Cinemática bicicleta, RK4 tractriz, *splines* PCHIP, enlace *fillet*, simulación y Pure Pursuit |
| [web/js/engine/envelope.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js) | 953 | OBBs, cápsulas `convexHull8`, unión Vatti (Clipper), márgenes `ClipperOffset`, trazas y resumen |
| [web/js/engine/collisions.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/collisions.js) | 1.070 | Distancias analíticas, CCD por cápsulas, poda AABB, escenarios y ensayo Reglamento (UE) 1230/2012 |
| [web/js/models/vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js) | 1.045 | Catálogos (`TRACTOR_CATALOG`, `TRAILER_CATALOG`, `VEHICLE_CATALOG`), métricas y validación |
| [web/js/view2d/viewer2d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view2d/viewer2d.js) | 2.504 | Visor técnico Canvas 2D, capas PNOA/XYZ, edición interactiva de vértices y medición |
| [web/js/view3d/viewer3d.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/view3d/viewer3d.js) | 1.228 | Visor Three.js 3D, proyección de mapas base sobre suelo, mallas del vehículo y sombras |
| [web/js/app.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/app.js) | 4.672 | Controlador principal UI, flujo paso a paso, `CommandHistory`, proyectos `.turnsim.json` |
| [web/js/export/exporters.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/export/exporters.js) | 1.346 | Exportadores DXF, SVG, PNG, informe HTML/PDF, Markdown y dictamen normativo español |
| [web/js/export/dxf_importer.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/export/dxf_importer.js) | 964 | Analizador e importador CAD DXF multicapa en cliente |
| [web/js/export/geojson_importer.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/export/geojson_importer.js) | 833 | Analizador GeoJSON y conversión UTM ETRS89 / WGS84 hacia PNOA |
| [web/js/engine/worker_client.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/worker_client.js) | 121 | Envoltorio de Web Worker con cola basada en `activeRequestId` y repliegue síncrono |
| [web/js/engine/worker_source.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/worker_source.js) | 1 (413 KB) | Código compilado en línea para instanciar Blob Worker sin CORS en `file://` |
| [web/js/i18n/locales.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/i18n/locales.js) | 424 | Diccionarios `es` y `en` mediante `I18nManager` |
| [web/js/vendor/clipper.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/vendor/clipper.js) | 7.634 | Biblioteca ClipperLib 6.4.2 adaptada para navegador/ES6 |
| [web/js/vendor/earcut.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/vendor/earcut.js) | 1.029 | Triangulación de polígonos con huecos para relleno en Three.js |
| [scripts/build_standalone_html.mjs](file:///home/jesus/Documentos/GIT/TurnSim/scripts/build_standalone_html.mjs) | 1.031 | Empaquetador que regenera `worker_source.js` y todos los puntos de entrada HTML |
| [tests/test_engine.mjs](file:///home/jesus/Documentos/GIT/TurnSim/tests/test_engine.mjs) | 2.299 | Batería de 67 comprobaciones automatizadas |
| [scripts/test_normativa_espanola.mjs](file:///home/jesus/Documentos/GIT/TurnSim/scripts/test_normativa_espanola.mjs) | 324 | Batería de 20 comprobaciones frente a Norma 3.1-IC y OC 32/2012 |
| `models/*.toml` (4 archivos) | 147 | Perfiles de vehículos de referencia en formato TOML (desconectados del flujo web) |

## 2. Mapa de dependencias

```mermaid
flowchart TD
    UI["web/js/app.js (Controlador UI + CommandHistory)"]
    VEH["web/js/models/vehicles.js"]
    KIN["web/js/engine/kinematics.js"]
    ENV["web/js/engine/envelope.js"]
    COL["web/js/engine/collisions.js"]
    WRK_C["web/js/engine/worker_client.js"]
    WRK_S["web/js/engine/worker_source.js"]
    CLIP["web/js/vendor/clipper.js"]
    EAR["web/js/vendor/earcut.js"]
    V2D["web/js/view2d/viewer2d.js"]
    V3D["web/js/view3d/viewer3d.js"]
    EXP["web/js/export/exporters.js"]
    DXF["web/js/export/dxf_importer.js"]
    GEO["web/js/export/geojson_importer.js"]
    BUILD["scripts/build_standalone_html.mjs"]

    UI --> VEH
    UI --> KIN
    UI --> WRK_C
    UI --> V2D
    UI --> V3D
    UI --> EXP
    UI --> DXF
    UI --> GEO
    WRK_C --> ENV
    WRK_C --> COL
    WRK_C --> WRK_S
    ENV --> KIN
    ENV --> CLIP
    COL --> KIN
    COL --> ENV
    KIN --> VEH
    V3D --> EAR
    EXP --> VEH
    EXP --> KIN
    EXP --> ENV
    BUILD --> WRK_S
```

## 3. Auditoría del proceso de construcción y puntos de entrada HTML

### 3.1. Identidad total de los cinco archivos HTML y sobrescritura de `web/index.html`

La comprobación mediante `sha256sum` demostró que los cinco archivos HTML existentes en el repositorio presentan el **mismo hash SHA-256** (`d8eb3e1d1a262e8307c350b88ccd8bb1b421b0ae3cc23fd3a4a3ece03349f3d8`) y exactamente `28.484` líneas cada uno:

- `index.html` (raíz)
- `simulacion_threejs.html` (raíz)
- `TurnSim_Standalone.html` (raíz)
- `web/index.html`
- `web/simulacion_threejs.html`

El empaquetador [scripts/build_standalone_html.mjs](file:///home/jesus/Documentos/GIT/TurnSim/scripts/build_standalone_html.mjs) concatena los módulos siguiendo `MODULE_ORDER`, elimina sentencias `import`/`export` mediante expresiones regulares (`stripImportsAndExports`, líneas 19-32) e inyecta el resultado completo dentro de una etiqueta `<script>` junto a los CDN externos de Three.js, OrbitControls y Earcut, sobrescribiendo incluso `web/index.html` en lugar de mantener una versión modular ES6 nativa en `web/`.

La verificación en Chrome *headless* (`google-chrome --headless --enable-unsafe-swiftshader --dump-dom file:///.../TurnSim_Standalone.html`) confirmó que `TurnSim_Standalone.html` carga sin errores fatales en protocolo `file://`, genera el DOM completo (`1,41 MB`) y renderiza correctamente el lienzo 2D inicial, aunque en resolución `1440x900` se observó solapamiento parcial entre la barra inferior de reproducción y la línea de estado inferior (registrado en `chrome_standalone_check.png`).

### 3.2. Duplicación del motor y riesgos del `stripImportsAndExports`

Debido a que `worker_source.js` embebe `413.813` bytes con la concatenación íntegra de `clipper.js`, `vehicles.js`, `kinematics.js`, `envelope.js` y `collisions.js` en una cadena JSON, y ese mismo archivo se vuelve a incrustar dentro de los HTML autónomos que ya incluyen esos cinco módulos en el hilo principal, cada archivo HTML de 28.484 líneas duplica en memoria el núcleo completo del simulador. Asimismo, la limpieza mediante expresiones regulares en `stripImportsAndExports` es frágil ante colisiones de identificadores globales si dos módulos llegan a declarar constantes locales con idéntico nombre.

## 4. Concurrencia, Web Worker y gestión de estado en `app.js`

### 4.1. Bloqueo de UI y callbacks huérfanos en `EngineWorkerClient`

En [web/js/engine/worker_client.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/worker_client.js#L50-L66):

```javascript
if (id !== this.activeRequestId) {
  return;
}
const cb = this._callbacks.get(id);
```

Cuando el usuario modifica rápidamente un parámetro (por ejemplo, arrastrando un vértice de ruta), cada llamada a `recomputeAll` o `recomputeInterferences` incrementa `this.activeRequestId`. Si una petición anterior (con `id < activeRequestId`) termina primero o si una petición falla con `this.worker.onerror`, la respuesta obsoleta se descarta antes de limpiar su entrada en `this._callbacks` (fuga progresiva en el mapa y, peor aún, si `app.js` no gestiona explícitamente un `timeout` o cancelación de bandera de carga, puede quedar pendiente un indicador visual o desincronizarse la invocación combinada de `recomputeAll` + `recomputeInterferences`). Adicionalmente, `URL.createObjectURL(blob)` en la línea 36 nunca invoca `URL.revokeObjectURL(blobUrl)`.

### 4.2. Inconsistencias en exportación y dictámenes normativos

La auditoría de [web/js/export/exporters.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/export/exporters.js#L530-L610) identificó tres defectos técnicos relevantes:

1. **Propiedad `vehicle?.isRigid` siempre `undefined` (línea 557):** `buildCombinedVehicle` ([vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L476-L530)) devuelve `hasTrailer: Boolean(...)` pero omite la propiedad booleana `isRigid`. Como resultado, en `buildNormativeComplianceSummary`, cualquier vehículo rígido comercial no incluido en los cuatro códigos patrón españoles (`spain_*`) cae en el valor por defecto de camión articulado (`maxPermissibleLength = 16.50 m`, `minNormRf = 10.30 m`) en lugar de aplicar `12,00 m` y `9,10 m`.
2. **Falso rechazo de anchura en frigoríficos ATP (líneas 539 y 585-587):** `maxPermissibleWidth` está fijado rígidamente a `2,55 m`. El ensayo automatizado en `audit_visual_sync.mjs` confirmó que `renault_t_4x2_sko` (`width = 2.60 m`, vehículo frigorífico autorizado hasta `2,60 m` según Directiva 96/53/CE y RD 2822/1998 Anexo IX) resulta marcado erróneamente como `widthCompliant: false`.
3. **Omisión de capas e islas en DXF y SVG:** `generateDXFContent` omite por completo las huellas de neumáticos (`traces.wheels`), desatiende la capa completa de `trailers[1..n]` en los fantasmas de posición y descarta `envelopeHoles` o polígonos isla secundarios al leer solo el polígono exterior principal.

## 5. Desconexión de archivos TOML, dependencias sin usar y discrepancias con `README.md`

- **Desconexión de `models/*.toml`:** Los cuatro archivos `.toml` ubicados en `models/` nunca son leídos por la aplicación web ni por el empaquetador. Sus dimensiones difieren en varios puntos de `web/js/models/vehicles.js` (por ejemplo, `daf_xf_4x2_eu.toml` fija `trailer.wheelbase = 7.700 m` frente a `7.630 m` en `krone_profi_liner`).
- **Dependencia huérfana:** `package.json` declara `"polygon-clipping": "^0.15.7"`, pero ningún archivo JS ni script de construcción la importa; el cálculo booleano recae íntegramente en `clipper-lib` (`web/js/vendor/clipper.js`).
- **Divergencias en `README.md`:** La documentación principal conserva afirmaciones obsoletas o inexactas respecto al estado actual del repositorio: menciona "18 pruebas unitarias" cuando `tests/test_engine.mjs` ejecuta 67, atribuye la unión de envolventes al algoritmo de recorte de segmentos de "Liang-Barsky" cuando la implementación real emplea el algoritmo de polígonos de Vatti (Clipper), y describe la aplicación como si dependiera directamente del cargador modular sin advertir de la sobrescritura compilada por `build_standalone_html.mjs`.
