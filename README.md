# TurnSim — Simulador de barrido de vehículos pesados 🚛📐

Aplicación web técnica, motor cinemático diferencial y generador de planos e informes para la simulación, verificación espacial y análisis de maniobrabilidad (*Swept Path Analysis*) de **vehículos ligeros, rígidos, autobuses, conjuntos articulados (4x2 + semirremolque), trenes de carretera (18,75 m) y megacamiones EMS (25,25 m)** en accesos industriales, intersecciones urbanas, glorietas, viales y muelles logísticos.

---

## 1. Características principales

1. **Catálogo normativo y configuración modular de vehículos:**
   - **Vehículos patrón españoles y europeos:** incluye turismo (P), furgoneta (L2), furgón (F), camión rígido (C), autobús rígido (A), camión articulado patrón (T) seleccionado por defecto, rígidos de 2 y 3 ejes, autobuses de 12 m y 15 m, tractoras europeas combinables (Renault T, Mercedes-Benz Actros, DAF XF, Volvo FH, Scania R) con semirremolques (Schmitz S.KO Cool frigorífico ATP de 2,60 m, S.CS, Krone Profi Liner, cisterna ADR), tren de carretera europeo y megacamión Euro-Modular EMS (25,25 m).
   - **Personalización geométrica en vivo:** edición paramétrica de batalla ($L_{wb}$, $L_t$), voladizos delantero/trasero, posición de quinta rueda (*kingpin offset* $h$), ancho de vía, anchura de carrocería y ángulos máximos de dirección y articulación con validación normativa (Directiva 96/53/CE y RD 2822/1998).

2. **Trazado CAD/GIS, mapas base y herramienta de medición:**
   - **Trazado interactivo:** modos **Spline CAD** continua y **Polilínea con acuerdos circulares (*fillet*)**, con conmutación de avance (`D`) y marcha atrás (`R`) por vértice.
   - **Importación DXF y GeoJSON:** carga de planos CAD DXF multicapa (detección de `EJES_VIALES` y `OBSTACULOS_ENVOLVENTES` con alineación UTM ETRS89) y carga múltiple de GeoJSON con origen compartido y *snap* magnético sobre ejes de referencia.
   - **Ortofotos y teselas:** capa aérea PNOA (IGN), servicios XYZ/TMS (p. ej. WebODM, con soporte de `tiles.json` y token opcional) y buscador toponímico OSM.
   - **Medición en planta 2D:** cálculo interactivo de distancia euclídea ($\Delta s$), incrementos ($\Delta X, \Delta Y$) y azimut ($\angle \theta$) con *snap* magnético a vértices y puntos clave del vehículo.

3. **Motor cinemático y geométrico 100 % local (sin servidor):**
   - Integración diferencial RK4 acoplada de la tractriz en arcos, clotoides y conjuntos multicuerpo, soporte reversible de avance y marcha atrás, límites de giro en eje directriz o trasero y detección de acodalamiento (*jackknifing*).
   - Cálculo de envolvente continua de barrido mediante algoritmo de Vatti (Clipper), banda perimetral de margen de seguridad y huellas de neumáticos.

4. **Comprobación geométrica de obstáculos e interferencias:**
   - Detección continua de colisión geométrica (CCD), incumplimiento de margen de seguridad, zona prohibida, situación no evaluable y maniobra viable, además de ensayo normativo de corona UE 1230/2012.
   - Escenarios preconfigurados: giro de 90° en acceso industrial, glorieta, muelle de carga marcha atrás y corona circular normativa UE.

5. **Doble visualización sincronizada (Planta 2D + Perspectiva 3D en Three.js):**
   - Vistas **Planta 2D**, **Visor 3D** y **Dividida 2D+3D** con tema claro/oscuro, proyección 3D de mapas base, curvas de telemetría por PK y selector bilingüe (`ES`/`EN`).

6. **Informes técnicos y exportación CAD:**
   - Informe técnico imprimible HTML/PDF y memoria en Markdown con diligencia técnica y cuadro normativo.
   - Descarga en **DXF multicapa** (envolvente, margen, siluetas, ejes y capa `0_HUELLA_NEUMATICO`) y **SVG vectorial** a escala métrica `1:1`.

---

## 2. Estructura del proyecto

```text
TurnSim/
├── index.html                         # Bundle HTML autónomo principal
├── simulacion_threejs.html            # Réplica autónoma del bundle
├── TurnSim_Standalone.html            # Paquete autónomo para distribución local (file://)
├── package.json                       # Metadatos del proyecto y scripts npm
├── requirements.txt                   # Dependencias Python opcionales para utilidades offline
├── .gitignore                         # Control de versiones
├── README.md                          # Documentación del proyecto
├── models/                            # Perfiles paramétricos TOML de referencia
├── web/                               # Código fuente modular ES6 de la aplicación
│   ├── index.html                     # HTML de entrada (sobrescrito al ejecutar build)
│   ├── simulacion_threejs.html        # Réplica HTML (sobrescrita al ejecutar build)
│   ├── css/styles.css                 # Hojas de estilo con tema oscuro y claro
│   └── js/
│       ├── app.js                     # Controlador principal e interactividad
│       ├── models/vehicles.js         # Catálogo de tractoras, remolques y combinaciones
│       ├── engine/kinematics.js       # Integrador numérico RK4 y tractrices
│       ├── engine/envelope.js         # Envolventes continuas Vatti (Clipper) y huellas
│       ├── engine/collisions.js       # Evaluador de interferencias y escenarios
│       ├── engine/worker_client.js    # Cliente Web Worker
│       ├── engine/worker_source.js    # Código inline del Web Worker (autogenerado en build)
│       ├── view2d/viewer2d.js         # Visor 2D Canvas con medición y basemaps
│       ├── view3d/viewer3d.js         # Visor 3D Three.js
│       ├── export/exporters.js        # Generadores HTML/PDF, Markdown, DXF y SVG
│       ├── export/dxf_importer.js     # Importador cliente DXF multicapa
│       ├── export/geojson_importer.js # Importador cliente GeoJSON con origen compartido
│       └── i18n/locales.js            # Diccionario de interfaz (es/en)
├── scripts/
│   ├── build_standalone_html.mjs      # Compilador autónomo en archivo único
│   ├── test_normativa_espanola.mjs    # 20 pruebas de validación normativa española
│   └── export_dxf.py                  # Exportador Python de referencia CAD
├── tests/
│   └── test_engine.mjs                # 67 pruebas unitarias y de integración geométrica
├── exports/                           # Salidas CAD exportadas de referencia
└── AUDITORIA_TECNICA/                 # Auditoría inicial, validación final y scripts independientes
    ├── 01..12*.md                     # Informes iniciales y plan de corrección
    ├── 13_PRUEBAS_Y_SCRIPTS/          # Scripts de contraste inicial
    └── VALIDACION_FINAL/              # Validación independiente tras correcciones (dictamen y brechas abiertas)
```

---

## 3. Puesta en marcha

### 3.1. Uso inmediato en el navegador (100 % cliente)

Puede ejecutarse abriendo directamente cualquiera de los archivos HTML autónomos mediante doble clic (`file://`):
- `index.html`
- `simulacion_threejs.html`
- `TurnSim_Standalone.html`

### 3.2. Servidor HTTP local (recomendado para desarrollo)

```bash
python3 -m http.server 8000
# O mediante npm:
npm start
```

Abra `http://localhost:8000` en su navegador.

### 3.3. Pruebas automatizadas y validación independiente

```bash
# 67 pruebas unitarias y de integración del motor
npm test

# 20 pruebas normativas (Norma 3.1-IC y RD 2822/1998)
node scripts/test_normativa_espanola.mjs

# Batería independiente de regresión y contraste NumPy/Shapely (requiere .venv)
node AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/run_validation_turnsim.mjs
.venv/bin/python3 AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/independent_reference_validator.py
node AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/audit_visual_and_exports.mjs
```

### 3.4. Reconstrucción de los HTML autónomos

Si realiza cambios en `web/js/` o `web/css/styles.css`, regenere `worker_source.js` y los paquetes HTML con:

```bash
node scripts/build_standalone_html.mjs
# O mediante npm:
npm run build
```

> **Nota para desarrolladores:** actualmente `scripts/build_standalone_html.mjs` sobrescribe también `web/index.html` y `web/simulacion_threejs.html` con el bundle monolítico (`H-28`).

---

## 4. Estado de validación técnica

El estado vigente tras la auditoría y validación independiente ([12_EVALUACION_FINAL.md](AUDITORIA_TECNICA/VALIDACION_FINAL/12_EVALUACION_FINAL.md)) es **VALIDADO CON LIMITACIONES**:

- **Ámbito validado:** maniobras en avance o retroceso directo mediante primitivas paramétricas (`straight`, `arc`, `clothoid`) y *splines* para un semirremolque comprobando ausencia de saturación del volante.
- **Brechas abiertas prioritarias para desarrollo:** consultables con detalle reproducible en [11_HALLAZGOS_RESIDUALES.md](AUDITORIA_TECNICA/VALIDACION_FINAL/11_HALLAZGOS_RESIDUALES.md) (control multicuerpo en *spline* marcha atrás `R-01`, casos límite `0/2π` e interior de círculo en `polygonToArcDistance` `R-02`, saturación en *spline* `R-03`/`R-04`, claves `wb/fo/w` en autocolisión `R-05` e inicialización en paso 1 multicuerpo `R-06`).

---

## 5. Licencia

Distribuido bajo licencia MIT. Consulte el código fuente para más detalles.
