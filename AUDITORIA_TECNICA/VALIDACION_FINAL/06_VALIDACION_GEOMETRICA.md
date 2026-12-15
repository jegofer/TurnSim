# 06. Validación geométrica, dimensional y de envolventes (Fase F)

Este informe consolida la validación dimensional del catálogo de 18 vehículos y los archivos `.toml`, la comprobación geométrica de envolventes de barrido (`Clipper` frente a `Shapely 2.2.0`) y el análisis de huellas de neumáticos.

## 1. Validación dimensional del catálogo de vehículos (`CAT-01`)

### 1.1. Megacamión EMS 25,25 m y Tren de carretera 18,75 m (`H-04`, `H-05`)

- **`ems_megatruck_2525` (`H-04`):** Al corregir `trailers[0].hitchOffset` de `+4.100` a `-4.100` y ajustar `trailers[1]` a `wheelbase = 6.000` y `rearOverhang = 2.800` ([vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L764-L818)), la longitud total acoplada medida en `EXP-17` y `CAT-01` pasa de `16.550 m` a exactamente **`25.250 m`**. El segundo semirremolque ocupa $X \in [-20.050, -9.950]\text{ m}$ detrás del primero ($X \in [-11.350, +2.150]\text{ m}$), eliminando el telescopaje completo. Sin embargo, al ubicarse `hitchOffset = -4.100` por delante del borde trasero de `trailers[0]` (`rearOverhang = 4.200`) y tener `trailers[1].frontOverhang = 1.300`, las cajas poligonales en línea recta conservan un **solape longitudinal de `1.400 m` (`3.5700 m²`)** verificado en Shapely.
- **`road_train_1875`:** La longitud total acoplada medida es **`17.500 m`** (`1.25 m` por debajo de los `18.75 m` del nombre). En recta existe un solape poligonal de `1.00 m²` entre tractora y plataforma del *dolly* y `3.00 m²` entre la caja trasera y el bastidor del *dolly* (`1.20 m` de voladizo delantero sobre la lanza).
- **Métricas derivadas (`H-05`):** `computeDerivedVehicleMetrics` y `validateVehicleParams` iteran `trailersList` para `totalCoupledLength` y validación básica de longitudes ([vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L890-L1047)), pero **`kingpinToRear`, `frontSwingRadius`, `trailerLength`, `effectiveTrailerWheelbase` y la regla de `2.04 m` siguen leyendo exclusivamente `vehicle.trailer`** (`vehicles.js:883-884, 918-919, 1053-1061`), por lo que reportan cotas parciales o nulas en multicuerpo.

### 1.2. Ángulos de dirección, autobuses y archivos `.toml` (`H-17`, `H-29`)

- **Coherencia de dirección en los 18 vehículos:** Solo 4 perfiles (`standard_turismo_p`, `standard_furgoneta_l2`, `spain_furgon_f` y `spain_camion_articulado_t`) cumplen $\delta_{\max} \ge \delta_{\text{equiv}}$. Los restantes **14 vehículos conservan $\delta_{\max} < \delta_{\text{equiv}}$** respecto a su `kerbTurningRadiusDeclared`, con déficits entre `1.71°` (`road_train_1875`: `37.0°` frente a `38.71°`) y `8.54°` (`coach_bus_15m`: `40.0°` frente a `48.54°`). Como efecto demostrado en `STR-01`, trazar el radio mínimo oficial `minRefRadius = 4.632 m` de `renault_t_4x2_sko` activa falsamente `anySteerExceeded: true`.
- **Autobuses (`coach_bus_15m` y `spain_autobus_rigido_a`):** `TRACTOR_CATALOG.coach_bus_15m` cambió su etiqueta a `(13,70 m)`, pero `VEHICLE_CATALOG.coach_bus_15m` ([vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L627-L629)) restaura `"15,00 m"` mientras sus cotas reales siguen sumando `13.70 m`. `spain_autobus_rigido_a` suma `13.60 m` (frente a `"15,00 m"` en `modelVariant` y `14.30 m` en `test_normativa_espanola.mjs`).
- **Desplazamiento del *kingpin* en `computeBodyPolygon`:** `computeEffectiveTrailerWheelbase(0)` ya devuelve `0` en lugar de `7.70 m`, pero cuando $L_{\text{eff}} \ne L_{\text{wb}}$ (ejes autodireccionales o corrección de arrastre), `computeBodyPolygon` ([kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L67-L87)) sigue anclando el cajón a `(tX, tY)` desplazando el frontal respecto al *kingpin*.
- **Archivos `models/*.toml` (`H-29`):** Persiste la divergencia detectada por `independent_reference_validator.py`: [daf_xf_4x2_eu.toml](file:///home/jesus/Documentos/GIT/TurnSim/models/daf_xf_4x2_eu.toml#L10) declara `trailer.wheelbase = 7.700` frente a `7.630` en [vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js#L388).

## 2. Validación de envolventes de barrido (`Clipper` vs. `Shapely`)

El criterio de aceptación exige una diferencia relativa de área $\le 2.0\%$, subestimación $\le 0.15\text{ m}^2$ y distancia de Hausdorff $\le 0.05\text{ m}$ frente a la unión booleana exacta en Shapely.

| Caso | Área Shapely ($\text{m}^2$) | Área TurnSim ($\text{m}^2$) | Dif. rel. (%) | Subestimación ($\text{m}^2$) | Sobreestimación ($\text{m}^2$) | Hausdorff (m) | Estado |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `EXP-02` (cuerpo) | `458.2260` | `465.1098` | `1.5023` | `0.0022` | `6.8860` | `0.10328` | Área ok / Hausdorff > `0.05 m` |
| `EXP-02` (margen `0.3 m`) | `505.2486` | `510.3180` | `1.0034` | `0.0345` | `5.1040` | `0.10331` | Área ok / Hausdorff > `0.05 m` |
| `EXP-03` (cuerpo) | `266.7911` | `269.1930` | `0.9003` | `0.0065` | `2.4084` | `0.09321` | Área ok / Hausdorff > `0.05 m` |
| `EXP-05` (cuerpo) | `133.5444` | `134.8433` | `0.9727` | `0.0912` | `1.3901` | `0.07692` | Área ok / Hausdorff > `0.05 m` |
| `EXP-06` (cuerpo) | `117.6094` | `118.5719` | `0.8183` | `0.0047` | `0.9671` | `0.05565` | Área ok / Hausdorff > `0.05 m` |
| `EXP-08` (cuerpo) | `251.0412` | `253.5565` | `1.0019` | `0.0799` | `2.5952` | `0.09423` | Área ok / Hausdorff > `0.05 m` |
| `LONG_FULL_NO_THINNING` | `1235.3420` | `1259.5203` | `1.9572` | `0.0041` | `24.1824` | `0.09671` | Mejora `0.3352 -> 0.0041 m²` / Hausdorff > `0.05 m` |
| `LONG_PREVIEW_THINNED` | `1235.3420` | `1259.5203` | `1.9572` | `0.0041` | `24.1824` | `0.09671` | En esta geometría coincide con `LONG_FULL` (`201` cápsulas en `73.5 ms` vs `601` en `111.8 ms`) |

La supresión del techo fijo de 300 cápsulas en modo normal ([envelope.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L366)) reduce la subestimación en la maniobra larga desde `0.3352 m²` hasta **`0.0041 m²`** y la distancia de Hausdorff desde `0.29848 m` hasta **`0.09671 m`**, manteniendo un tiempo de cómputo de `111.76 ms`. No obstante, las distancias de Hausdorff permanecen entre `0.056 m` y `0.103 m` (por encima del umbral `0.05 m` establecido en `10_PLAN_DE_CORRECCION.md`) debido a que el muestreo adaptativo usa umbrales fijos (`maxDeltaThetaRad = 1.5°`, `maxDeltaDistM = 0.60 m`) sin control explícito del error sagital y a las envolventes convexas `convexHull8` entre pares espaciados. Además, aunque `computeSweptEnvelope` devuelve ahora la matriz `envelopePolygons`, los visores 2D/3D y exportadores siguen leyendo únicamente `envelopePolygon` (`exPolygons[0]`), descartando posibles islas secundarias (`H-13`), y `computeCrossSectionWidth` mantiene el recorte `maxSearchDist = 16.0` (`H-32`).

## 3. Huellas de neumáticos (`H-14`)

La comprobación `wheelTracesAudit` verifica la extracción de huellas en [envelope.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/envelope.js#L865-L891) sobre un tramo de `141` estados:

- **Trídem (`spain_camion_articulado_t`):** `141` puntos en `tractor_front_left/right`, `tractor_rear_left/right`, `trailer_tridem_left/right` y los 3 centros `trailer_axle1/2/3_center`.
- **Tándem (`axleCount === 2`):** Se pueblan `141` puntos en `trailer_axle1_center`, `trailer_axle2_center` y `trailer_tridem_left/right` (tomando el segundo eje).
- **Multicuerpo (`road_train_1875` y `ems_megatruck_2525`):** Ambos rellenan `141` puntos en `secondary_left` y `secondary_right`, pero solo registran un eje por cuerpo adicional (`axles[length-1]` en 2 ejes) y en configuraciones de tres o más remolques omitirían los cuerpos intermedios (`trailers[1..n-2]`). En la rama *legacy* sin `trailersData` de [kinematics.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/engine/kinematics.js#L292), el soporte de `axleCount === 2` sigue omitido.
