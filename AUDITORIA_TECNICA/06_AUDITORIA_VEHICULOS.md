# 06. Auditoría de vehículos pesados y validación dimensional

## 1. Catálogo completo y contraste paramétrico

Se auditaron los **18 vehículos** definidos en `VEHICLE_CATALOG` ([web/js/models/vehicles.js](file:///home/jesus/Documentos/GIT/TurnSim/web/js/models/vehicles.js)), las bibliotecas modulares `TRACTOR_CATALOG` y `TRAILER_CATALOG`, y los cuatro archivos paramétricos de configuración en `models/*.toml`. La tabla siguiente resume las cotas geométricas verificadas por `catalogAudit` en [turnsim_results.json](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/turnsim_results.json):

| ID de vehículo | $L_{\text{tractor}}$ (m) | $L_{\text{remolque}}$ (m) | $L_{\text{total}}$ calc. (m) | $R_{\min,\text{ref}}$ (m) | $R_{\text{kerb}}$ (m) | $R_{\text{wall}}$ calc. (m) | $\delta_{\max}$ catálogo ($^\circ$) | $\delta_{\text{equiv}}$ calc. ($^\circ$) | Alertas validación |
| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :---: |
| `standard_turismo_p` | `4,75` | `0,00` | `4,75` | `4,43` | `5,95` | `6,55` | `34,0` | `32,74` | `0` |
| `standard_furgoneta_l2` | `5,93` | `0,00` | `5,93` | `4,87` | `6,80` | `7,50` | `38,0` | `36,98` | `0` |
| `spain_furgon_f` | `6,35` | `0,00` | `6,35` | `5,44` | `7,50` | `8,15` | `38,0` | `36,31` | `0` |
| `spain_camion_ligero_c` | `10,55` | `0,00` | `10,55` | `5,54` | `9,10` | `10,24` | `45,0` | **`48,45`** | `0` |
| `spain_autobus_rigido_a` | `13,60` | `0,00` | **`13,60`** | `6,35` | `10,50` | `12,65` | `45,0` | **`49,56`** | `0` |
| `rigid_truck_2axle` | `8,50` | `0,00` | `8,50` | `4,59` | `7,20` | `8,32` | `38,0` | **`44,40`** | `0` |
| `rigid_truck_3axle` | `10,20` | `0,00` | `10,20` | `5,65` | `8,40` | `9,53` | `36,0` | **`42,07`** | `0` |
| `city_bus_12m` | `12,00` | `0,00` | `12,00` | `5,66` | `8,90` | `11,01` | `42,0` | **`45,96`** | `0` |
| `coach_bus_15m` | `13,70` | `0,00` | **`13,70`** | `6,27` | `10,20` | `12,45` | `40,0` | **`48,54`** | `0` |
| `spain_camion_articulado_t` | `6,30` | `12,60` | **`15,80`** | `8,46` | `10,30` | `11,03` | `40,0` | `24,75` | `0` |
| `generic_schlepp_1650` | `6,00` | `12,00` | `15,40` | `4,62` | `6,85` | `7,86` | `36,0` | **`39,41`** | `1` |
| `renault_t_4x2_sko` | `5,99` | `13,59` | `16,52` | `4,63` | `6,86` | `7,85` | `36,2` | **`39,37`** | `2` |
| `mercedes_actros_4x2_scs` | `6,19` | `13,50` | `16,45` | `4,45` | `6,65` | `7,69` | `36,5` | **`39,74`** | `1` |
| `daf_xf_4x2_eu` | `5,92` | `13,43` | `16,46` | `4,47` | `6,72` | `7,73` | `36,9` | **`40,38`** | `1` |
| `volvo_fh_scs` | `6,00` | `13,50` | `16,50` | `4,50` | `6,75` | `7,75` | `36,5` | **`40,16`** | `1` |
| `scania_r_sko` | `5,92` | `13,59` | `16,48` | `4,48` | `6,70` | `7,71` | `36,6` | **`39,95`** | `1` |
| `road_train_1875` | `8,40` | `8,20` | **`15,30`** | `5,99` | `8,50` | `9,55` | `37,0` | **`38,71`** | `0` |
| `ems_megatruck_2525` | `6,00` | `13,50` | **`16,55`** | `4,50` | `6,75` | `7,77` | `36,5` | **`40,16`** | `2` |

## 2. Clasificación según origen de las cotas

- **Dimensiones normativas oficiales (Norma 3.1-IC Tabla A3.1):** `spain_furgon_f`, `spain_camion_ligero_c`, `spain_autobus_rigido_a` y `spain_camion_articulado_t` buscan reproducir los vehículos patrón españoles, aunque en los casos `a` y `t` existen discrepancias entre la etiqueta del catálogo, la definición usada en `scripts/test_normativa_espanola.mjs` y la suma real de sus parámetros.
- **Dimensiones de ficha técnica de fabricante (parcialmente verificadas):** `renault_t_4x2_sko`, `mercedes_actros_4x2_scs`, `daf_xf_4x2_eu`, `volvo_fh_scs`, `scania_r_sko` y los semirremolques Schmitz/Krone corresponden a proporciones reales comerciales de tractores 4x2 y cajas de 13,50–13,62 m, pero combinan radios de giro exteriores declarados (`kerbTurningRadiusDeclared`) con ángulos máximos de rueda exterior asignados al parámetro equivalente de bicicleta `maxSteerAngleDeg`.
- **Dimensiones genéricas de referencia o aproximadas:** turismos, furgonetas L2, camiones rígidos de 2/3 ejes, autobuses de 12/15 m, `generic_schlepp_1650`, `road_train_1875` y `ems_megatruck_2525`.

## 3. Hallazgos dimensionales críticos y altos

### 3.1. Telescopaje completo de `ems_megatruck_2525` (`CRÍTICO`)

En `vehicles.js:785-809`, el primer cuerpo articulado del megacamión EMS (`primary_semitrailer`) define `wheelbase = 7.700`, `frontOverhang = 1.600`, `rearOverhang = 4.200` y `hitchOffset = +4.100`. En la convención geométrica de `kinematics.js:1002` y `computeHitchPoint`, el desplazamiento `hitchOffset` positivo apunta hacia **delante** (sentido $+\cos\theta_t$) respecto al centro del trídem. En consecuencia:

- En el estado inicial (`EXP-17`, `turnsim_results.json`), `trailers[0]` ocupa longitudinalmente el intervalo $X \in [-11{,}35,\; +2{,}15]\text{ m}$ con centro de trídem en $X = -7{,}15\text{ m}$.
- El enganche secundario resulta situado en $X_h = -7{,}15 + 4{,}10 = -3{,}05\text{ m}$, esto es, **4,10 m por delante del trídem y dentro de la propia plataforma primaria**.
- Por ello, `trailers[1]` (`wheelbase = 5.500`, `frontOverhang = 1.300`, `rearOverhang = 1.800`) ocupa el intervalo $X \in [-10{,}35,\; -1{,}75]\text{ m}$, quedando **íntegramente encastrado dentro del primer semirremolque**. La longitud total real en simulación es de apenas `13,50 m` hacia atrás más `3,80+1,40 = 5,20 m` hacia delante (`16,55 m` acoplados), muy lejos de los `25,25 m` declarados.

### 3.2. Omisión de `vehicle.trailers[]` en validación y métricas (`CRÍTICO`)

Tanto `computeDerivedVehicleMetrics` (`vehicles.js:876-945`) como `validateVehicleParams` (`950-1045`) operan únicamente sobre el campo heredado `vehicle.trailer` e ignoran la lista `vehicle.trailers[]`. Esto explica dos anomalías comprobadas en `catalogAudit`:

1. `road_train_1875` calcula `totalCoupledLength = 15.30 m` (sumando solo un remolque de `8,20 m` al tractor con enganche trasero `hitchOffset = -2.10`) cuando sus cuerpos encadenados abarcan físicamente `17,50 m` ($[-11{,}30, +6{,}20]\text{ m}$) con solape entre dolly y caja frontal.
2. `ems_megatruck_2525` calcula `totalCoupledLength = 16.55 m` y dispara falsamente la advertencia reglamentaria de la Directiva 96/53/CE contra `16,50 m`, sin comprobar los `25,25 m` propios de un conjunto euro-modular ni validar las dimensiones de `trailers[1]`.

### 3.3. Incoherencia entre `maxSteerAngleDeg` y `steerAngleEquivDeg` en 14/18 vehículos (`ALTO`)

`computeDerivedVehicleMetrics` deduce el radio mínimo de referencia $R_{\min,\text{ref}}$ a partir de `kerbTurningRadiusDeclared`:

$$R_{\min,\text{ref}} = \sqrt{R_{\text{kerb}}^2 - L_{\text{wb}}^2} - \frac{T_f}{2}, \qquad \delta_{\text{equiv}} = \arctan\left(\frac{L_{\text{wb}}}{R_{\min,\text{ref}}}\right)$$

En **14 de los 18 vehículos del catálogo**, $\delta_{\max} < \delta_{\text{equiv}}$. Por ejemplo, en `renault_t_4x2_sko`, $\delta_{\max} = 36{,}2^\circ$ cuando su radio mínimo `kerb` de catálogo requiere un ángulo equivalente de bicicleta $\delta_{\text{equiv}} = 39{,}37^\circ$ (e interior de $47{,}2^\circ$). Al simular un giro en el radio mínimo oficial del vehículo, `kinematics.js:342` compara la bicicleta frente a `36,2°` y marca la maniobra como exceso mecánico de dirección aunque esté dentro de la ficha técnica del fabricante.

### 3.4. Déficit dimensional en autobuses y desajuste entre `.toml` y JS (`ALTO` / `MEDIO`)

- `coach_bus_15m` declara `"15,00 m"` en su nombre y variante, pero sus cotas (`7.100 + 2.800 + 3.800`) suman **`13,70 m`** (déficit de `1,30 m`).
- `spain_autobus_rigido_a` suma **`13,60 m`** (`7.450 + 2.650 + 3.500`), lo que coincide con los 13,60 m de carrocería, mientras que su etiqueta de variante alude a `15,00 m` y el script `scripts/test_normativa_espanola.mjs` usa una copia desconectada con `wheelbase = 8.15 m` (`14,30 m` totales).
- En `spain_camion_articulado_t`, la combinación suma `15,80 m` (con semirremolque de `12,60 m`, frente a la variante rotulada `"L_total 16,50 m"`).
- `computeEffectiveTrailerWheelbase` evalúa `Number(trailer.wheelbase || 7.70)`, convirtiendo `0` en `7,70 m` en configuraciones nulas, y `models/daf_xf_4x2_eu.toml` fija `trailer.wheelbase = 7.700` frente a `7.630` en `krone_profi_liner` (`vehicles.js`). Asimismo, `schmitz_sko_cool`, `schmitz_scs_universal` y `krone_profi_liner` carecen de `chamferedCorners: true` en su ficha de catálogo, provocando avisos en el radio frontal de `2,04 m` de la Directiva 96/53/CE (`2,05 m` rectangular).
