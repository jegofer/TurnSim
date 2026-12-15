# 10. Pruebas de estrés y casos límite (Fase I)

La campaña de estrés (`STR-01` a `STR-09`) evalúa la estabilidad numérica, el rendimiento computacional sin el tope antiguo de 300 cápsulas y la robustez frente a entradas extremas o degeneradas mediante [run_validation_turnsim.mjs](file:///home/jesus/Documentos/GIT/TurnSim/AUDITORIA_TECNICA/VALIDACION_FINAL/scripts_y_datos/run_validation_turnsim.mjs). Se distingue expresamente entre pruebas dentro del dominio cinemático admitido y pruebas de robustez fuera de dominio.

## 1. Resumen de ensayos de estrés y casos límite

| Ensayo | Dominio | Configuración ensayada | Resultados cuantificados | Comportamiento observado |
| :--- | :--- | :--- | :--- | :--- |
| `STR-01` | Límite catálogo (`R = minRefRadius`) | `renault_t_4x2_sko`, arco $180^\circ$ con $R = 4.632\text{ m}$ | `361` estados, `maxSteer = 39.36°` (`exceeds=true`), `maxArtic = 93.99°` (`exceeds=true`) | Pone de manifiesto `H-17`: el radio declarado de ficha técnica excede `maxSteerAngleDeg = 36.2°` y provoca *jackknifing* |
| `STR-02` | **Fuera de dominio** ($0.5\,R_{\min}$) | `renault_t_4x2_sko`, arco $90^\circ$ con $R = 2.316\text{ m}$ | `181` estados, `maxSteer = 58.64°`, `anySteerExceeded = true`, sin `NaN` | Estable numéricamente; señala correctamente la inviabilidad mecánica de la dirección |
| `STR-03` | Articulación extrema | Retroceso rectilíneo `5 m` desde $\gamma_0 = 84^\circ$ | `101` estados, `maxArtic = 123.18°`, `anyArticulationExceeded = true` | Transición continua hasta el acodalamiento sin explosión numérica |
| `STR-04` | Maniobra muy larga (`> 1 km`) | `20` rectas (`20 m`) + `20` arcos alternos (`±120°, R=15 m`), `previewMode: false` | `1028.319 m`, **`6401` estados**, envolvente de `3571` vértices, `maxWidth = 4.97 m`, tiempo total **`406.17 ms`** | Elimina el diezmado de 300 cápsulas manteniendo coste subsegundo mediante unión por bloques Clipper |
| `STR-05` | Cambios frecuentes de dirección | Zig-zag de `6` tramos alternando avance y retroceso en *spline* | $\eta_{\text{slip}}$ tractora `4.7e-5`, remolque `4.9e-5`, salto máx. `0.2058 m`; `maxSteer = 40°` (`true`), `maxArtic = 55.31°` (`false`) | Sin deriva lateral espuria, pero repite saturación *bang-bang* y tope de articulación `0.65 * 85°` |
| `STR-06` | Obstáculo a `1 mm` de carrocería | Muro a `0.001 m` del borde lateral (`y = 1.276 m`) | `MARGIN_VIOLATION`, `minClearanceM = 0.001 m` (`stepIndex = 4`) | Resolución geométrica exacta al milímetro |
| `STR-07` | Pasos extremos (`0.005 m` vs `1.0 m`) | Clotoide `20 m` ($0 \to 0.08\text{ m}^{-1}$) | `ds=0.005`: `4001` estados en `23.58 ms` (`x=18.757371, ty=2.293734`); `ds=1.0`: `21` estados (`x=18.757369, ty=2.293734`) | Diferencia inferior a `2e-6 m` entre paso grueso `1.0 m` y paso ultrafino `0.005 m` gracias a `evalClothoidRK4` |
| `STR-08` | **Fuera de dominio** (entradas degeneradas) | 1 *waypoint*; puntos duplicados; retroceso colineal $180^\circ$ `[0,0]->[20,0]->[0,0]` | `1wp`: `0` segs sin excepción; `dup`: `109` estados sin `NaN`; `180°`: `201` estados sin `NaN` (`maxArtic = 180°`) | No lanza excepciones ni genera `NaN`; en el caso `180°` el interpolador sobrepasa `x = 21.34 m` e invierte el eje sobre sí mismo |
| `STR-09` | Valores extremos admitidos | Tractora `Lwb=6.5, w=3.2 m` + remolque `L=12.0, ro=6.0, w=3.2 m` (`L_tot = 25.20 m`) | `valid: true`, `3` advertencias normativas, `maxSweptWidth = 8.679 m`, sin `NaN` | Validación dimensional y cálculo completo estables en los límites superiores del dominio |

## 2. Conclusiones de estrés

1. El coste computacional tras suprimir el límite de 300 cápsulas en `computeSweptEnvelope` (`STR-04`: `406.17 ms` para `1.028 m` y `6.401` estados) resulta completamente viable para ejecución interactiva y en *worker* sin degradar la envolvente geométrica.
2. En el integrador de clotoides (`STR-07`), incluso con un paso extremo de `1.0 m`, el error de posición respecto a `0.005 m` permanece por debajo de `2 micrómetros`.
3. Las entradas degeneradas y las configuraciones fuera de dominio (`0.5 R_min`, vértices duplicados o colineales a $180^\circ$) no producen excepciones no capturadas ni valores `NaN`, aunque la interpolación *spline* ante vértices antiparalelos genera bucles/inversiones no realizables por un vehículo articulado real.
