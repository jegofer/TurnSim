# 04. Seguimiento de hallazgos y limitaciones pendientes (Cierre Fase 5)

Actualizado al cierre de la **Fase 5 (Regresión global y versión candidata)** — 2026-12-16.

## 1. Hallazgos resueltos y verificados (`VERIFICADO`)

| Fase | Hallazgos verificados | Evidencia principal |
| :--- | :--- | :--- |
| **Línea base (`87bf103`)** | `H-07`, `H-08`, `H-21`, `H-27`, `H-30` | Confirmados en regresión global (`npm test` + `test_normativa_espanola.mjs`). |
| **Fase 2** | `C-02`, `C-06`, `C-07`, `C-08`, `C-09`, `C-12`, `C-13`, `C-14`, `C-18` (cinemática) | `TEST-50..TEST-55`, suites independientes Carbon (`IND-01..IND-08`, `IND-12`) y Neon (`EXP-02`, `EXP-11`, `EXP-18`, `KIN-11`). |
| **Fase 3** | `C-01`, `C-03`, `C-05`, `C-10` (motor/CCD), `C-11`, `C-16` (respaldo `states[]`), `C-18` (huellas) | `TEST-25`, `TEST-56..TEST-60`, suites independientes Carbon (`IND-09..IND-11`) y Neon (`LONG_FULL_NO_THINNING`). |
| **Fase 4** | `C-04`, `C-10` (consumidores multi-isla), `C-15`, `C-16` (visores/Worker/UI), `C-17` (i18n/CSS/TOML), `C-18` (limpieza) | `TEST-40`, `TEST-61..TEST-64`, suite independiente Carbon (`IND-14`). |
| **Fase 5** | Estabilización determinista JIT (`envelope.js`), `openStructuredTechnicalReport` sin DOM (`exporters.js`), `RECOMPUTE_INTERFERENCES` con `vehicle` en Worker (`build_standalone_html.mjs`) y reconstrucción `npm run build` | `15/15` ejecuciones consecutivas de `npm test` (`82/82`), `20/20` normativa española, validación `node:vm` y 5 HTML autónomos con SHA-256 idéntico. |

---

## 2. Hallazgos no modificados o descartados con justificación (`DESCARTADO CON JUSTIFICACIÓN`)

- **`H-28` (sobrescritura de `web/index.html` por `scripts/build_standalone_html.mjs`):** Se mantiene el diseño de distribución monolítica actual por compatibilidad con el flujo de publicación y los 5 destinos idénticos (`TurnSim_Standalone.html`, `index.html`, `simulacion_threejs.html`, `web/index.html`, `web/simulacion_threejs.html`), quedando documentado como mejora arquitectónica de plantilla para una iteración futura.
- **`H-25` (ángulo Ackermann diferencial en mallas de ruedas 3D):** Impacto puramente cosmético en visualización 3D; no afecta a la cinemática, envolventes ni interferencias.
- **Ampliación de `cabRearDist` más allá de la cabina ISO 1726 (`C-05` / `IND-11`):** En tractores europeos 4x2 con batalla `3,80 m` (`renault_t_4x2_sko`), la pared trasera de la cabina (`2,35 m` desde el parachoques) respeta el radio de barrido frontal ISO 1726 (`2,046 m`), por lo que la envolvente de cabina no interseca el semirremolque en giros normales $\le 85^\circ$. A ángulos extremos de tijera (`113°`), el contacto se produce con chasis/carenados traseros y queda señalizado por `anyArticulationExceeded = true` (`> 85°`). No se alarga artificialmente `cabPoly` para evitar falsos positivos en giros válidos.

---

## 3. Limitaciones físicas y técnicas vigentes (alcance conocido)

Estas limitaciones pertenecen al modelo matemático/geométrico actual y deben figurar en el alcance de cualquier reauditoría independiente:

1. **Cinemática plana a baja velocidad ($v \le 15\text{ km/h}$):** No modela dinámica lateral, deslizamiento de neumáticos, inercia, transferencia de carga, peralte ni pendientes longitudinales 3D.
2. **Reducción a eje equivalente en bogies multi-eje:** Los tándem y trídem (rígidos o con tercer eje autodireccional pasivo) se representan mediante una batalla efectiva equivalente $L_{\text{eff}}$; no se simulan fuerzas de arrastre lateral por neumático.
3. **Sin verificación volumétrica 3D de gálibos verticales:** La detección de colisiones y envolventes barridas es estrictamente 2D en planta (no evalúa puentes, viseras, pórticos ni cambios de rasante).
4. **Marcha atrás automática en conjuntos multicuerpo ($n_{\text{trailers}} > 1$):** El controlador automático de *spline* en retroceso estabiliza el primer semirremolque; los remolques secundarios (`j >= 1`) siguen integración pasiva y cualquier excedencia de articulación queda señalizada mediante `anyArticulationExceeded = true` y estado `NOT_EVALUABLE`.
5. **Curvas *spline* saturadas con radios imposibles ($R \ll R_{\min}$) o bucles antiparalelos ($175^\circ\text{–}180^\circ$) sin `autoDetectCusps`:** Cuando se exige seguir waypoints físicamente inviables, la trayectoria satura la dirección respetando la restricción no holónoma (sin teletransporte), pero puede apartarse geométricamente de la polilínea solicitada y registrar excesos cinemáticos (`anySteerExceeded`, `anyArticulationExceeded`).
6. **Dependencia de entorno gráfico para pruebas visuales de navegador:** La verificación de Fase 5 cubre el motor, exportadores, Worker VM y suites matemáticas/geométricas independientes, pero no incluye una prueba visual interactiva automatizada (Playwright/WebGL) en navegador real.
