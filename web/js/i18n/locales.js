/**
/**
 * Diccionarios de internacionalización (i18n) para TurnSim / OSPA
 * Soporta español (es) e inglés (en) sin dependencias externas.
 */

export const LOCALES = {
  es: {
    app_title: "TurnSim",
    app_subtitle: "SIMULADOR DE BARRIDO DE VEHÍCULOS PESADOS",
    nav_methodology: "📘 Guía y metodología",
    nav_jump_critical: "📍 PK crítico",
    nav_undo: "↩️ Deshacer",
    nav_redo: "↪️ Rehacer",
    nav_save_session: "💾 Guardar",
    nav_load_session: "📂 Cargar",

    // Sección A
    section_a_title: "A. Selección de vehículo de diseño",
    lbl_vehicle_preset: "Conjunto articulado / rígido preconfigurado",
    lbl_independent_select: "Selección independiente y combinaciones",
    lbl_tractor_select: "Cabeza tractora / Chasis rígido",
    lbl_trailer_select: "Semirremolque (o cuerpo único)",
    badge_verified: "Verificado",
    badge_provisional: "Perfil de prueba",
    badge_rigid: "Vehículo rígido sin semirremolque (Cuerpo único)",

    // Sección B
    section_b_title: "B. Personalización geométrica",
    sub_tractor_params: "Cabeza tractora / Chasis rígido",
    lbl_tr_wb: "Batalla Lwb (m)",
    lbl_tr_w: "Anchura W (m)",
    lbl_tr_fo: "Vol. del. (m)",
    lbl_tr_ro: "Vol. tras. (m)",
    lbl_tr_track: "Vía ejes (m)",
    lbl_tr_hitch: "Avance 5.ª rueda h (m)",
    lbl_tr_steer: "Ángulo máx. dir. δ (°)",
    sub_trailer_params: "Semirremolque (3 ejes trídem)",
    lbl_tl_wb: "Kingpin a trídem Lt (m)",
    lbl_tl_w: "Anchura Wt (m)",
    lbl_tl_fo: "Vol. del. (m)",
    lbl_tl_ro: "Vol. tras. (m)",
    lbl_tl_spacing: "Sep. ejes (m)",
    lbl_lim_artic: "Límite tijera γmáx (°)",
    btn_reset_vehicle: "Restaurar original",

    // Sección C
    section_c_title: "C. Configuración de la maniobra",
    stage_1_title: "1. Escenario y mapa base",
    stage_2_title: "2. Selección y cotas de vehículo",
    stage_3_title: "3. Trazado y tramos de maniobra",
    stage_4_title: "4. Simulación cinemática y capas",
    stage_5_title: "5. Análisis de resguardo y obstáculos",
    stage_6_title: "6. Informes técnicos y exportación",
    dxf_drop_title: "📂 Cargar plano CAD o GIS (.DXF, .GeoJSON)",
    dxf_drop_hint: "Arrastre su archivo DXF o GeoJSON con cartografía, o haga clic para examinar",
    lbl_scenario: "Escenario viario preconfigurado",
    sub_initial_pose: "Posición y orientación inicial",
    lbl_pose_x: "X₀ (m)",
    lbl_pose_y: "Y₀ (m)",
    lbl_pose_heading: "Azimut θ₀ (°)",
    lbl_pose_artic: "Articulación inicial tractora-remolque γ₀ (°)",
    sub_interactive_trace: "Trazado interactivo y tramos de maniobra",
    btn_draw_waypoints_sidebar: "✏️ Trazar / Editar ruta en plano 2D",
    btn_draw_waypoints_active: "✏️ Trazar en plano [Activo]",
    btn_add_straight: "+ Añadir recta",
    btn_add_arc: "+ Añadir curva",
    lbl_waypoints_collapsible: "Generar por puntos de paso (waypoints X, Y)",
    lbl_waypoints_text: "Lista de coordenadas X, Y (una por línea)",
    lbl_waypoints_radius: "Radio acuerdo (m)",
    lbl_waypoints_dir: "Sentido",
    opt_dir_forward: "Avance",
    opt_dir_reverse: "Marcha atrás",
    btn_apply_waypoints: "Generar tramos desde puntos",
    sub_integration_step: "Paso de integración numérica",
    lbl_step_straight: "Paso recta Δs (m)",
    lbl_step_arc: "Paso curva Δθ (°)",

    // Sección D
    section_analysis_summary_title: "Resumen de resultados y dictamen",
    section_ab_title: "Comparación visual A/B (Referencia)",
    btn_ab_save_ref: "📌 Fijar referencia (A)",
    btn_ab_clear_ref: "🗑️ Limpiar",
    chk_ab_visible: "Mostrar envolvente de referencia (A)",
    preset_envelope: "🎯 Envolvente",
    preset_audit: "🔍 Auditoría",
    preset_clean: "🖼️ Vista limpia",
    vehicle_diagram_hint: "Seleccione un campo inferior para resaltar su cota en el esquema.",
    shortcuts_title: "⌨️ Atajos de teclado",
    section_layers_title: "D. Capas técnicas visibles",
    section_d_title: "E. Margen y obstáculos viarios",
    lbl_view_mode: "Modo de visualización principal",
    btn_view_2d: "Planta 2D",
    btn_view_3d: "Visor 3D",
    btn_view_split: "Dividida 2D+3D",
    sub_visible_layers: "Capas técnicas visibles",
    chk_envelope: "Envolvente física",
    chk_margin: "Margen seguridad",
    chk_wheels: "Huellas de ruedas",
    chk_refs: "Trazas ejes ref.",
    chk_ghosts: "Siluetas paso",
    chk_obstacles: "Obstáculos viarios",
    chk_cad_bg: "Plano fondo CAD",
    chk_dims: "Cotas y holguras",
    chk_axles: "Ruedas y kingpin",
    chk_grid: "Cuadrícula métrica",
    chk_pnoa: "Ortofoto PNOA (IGN)",
    sub_safety_and_obs: "Margen de seguridad y obstáculos",
    lbl_safety_margin: "Margen lateral dseg (m)",
    btn_add_obstacle: "+ Añadir obstáculo",
    obs_hint: "💡 En la vista 2D puede mover un obstáculo manteniendo pulsado Shift + arrastrar.",

    // Sección E
    section_e_title: "F. Informes técnicos y exportación CAD",
    lbl_project_name: "Título del proyecto / expediente",
    diligence_section_title: "Diligencia técnica del proyecto",
    lbl_diligence_author: "Autor del estudio",
    lbl_diligence_collegiate: "Colegiado n.º",
    lbl_diligence_date: "Fecha",
    lbl_diligence_organization: "Organismo o consultora",
    btn_export_pdf: "📄 1. Generar informe técnico PDF estructurado",
    btn_export_snapshot: "🖼️ 2. Exportación gráfica del visor (PDF / PNG)",
    btn_export_md: "📝 3. Descargar informe en Markdown (.md)",
    chk_rep_curves: "Incluir curvas de telemetría PK",
    chk_rep_orthophoto: "Incluir lámina con ortofoto (si está activa)",
    chk_rep_normative: "Incluir anexo normativo detallado",
    btn_export_dxf: "📐 Descargar DXF (CAD)",
    btn_export_svg: "📏 Descargar SVG a escala",
    btn_export_session: "💾 Guardar proyecto (.turnsim.json)",
    btn_import_session: "📂 Cargar proyecto (.turnsim.json)",

    // Telemetría superior
    kpi_swept_width: "Anchura máx. barrida",
    kpi_total_dist: "Recorrido eje ref.",
    kpi_max_steer: "Dirección máx. (δ)",
    kpi_max_artic: "Articulación máx. (γ)",
    kpi_min_clearance: "Holgura mín. obstáculo",
    kpi_short_swept: "Barrido:",
    kpi_short_dist: "Recorrido:",
    kpi_short_clearance: "Holgura:",
    autosave_banner_text: "💾 Sesión previa guardada detectada. ¿Desea recuperarla?",
    btn_restore_autosave: "Restaurar",

    // Stepper y capas adicionales
    step_1: "Escenario",
    step_2: "Vehículo",
    step_3: "Maniobra",
    step_4: "Simulación",
    step_5: "Análisis",
    step_6: "Exportar",
    chk_ref_axes: "Ejes viales de referencia",

    // Etapa 1 y navegación entre etapas
    opt1_title: "🛰️ Opción 1: Usar solo mapa base (sin plano CAD)",
    opt1_desc: "Si no dispones de archivo DXF o GeoJSON, activa una ortofoto aérea para trazar directamente encima:",
    opt2_title: "📂 Opción 2: Cargar plano CAD o GIS (opcional)",
    btn_next_vehicle: "Avanzar a 2. Vehículo ▶",
    btn_prev_scenario: "◀ Escenario",
    btn_next_maneuver: "3. Maniobra ▶",
    btn_prev_vehicle: "◀ Vehículo",
    btn_next_sim: "4. Simulación ▶",
    btn_prev_maneuver: "◀ Maniobra",
    btn_next_analysis: "5. Análisis ▶",
    btn_prev_sim: "◀ Simulación",
    btn_next_export: "6. Exportar ▶",
    btn_prev_analysis: "◀ Análisis",
    btn_back_viewer: "✓ Volver al visor",
    badge_verified_full: "Perfil verificado (Ficha fabricante)",
    badge_provisional_full: "Perfil provisional",
    badge_custom_modified: "Perfil modificado manualmente por el usuario",
    lbl_waypoints_method: "Método trazado",
    btn_follow_3d: "🎥 Seguir vehículo",
    btn_iso_3d: "📐 Isométrica",
    btn_top_3d: "🛰️ Cenital",
    lbl_basemaps_dock: "Mapas base",
    imported_layers_title: "🗂️ Capas CAD / GeoJSON cargadas",
    imported_layers_empty: "No hay capas CAD / GeoJSON cargadas.",
    imported_layer_toggle_title: "Mostrar u ocultar esta capa en el mapa",
    imported_layer_edit_title: "Cambiar rol / comportamiento de esta capa (o doble clic en la fila)",
    imported_layer_delete_title: "Eliminar esta capa del lienzo",
    imported_layer_removed: "Capa «{name}» eliminada del lienzo",
    imported_layer_hidden: "Capa «{name}» ocultada",
    imported_layer_shown: "Capa «{name}» visible",
    imported_layer_role_updated: "Capa «{name}» actualizada a: {role}",
    viewport_drop_title: "Suelte aquí para abrir en TurnSim",
    viewport_drop_hint: "Proyecto de simulación (.turnsim.json), GeoJSON (.geojson) o plano CAD (.dxf)",
    viewport_drop_unsupported: "Formato no compatible. Suelte un archivo .turnsim.json, .geojson o .dxf.",
    imported_layer_modal_title: "⚙️ Configurar comportamiento de capa",
    imported_layer_modal_current: "Comportamiento actual",
    imported_layer_modal_role_lbl: "Nuevo comportamiento en la simulación",
    imported_layer_modal_apply: "✓ Aplicar cambio",
    imported_layer_modal_cancel: "Cancelar",
    imported_layer_mixed_warning: "⚠️ Esta capa contiene geometrías de varios tipos. Al aplicar un nuevo rol se reclasificarán todas sus entidades a ese comportamiento (reversible con Ctrl+Z).",
    layer_role_obstacles: "Obstáculos físicos (colisión)",
    layer_role_obstacles_short: "Obstáculos",
    layer_role_obstacles_desc: "Sólidos físicos que bloquean el paso. Provocan estado de colisión directa y evaluación de margen de seguridad lateral.",
    layer_role_boundaries: "Bordes de calzada / bordillos",
    layer_role_boundaries_short: "Bordillos",
    layer_role_boundaries_desc: "Contornos abiertos y bordillos viarios evaluados en detección de colisiones y margen de seguridad lateral.",
    layer_role_restricted: "Zonas restringidas / excluidas",
    layer_role_restricted_short: "Restringida",
    layer_role_restricted_desc: "Áreas prohibidas, peatonales o de exclusión. Generan alerta de invasión de zona restringida al ser pisadas.",
    layer_role_background: "Fondo contextual (solo visual)",
    layer_role_background_short: "Solo visual",
    layer_role_background_desc: "Cartografía de referencia visible en 2D y 3D sin participar en la detección de colisiones ni márgenes.",
    layer_role_reference_axes: "Ejes viales de referencia (guía + snap)",
    layer_role_reference_axes_short: "Ejes ref.",
    layer_role_reference_axes_desc: "Líneas guía con snap magnético y adopción rápida como trayectoria (Shift + clic). No generan colisiones.",
    layer_role_mixed: "Mixto (varios tipos)",
    layer_role_mixed_short: "Mixto",

    // Visores
    badge_pane_2d: "PLANTA TÉCNICA 2D (MÉTRICA CAD/GIS)",
    badge_pane_3d: "PERSPECTIVA 3D SINCRONIZADA (THREE.JS)",
    btn_draw_route: "✏️ Trazar/Editar ruta",
    btn_draw_route_active: "✏️ Trazar [Activo]",
    btn_clear_path: "🗑️ Borrar trazado",
    lbl_auto_cusps: "Detectar cúspides marcha atrás automáticamente (> 125°)",
    btn_dir_forward: "▶ Avance (D)",
    btn_dir_reverse: "◀ Retroceso (R)",
    ctx_wp_reverse_from: "◀ Marcha atrás desde este vértice",
    ctx_wp_forward_from: "▶ Avance desde este vértice",
    ctx_wp_delete: "🗑️ Eliminar vértice",
    btn_toggle_pnoa: "🛰️ Ortofoto PNOA",
    btn_config_pnoa: "⚙️ Configurar PNOA",
    dialog_pnoa_title: "🛰️ Capa de ortofotografías aéreas PNOA (IGN)",
    chk_xyz: "🛰️ Servicio XYZ",
    btn_toggle_xyz: "🛰️ Servicio XYZ",
    dialog_xyz_title: "🛰️ Servicio XYZ — Ortoimagen WebODM / Teselas EPSG:3857",
    placeholder_toponym_search: "🔍 Buscar lugar en España (OSM)...",
    toponym_search_title: "Buscar municipios, calles, glorietas o carreteras en España (OpenStreetMap) y posicionar la ortofoto PNOA",
    toponym_no_results: "No se encontraron lugares en España para esta búsqueda",
    toponym_searching: "Buscando en OpenStreetMap...",
    calc_indicator_text: "Calculando trayectoria y envolventes de barrido...",
    btn_measure: "📏 Medir distancia",
    btn_measure_active: "📏 Medir [Activo]",
    btn_fit_2d: "⊡ Encuadrar 2D",
    btn_fit_3d: "⊡ Encuadrar 3D",
    btn_fit_traj_2d: "🎯 Encuadrar trayectoria",
    btn_fit_traj_3d: "🎯 Encuadrar trayectoria",
    btn_fit_traj_title: "Hacer zoom extensión a las capas de trayectoria y envolvente del vehículo",
    toast_no_trajectory_to_fit: "No hay ninguna trayectoria o vehículo activo para encuadrar.",
    legend_title: "📋 Leyenda de líneas y barrido",

    // Panel de Curvas PK
    curves_panel_title: "📈 Curvas de telemetría a lo largo del recorrido (PK)",
    curves_steer_label: "Ángulo de dirección δ(s)",
    curves_artic_label: "Ángulo de articulación γ(s)",
    curves_alerts_label: "Alertas",
    curves_clearance_label: "Holgura libre d_mín(s)",
    curves_pk_axis: "PK / Distancia acumulada (m)",
    btn_toggle_curves: "📈 Curvas de telemetría",
    btn_toggle_curves_hide: "📈 Ocultar telemetría",

    // Timeline inferior
    btn_play: "▶ Reproducir",
    btn_pause: "⏸ Pausar",
    btn_reset_timeline: "⏮ Inicio",

    // Estados
    status_clear: "HOLGURA SEGURA",
    status_margin_violation: "MARGEN EXCEDIDO",
    status_restricted_invasion: "INVASIÓN ÁREA",
    status_collision: "COLISIÓN",
    status_not_evaluable: "LÍMITE EXCEDIDO",
    status_ready_idle: "LISTO (REPOSO)",
    status_no_interferences: "SIN INTERFERENCIAS",
    status_ready_no_sim: "SIN SIMULACIÓN",

    // Telemetría y listas dinámicas
    lbl_forward_short: "AVANCE",
    lbl_reverse_short: "ATRÁS",
    lbl_rigid_na: "N/A (Rígido)",
    alert_collision_short: "Colisión",
    alert_margin_short: "Margen",
    seg_empty: "No hay tramos configurados. Trace una ruta con ✏️ Trazar/Editar ruta o añada un tramo manual.",
    seg_straight: "Tramo recto",
    seg_arc: "Curva circular",
    seg_spline: "Spline CAD continua",
    seg_delete_title: "Eliminar tramo",
    obs_empty: "Sin obstáculos activos. Se pueden importar desde archivo DXF o añadir manualmente.",
    obs_jump_pk: "📍 PK",

    // Canvas 2D
    v2d_calculating: "⏳ Calculando trayectoria y envolventes de barrido...",
    v2d_calculating_sub: "Integrando cinemática RK4 y discretización geométrica...",
    v2d_empty_title: "Simulador de trayectorias de barrido TurnSim",
    v2d_empty_sub: "¿Cómo empezar? Elige cualquiera de estas opciones:",
    v2d_empty_step1: "1. 🛰️ Activa un mapa base (PNOA o Servicio XYZ) en el panel izquierdo",
    v2d_empty_step2: "2. 📂 O carga un plano CAD (.DXF) / cartografía (.GeoJSON) en el panel izquierdo",
    v2d_empty_step3: "3. ✏️ Pulsa «Trazar/Editar ruta» arriba para dibujar la trayectoria",
    v2d_dmin_prefix: "d_mín",
    v2d_collision_short: "Colisión",
    v2d_margin_short: "Margen",

    // Mensajes generales
    toast_autosave_restored: "Sesión anterior restaurada desde el guardado automático.",
    toast_session_saved: "Proyecto TurnSim exportado correctamente.",
    toast_session_overwritten: "Proyecto actualizado en {name}.",
    toast_session_loaded: "Proyecto TurnSim cargado con éxito.",
    toast_undo: "Acción deshecha (Ctrl+Z).",
    toast_redo: "Acción rehecha (Ctrl+Y).",
    dialog_methodology_title: "Guía técnica, metodología cinemática y normativa"
  },
  en: {
    app_title: "TurnSim",
    app_subtitle: "HEAVY VEHICLE SWEPT PATH ANALYZER",
    nav_methodology: "📘 Technical Guide & Standards",
    nav_jump_critical: "📍 Critical PK",
    nav_undo: "↩️ Undo",
    nav_redo: "↪️ Redo",
    nav_save_session: "💾 Save",
    nav_load_session: "📂 Load",

    // Section A
    section_a_title: "A. Design Vehicle Selection",
    lbl_vehicle_preset: "Preconfigured Articulated / Rigid Vehicle",
    lbl_independent_select: "Independent Selection & Combinations",
    lbl_tractor_select: "Tractor Unit / Rigid Chassis",
    lbl_trailer_select: "Semi-trailer (or Single Body)",
    badge_verified: "Verified",
    badge_provisional: "Test Profile",
    badge_rigid: "Rigid single-body vehicle without semi-trailer",

    // Section B
    section_b_title: "B. Geometric Customization",
    sub_tractor_params: "Tractor Unit / Rigid Chassis",
    lbl_tr_wb: "Wheelbase Lwb (m)",
    lbl_tr_w: "Width W (m)",
    lbl_tr_fo: "Front Overhang (m)",
    lbl_tr_ro: "Rear Overhang (m)",
    lbl_tr_track: "Axle Track (m)",
    lbl_tr_hitch: "Fifth Wheel Offset h (m)",
    lbl_tr_steer: "Max Steering Angle δ (°)",
    sub_trailer_params: "Semi-trailer (3-axle tridem)",
    lbl_tl_wb: "Kingpin to Tridem Lt (m)",
    lbl_tl_w: "Width Wt (m)",
    lbl_tl_fo: "Front Overhang (m)",
    lbl_tl_ro: "Rear Overhang (m)",
    lbl_tl_spacing: "Axle Spacing (m)",
    lbl_lim_artic: "Jackknife Limit γmax (°)",
    btn_reset_vehicle: "Reset to Default",

    // Section C
    section_c_title: "C. Maneuver & Path Setup",
    stage_1_title: "1. Scenario & Basemap",
    stage_2_title: "2. Vehicle Selection & Dimensions",
    stage_3_title: "3. Path & Maneuver Segments",
    stage_4_title: "4. Kinematic Simulation & Layers",
    stage_5_title: "5. Clearance Analysis & Obstacles",
    stage_6_title: "6. Technical Reports & Export",
    dxf_drop_title: "📂 Load CAD or GIS drawing (.DXF, .GeoJSON)",
    dxf_drop_hint: "Drop your DXF or GeoJSON drawing file or click to browse",
    lbl_scenario: "Preconfigured Road Scenario",
    sub_initial_pose: "Initial Pose & Orientation",
    lbl_pose_x: "X₀ (m)",
    lbl_pose_y: "Y₀ (m)",
    lbl_pose_heading: "Heading θ₀ (°)",
    lbl_pose_artic: "Initial Articulation Angle γ₀ (°)",
    sub_interactive_trace: "Interactive Tracing & Maneuver Segments",
    btn_draw_waypoints_sidebar: "✏️ Trace / Edit Path on 2D Plan",
    btn_draw_waypoints_active: "✏️ Tracing on Plan [Active]",
    btn_add_straight: "+ Add Straight",
    btn_add_arc: "+ Add Curve",
    lbl_waypoints_collapsible: "Generate from Waypoints (X, Y)",
    lbl_waypoints_text: "X, Y Coordinate List (one per line)",
    lbl_waypoints_radius: "Fillet Radius (m)",
    lbl_waypoints_dir: "Direction",
    opt_dir_forward: "Forward",
    opt_dir_reverse: "Reverse",
    btn_apply_waypoints: "Generate Segments from Points",
    sub_integration_step: "Numerical Integration Step",
    lbl_step_straight: "Straight Step Δs (m)",
    lbl_step_arc: "Curve Step Δθ (°)",

    // Section D
    section_analysis_summary_title: "Results Summary & Verdict",
    section_ab_title: "A/B Visual Comparison (Reference)",
    btn_ab_save_ref: "📌 Pin Reference (A)",
    btn_ab_clear_ref: "🗑️ Clear",
    chk_ab_visible: "Show reference envelope (A)",
    preset_envelope: "🎯 Envelope",
    preset_audit: "🔍 Full Audit",
    preset_clean: "🖼️ Clean View",
    vehicle_diagram_hint: "Focus any field below to highlight its dimension in the diagram.",
    shortcuts_title: "⌨️ Keyboard Shortcuts",
    section_layers_title: "D. Visible Technical Layers",
    section_d_title: "E. Margin & Road Obstacles",
    lbl_view_mode: "Main Viewport Mode",
    btn_view_2d: "2D Plan",
    btn_view_3d: "3D View",
    btn_view_split: "Split 2D+3D",
    sub_visible_layers: "Visible Technical Layers",
    chk_envelope: "Physical Envelope",
    chk_margin: "Safety Margin",
    chk_wheels: "Wheel Tracks",
    chk_refs: "Ref. Axle Trajectories",
    chk_ghosts: "Swept Silhouettes",
    chk_obstacles: "Roadside Obstacles",
    chk_cad_bg: "CAD Background",
    chk_dims: "Dimensions & Clearances",
    chk_axles: "Wheels & Kingpin",
    chk_grid: "Metric Grid",
    chk_pnoa: "PNOA Orthophoto (IGN)",
    sub_safety_and_obs: "Safety Margin & Obstacles",
    lbl_safety_margin: "Lateral Margin dseg (m)",
    btn_add_obstacle: "+ Add Obstacle",
    obs_hint: "💡 In 2D view, you can drag obstacles by holding Shift + drag.",

    // Section E
    section_e_title: "F. Technical Reports & CAD Export",
    lbl_project_name: "Project / Case Title",
    diligence_section_title: "Project Technical Sign-off",
    lbl_diligence_author: "Study Author",
    lbl_diligence_collegiate: "License / Reg. No.",
    lbl_diligence_date: "Date",
    lbl_diligence_organization: "Organization / Consultancy",
    btn_export_pdf: "📄 1. Generate Structured Technical PDF Report",
    btn_export_snapshot: "🖼️ 2. Graphic Viewport Export (PDF / PNG)",
    btn_export_md: "📝 3. Download Markdown Report (.md)",
    chk_rep_curves: "Include PK telemetry curves",
    chk_rep_orthophoto: "Include orthophoto plate (if active)",
    chk_rep_normative: "Include detailed regulatory annex",
    btn_export_dxf: "📐 Download DXF (CAD)",
    btn_export_svg: "📏 Download Scale SVG",
    btn_export_session: "💾 Save Project (.turnsim.json)",
    btn_import_session: "📂 Load Project (.turnsim.json)",

    // Top Telemetry
    kpi_swept_width: "Max Swept Width",
    kpi_total_dist: "Ref. Path Length",
    kpi_max_steer: "Max Steering (δ)",
    kpi_max_artic: "Max Articulation (γ)",
    kpi_min_clearance: "Min Obstacle Clearance",
    kpi_short_swept: "Swept:",
    kpi_short_dist: "Distance:",
    kpi_short_clearance: "Clearance:",
    autosave_banner_text: "💾 Previous saved session detected. Restore it?",
    btn_restore_autosave: "Restore",

    // Stepper & additional layers
    step_1: "Scenario",
    step_2: "Vehicle",
    step_3: "Maneuver",
    step_4: "Simulation",
    step_5: "Analysis",
    step_6: "Export",
    chk_ref_axes: "Reference road axes",

    // Stage 1 & stage navigation
    opt1_title: "🛰️ Option 1: Use basemap only (no CAD plan)",
    opt1_desc: "If you do not have a DXF or GeoJSON file, enable an aerial orthophoto to trace directly on top:",
    opt2_title: "📂 Option 2: Load CAD or GIS plan (optional)",
    btn_next_vehicle: "Next: 2. Vehicle ▶",
    btn_prev_scenario: "◀ Scenario",
    btn_next_maneuver: "3. Maneuver ▶",
    btn_prev_vehicle: "◀ Vehicle",
    btn_next_sim: "4. Simulation ▶",
    btn_prev_maneuver: "◀ Maneuver",
    btn_next_analysis: "5. Analysis ▶",
    btn_prev_sim: "◀ Simulation",
    btn_next_export: "6. Export ▶",
    btn_prev_analysis: "◀ Analysis",
    btn_back_viewer: "✓ Back to viewer",
    badge_verified_full: "Verified profile (Manufacturer spec)",
    badge_provisional_full: "Provisional profile",
    badge_custom_modified: "User-modified custom profile",
    lbl_waypoints_method: "Tracing method",
    btn_follow_3d: "🎥 Follow vehicle",
    btn_iso_3d: "📐 Isometric",
    btn_top_3d: "🛰️ Top-down",
    lbl_basemaps_dock: "Basemaps",
    imported_layers_title: "🗂️ Loaded CAD / GeoJSON Layers",
    imported_layers_empty: "No CAD / GeoJSON layers loaded.",
    imported_layer_toggle_title: "Show or hide this layer on the map",
    imported_layer_edit_title: "Change layer role / behavior (or double-click row)",
    imported_layer_delete_title: "Remove this layer from canvas",
    imported_layer_removed: "Layer \"{name}\" removed from canvas",
    imported_layer_hidden: "Layer \"{name}\" hidden",
    imported_layer_shown: "Layer \"{name}\" shown",
    imported_layer_role_updated: "Layer \"{name}\" updated to: {role}",
    viewport_drop_title: "Drop here to open in TurnSim",
    viewport_drop_hint: "Simulation project (.turnsim.json), GeoJSON (.geojson), or CAD drawing (.dxf)",
    viewport_drop_unsupported: "Unsupported format. Drop a .turnsim.json, .geojson, or .dxf file.",
    imported_layer_modal_title: "⚙️ Configure layer behavior",
    imported_layer_modal_current: "Current behavior",
    imported_layer_modal_role_lbl: "New simulation behavior",
    imported_layer_modal_apply: "✓ Apply change",
    imported_layer_modal_cancel: "Cancel",
    imported_layer_mixed_warning: "⚠️ This layer contains geometries of multiple types. Applying a new role will reclassify all its entities to that behavior (undoable with Ctrl+Z).",
    layer_role_obstacles: "Physical obstacles (collision)",
    layer_role_obstacles_short: "Obstacles",
    layer_role_obstacles_desc: "Solid physical structures that block passage. Evaluated for direct collision and lateral safety margin.",
    layer_role_boundaries: "Road edges / curbs",
    layer_role_boundaries_short: "Curbs",
    layer_role_boundaries_desc: "Open road edges and curbs evaluated for collision detection and lateral safety margin.",
    layer_role_restricted: "Restricted / excluded zones",
    layer_role_restricted_short: "Restricted",
    layer_role_restricted_desc: "No-go, pedestrian, or excluded areas. Trigger a restricted zone invasion alert if entered.",
    layer_role_background: "Contextual background (visual only)",
    layer_role_background_short: "Visual only",
    layer_role_background_desc: "Reference geometry rendered in 2D and 3D without participating in collision or margin checks.",
    layer_role_reference_axes: "Reference road axes (guide + snap)",
    layer_role_reference_axes_short: "Ref. axes",
    layer_role_reference_axes_desc: "Guide lines with magnetic snap and quick path adoption (Shift + click). Do not trigger collisions.",
    layer_role_mixed: "Mixed (multiple types)",
    layer_role_mixed_short: "Mixed",

    // Viewports
    badge_pane_2d: "2D TECHNICAL PLAN (CAD/GIS METRIC)",
    badge_pane_3d: "SYNCHRONIZED 3D PERSPECTIVE (THREE.JS)",
    btn_draw_route: "✏️ Trace Route",
    btn_draw_route_active: "✏️ Tracing [Active]",
    btn_clear_path: "🗑️ Clear Route",
    lbl_auto_cusps: "Auto-detect reverse cusps (> 120°)",
    btn_dir_forward: "▶ Forward (D)",
    btn_dir_reverse: "◀ Reverse (R)",
    ctx_wp_reverse_from: "◀ Reverse from this vertex",
    ctx_wp_forward_from: "▶ Forward from this vertex",
    ctx_wp_delete: "🗑️ Delete vertex",
    btn_toggle_pnoa: "🛰️ PNOA Orthophoto",
    btn_config_pnoa: "⚙️ Configure PNOA",
    dialog_pnoa_title: "🛰️ PNOA Aerial Orthophoto Layer (IGN)",
    chk_xyz: "🛰️ XYZ Service",
    btn_toggle_xyz: "🛰️ XYZ Service",
    dialog_xyz_title: "🛰️ XYZ Service — WebODM Orthophoto / EPSG:3857 Tiles",
    placeholder_toponym_search: "🔍 Search place in Spain (OSM)...",
    toponym_search_title: "Search municipalities, streets, roundabouts or roads in Spain (OpenStreetMap) and center the PNOA orthophoto",
    toponym_no_results: "No places found in Spain for this search",
    toponym_searching: "Searching OpenStreetMap...",
    calc_indicator_text: "Computing swept path and envelopes...",
    btn_measure: "📏 Measure Distance",
    btn_measure_active: "📏 Measuring [Active]",
    btn_fit_2d: "⊡ Fit 2D",
    btn_fit_3d: "⊡ Fit 3D",
    btn_fit_traj_2d: "🎯 Fit trajectory",
    btn_fit_traj_3d: "🎯 Fit trajectory",
    btn_fit_traj_title: "Zoom to the extent of the vehicle trajectory and swept envelope layers",
    toast_no_trajectory_to_fit: "No active vehicle trajectory to zoom to.",
    legend_title: "📋 Legend & Swept Layers",

    // PK Curves Panel
    curves_panel_title: "📈 Telemetry Curves along Path (PK)",
    curves_steer_label: "Steering angle δ(s)",
    curves_artic_label: "Articulation angle γ(s)",
    curves_alerts_label: "Alerts",
    curves_clearance_label: "Min clearance d_min(s)",
    curves_pk_axis: "PK / Cumulative distance (m)",
    btn_toggle_curves: "📈 Telemetry Curves",
    btn_toggle_curves_hide: "📈 Hide Telemetry",

    // Bottom Timeline
    btn_play: "▶ Play",
    btn_pause: "⏸ Pause",
    btn_reset_timeline: "⏮ Beginning",

    // Statuses
    status_clear: "SAFE CLEARANCE",
    status_margin_violation: "MARGIN ALERT",
    status_restricted_invasion: "RESTRICTED AREA",
    status_collision: "COLLISION",
    status_not_evaluable: "NOT EVALUABLE",
    status_ready_idle: "READY (IDLE)",
    status_no_interferences: "NO INTERFERENCES",
    status_ready_no_sim: "NO SIMULATION",

    // Dynamic telemetry & lists
    lbl_forward_short: "FORWARD",
    lbl_reverse_short: "REVERSE",
    lbl_rigid_na: "N/A (Rigid)",
    alert_collision_short: "Collision",
    alert_margin_short: "Margin",
    seg_empty: "No segments configured. Trace a route with ✏️ Trace Route or add a manual segment.",
    seg_straight: "Straight segment",
    seg_arc: "Circular curve",
    seg_spline: "Continuous CAD spline",
    seg_delete_title: "Delete segment",
    obs_empty: "No active obstacles. Import from DXF/GeoJSON or add manually.",
    obs_jump_pk: "📍 PK",

    // 2D Canvas
    v2d_calculating: "⏳ Computing trajectory and swept path envelopes...",
    v2d_calculating_sub: "Integrating RK4 kinematics and geometric discretization...",
    v2d_empty_title: "TurnSim Swept Path Simulator",
    v2d_empty_sub: "How to start? Choose any of these options:",
    v2d_empty_step1: "1. 🛰️ Enable a basemap (PNOA or XYZ Service) in the left panel",
    v2d_empty_step2: "2. 📂 Or load a CAD (.DXF) / GIS (.GeoJSON) plan on the left panel",
    v2d_empty_step3: "3. ✏️ Click «Trace Route» above to draw the trajectory",
    v2d_dmin_prefix: "d_min",
    v2d_collision_short: "Collision",
    v2d_margin_short: "Margin",

    // General Messages
    toast_autosave_restored: "Previous session restored from autosave.",
    toast_session_saved: "TurnSim project exported successfully.",
    toast_session_overwritten: "Project updated in {name}.",
    toast_session_loaded: "TurnSim project loaded successfully.",
    toast_undo: "Action undone (Ctrl+Z).",
    toast_redo: "Action redone (Ctrl+Y).",
    dialog_methodology_title: "Technical Guide, Kinematic Methodology & Standards"
  }
};

/**
 * Gestor de idiomas (i18n) para TurnSim
 */
export class I18nManager {
  constructor(defaultLang = "es") {
    let saved = null;
    try {
      saved = localStorage.getItem("turnsim_lang");
    } catch (_) {}
    this.currentLang = saved && (saved === "es" || saved === "en") ? saved : defaultLang;
  }

  t(key, fallback = "") {
    const dict = LOCALES[this.currentLang] || LOCALES.es;
    return dict[key] !== undefined ? dict[key] : (LOCALES.es[key] || fallback || key);
  }

  setLanguage(lang) {
    if (lang !== "es" && lang !== "en") return;
    this.currentLang = lang;
    try {
      if (typeof localStorage !== "undefined") {
        localStorage.setItem("turnsim_lang", lang);
      }
    } catch (_) {}
    if (typeof document !== "undefined" && document.documentElement) {
      document.documentElement.lang = lang;
      this.updateDOM();
    }
  }

  toggleLanguage() {
    this.setLanguage(this.currentLang === "es" ? "en" : "es");
    return this.currentLang;
  }

  updateDOM() {
    if (typeof document === "undefined") return;
    const elements = document.querySelectorAll("[data-i18n]");
    elements.forEach((el) => {
      const key = el.getAttribute("data-i18n");
      const attr = el.getAttribute("data-i18n-attr");
      const text = this.t(key);
      if (attr) {
        el.setAttribute(attr, text);
      } else {
        el.textContent = text;
      }
    });

    const langToggleBtn = document.getElementById("btn-lang-toggle");
    if (langToggleBtn) {
      langToggleBtn.textContent = this.currentLang === "es" ? "🌐 EN" : "🌐 ES";
      langToggleBtn.title = this.currentLang === "es" ? "Switch to English" : "Cambiar a Español";
    }

    const phElements = document.querySelectorAll("[data-i18n-placeholder]");
    phElements.forEach((el) => {
      const key = el.getAttribute("data-i18n-placeholder");
      el.setAttribute("placeholder", this.t(key));
    });

    const titleElements = document.querySelectorAll("[data-i18n-title]");
    titleElements.forEach((el) => {
      const key = el.getAttribute("data-i18n-title");
      el.setAttribute("title", this.t(key));
    });
  }
}
