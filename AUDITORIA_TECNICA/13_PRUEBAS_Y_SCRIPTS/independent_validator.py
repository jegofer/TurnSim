#!/usr/bin/env python3
"""
Validador Matemático, Cinemático y Geométrico Independiente de TurnSim.
Utiliza NumPy y Shapely 2.2.0 de forma totalmente desacoplada del código JavaScript.
"""
import json
import math
from pathlib import Path
import numpy as np
from shapely.geometry import Polygon, LineString, Point
from shapely.ops import unary_union


def norm_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rk4_independent_sim(vehicle, segments, start_pose, ds_step=0.001, steering_ref="rear_axle"):
    """
    Integrador ODE RK4 independiente en parámetro de arco s (paso ultrafino ds_step = 1 mm)
    para el sistema acoplado tractora + N remolques sin ninguna lógica de TurnSim.
    """
    tv = vehicle["tractor"]
    Lwb = float(tv["wheelbase"])
    h = float(tv.get("hitchOffset", tv.get("rearOverhang", 0.0)))
    x = float(start_pose.get("x", 0.0))
    y = float(start_pose.get("y", 0.0))
    th = math.radians(float(start_pose.get("headingDeg", 0.0)))
    init_artic = math.radians(float(start_pose.get("initialArticulationDeg", 0.0)))

    trailers_defs = vehicle.get("trailers")
    if not trailers_defs:
        tr = vehicle.get("trailer")
        trailers_defs = [tr] if tr and float(tr.get("wheelbase", 0.0)) > 0 else []

    trailers = []
    px, py, pth, ph = x, y, th, h
    for idx, td in enumerate(trailers_defs):
        Lt = float(td["wheelbase"])
        # Aplicar mismas reglas físicas declaradas si tiene autodireccional o corrección
        if td.get("selfSteeringAxle") == "axle3" or td.get("hasSelfSteeringAxle"):
            Lt = Lt - float(td.get("axleSpacing", 1.31)) / 2.0
        elif td.get("effectiveWheelbaseCorrectionM") is not None:
            Lt = Lt + float(td["effectiveWheelbaseCorrectionM"])
        elif (int(td.get("axleCount", 3)) == 3 and td.get("applyTireScrubCorrection")) or td.get("axleConfiguration") == "tridem_rigid":
            Lt = Lt + 0.12
        hx = px + ph * math.cos(pth)
        hy = py + ph * math.sin(pth)
        tth = norm_angle(pth - (init_artic if idx == 0 else 0.0))
        tx = hx - Lt * math.cos(tth)
        ty = hy - Lt * math.sin(tth)
        trailers.append({"Lt": Lt, "h_next": float(td.get("hitchOffset", td.get("rearOverhang", 0.0))), "th": tth, "tx": tx, "ty": ty, "hx": hx, "hy": hy})
        px, py, pth, ph = tx, ty, tth, trailers[-1]["h_next"]

    def deriv_state(state_vec, k_fn, s_local, dir_sign):
        # state_vec = [x, y, th, th_t0, th_t1, ...]
        _, _, th_c = state_vec[0], state_vec[1], state_vec[2]
        kap = k_fn(s_local)
        vx = dir_sign * math.cos(th_c)
        vy = dir_sign * math.sin(th_c)
        omega = dir_sign * kap
        dvec = [vx, vy, omega]

        pvx, pvy, pth_c, pomega, ph_off = vx, vy, th_c, omega, h
        for j, tr_info in enumerate(trailers):
            th_t = state_vec[3 + j]
            vhx = pvx - ph_off * math.sin(pth_c) * pomega
            vhy = pvy + ph_off * math.cos(pth_c) * pomega
            omega_t = (-vhx * math.sin(th_t) + vhy * math.cos(th_t)) / tr_info["Lt"]
            dvec.append(omega_t)
            # velocidad del punto de referencia del remolque j para encadenar si hubiera j+1
            pvx = vhx + tr_info["Lt"] * math.sin(th_t) * omega_t
            pvy = vhy - tr_info["Lt"] * math.cos(th_t) * omega_t
            pth_c = th_t
            pomega = omega_t
            ph_off = tr_info["h_next"]
        return np.array(dvec, dtype=float)

    vec = np.array([x, y, th] + [t["th"] for t in trailers], dtype=float)
    total_s = 0.0

    for seg in segments:
        stype = seg["type"]
        dir_sign = 1.0 if float(seg.get("direction", 1)) >= 0 else -1.0
        seg_ref = seg.get("steeringReferencePoint", steering_ref)

        if stype == "straight":
            L = abs(float(seg.get("length", 0.0)))
            def k_fn(_s): return 0.0
        elif stype == "arc":
            nom_R = max(0.5, abs(float(seg.get("radius", 12.5))))
            R = nom_R
            if seg_ref == "front_axle":
                max_steer_rad = math.radians(float(tv.get("maxSteerAngleDeg", 38.0)))
                min_rear_r = Lwb / math.tan(max_steer_rad)
                R = max(min_rear_r, math.sqrt(nom_R**2 - Lwb**2)) if nom_R > Lwb else min_rear_r
            ang_deg = float(seg.get("angle", 0.0))
            if abs(ang_deg) < 1e-9:
                continue
            turn_side = 1.0 if ang_deg >= 0 else -1.0
            L = R * abs(math.radians(ang_deg))
            kap_const = turn_side / R
            def k_fn(_s, kv=kap_const): return kv
        elif stype == "clothoid":
            L = max(0.01, abs(float(seg.get("length", 1.0))))
            k0 = float(seg.get("kStart", 0.0))
            k1 = float(seg.get("kEnd", 0.0))
            def k_fn(s_loc, a=k0, b=k1, ll=L): return a + (b - a) * (s_loc / ll)
        else:
            continue

        n_steps = max(1, int(math.ceil(L / ds_step)))
        hs = L / n_steps
        for i in range(n_steps):
            s0 = i * hs
            k1_v = deriv_state(vec, k_fn, s0, dir_sign)
            k2_v = deriv_state(vec + 0.5 * hs * k1_v, k_fn, s0 + 0.5 * hs, dir_sign)
            k3_v = deriv_state(vec + 0.5 * hs * k2_v, k_fn, s0 + 0.5 * hs, dir_sign)
            k4_v = deriv_state(vec + hs * k3_v, k_fn, s0 + hs, dir_sign)
            vec = vec + (hs / 6.0) * (k1_v + 2.0 * k2_v + 2.0 * k3_v + k4_v)
            vec[2] = norm_angle(vec[2])
            for j in range(len(trailers)):
                vec[3 + j] = norm_angle(vec[3 + j])
            total_s += hs

    # Reconstruir posiciones finales de todos los cuerpos
    xf, yf, thf = float(vec[0]), float(vec[1]), float(vec[2])
    px, py, pth, ph = xf, yf, thf, h
    out_trailers = []
    for j, tr_info in enumerate(trailers):
        th_t = float(vec[3 + j])
        hx = px + ph * math.cos(pth)
        hy = py + ph * math.sin(pth)
        tx = hx - tr_info["Lt"] * math.cos(th_t)
        ty = hy - tr_info["Lt"] * math.sin(th_t)
        out_trailers.append({"tx": tx, "ty": ty, "theading": th_t, "hx": hx, "hy": hy, "articDeg": math.degrees(norm_angle(pth - th_t))})
        px, py, pth, ph = tx, ty, th_t, tr_info["h_next"]

    return {"x": xf, "y": yf, "heading": thf, "trailers": out_trailers, "total_s": total_s}


def check_non_holonomic_slip(states, wheelbase_tr=None):
    """Mide deslizamiento lateral espurio del eje motriz de tractora y del eje trasero del remolque."""
    max_lat_tractor_ratio = 0.0
    max_lat_tractor_m = 0.0
    max_lat_trailer_ratio = 0.0
    max_lat_trailer_m = 0.0
    max_step_jump_tractor = 0.0
    max_step_jump_trailer = 0.0
    max_hitch_err = 0.0

    for i in range(len(states) - 1):
        s0, s1 = states[i], states[i + 1]
        dx = s1["x"] - s0["x"]
        dy = s1["y"] - s0["y"]
        ds = math.hypot(dx, dy)
        if ds > max_step_jump_tractor:
            max_step_jump_tractor = ds
        if ds > 1e-4:
            th_mid = s0["heading"] + 0.5 * norm_angle(s1["heading"] - s0["heading"])
            lat = abs(-dx * math.sin(th_mid) + dy * math.cos(th_mid))
            ratio = lat / ds
            if ratio > max_lat_tractor_ratio:
                max_lat_tractor_ratio = ratio
            if lat > max_lat_tractor_m:
                max_lat_tractor_m = lat

        if s0.get("tx") is not None and s1.get("tx") is not None:
            tdx = s1["tx"] - s0["tx"]
            tdy = s1["ty"] - s0["ty"]
            tds = math.hypot(tdx, tdy)
            if tds > max_step_jump_trailer:
                max_step_jump_trailer = tds
            if tds > 1e-4:
                tth_mid = s0["theading"] + 0.5 * norm_angle(s1["theading"] - s0["theading"])
                tlat = abs(-tdx * math.sin(tth_mid) + tdy * math.cos(tth_mid))
                tratio = tlat / tds
                if tratio > max_lat_trailer_ratio:
                    max_lat_trailer_ratio = tratio
                if tlat > max_lat_trailer_m:
                    max_lat_trailer_m = tlat

    if wheelbase_tr is not None:
        for s in states:
            if s.get("tx") is not None and s.get("hitch"):
                hx_calc = s["tx"] + wheelbase_tr * math.cos(s["theading"])
                hy_calc = s["ty"] + wheelbase_tr * math.sin(s["theading"])
                err = math.hypot(hx_calc - s["hitch"][0], hy_calc - s["hitch"][1])
                if err > max_hitch_err:
                    max_hitch_err = err

    return {
        "maxLateralSlipTractorRatio": round(max_lat_tractor_ratio, 6),
        "maxLateralSlipTractorM": round(max_lat_tractor_m, 6),
        "maxLateralSlipTrailerRatio": round(max_lat_trailer_ratio, 6),
        "maxLateralSlipTrailerM": round(max_lat_trailer_m, 6),
        "maxStepJumpTractorM": round(max_step_jump_tractor, 4),
        "maxStepJumpTrailerM": round(max_step_jump_trailer, 4),
        "maxHitchDiscrepancyM": max_hitch_err
    }


def shapely_envelope_compare(states, turnsim_env_coords, turnsim_holes_coords=None, margin=0.0):
    """Construye la unión booleana de referencia en Shapely a partir de todos los polígonos de estado."""
    polys = []
    for s in states:
        if s.get("tractorPolygon") and len(s["tractorPolygon"]) >= 3:
            polys.append(Polygon(s["tractorPolygon"]))
        if s.get("trailers"):
            for tr in s["trailers"]:
                if tr.get("polygon") and len(tr["polygon"]) >= 3:
                    polys.append(Polygon(tr["polygon"]))
        elif s.get("trailerPolygon") and len(s["trailerPolygon"]) >= 3:
            polys.append(Polygon(s["trailerPolygon"]))

    ref_geom = unary_union(polys)
    if margin > 0:
        ref_geom = ref_geom.buffer(margin, quad_segs=32)

    ts_poly = Polygon(turnsim_env_coords, holes=turnsim_holes_coords or [])
    if not ts_poly.is_valid:
        ts_poly = ts_poly.buffer(0)

    area_ref = ref_geom.area
    area_ts = ts_poly.area
    sym_diff = ref_geom.symmetric_difference(ts_poly).area
    # Subestimación: área cubierta por la referencia pero NO por TurnSim
    underestimated_area = ref_geom.difference(ts_poly).area
    overestimated_area = ts_poly.difference(ref_geom).area
    hausdorff = ref_geom.hausdorff_distance(ts_poly)

    return {
        "shapelyAreaM2": round(area_ref, 4),
        "turnsimAreaM2": round(area_ts, 4),
        "absAreaDiffM2": round(abs(area_ts - area_ref), 4),
        "relAreaDiffPct": round(100.0 * abs(area_ts - area_ref) / max(1e-9, area_ref), 4),
        "symDiffM2": round(sym_diff, 4),
        "underestimatedAreaM2": round(underestimated_area, 4),
        "overestimatedAreaM2": round(overestimated_area, 4),
        "hausdorffM": round(hausdorff, 5),
        "turnsimIsValid": bool(Polygon(turnsim_env_coords, holes=turnsim_holes_coords or []).is_valid)
    }


def main():
    base = Path(__file__).parent
    data = json.loads((base / "turnsim_results.json").read_text(encoding="utf-8"))
    cases = data["cases"]

    ode_comparisons = {}
    for cid in ["EXP-01", "EXP-02", "EXP-03", "EXP-04", "EXP-05", "EXP-06", "EXP-07", "EXP-08", "EXP-09", "EXP-10", "EXP-12", "EXP-13", "EXP-17"]:
        if cid == "EXP-17":
            for subk in ["roadTrain", "ems"]:
                c = cases["EXP-17"][subk]
                ref = rk4_independent_sim(c["vehicle"], c["maneuver"]["segments"], c["maneuver"]["startPose"], ds_step=0.002)
                last = c["states"][-1]
                err_pos = math.hypot(last["x"] - ref["x"], last["y"] - ref["y"])
                err_th = abs(norm_angle(last["heading"] - ref["heading"]))
                tr_errs = []
                for idx, rtr in enumerate(ref["trailers"]):
                    st_tr = last["trailers"][idx] if last.get("trailers") and idx < len(last["trailers"]) else last
                    tr_errs.append({
                        "trailerIdx": idx,
                        "errPosM": math.hypot(st_tr["tx"] - rtr["tx"], st_tr["ty"] - rtr["ty"]),
                        "errHeadingRad": abs(norm_angle(st_tr["theading"] - rtr["theading"])),
                        "tsArticDeg": st_tr["articulationAngleDeg"],
                        "refArticDeg": rtr["articDeg"]
                    })
                ode_comparisons[f"EXP-17_{subk}"] = {
                    "errTractorPosM": err_pos,
                    "errTractorHeadingRad": err_th,
                    "trailers": tr_errs
                }
            continue

        c = cases[cid]
        ref = rk4_independent_sim(c["vehicle"], c["maneuver"]["segments"], c["maneuver"]["startPose"], ds_step=0.002)
        last = c["states"][-1]
        err_pos = math.hypot(last["x"] - ref["x"], last["y"] - ref["y"])
        err_th = abs(norm_angle(last["heading"] - ref["heading"]))
        err_tr_pos = math.hypot(last["tx"] - ref["trailers"][0]["tx"], last["ty"] - ref["trailers"][0]["ty"]) if ref["trailers"] else 0.0
        err_tr_th = abs(norm_angle(last["theading"] - ref["trailers"][0]["theading"])) if ref["trailers"] else 0.0
        ode_comparisons[cid] = {
            "turnsimEnd": {"x": last["x"], "y": last["y"], "heading": last["heading"], "tx": last["tx"], "ty": last["ty"], "theading": last["theading"], "articDeg": last["articulationAngleDeg"]},
            "refEnd": {"x": ref["x"], "y": ref["y"], "heading": ref["heading"], "tx": ref["trailers"][0]["tx"] if ref["trailers"] else None, "ty": ref["trailers"][0]["ty"] if ref["trailers"] else None, "theading": ref["trailers"][0]["theading"] if ref["trailers"] else None, "articDeg": ref["trailers"][0]["articDeg"] if ref["trailers"] else None},
            "errTractorPosM": err_pos,
            "errTractorHeadingRad": err_th,
            "errTrailerPosM": err_tr_pos,
            "errTrailerHeadingRad": err_tr_th
        }

    # EXP-02: Solución analítica exacta del régimen estacionario en giro circular
    c02 = cases["EXP-02"]
    R1 = 12.5
    h02 = c02["vehicle"]["tractor"]["hitchOffset"]
    Lt02 = c02["vehicle"]["trailer"]["wheelbase"]
    Rt_exact = math.sqrt(R1**2 + h02**2 - Lt02**2)
    gamma_exact_deg = math.degrees(math.asin(Lt02 / math.sqrt(R1**2 + h02**2)) - math.atan(h02 / R1))
    last02 = c02["states"][-1]
    # Centro del círculo de giro para arco +Y desde (0,0), heading=0 -> cx=0, cy=R1
    Rt_turnsim = math.hypot(last02["tx"] - 0.0, last02["ty"] - R1)
    analytical_exp02 = {
        "Rt_exact_m": Rt_exact,
        "Rt_turnsim_m": Rt_turnsim,
        "Rt_error_m": abs(Rt_turnsim - Rt_exact),
        "gamma_exact_deg": gamma_exact_deg,
        "gamma_turnsim_deg": last02["articulationAngleDeg"],
        "gamma_error_deg": abs(last02["articulationAngleDeg"] - gamma_exact_deg)
    }

    # EXP-09 Perturbada: Solución analítica exacta en retroceso rectilíneo: tan(gamma/2) = tan(gamma0/2)*exp(s/Lt)
    c09 = cases["EXP-09"]
    Lt09 = c09["vehicle"]["trailer"]["wheelbase"]
    s09 = 25.0
    g0_rad = math.radians(2.0)
    gamma_exact_09 = math.degrees(2.0 * math.atan(math.tan(g0_rad / 2.0) * math.exp(s09 / Lt09)))
    last09p = c09["perturbed2DegStates"][-1]
    analytical_exp09 = {
        "gamma_exact_deg": gamma_exact_09,
        "gamma_turnsim_deg": abs(last09p["articulationAngleDeg"]),
        "gamma_error_deg": abs(abs(last09p["articulationAngleDeg"]) - gamma_exact_09)
    }

    # Estudio de convergencia RK4 (Arco vs Clotoide)
    conv_out = {"arc": [], "clothoid": []}
    veh_renault = cases["EXP-02"]["vehicle"]
    ref_arc = rk4_independent_sim(veh_renault, [{"type": "arc", "radius": 12.5, "angle": 180, "direction": 1}], {"x": 0, "y": 0, "headingDeg": 0}, ds_step=0.0005)
    for row in data["convergence"]["arc"]:
        err_th = abs(norm_angle(row["theading"] - ref_arc["trailers"][0]["theading"]))
        err_p = math.hypot(row["tx"] - ref_arc["trailers"][0]["tx"], row["ty"] - ref_arc["trailers"][0]["ty"])
        conv_out["arc"].append({**row, "errTrailerHeadingRad": err_th, "errTrailerPosM": err_p})
    for i in range(len(conv_out["arc"]) - 1):
        e1 = conv_out["arc"][i]["errTrailerHeadingRad"]
        e2 = conv_out["arc"][i + 1]["errTrailerHeadingRad"]
        conv_out["arc"][i + 1]["empiricalOrder"] = math.log2(e1 / e2) if e2 > 1e-15 and e1 > e2 else None

    ref_cloth = rk4_independent_sim(veh_renault, [{"type": "clothoid", "length": 20, "kStart": 0, "kEnd": 1 / 12.5, "direction": 1}], {"x": 0, "y": 0, "headingDeg": 0}, ds_step=0.0005)
    for row in data["convergence"]["clothoid"]:
        err_th = abs(norm_angle(row["theading"] - ref_cloth["trailers"][0]["theading"]))
        err_p = math.hypot(row["tx"] - ref_cloth["trailers"][0]["tx"], row["ty"] - ref_cloth["trailers"][0]["ty"])
        conv_out["clothoid"].append({**row, "errTrailerHeadingRad": err_th, "errTrailerPosM": err_p})
    for i in range(len(conv_out["clothoid"]) - 1):
        e1 = conv_out["clothoid"][i]["errTrailerHeadingRad"]
        e2 = conv_out["clothoid"][i + 1]["errTrailerHeadingRad"]
        conv_out["clothoid"][i + 1]["empiricalOrder"] = math.log2(e1 / e2) if e2 > 1e-15 and e1 > e2 else None

    # Auditoría física de deslizamiento lateral (condición no holónoma)
    slip_audit = {
        "EXP-03_fwd": check_non_holonomic_slip(cases["EXP-03"]["states"], cases["EXP-03"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-09_rev_straight_rk4": check_non_holonomic_slip(cases["EXP-09"]["states"], cases["EXP-09"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-10_rev_arc_rk4": check_non_holonomic_slip(cases["EXP-10"]["states"], cases["EXP-10"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-10_rev_spline_trailer_first": check_non_holonomic_slip(cases["EXP-10"]["splineReverseStates"], cases["EXP-10"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-11_dock_spline": check_non_holonomic_slip(cases["EXP-11"]["states"], cases["EXP-11"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-11_dock_fillet": check_non_holonomic_slip(cases["EXP-11"]["filletStates"], cases["EXP-11"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-18_cusp_gt_105_spline": check_non_holonomic_slip(cases["EXP-18"]["states"], cases["EXP-18"]["vehicle"]["trailer"]["wheelbase"])
    }

    # Validación geométrica independiente con Shapely 2.2.0
    envelope_audit = {}
    for cid in ["EXP-02", "EXP-03", "EXP-05", "EXP-06", "EXP-08"]:
        c = cases[cid]
        envelope_audit[cid] = {
            "body": shapely_envelope_compare(c["states"], c["envelope"], c.get("envelopeHoles"), margin=0.0),
            "margin": shapely_envelope_compare(c["states"], c["marginEnvelope"], c.get("marginEnvelopeHoles"), margin=0.3) if c.get("marginEnvelope") else None
        }
    long_st = data["longEnvelopeStudy"]
    envelope_audit["LONG_THINNING_300"] = shapely_envelope_compare(long_st["states"], long_st["envelope"], long_st.get("envelopeHoles"), margin=0.0)

    # Validación independiente EXP-15 (polygonToArcDistance secante e interior)
    u_sec = cases["EXP-15"]["unitPolygonToArcSecant"]
    box_sec = Polygon(u_sec["box"])
    angs_sec = np.linspace(math.radians(u_sec["arc"]["startDeg"]), math.radians(u_sec["arc"]["endDeg"]), 720)
    arc_sec_line = LineString([(u_sec["arc"]["cx"] + u_sec["arc"]["r"] * math.cos(a), u_sec["arc"]["cy"] + u_sec["arc"]["r"] * math.sin(a)) for a in angs_sec])
    u_in = cases["EXP-15"]["unitPolygonToArcInside"]
    box_in = Polygon(u_in["box"])
    angs_in = np.linspace(math.radians(u_in["arc"]["startDeg"]), math.radians(u_in["arc"]["endDeg"]), 360)
    arc_in_line = LineString([(u_in["arc"]["cx"] + u_in["arc"]["r"] * math.cos(a), u_in["arc"]["cy"] + u_in["arc"]["r"] * math.sin(a)) for a in angs_in])

    collision_arc_audit = {
        "secant_turnsim": u_sec["result"],
        "secant_shapely_distance": float(box_sec.distance(arc_sec_line)),
        "secant_shapely_intersects": bool(box_sec.intersects(arc_sec_line)),
        "inside_turnsim": u_in["result"],
        "inside_shapely_distance": float(box_in.distance(arc_in_line)),
        "inside_shapely_intersects": bool(box_in.intersects(arc_in_line)),
        "exp15_turnsim_report": cases["EXP-15"]["interference"]
    }

    out = {
        "analytical_exp02": analytical_exp02,
        "analytical_exp09": analytical_exp09,
        "ode_comparisons": ode_comparisons,
        "convergence": conv_out,
        "slip_audit": slip_audit,
        "envelope_audit": envelope_audit,
        "collision_arc_audit": collision_arc_audit
    }
    (base / "validation_metrics.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    print("Validación independiente completada.")
    print("EXP-02 Rt error (m):", analytical_exp02["Rt_error_m"], "gamma err (deg):", analytical_exp02["gamma_error_deg"])
    print("EXP-09 perturbed gamma err (deg):", analytical_exp09["gamma_error_deg"])
    print("EXP-10 spline rev tractor lateral slip ratio:", slip_audit["EXP-10_rev_spline_trailer_first"]["maxLateralSlipTractorRatio"])
    print("EXP-18 cusp>105 jump (m):", slip_audit["EXP-18_cusp_gt_105_spline"]["maxStepJumpTractorM"])
    print("EXP-15 secant arc_curb -> TurnSim:", u_sec["result"]["intersects"], u_sec["result"]["distance"], "| Shapely:", box_sec.intersects(arc_sec_line), box_sec.distance(arc_sec_line))
    print("LONG >300 capsules underestimated area (m2):", envelope_audit["LONG_THINNING_300"]["underestimatedAreaM2"])


if __name__ == "__main__":
    main()
