#!/usr/bin/env python3
"""
Validador Matemático, Cinemático y Geométrico Independiente (Validación Final de TurnSim).
Totalmente desacoplado de TurnSim: utiliza NumPy 2.5.4 y Shapely 2.2.0.
Contrasta turnsim_final_cases.json contra soluciones analíticas exactas,
integrador ODE RK4 acoplado independiente, auditoría no holónoma,
uniones booleanas Shapely, intersecciones analíticas arco-polígono,
solape multicuerpo/autocolisión y TOML vs catálogo JS.
"""
import json
import math
import re
from pathlib import Path
import numpy as np
from shapely.geometry import Polygon, LineString, Point
from shapely.ops import unary_union


def norm_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def rk4_independent_sim(vehicle, segments, start_pose, ds_step=0.001, steering_ref="rear_axle"):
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
        h_next = float(td["hitchOffset"]) if "hitchOffset" in td and td["hitchOffset"] is not None else -float(td.get("rearOverhang", 0.0))
        trailers.append({"Lt": Lt, "h_next": h_next, "th": tth, "tx": tx, "ty": ty, "hx": hx, "hy": hy})
        px, py, pth, ph = tx, ty, tth, h_next

    def deriv_state(state_vec, k_fn, s_local, dir_sign):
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
            # Velocidad del eje del remolque j para encadenar j+1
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

        if L < 1e-12:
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
    max_lat_tractor_ratio = 0.0
    max_lat_tractor_m = 0.0
    max_lat_trailer_ratio = 0.0
    max_lat_trailer_m = 0.0
    max_lat_tr2_ratio = 0.0
    max_lat_tr2_m = 0.0
    max_step_jump_tractor = 0.0
    max_step_jump_trailer = 0.0
    max_step_jump_tr2 = 0.0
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
            max_lat_tractor_ratio = max(max_lat_tractor_ratio, ratio)
            max_lat_tractor_m = max(max_lat_tractor_m, lat)

        if s0.get("tx") is not None and s1.get("tx") is not None:
            tdx = s1["tx"] - s0["tx"]
            tdy = s1["ty"] - s0["ty"]
            tds = math.hypot(tdx, tdy)
            max_step_jump_trailer = max(max_step_jump_trailer, tds)
            if tds > 1e-4:
                tth_mid = s0["theading"] + 0.5 * norm_angle(s1["theading"] - s0["theading"])
                tlat = abs(-tdx * math.sin(tth_mid) + tdy * math.cos(tth_mid))
                max_lat_trailer_ratio = max(max_lat_trailer_ratio, tlat / tds)
                max_lat_trailer_m = max(max_lat_trailer_m, tlat)

        t0s = s0.get("trailers") or []
        t1s = s1.get("trailers") or []
        if len(t0s) > 1 and len(t1s) > 1:
            t2dx = t1s[1]["tx"] - t0s[1]["tx"]
            t2dy = t1s[1]["ty"] - t0s[1]["ty"]
            t2ds = math.hypot(t2dx, t2dy)
            max_step_jump_tr2 = max(max_step_jump_tr2, t2ds)
            if t2ds > 1e-4:
                t2th_mid = t0s[1]["theading"] + 0.5 * norm_angle(t1s[1]["theading"] - t0s[1]["theading"])
                t2lat = abs(-t2dx * math.sin(t2th_mid) + t2dy * math.cos(t2th_mid))
                max_lat_tr2_ratio = max(max_lat_tr2_ratio, t2lat / t2ds)
                max_lat_tr2_m = max(max_lat_tr2_m, t2lat)

    if wheelbase_tr is not None:
        for s in states:
            if s.get("tx") is not None and s.get("hitch"):
                hx_calc = s["tx"] + wheelbase_tr * math.cos(s["theading"])
                hy_calc = s["ty"] + wheelbase_tr * math.sin(s["theading"])
                err = math.hypot(hx_calc - s["hitch"][0], hy_calc - s["hitch"][1])
                max_hitch_err = max(max_hitch_err, err)

    return {
        "maxLateralSlipTractorRatio": round(max_lat_tractor_ratio, 6),
        "maxLateralSlipTractorM": round(max_lat_tractor_m, 6),
        "maxLateralSlipTrailerRatio": round(max_lat_trailer_ratio, 6),
        "maxLateralSlipTrailerM": round(max_lat_trailer_m, 6),
        "maxLateralSlipTr2Ratio": round(max_lat_tr2_ratio, 6),
        "maxLateralSlipTr2M": round(max_lat_tr2_m, 6),
        "maxStepJumpTractorM": round(max_step_jump_tractor, 4),
        "maxStepJumpTrailerM": round(max_step_jump_trailer, 4),
        "maxStepJumpTr2M": round(max_step_jump_tr2, 4),
        "maxHitchDiscrepancyM": max_hitch_err
    }


def shapely_envelope_compare(states, turnsim_env_coords, turnsim_holes_coords=None, margin=0.0):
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

    ts_poly_raw = Polygon(turnsim_env_coords, holes=turnsim_holes_coords or [])
    ts_poly = ts_poly_raw if ts_poly_raw.is_valid else ts_poly_raw.buffer(0)

    area_ref = ref_geom.area
    area_ts = ts_poly.area
    sym_diff = ref_geom.symmetric_difference(ts_poly).area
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
        "turnsimIsValid": bool(ts_poly_raw.is_valid)
    }


def compute_convergence_series(rows, ref_x, ref_y, ref_th, step_key, pos_keys=("tx", "ty"), th_key="theading", nested_idx=None):
    out = []
    for row in rows:
        if nested_idx is None:
            px, py, pth = row[pos_keys[0]], row[pos_keys[1]], row[th_key]
        else:
            tr = row["trailers"][nested_idx]
            px, py, pth = tr[pos_keys[0]], tr[pos_keys[1]], tr[th_key]
        err_th = abs(norm_angle(pth - ref_th))
        err_p = math.hypot(px - ref_x, py - ref_y)
        out.append({step_key: row[step_key], "errPosM": err_p, "errHeadingRad": err_th, "statesCount": row.get("statesCount")})
    for i in range(len(out) - 1):
        e1 = out[i]["errHeadingRad"]
        e2 = out[i + 1]["errHeadingRad"]
        ep1 = out[i]["errPosM"]
        ep2 = out[i + 1]["errPosM"]
        out[i + 1]["orderHeading"] = round(math.log2(e1 / e2), 4) if e2 > 1e-14 and e1 > e2 else None
        out[i + 1]["orderPos"] = round(math.log2(ep1 / ep2), 4) if ep2 > 1e-14 and ep1 > ep2 else None
    return out


def parse_simple_toml(path: Path):
    data = {}
    section = None
    for raw in path.read_text(encoding="utf-8").splitlines():
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if line.startswith("[") and line.endswith("]"):
            section = line[1:-1].strip()
            data.setdefault(section, {})
            continue
        if "=" in line:
            k, v = [x.strip() for x in line.split("=", 1)]
            if v.startswith('"') and v.endswith('"'):
                val = v[1:-1]
            elif v.lower() in ("true", "false"):
                val = v.lower() == "true"
            else:
                try:
                    val = float(v)
                except ValueError:
                    val = v
            if section:
                data[section][k] = val
            else:
                data[k] = val
    return data


def main():
    base = Path(__file__).parent
    repo_root = base.parents[2]
    data = json.loads((base / "turnsim_final_cases.json").read_text(encoding="utf-8"))
    old_val_path = repo_root / "AUDITORIA_TECNICA/13_PRUEBAS_Y_SCRIPTS/validation_metrics.json"
    old_metrics = json.loads(old_val_path.read_text(encoding="utf-8")) if old_val_path.exists() else {}

    cases = data["cases"]

    # 1. Comparación ODE RK4 independiente en EXP y KIN paramétricos
    ode_comparisons = {}
    for cid in ["EXP-01", "EXP-02", "EXP-03", "EXP-04", "EXP-05", "EXP-06", "EXP-07", "EXP-08", "EXP-09", "EXP-10", "EXP-12", "EXP-13", "EXP-17"]:
        if cid == "EXP-17":
            for subk in ["roadTrain", "ems"]:
                c = cases["EXP-17"][subk]
                ref = rk4_independent_sim(c["vehicle"], c["maneuver"]["segments"], c["maneuver"]["startPose"], ds_step=0.002)
                last = c["states"][-1]
                tr_errs = []
                for idx, rtr in enumerate(ref["trailers"]):
                    st_tr = last["trailers"][idx]
                    tr_errs.append({
                        "trailerIdx": idx,
                        "errPosM": math.hypot(st_tr["tx"] - rtr["tx"], st_tr["ty"] - rtr["ty"]),
                        "errHeadingRad": abs(norm_angle(st_tr["theading"] - rtr["theading"])),
                        "tsArticDeg": st_tr["articulationAngleDeg"],
                        "refArticDeg": rtr["articDeg"]
                    })
                ode_comparisons[f"EXP-17_{subk}"] = {
                    "errTractorPosM": math.hypot(last["x"] - ref["x"], last["y"] - ref["y"]),
                    "errTractorHeadingRad": abs(norm_angle(last["heading"] - ref["heading"])),
                    "trailers": tr_errs
                }
            continue
        c = cases[cid]
        ref = rk4_independent_sim(c["vehicle"], c["maneuver"]["segments"], c["maneuver"]["startPose"], ds_step=0.002)
        last = c["states"][-1]
        ode_comparisons[cid] = {
            "errTractorPosM": math.hypot(last["x"] - ref["x"], last["y"] - ref["y"]),
            "errTractorHeadingRad": abs(norm_angle(last["heading"] - ref["heading"])),
            "errTrailerPosM": math.hypot(last["tx"] - ref["trailers"][0]["tx"], last["ty"] - ref["trailers"][0]["ty"]) if ref["trailers"] else 0.0,
            "errTrailerHeadingRad": abs(norm_angle(last["theading"] - ref["trailers"][0]["theading"])) if ref["trailers"] else 0.0
        }

    # También KIN paramétricos y REV-11 multicuerpo arc
    for kgroup, key_list in [
        ("kinematicsSuite", ["KIN-01_fwd", "KIN-01_rev", "KIN-02_R10", "KIN-02_R12.5", "KIN-02_R15", "KIN-03_90", "KIN-03_180", "KIN-04_S_clothoid", "KIN-05_step_curvature", "KIN-06_tight_turn", "KIN-09_jackknife_arc", "KIN-10_left", "KIN-10_right", "KIN-11_ems_h12_straight"]),
        ("reverseCampaign", ["REV-01_reversibility", "REV-02_pert_5deg", "REV-03_arc_90", "REV-11_RT_arc", "REV-11_EMS_arc"])
    ]:
        for cid in key_list:
            c = data[kgroup][cid]
            ref = rk4_independent_sim(c["vehicle"], c["maneuver"]["segments"], c["maneuver"]["startPose"], ds_step=0.002)
            last = c["states"][-1]
            tr_errs = []
            for idx, rtr in enumerate(ref["trailers"]):
                st_tr = last["trailers"][idx]
                tr_errs.append({
                    "trailerIdx": idx,
                    "errPosM": math.hypot(st_tr["tx"] - rtr["tx"], st_tr["ty"] - rtr["ty"]),
                    "errHeadingRad": abs(norm_angle(st_tr["theading"] - rtr["theading"]))
                })
            ode_comparisons[cid] = {
                "errTractorPosM": math.hypot(last["x"] - ref["x"], last["y"] - ref["y"]),
                "errTractorHeadingRad": abs(norm_angle(last["heading"] - ref["heading"])),
                "trailers": tr_errs
            }

    # Simetría izquierda vs derecha KIN-10
    k10l = data["kinematicsSuite"]["KIN-10_left"]["states"][-1]
    k10r = data["kinematicsSuite"]["KIN-10_right"]["states"][-1]
    symmetry_check = {
        "errX": abs(k10l["x"] - k10r["x"]),
        "errY": abs(k10l["y"] + k10r["y"]),
        "errHeading": abs(k10l["heading"] + k10r["heading"]),
        "errTx": abs(k10l["tx"] - k10r["tx"]),
        "errTy": abs(k10l["ty"] + k10r["ty"]),
        "errTheading": abs(k10l["theading"] + k10r["theading"])
    }

    # Soluciones analíticas exactas EXP-02 y EXP-09 y REV-02
    c02 = cases["EXP-02"]
    R1, h02, Lt02 = 12.5, c02["vehicle"]["tractor"]["hitchOffset"], c02["vehicle"]["trailer"]["wheelbase"]
    Rt_exact = math.sqrt(R1**2 + h02**2 - Lt02**2)
    gamma_exact_deg = math.degrees(math.asin(Lt02 / math.sqrt(R1**2 + h02**2)) - math.atan(h02 / R1))
    last02 = c02["states"][-1]
    Rt_ts = math.hypot(last02["tx"], last02["ty"] - R1)
    analytical = {
        "EXP-02": {
            "Rt_exact_m": Rt_exact, "Rt_turnsim_m": Rt_ts, "Rt_error_m": abs(Rt_ts - Rt_exact),
            "gamma_exact_deg": gamma_exact_deg, "gamma_turnsim_deg": last02["articulationAngleDeg"],
            "gamma_error_deg": abs(last02["articulationAngleDeg"] - gamma_exact_deg)
        }
    }
    for tag, st_last, g0_deg, s_len, v_obj in [
        ("EXP-09_pert2", cases["EXP-09"]["perturbed2DegStates"][-1], 2.0, 25.0, cases["EXP-09"]["vehicle"]),
        ("REV-02_pert5", data["reverseCampaign"]["REV-02_pert_5deg"]["states"][-1], 5.0, 25.0, data["reverseCampaign"]["REV-02_pert_5deg"]["vehicle"])
    ]:
        Lt = v_obj["trailer"]["wheelbase"]
        g_ex = math.degrees(2.0 * math.atan(math.tan(math.radians(g0_deg) / 2.0) * math.exp(s_len / Lt)))
        analytical[tag] = {
            "gamma_exact_deg": g_ex,
            "gamma_turnsim_deg": abs(st_last["articulationAngleDeg"]),
            "gamma_error_deg": abs(abs(st_last["articulationAngleDeg"]) - g_ex)
        }

    # 2. Estudio de convergencia RK4 ampliado
    conv = data["convergence"]
    veh_ren = cases["EXP-02"]["vehicle"]
    veh_rt = cases["EXP-17"]["roadTrain"]["vehicle"]
    veh_ems = cases["EXP-17"]["ems"]["vehicle"]

    ref_arc_ren = rk4_independent_sim(veh_ren, [{"type": "arc", "radius": 12.5, "angle": 180, "direction": 1}], {"x": 0, "y": 0, "headingDeg": 0}, ds_step=0.0005)
    ref_arc_rt = rk4_independent_sim(veh_rt, [{"type": "arc", "radius": 12.5, "angle": 180, "direction": 1}], {"x": 0, "y": 0, "headingDeg": 0}, ds_step=0.0005)
    ref_arc_ems = rk4_independent_sim(veh_ems, [{"type": "arc", "radius": 12.5, "angle": 180, "direction": 1}], {"x": 0, "y": 0, "headingDeg": 0}, ds_step=0.0005)
    ref_cl_ren = rk4_independent_sim(veh_ren, [{"type": "clothoid", "length": 20, "kStart": 0, "kEnd": 1 / 12.5, "direction": 1}], {"x": 0, "y": 0, "headingDeg": 0}, ds_step=0.0005)
    ref_cl_ems = rk4_independent_sim(veh_ems, [{"type": "clothoid", "length": 20, "kStart": 0, "kEnd": 1 / 12.5, "direction": 1}], {"x": 0, "y": 0, "headingDeg": 0}, ds_step=0.0005)
    ref_tight = rk4_independent_sim(veh_ren, [{"type": "arc", "radius": 7.5, "angle": 180, "direction": 1}], {"x": 0, "y": 0, "headingDeg": 0}, ds_step=0.0005)
    ref_rev5 = rk4_independent_sim(veh_ren, [{"type": "straight", "length": 15, "direction": -1}], {"x": 0, "y": 0, "headingDeg": 0, "initialArticulationDeg": 5.0}, ds_step=0.0005)

    convergence_audit = {
        "arc_renault_j0": compute_convergence_series(conv["arc_renault_j0"], ref_arc_ren["trailers"][0]["tx"], ref_arc_ren["trailers"][0]["ty"], ref_arc_ren["trailers"][0]["theading"], "arcStepDeg"),
        "arc_roadtrain_j0": compute_convergence_series(conv["arc_roadtrain_j0_j1"], ref_arc_rt["trailers"][0]["tx"], ref_arc_rt["trailers"][0]["ty"], ref_arc_rt["trailers"][0]["theading"], "arcStepDeg", nested_idx=0),
        "arc_roadtrain_j1": compute_convergence_series(conv["arc_roadtrain_j0_j1"], ref_arc_rt["trailers"][1]["tx"], ref_arc_rt["trailers"][1]["ty"], ref_arc_rt["trailers"][1]["theading"], "arcStepDeg", nested_idx=1),
        "arc_ems_j0": compute_convergence_series(conv["arc_ems_j0_j1"], ref_arc_ems["trailers"][0]["tx"], ref_arc_ems["trailers"][0]["ty"], ref_arc_ems["trailers"][0]["theading"], "arcStepDeg", nested_idx=0),
        "arc_ems_j1": compute_convergence_series(conv["arc_ems_j0_j1"], ref_arc_ems["trailers"][1]["tx"], ref_arc_ems["trailers"][1]["ty"], ref_arc_ems["trailers"][1]["theading"], "arcStepDeg", nested_idx=1),
        "clothoid_renault_j0": compute_convergence_series(conv["clothoid_renault_j0"], ref_cl_ren["trailers"][0]["tx"], ref_cl_ren["trailers"][0]["ty"], ref_cl_ren["trailers"][0]["theading"], "straightStep"),
        "clothoid_ems_j0": compute_convergence_series(conv["clothoid_ems_j0_j1"], ref_cl_ems["trailers"][0]["tx"], ref_cl_ems["trailers"][0]["ty"], ref_cl_ems["trailers"][0]["theading"], "straightStep", nested_idx=0),
        "clothoid_ems_j1": compute_convergence_series(conv["clothoid_ems_j0_j1"], ref_cl_ems["trailers"][1]["tx"], ref_cl_ems["trailers"][1]["ty"], ref_cl_ems["trailers"][1]["theading"], "straightStep", nested_idx=1),
        "tight_arc_j0": compute_convergence_series(conv["tight_arc_j0"], ref_tight["trailers"][0]["tx"], ref_tight["trailers"][0]["ty"], ref_tight["trailers"][0]["theading"], "arcStepDeg"),
        "rev_perturbed_5deg_j0": compute_convergence_series(conv["rev_perturbed_5deg"], ref_rev5["trailers"][0]["tx"], ref_rev5["trailers"][0]["ty"], ref_rev5["trailers"][0]["theading"], "straightStep")
    }

    # 3. Auditoría no holónoma (slip + seguimiento en muelle)
    slip_audit = {
        "EXP-03_fwd": check_non_holonomic_slip(cases["EXP-03"]["states"], cases["EXP-03"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-09_rev_straight_rk4": check_non_holonomic_slip(cases["EXP-09"]["states"], cases["EXP-09"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-10_rev_arc_rk4": check_non_holonomic_slip(cases["EXP-10"]["states"], cases["EXP-10"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-10_rev_spline": check_non_holonomic_slip(cases["EXP-10"]["splineReverseStates"], cases["EXP-10"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-11_dock_spline": check_non_holonomic_slip(cases["EXP-11"]["states"], cases["EXP-11"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-11_dock_fillet": check_non_holonomic_slip(cases["EXP-11"]["filletStates"], cases["EXP-11"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-12_tight_spline": check_non_holonomic_slip(cases["EXP-12"]["splineTightStates"], cases["EXP-12"]["vehicle"]["trailer"]["wheelbase"]),
        "EXP-18_cusp_gt_105_spline": check_non_holonomic_slip(cases["EXP-18"]["states"], cases["EXP-18"]["vehicle"]["trailer"]["wheelbase"]),
        "KIN-08_spline_sat_rear": check_non_holonomic_slip(data["kinematicsSuite"]["KIN-08_spline_sat_rear"]["states"], veh_ren["trailer"]["wheelbase"]),
        "KIN-08_spline_sat_front": check_non_holonomic_slip(data["kinematicsSuite"]["KIN-08_spline_sat_front"]["states"], veh_ren["trailer"]["wheelbase"]),
        "KIN-11_ems_h12_straight": check_non_holonomic_slip(data["kinematicsSuite"]["KIN-11_ems_h12_straight"]["states"], veh_ems["trailers"][0]["wheelbase"]),
        "KIN-12_ems_h12_spline": check_non_holonomic_slip(data["kinematicsSuite"]["KIN-12_ems_h12_spline"]["states"], veh_ems["trailers"][0]["wheelbase"]),
        "REV-04_dock_viable_spline": check_non_holonomic_slip(data["reverseCampaign"]["REV-04_dock_viable_spline"]["states"], cases["EXP-01"]["vehicle"]["trailer"]["wheelbase"]),
        "REV-05_dock_tight_spline": check_non_holonomic_slip(data["reverseCampaign"]["REV-05_dock_tight_spline"]["states"], cases["EXP-01"]["vehicle"]["trailer"]["wheelbase"]),
        "REV-06_S_spline_rev": check_non_holonomic_slip(data["reverseCampaign"]["REV-06_S_spline_rev"]["states"], cases["EXP-01"]["vehicle"]["trailer"]["wheelbase"]),
        "REV-08_cusp_spline": check_non_holonomic_slip(data["reverseCampaign"]["REV-08_cusp_spline"]["states"], cases["EXP-01"]["vehicle"]["trailer"]["wheelbase"]),
        "REV-08_cusp_fillet": check_non_holonomic_slip(data["reverseCampaign"]["REV-08_cusp_fillet"]["states"], cases["EXP-01"]["vehicle"]["trailer"]["wheelbase"]),
        "REV-09_3point_spline": check_non_holonomic_slip(data["reverseCampaign"]["REV-09_3point_spline"]["states"], cases["EXP-01"]["vehicle"]["trailer"]["wheelbase"]),
        "REV-10_rigid_spline_rev": check_non_holonomic_slip(data["reverseCampaign"]["REV-10_rigid_spline_rev"]["states"], None),
        "REV-11_EMS_spline": check_non_holonomic_slip(data["reverseCampaign"]["REV-11_EMS_spline"]["states"], veh_ems["trailers"][0]["wheelbase"]),
        "REV-11_RT_spline": check_non_holonomic_slip(data["reverseCampaign"]["REV-11_RT_spline"]["states"], veh_rt["trailers"][0]["wheelbase"]),
        "REV-12_inline_dir_switch": check_non_holonomic_slip(data["reverseCampaign"]["REV-12_inline_dir_switch"]["states"], cases["EXP-01"]["vehicle"]["trailer"]["wheelbase"]),
        "STR-05_zigzag6": check_non_holonomic_slip(data["stressTests"]["STR05_zigzag6"]["states"], cases["EXP-01"]["vehicle"]["trailer"]["wheelbase"])
    }

    # Error de llegada al último waypoint en maniobras de atraque en spline marcha atrás
    dock_tracking = {}
    for label, rec in [
        ("EXP-10_spline", {"states": cases["EXP-10"]["splineReverseStates"], "target": [-28, -18], "summary": cases["EXP-10"]["splineReverseSummary"]}),
        ("EXP-11_spline", {"states": cases["EXP-11"]["states"], "target": [16, -28], "summary": cases["EXP-11"]["summary"]}),
        ("REV-04_viable", {"states": data["reverseCampaign"]["REV-04_dock_viable_spline"]["states"], "target": [20, -48], "summary": data["reverseCampaign"]["REV-04_dock_viable_spline"]["summary"]}),
        ("REV-05_tight", {"states": data["reverseCampaign"]["REV-05_dock_tight_spline"]["states"], "target": [-16, -22], "summary": data["reverseCampaign"]["REV-05_dock_tight_spline"]["summary"]}),
        ("REV-06_S", {"states": data["reverseCampaign"]["REV-06_S_spline_rev"]["states"], "target": [-75, 0], "summary": data["reverseCampaign"]["REV-06_S_spline_rev"]["summary"]}),
        ("REV-10_rigid", {"states": data["reverseCampaign"]["REV-10_rigid_spline_rev"]["states"], "target": [-24, -15], "summary": data["reverseCampaign"]["REV-10_rigid_spline_rev"]["summary"]})
    ]:
        end_s = rec["states"][-1]
        ref_x = end_s["tx"] if end_s.get("tx") is not None else end_s["x"]
        ref_y = end_s["ty"] if end_s.get("ty") is not None else end_s["y"]
        err_m = math.hypot(ref_x - rec["target"][0], ref_y - rec["target"][1])
        dock_tracking[label] = {
            "target": rec["target"],
            "actualEndRef": [round(ref_x, 3), round(ref_y, 3)],
            "endErrorM": round(err_m, 3),
            "maxArticDeg": round(rec["summary"].get("maxArticulationAngleDeg", 0), 2),
            "anyArticExceeded": rec["summary"].get("anyArticulationExceeded"),
            "anySteerExceeded": rec["summary"].get("anySteerExceeded")
        }

    # 4. Envolventes Shapely vs Clipper
    envelope_audit = {}
    for cid in ["EXP-02", "EXP-03", "EXP-05", "EXP-06", "EXP-08"]:
        c = cases[cid]
        envelope_audit[cid] = {
            "body": shapely_envelope_compare(c["states"], c["envelope"], c.get("envelopeHoles"), margin=0.0),
            "margin": shapely_envelope_compare(c["states"], c["marginEnvelope"], c.get("marginEnvelopeHoles"), margin=0.3) if c.get("marginEnvelope") else None
        }
    long_full = data["longEnvelopeStudy"]
    long_prev = data["longEnvelopePreview"]
    envelope_audit["LONG_FULL_NO_THINNING"] = {
        **shapely_envelope_compare(long_full["states"], long_full["envelope"], long_full.get("envelopeHoles"), margin=0.0),
        "sampledIndices": long_full["sampledIndices"],
        "computeMs": round(long_full["computeMs"], 2)
    }
    envelope_audit["LONG_PREVIEW_THINNED"] = {
        **shapely_envelope_compare(long_full["states"], long_prev["envelope"], long_prev.get("envelopeHoles"), margin=0.0),
        "sampledIndices": long_prev["sampledIndices"],
        "computeMs": round(long_prev["computeMs"], 2)
    }

    # 5. Colisiones con Shapely (arc_curb unit tests + autocolisión geométrica + solapes en recta)
    arc_unit_validation = {}
    for name, u in data["collisionTests"]["unitArcTests"].items():
        poly = Polygon(u["box"])
        s_deg, e_deg = u["startDeg"], u["endDeg"]
        n_pts = max(360, int(abs(e_deg - s_deg) * 4))
        angs = np.linspace(math.radians(s_deg), math.radians(e_deg), n_pts)
        arc_line = LineString([(u["cx"] + u["r"] * math.cos(a), u["cy"] + u["r"] * math.sin(a)) for a in angs])
        sh_dist = float(poly.distance(arc_line))
        sh_inter = bool(poly.intersects(arc_line))
        ts_res = u["res"]
        arc_unit_validation[name] = {
            "turnsim_dist": ts_res["distance"],
            "turnsim_intersects": ts_res["intersects"],
            "shapely_dist": round(sh_dist, 6),
            "shapely_intersects": sh_inter,
            "dist_err": abs(ts_res["distance"] - sh_dist),
            "match_intersects": ts_res["intersects"] == sh_inter
        }

    # Autocolisión y solapes poligonales multicuerpo independientes en Shapely
    self_col_audit = {}
    for k, v in data["collisionTests"]["COL08_selfCollisionT"].items():
        p_tr = Polygon(v["tractorPolygon"])
        p_tl = Polygon(v["trailerPolygon"])
        inter_area = p_tr.intersection(p_tl).area
        self_col_audit[k] = {
            "turnsimStatus": v["globalStatus"],
            "turnsimSelfCol": v["selfCollision"],
            "shapelyIntersectionAreaM2": round(inter_area, 4),
            "shapelyDistM": round(p_tr.distance(p_tl), 4)
        }

    multibody_overlap = {}
    for tag, rec in data["collisionTests"]["COL09_multibodySelfCollision"].items():
        for phase in ["straight0", "tightRevTurn"]:
            st = rec[phase]["endState"] if phase == "tightRevTurn" else rec[phase]["state0"]
            p_tr = Polygon(st["tractorPolygon"])
            p_0 = Polygon(st["trailers"][0]["polygon"])
            p_1 = Polygon(st["trailers"][1]["polygon"])
            multibody_overlap[f"{tag}_{phase}"] = {
                "turnsimStatus": rec[phase]["globalStatus"],
                "turnsimSelfCol": rec[phase]["selfCollision"],
                "tr_t0_interAreaM2": round(p_tr.intersection(p_0).area, 4),
                "t0_t1_interAreaM2": round(p_0.intersection(p_1).area, 4),
                "tr_t1_interAreaM2": round(p_tr.intersection(p_1).area, 4)
            }

    # 6. Catálogo de 18 vehículos (delta_max vs delta_equiv, longitudes, solape en recta, TOML)
    catalog_summary = {}
    for vid, vc in data["catalogAudit"].items():
        tv = vc["tractor"]
        Lwb = tv["wheelbase"]
        r_kerb = tv.get("kerbTurningRadiusDeclared")
        track_f = tv.get("trackWidthFront", tv["width"] - 0.3)
        delta_equiv = None
        if r_kerb and r_kerb > Lwb:
            r_rear_outer = math.sqrt(r_kerb**2 - Lwb**2)
            r_rear_center = r_rear_outer - track_f / 2.0
            delta_equiv = math.degrees(math.atan(Lwb / r_rear_center)) if r_rear_center > 0 else 90.0

        s0 = vc["initialState0"]
        straight_overlap = {}
        if s0.get("trailers") and len(s0["trailers"]) >= 2:
            p_tr = Polygon(s0["tractorPolygon"])
            p_0 = Polygon(s0["trailers"][0]["polygon"])
            p_1 = Polygon(s0["trailers"][1]["polygon"])
            straight_overlap = {
                "tr_t0_areaM2": round(p_tr.intersection(p_0).area, 4),
                "t0_t1_areaM2": round(p_0.intersection(p_1).area, 4)
            }
        catalog_summary[vid] = {
            "name": vc["name"],
            "totalCoupledLength": vc["derivedMetrics"]["totalCoupledLength"],
            "tractorLength": vc["derivedMetrics"]["tractorLength"],
            "maxSteerAngleDeg": tv["maxSteerAngleDeg"],
            "deltaEquivDeg": round(delta_equiv, 2) if delta_equiv is not None else None,
            "steerCoherent": (tv["maxSteerAngleDeg"] >= delta_equiv - 0.05) if delta_equiv is not None else None,
            "valid": vc["validation"]["valid"],
            "warningsCount": len(vc["validation"]["warnings"]),
            "straightOverlap": straight_overlap
        }

    # Comparación TOML vs JS
    toml_diffs = {}
    key_map = {
        "wheelbase": "wheelbase",
        "front_overhang": "frontOverhang",
        "rear_overhang": "rearOverhang",
        "width": "width",
        "hitch_offset": "hitchOffset"
    }
    for toml_file in sorted((repo_root / "models").glob("*.toml")):
        tdata = parse_simple_toml(toml_file)
        vid = toml_file.stem
        vid_js = "generic_schlepp_1650" if vid == "trailer_1650_giro90" else vid
        js_v = data["catalogAudit"].get(vid_js)
        diffs = []
        if js_v:
            t_tr = tdata.get("vehicle", {})
            t_tl = tdata.get("vehicle.trailer", {})
            for tk, jk in key_map.items():
                if tk in t_tr and abs(float(t_tr[tk]) - float(js_v["tractor"].get(jk, 0))) > 1e-6:
                    diffs.append(f"tractor.{jk}: toml={t_tr[tk]} vs js={js_v['tractor'].get(jk)}")
            for tk, jk in key_map.items():
                if tk in t_tl and js_v["trailer"] and jk != "hitchOffset" and abs(float(t_tl[tk]) - float(js_v["trailer"].get(jk, 0))) > 1e-6:
                    diffs.append(f"trailer.{jk}: toml={t_tl[tk]} vs js={js_v['trailer'].get(jk)}")
        toml_diffs[toml_file.name] = {"mappedId": vid_js, "diffs": diffs}

    report = {
        "analytical": analytical,
        "symmetryCheckKIN10": symmetry_check,
        "odeComparisons": ode_comparisons,
        "convergenceAudit": convergence_audit,
        "slipAudit": slip_audit,
        "dockTracking": dock_tracking,
        "envelopeAudit": envelope_audit,
        "arcUnitValidation": arc_unit_validation,
        "selfCollisionAudit": self_col_audit,
        "multibodyOverlapAudit": multibody_overlap,
        "catalogSummary": catalog_summary,
        "tomlDiffs": toml_diffs,
        "previousBaselineSnapshot": {
            "EXP10_rev_spline_slip": old_metrics.get("slip_audit", {}).get("EXP-10_rev_spline_trailer_first"),
            "EXP11_dock_spline_slip": old_metrics.get("slip_audit", {}).get("EXP-11_dock_spline"),
            "EXP18_cusp_slip": old_metrics.get("slip_audit", {}).get("EXP-18_cusp_gt_105_spline"),
            "EXP15_arc_secant": old_metrics.get("collision_arc_audit", {}).get("secant_turnsim"),
            "LONG_THINNING_300": old_metrics.get("envelope_audit", {}).get("LONG_THINNING_300")
        }
    }

    (base / "independent_validation_report.json").write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")
    print("Validación independiente final completada.")
    print("EXP-02 Rt err (m):", analytical["EXP-02"]["Rt_error_m"], "gamma err (deg):", analytical["EXP-02"]["gamma_error_deg"])
    print("EXP-11 dock spline tractor slip:", slip_audit["EXP-11_dock_spline"]["maxLateralSlipTractorRatio"], "trailer slip:", slip_audit["EXP-11_dock_spline"]["maxLateralSlipTrailerRatio"])
    print("EXP-18 cusp spline jump (m):", slip_audit["EXP-18_cusp_gt_105_spline"]["maxStepJumpTractorM"], "slip:", slip_audit["EXP-18_cusp_gt_105_spline"]["maxLateralSlipTractorRatio"])
    print("KIN-11 EMS H-12 jump tr2 (m):", slip_audit["KIN-11_ems_h12_straight"]["maxStepJumpTr2M"], "slip tr2:", slip_audit["KIN-11_ems_h12_straight"]["maxLateralSlipTr2Ratio"])
    print("LONG_FULL_NO_THINNING underestimated (m2):", envelope_audit["LONG_FULL_NO_THINNING"]["underestimatedAreaM2"], "hausdorff:", envelope_audit["LONG_FULL_NO_THINNING"]["hausdorffM"])


if __name__ == "__main__":
    main()
