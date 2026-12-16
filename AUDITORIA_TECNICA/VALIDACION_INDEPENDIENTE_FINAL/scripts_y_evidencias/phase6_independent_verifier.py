#!/usr/bin/env python3
"""
FASE 6 — Verificador matemático y geométrico independiente post-correcciones de TurnSim (8ec7a4a)
Contrasta las salidas de phase6_turnsim_probe_outputs.json frente a:
  1. Integración adaptativa Dormand-Prince de 8.º orden (SciPy DOP853, rtol=1e-13, atol=1e-13)
  2. Solución cerrada analítica exponencial de retroceso rectilíneo
  3. Geometría computacional euclídea exacta (Shapely 2.x) para envolventes, arcos, UE 1230/2012 y holguras
Genera: phase6_verification_results.json
"""

import json
import math
from pathlib import Path
import numpy as np
from scipy.integrate import solve_ivp
from shapely.geometry import Polygon, Point, LineString
from shapely.ops import unary_union


HERE = Path(__file__).resolve().parent
PROBE_JSON = HERE / "phase6_turnsim_probe_outputs.json"
OUT_JSON = HERE / "phase6_verification_results.json"


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def effective_trailer_wb(tr: dict) -> float:
    base_l = float(tr.get("wheelbase", 7.70))
    axle_count = int(tr.get("axleCount", 3))
    spacing = float(tr.get("axleSpacing", 1.31))
    if (
        tr.get("selfSteeringAxle") == "axle3"
        or tr.get("hasSelfSteeringAxle")
        or tr.get("axleConfiguration") == "tridem_self_steering_3rd"
    ):
        return round(base_l - spacing / 2.0, 4)
    if "effectiveWheelbaseCorrectionM" in tr and tr["effectiveWheelbaseCorrectionM"] is not None:
        return round(base_l + float(tr["effectiveWheelbaseCorrectionM"]), 4)
    if (axle_count == 3 and tr.get("applyTireScrubCorrection")) or tr.get("axleConfiguration") == "tridem_rigid":
        return round(base_l + 0.12, 4)
    return base_l


def body_polygon_coords(rx: float, ry: float, heading: float, seg: dict, l_eff: float | None = None) -> list[tuple[float, float]]:
    w = float(seg["width"])
    wb = float(seg["wheelbase"])
    le = l_eff if (l_eff is not None and l_eff > 0) else wb
    l_front = le + float(seg["frontOverhang"])
    l_rear = (wb - le) + float(seg["rearOverhang"])
    hw = 0.5 * w
    c = math.cos(heading)
    s = math.sin(heading)
    rc, rs = rx - l_rear * c, ry - l_rear * s
    fc, fs = rx + l_front * c, ry + l_front * s
    ws, wc = hw * s, hw * c
    return [
        (rc + ws, rs - wc),
        (rc - ws, rs + wc),
        (fc - ws, fs + wc),
        (fc + ws, fs - wc),
    ]


def integrate_maneuver_dop853(vehicle: dict, maneuver: dict) -> dict:
    """Integrador externo independiente SciPy DOP853 (tol=1e-13) para tractora + N remolques."""
    tv = vehicle["tractor"]
    h0 = float(tv.get("hitchOffset", tv.get("rearOverhang", 0.0)))
    tr_defs = vehicle.get("trailers") or ([vehicle["trailer"]] if vehicle.get("trailer") else [])
    n_tr = len(tr_defs)
    l_effs = [effective_trailer_wb(t) for t in tr_defs]
    h_offs = [float(t["hitchOffset"]) if "hitchOffset" in t and t["hitchOffset"] is not None else -float(t.get("rearOverhang", 0.0)) for t in tr_defs]

    sp = maneuver.get("startPose", {})
    x = float(sp.get("x", 0.0))
    y = float(sp.get("y", 0.0))
    th = math.radians(float(sp.get("headingDeg", 0.0)))
    gamma0 = math.radians(float(sp.get("initialArticulationDeg", 0.0)))

    th_tr = []
    cur_h = th
    for j in range(n_tr):
        tj = wrap_angle(cur_h - (gamma0 if j == 0 else 0.0))
        th_tr.append(tj)
        cur_h = tj

    for seg in maneuver.get("segments", []):
        seg_type = seg["type"]
        direction = -1.0 if (seg.get("direction") == -1 or float(seg.get("length", 1.0)) < 0) else 1.0

        if seg_type == "straight":
            seg_len = abs(float(seg["length"]))
            k0, k_slope = 0.0, 0.0
        elif seg_type == "arc":
            r = abs(float(seg["radius"]))
            ang_deg = float(seg["angle"])
            turn_side = 1.0 if ang_deg >= 0 else -1.0
            seg_len = r * math.radians(abs(ang_deg))
            k0, k_slope = turn_side / r, 0.0
        elif seg_type == "clothoid":
            seg_len = abs(float(seg["length"]))
            k0 = float(seg.get("kStart", 0.0))
            k1 = float(seg.get("kEnd", 0.0))
            k_slope = (k1 - k0) / seg_len
        else:
            raise ValueError(f"Unsupported parametric segment: {seg_type}")

        y0 = np.array([x, y, th] + th_tr, dtype=float)

        def rhs(s, state):
            _, _, h_c = state[0], state[1], state[2]
            kap = k0 + k_slope * s
            vx = direction * math.cos(h_c)
            vy = direction * math.sin(h_c)
            om = direction * kap
            vhx = vx - h0 * om * math.sin(h_c)
            vhy = vy + h0 * om * math.cos(h_c)
            d_tr = []
            for j in range(n_tr):
                th_j = state[3 + j]
                ct, st = math.cos(th_j), math.sin(th_j)
                dth_j = (vhy * ct - vhx * st) / l_effs[j]
                d_tr.append(dth_j)
                if j < n_tr - 1:
                    arm = h_offs[j] - l_effs[j]
                    vhx += arm * dth_j * (-st)
                    vhy += arm * dth_j * ct
            return np.array([vx, vy, om] + d_tr, dtype=float)

        sol = solve_ivp(rhs, (0.0, seg_len), y0, method="DOP853", rtol=1e-13, atol=1e-13)
        yf = sol.y[:, -1]
        x, y, th = float(yf[0]), float(yf[1]), wrap_angle(float(yf[2]))
        th_tr = [wrap_angle(float(yf[3 + j])) for j in range(n_tr)]

    # Reconstruct trailer axle positions
    hx = x + h0 * math.cos(th)
    hy = y + h0 * math.sin(th)
    trailers_out = []
    px_h, py_h = hx, hy
    parent_h = th
    for j in range(n_tr):
        tj = th_tr[j]
        tx = px_h - l_effs[j] * math.cos(tj)
        ty = py_h - l_effs[j] * math.sin(tj)
        trailers_out.append({
            "tx": tx,
            "ty": ty,
            "theading": tj,
            "hitch": [px_h, py_h],
            "articulationAngleDeg": math.degrees(wrap_angle(parent_h - tj))
        })
        px_h = tx + h_offs[j] * math.cos(tj)
        py_h = ty + h_offs[j] * math.sin(tj)
        parent_h = tj

    return {
        "x": x,
        "y": y,
        "heading": th,
        "hitch": [hx, hy],
        "trailers": trailers_out
    }


def evaluate_invariants_and_slip(states: list[dict], vehicle: dict) -> dict:
    """Mide invariancia rígida de barras y deslizamiento lateral no holónomo sobre estados de TurnSim."""
    tv = vehicle["tractor"]
    h0 = float(tv.get("hitchOffset", tv.get("rearOverhang", 0.0)))
    tr_defs = vehicle.get("trailers") or ([vehicle["trailer"]] if vehicle.get("trailer") else [])
    l_effs = [effective_trailer_wb(t) for t in tr_defs]

    max_hitch_err = 0.0
    max_link_errs = [0.0 for _ in tr_defs]
    max_tractor_slip = 0.0
    max_trailer_slips = [0.0 for _ in tr_defs]
    max_tractor_step_jump = 0.0

    for i, s in enumerate(states):
        hx_exp = s["x"] + h0 * math.cos(s["heading"])
        hy_exp = s["y"] + h0 * math.sin(s["heading"])
        max_hitch_err = max(max_hitch_err, math.hypot(s["hitch"][0] - hx_exp, s["hitch"][1] - hy_exp))

        trs = s.get("trailers") or []
        for j, t in enumerate(trs):
            if j < len(l_effs):
                d_link = math.hypot(t["hitch"][0] - t["tx"], t["hitch"][1] - t["ty"])
                max_link_errs[j] = max(max_link_errs[j], abs(d_link - l_effs[j]))

        if i > 0:
            sp = states[i - 1]
            dx = s["x"] - sp["x"]
            dy = s["y"] - sp["y"]
            ds_chord = math.hypot(dx, dy)
            max_tractor_step_jump = max(max_tractor_step_jump, ds_chord)
            if ds_chord > 1e-7 and s["direction"] == sp["direction"]:
                h_mid = wrap_angle(sp["heading"] + 0.5 * wrap_angle(s["heading"] - sp["heading"]))
                lat = abs(-dx * math.sin(h_mid) + dy * math.cos(h_mid))
                max_tractor_slip = max(max_tractor_slip, lat / ds_chord)

            trs_p = sp.get("trailers") or []
            for j in range(min(len(trs), len(trs_p))):
                tdx = trs[j]["tx"] - trs_p[j]["tx"]
                tdy = trs[j]["ty"] - trs_p[j]["ty"]
                tds = math.hypot(tdx, tdy)
                if tds > 1e-7 and s["direction"] == sp["direction"]:
                    th_mid = wrap_angle(trs_p[j]["theading"] + 0.5 * wrap_angle(trs[j]["theading"] - trs_p[j]["theading"]))
                    tlat = abs(-tdx * math.sin(th_mid) + tdy * math.cos(th_mid))
                    max_trailer_slips[j] = max(max_trailer_slips[j], tlat / tds)

    return {
        "maxHitchRigidErrorM": max_hitch_err,
        "maxTrailerLinkRigidErrorsM": max_link_errs,
        "maxTractorLateralSlipRatio": max_tractor_slip,
        "maxTrailerLateralSlipRatios": max_trailer_slips,
        "maxTractorStepJumpM": max_tractor_step_jump
    }


def compute_shapely_swept_union(states: list[dict]) -> Polygon:
    caps = []
    for i in range(len(states) - 1):
        s0, s1 = states[i], states[i + 1]
        caps.append(Polygon(s0["tractorPolygon"] + s1["tractorPolygon"]).convex_hull)
        trs0 = s0.get("trailers") or []
        trs1 = s1.get("trailers") or []
        if trs0 and trs1:
            for j in range(min(len(trs0), len(trs1))):
                if trs0[j].get("polygon") and trs1[j].get("polygon"):
                    caps.append(Polygon(trs0[j]["polygon"] + trs1[j]["polygon"]).convex_hull)
        elif s0.get("trailerPolygon") and s1.get("trailerPolygon"):
            caps.append(Polygon(s0["trailerPolygon"] + s1["trailerPolygon"]).convex_hull)
    return unary_union(caps)


def exact_eu1230_steady_radii(vehicle: dict) -> dict:
    """Solución analítica geométrica exacta en régimen estacionario circular UE 1230/2012 (R_ext = 12,50 m)."""
    tv = vehicle["tractor"]
    lwb = float(tv["wheelbase"])
    lfo = float(tv["frontOverhang"])
    lro = float(tv["rearOverhang"])
    wtr = float(tv["width"])
    h0 = float(tv.get("hitchOffset", 0.0))
    xf = lwb + lfo
    r_outer_lim = 12.50
    r_ref = math.sqrt(r_outer_lim ** 2 - xf ** 2) - 0.5 * wtr

    # Tractora en régimen estacionario: centro de giro a distancia r_ref a la izquierda del eje trasero (0,0) -> C = (0, r_ref)
    # Pared interior tractora: y_local = +wtr/2 -> distancia mínima desde C=(0, r_ref) al segmento x in [-lro, +xf], y = wtr/2
    if -lro <= 0.0 <= xf:
        r_min_tractor = max(0.0, r_ref - 0.5 * wtr)
    else:
        r_min_tractor = min(math.hypot(-lro, r_ref - 0.5 * wtr), math.hypot(xf, r_ref - 0.5 * wtr))

    r_min = r_min_tractor
    tr_defs = vehicle.get("trailers") or ([vehicle["trailer"]] if vehicle.get("trailer") else [])
    # Radio de la quinta rueda de la tractora respecto a C:
    r_hitch = math.hypot(h0, r_ref)
    impossible_steady = False
    for j, t in enumerate(tr_defs):
        le = effective_trailer_wb(t)
        if r_hitch <= le:
            impossible_steady = True
            r_min = 0.0
            break
        r_axle = math.sqrt(r_hitch ** 2 - le ** 2)
        wt = float(t["width"])
        wb_nom = float(t["wheelbase"])
        x_front = le + float(t["frontOverhang"])
        x_rear = -((wb_nom - le) + float(t["rearOverhang"]))
        if x_rear <= 0.0 <= x_front:
            r_body_min = max(0.0, r_axle - 0.5 * wt)
        else:
            r_body_min = min(math.hypot(x_rear, r_axle - 0.5 * wt), math.hypot(x_front, r_axle - 0.5 * wt))
        r_min = min(r_min, r_body_min)
        h_off = float(t["hitchOffset"]) if "hitchOffset" in t and t["hitchOffset"] is not None else -float(t.get("rearOverhang", 0.0))
        r_hitch = math.hypot(h_off, r_axle)

    return {
        "RrefExactM": r_ref,
        "rInnerSteadyAnalyticalM": r_min,
        "impossibleSteadyState": impossible_steady,
        "rInnerAnalyticalPass": r_min >= 5.30 - 0.005
    }


def main():
    data = json.loads(PROBE_JSON.read_text(encoding="utf-8"))
    report = {
        "metadata": data["metadata"],
        "PI01_turn90": {},
        "PI02_turn180": {},
        "PI03_constantRadiusAndEU1230": {},
        "PI04_reverseMotion": {},
        "PI05_reverseDirectionChange": {},
        "PI06_tightSpaceAndSelfCollision": {},
        "PI07_obstaclesArcsAndCCD": {},
        "PI08_convergenceAndOrder": {},
        "adversarialFindings": data["adversarialFindings"],
        "bundleAndExportsVerification": data["bundleAndExportsVerification"]
    }

    # PI-01: Giro 90° vs DOP853 + Shapely
    for key, item in data["PI01_turn90"].items():
        ref = integrate_maneuver_dop853(item["vehicle"], item["maneuver"])
        end_ts = item["states"][-1]
        err_tractor = math.hypot(end_ts["x"] - ref["x"], end_ts["y"] - ref["y"])
        err_tr0 = math.hypot(end_ts["tx"] - ref["trailers"][0]["tx"], end_ts["ty"] - ref["trailers"][0]["ty"])
        err_gamma_deg = abs(end_ts["articulationAngleDeg"] - ref["trailers"][0]["articulationAngleDeg"])
        inv = evaluate_invariants_and_slip(item["states"], item["vehicle"])

        sh_union = compute_shapely_swept_union(item["states"])
        ts_poly = Polygon(item["envelope"], item.get("envelopeHoles") or [])
        area_diff_pct = abs(ts_poly.area - sh_union.area) / sh_union.area * 100.0
        hausdorff_m = ts_poly.hausdorff_distance(sh_union)

        report["PI01_turn90"][key] = {
            "tractorPosErrorVsDOP853_M": err_tractor,
            "trailerPosErrorVsDOP853_M": err_tr0,
            "articulationErrorVsDOP853_Deg": err_gamma_deg,
            "shapelyAreaM2": sh_union.area,
            "turnsimAreaM2": ts_poly.area,
            "areaDiffPct": area_diff_pct,
            "hausdorffDistanceM": hausdorff_m,
            "isSimpleValidPolygon": bool(ts_poly.is_valid),
            "invariants": inv
        }

    # PI-02: Giro 180° (1 remolque y 2 remolques EMS) vs DOP853 + Shapely
    for key, item in data["PI02_turn180"].items():
        ref = integrate_maneuver_dop853(item["vehicle"], item["maneuver"])
        end_ts = item["states"][-1]
        tr_errs = [
            math.hypot(end_ts["trailers"][j]["tx"] - ref["trailers"][j]["tx"], end_ts["trailers"][j]["ty"] - ref["trailers"][j]["ty"])
            for j in range(len(ref["trailers"]))
        ]
        inv = evaluate_invariants_and_slip(item["states"], item["vehicle"])
        sh_union = compute_shapely_swept_union(item["states"])
        ts_poly = Polygon(item["envelope"], item.get("envelopeHoles") or [])
        report["PI02_turn180"][key] = {
            "tractorPosErrorVsDOP853_M": math.hypot(end_ts["x"] - ref["x"], end_ts["y"] - ref["y"]),
            "trailerPosErrorsVsDOP853_M": tr_errs,
            "shapelyAreaM2": sh_union.area,
            "turnsimAreaM2": ts_poly.area,
            "areaDiffPct": abs(ts_poly.area - sh_union.area) / sh_union.area * 100.0,
            "hausdorffDistanceM": ts_poly.hausdorff_distance(sh_union),
            "isSimpleValidPolygon": bool(ts_poly.is_valid),
            "invariants": inv
        }

    # PI-03: Curva constante 540° (R=10 m) vs DOP853 + corona analítica exacta + UE 1230/2012 (18 vehículos)
    c540 = data["PI03_constantRadiusAndEU1230"]["constantRadius540_R10"]
    ref540 = integrate_maneuver_dop853(c540["vehicle"], c540["maneuver"])
    end540 = c540["endState"]
    # Corona analítica interior en R=10 m (centro en (0, 10))
    tv_d = c540["vehicle"]["tractor"]
    tr_d = c540["vehicle"]["trailer"]
    r_h = math.hypot(tv_d["hitchOffset"], 10.0)
    r_tr_ax = math.sqrt(r_h ** 2 - tr_d["wheelbase"] ** 2)
    r_inner_exact_10 = r_tr_ax - 0.5 * tr_d["width"]
    hole0 = c540["envelopeHoles"][0] if c540.get("envelopeHoles") else []
    hole_radii = [math.hypot(px - 0.0, py - 10.0) for px, py in hole0]
    min_hole_r = min(hole_radii) if hole_radii else None

    eu_checks = {}
    false_positives = 0
    false_negatives = 0
    max_r_inner_diff_single = 0.0
    for vid, entry in data["PI03_constantRadiusAndEU1230"]["eu1230Catalog"].items():
        ana = exact_eu1230_steady_radii(entry["vehicle"])
        eu = entry["euResult"]
        diff_r = abs(eu["rInnerMeasuredM"] - ana["rInnerSteadyAnalyticalM"])
        # En 540° los conjuntos largos de 2 remolques aún se aproximan asintóticamente (+1..8 mm), en 1 cuerpo ya están a < 1.5 mm
        n_tr = len(entry["vehicle"].get("trailers") or ([entry["vehicle"]["trailer"]] if entry["vehicle"].get("trailer") else []))
        if n_tr <= 1:
            max_r_inner_diff_single = max(max_r_inner_diff_single, diff_r)
        if eu["compliant"] and not ana["rInnerAnalyticalPass"]:
            false_positives += 1
        eu_checks[vid] = {
            "turnsimRInnerM": eu["rInnerMeasuredM"],
            "analyticalSteadyRInnerM": round(ana["rInnerSteadyAnalyticalM"], 4),
            "absDiffM": round(diff_r, 5),
            "turnsimTailSwingM": eu["tailSwingMeasuredM"],
            "turnsimCompliant": eu["compliant"]
        }

    report["PI03_constantRadiusAndEU1230"] = {
        "constantRadius540_R10": {
            "tractorPosErrorVsDOP853_M": math.hypot(end540["x"] - ref540["x"], end540["y"] - ref540["y"]),
            "trailerPosErrorVsDOP853_M": math.hypot(end540["tx"] - ref540["trailers"][0]["tx"], end540["ty"] - ref540["trailers"][0]["ty"]),
            "articulationErrorVsDOP853_Deg": abs(end540["articulationAngleDeg"] - ref540["trailers"][0]["articulationAngleDeg"]),
            "analyticalInnerRadiusM": r_inner_exact_10,
            "minEnvelopeHoleRadiusM": min_hole_r,
            "innerChordInvasionMM": (r_inner_exact_10 - min_hole_r) * 1000.0 if min_hole_r is not None else None
        },
        "eu1230Summary": {
            "totalCatalogVehicles": len(eu_checks),
            "falsePositiveCount": false_positives,
            "maxInnerRadiusErrorSingleBodyM": max_r_inner_diff_single,
            "compliantVehicles": [k for k, v in eu_checks.items() if v["turnsimCompliant"]],
            "nonCompliantVehicles": [k for k, v in eu_checks.items() if not v["turnsimCompliant"]],
            "perVehicle": eu_checks
        }
    }

    # PI-04: Marcha atrás (fórmula analítica exponencial exacta, arco DOP853 y controlador spline)
    rev_st = data["PI04_reverseMotion"]["straightPerturbed5Deg_20m"]
    lt_ren = effective_trailer_wb(rev_st["vehicle"]["trailer"])
    gamma0_rad = math.radians(5.0)
    # Solución analítica cerrada exacta para retroceso recto de la quinta rueda |s| = 20.0 m:
    # d(gamma)/d|s| = sin(gamma) / L_t  =>  tan(gamma(|s|)/2) = tan(gamma_0/2) * exp(|s| / L_t)
    max_ana_gamma_err_deg = 0.0
    end_gamma_ana_deg = math.degrees(2.0 * math.atan(math.tan(0.5 * gamma0_rad) * math.exp(20.0 / lt_ren)))
    for s in rev_st["states"]:
        s_abs = abs(s["signedDist"])
        g_ana = math.degrees(2.0 * math.atan(math.tan(0.5 * gamma0_rad) * math.exp(s_abs / lt_ren)))
        max_ana_gamma_err_deg = max(max_ana_gamma_err_deg, abs(s["articulationAngleDeg"] - g_ana))
    inv_rev_st = evaluate_invariants_and_slip(rev_st["states"], rev_st["vehicle"])

    rev_arc = data["PI04_reverseMotion"]["curvedReverseArc_R25_45"]
    ref_rev_arc = integrate_maneuver_dop853(rev_arc["vehicle"], rev_arc["maneuver"])
    end_ra = rev_arc["states"][-1]
    inv_rev_arc = evaluate_invariants_and_slip(rev_arc["states"], rev_arc["vehicle"])

    rev_gentle = data["PI04_reverseMotion"]["reverseSplineGentleDockS"]
    inv_rev_gentle = evaluate_invariants_and_slip(rev_gentle["states"], rev_st["vehicle"])
    end_gentle = rev_gentle["states"][-1]
    gentle_target_err_m = math.hypot(end_gentle["tx"] - 0.0, end_gentle["ty"] - 0.0)

    rev_dock = data["PI04_reverseMotion"]["reverseSplineFeasibleDockS"]
    inv_rev_dock = evaluate_invariants_and_slip(rev_dock["states"], rev_st["vehicle"])
    end_dock = rev_dock["states"][-1]
    dock_target_err_m = math.hypot(end_dock["tx"] - 0.0, end_dock["ty"] - 0.0)

    report["PI04_reverseMotion"] = {
        "straightPerturbed5Deg_20m": {
            "analyticalFinalArticDeg": end_gamma_ana_deg,
            "turnsimFinalArticDeg": rev_st["states"][-1]["articulationAngleDeg"],
            "maxArticErrorVsAnalyticalClosedFormDeg": max_ana_gamma_err_deg,
            "signedDistEndM": rev_st["states"][-1]["signedDist"],
            "invariants": inv_rev_st
        },
        "curvedReverseArc_R25_45": {
            "tractorPosErrorVsDOP853_M": math.hypot(end_ra["x"] - ref_rev_arc["x"], end_ra["y"] - ref_rev_arc["y"]),
            "trailerPosErrorVsDOP853_M": math.hypot(end_ra["tx"] - ref_rev_arc["trailers"][0]["tx"], end_ra["ty"] - ref_rev_arc["trailers"][0]["ty"]),
            "articulationErrorVsDOP853_Deg": abs(end_ra["articulationAngleDeg"] - ref_rev_arc["trailers"][0]["articulationAngleDeg"]),
            "invariants": inv_rev_arc
        },
        "reverseSplineGentleDockS": {
            "summary": rev_gentle["summary"],
            "finalTrailerAxleToTargetErrorM": gentle_target_err_m,
            "finalTrailerYErrorM": abs(end_gentle["ty"] - 0.0),
            "invariants": inv_rev_gentle
        },
        "reverseSplineFeasibleDockS": {
            "summary": rev_dock["summary"],
            "finalTrailerAxleToTargetErrorM": dock_target_err_m,
            "invariants": inv_rev_dock
        },
        "reverseSplineImpossibleHairpin": data["PI04_reverseMotion"]["reverseSplineImpossibleHairpin"]["summary"],
        "reverseSplineMultibodyEMS": {
            "summary": data["PI04_reverseMotion"]["reverseSplineMultibodyEMS"]["summary"],
            "interferenceGlobalStatus": data["PI04_reverseMotion"]["reverseSplineMultibodyEMS"]["interferenceGlobalStatus"],
            "kinematicInvalid": data["PI04_reverseMotion"]["reverseSplineMultibodyEMS"]["kinematicInvalid"]
        }
    }

    # PI-05: Maniobra en K con cambios de dirección (avance -> retroceso -> avance)
    fillet_k = data["PI05_reverseDirectionChange"]["filletMode"]
    ref_k = integrate_maneuver_dop853(data["PI01_turn90"]["spain_camion_articulado_t"]["vehicle"], fillet_k["maneuver"])
    end_kf = fillet_k["states"][-1]
    inv_kf = evaluate_invariants_and_slip(fillet_k["states"], data["PI01_turn90"]["spain_camion_articulado_t"]["vehicle"])

    spline_k = data["PI05_reverseDirectionChange"]["splineMode"]
    inv_ks = evaluate_invariants_and_slip(spline_k["states"], data["PI01_turn90"]["spain_camion_articulado_t"]["vehicle"])
    # Verificar saltos en los puntos donde s.direction cambia de signo
    cusp_jumps_fillet = []
    for i in range(1, len(fillet_k["states"])):
        if fillet_k["states"][i]["direction"] != fillet_k["states"][i - 1]["direction"]:
            cusp_jumps_fillet.append(math.hypot(
                fillet_k["states"][i]["x"] - fillet_k["states"][i - 1]["x"],
                fillet_k["states"][i]["y"] - fillet_k["states"][i - 1]["y"]
            ))
    cusp_jumps_spline = []
    for i in range(1, len(spline_k["states"])):
        if spline_k["states"][i]["direction"] != spline_k["states"][i - 1]["direction"]:
            cusp_jumps_spline.append(math.hypot(
                spline_k["states"][i]["x"] - spline_k["states"][i - 1]["x"],
                spline_k["states"][i]["y"] - spline_k["states"][i - 1]["y"]
            ))

    report["PI05_reverseDirectionChange"] = {
        "filletMode": {
            "tractorEndPosErrorVsDOP853_M": math.hypot(end_kf["x"] - ref_k["x"], end_kf["y"] - ref_k["y"]),
            "trailerEndPosErrorVsDOP853_M": math.hypot(end_kf["tx"] - ref_k["trailers"][0]["tx"], end_kf["ty"] - ref_k["trailers"][0]["ty"]),
            "endTargetDistanceTo32_18_M": math.hypot(end_kf["x"] - 32.0, end_kf["y"] - 18.0),
            "cuspTransitionStepJumpsM": cusp_jumps_fillet,
            "invariants": inv_kf
        },
        "splineMode": {
            "summary": spline_k["summary"],
            "cuspTransitionStepJumpsM": cusp_jumps_spline,
            "invariants": inv_ks
        }
    }

    # PI-06: Espacio reducido (loading_dock_reverse) frente a distancias exactas Shapely
    dock_p = data["PI06_tightSpaceAndSelfCollision"]["loadingDockPreset"]
    obs_polys = {}
    for ob in dock_p["obstacles"]:
        cx_o, cy_o = float(ob["x"]), float(ob["y"])
        hl, hw = 0.5 * float(ob["length"]), 0.5 * float(ob["width"])
        ang = math.radians(float(ob.get("headingDeg", 0.0)))
        ca, sa = math.cos(ang), math.sin(ang)
        pts = [
            (cx_o + lx * ca - ly * sa, cy_o + lx * sa + ly * ca)
            for lx, ly in [(-hl, -hw), (-hl, hw), (hl, hw), (hl, -hw)]
        ]
        obs_polys[ob["id"]] = Polygon(pts)

    sh_swept_dock = compute_shapely_swept_union(dock_p["states"])
    dock_cmp = {}
    for rep_ob in dock_p["interferenceReport"]["obstacleReports"]:
        oid = rep_ob["obstacleId"]
        if oid in obs_polys:
            d_sh = sh_swept_dock.distance(obs_polys[oid])
            dock_cmp[oid] = {
                "turnsimMinDistM": rep_ob["minDistanceM"],
                "shapelyExactDistM": round(d_sh, 4),
                "absErrorM": round(abs(rep_ob["minDistanceM"] - d_sh), 5),
                "status": rep_ob["status"]
            }

    report["PI06_tightSpaceAndSelfCollision"] = {
        "loadingDockClearancesVsShapely": dock_cmp,
        "selfCollisionShortVsStandardTractor": data["PI06_tightSpaceAndSelfCollision"]["selfCollisionShortVsStandardTractor"]
    }

    # PI-07: Arcos frontera vs Shapely (4096 segmentos sobre los vértices exportados y analítico) + CCD
    arc_cmp = {}
    for k, ac in data["PI07_obstaclesArcsAndCCD"]["arcBoundaryCases"].items():
        poly_sh = Polygon(ac["poly"])
        # Construimos el arco denso (4096 pts) sobre el mismo span canónico de getObstacleVertices para verificar paridad visual-colisión
        v0 = ac["verts"][0]
        v_mid = ac["verts"][len(ac["verts"]) // 2]
        v_end = ac["verts"][-1]
        a0 = math.atan2(v0[1] - ac["cy"], v0[0] - ac["cx"])
        am = math.atan2(v_mid[1] - ac["cy"], v_mid[0] - ac["cx"])
        a1 = math.atan2(v_end[1] - ac["cy"], v_end[0] - ac["cx"])
        # Desenrollar ángulo CCW desde a0 pasando por am hasta a1
        d_m = (am - a0) % (2.0 * math.pi)
        d_tot = (a1 - a0) % (2.0 * math.pi)
        if d_tot < d_m:
            d_tot += 2.0 * math.pi
        dense_arc = LineString([
            (ac["cx"] + ac["r"] * math.cos(a0 + d_tot * t / 4096.0),
             ac["cy"] + ac["r"] * math.sin(a0 + d_tot * t / 4096.0))
            for t in range(4097)
        ])
        d_sh = poly_sh.distance(dense_arc)
        arc_cmp[k] = {
            "turnsimDistM": round(ac["res"]["distance"], 6),
            "shapelyDenseArcDistM": round(d_sh, 6),
            "absErrorM": round(abs(ac["res"]["distance"] - d_sh), 7),
            "spanDegCanonical": round(math.degrees(d_tot), 2)
        }

    report["PI07_obstaclesArcsAndCCD"] = {
        "arcBoundaryCasesVsShapely": arc_cmp,
        "ccdTunnelingAndInnerSensitivity": data["PI07_obstaclesArcsAndCCD"]["ccdTunnelingAndInnerSensitivity"]
    }

    # PI-08: Orden empírico de convergencia frente a DOP853 y solución exacta
    ref_cloth_ems = integrate_maneuver_dop853(
        data["PI02_turn180"]["ems_megatruck_2525"]["vehicle"],
        {
            "startPose": {"x": 0, "y": 0, "headingDeg": 0, "initialArticulationDeg": 0},
            "segments": [
                {"type": "clothoid", "length": 18.0, "kStart": 0.0, "kEnd": 0.07, "direction": 1},
                {"type": "clothoid", "length": 18.0, "kStart": 0.07, "kEnd": -0.07, "direction": 1}
            ]
        }
    )
    cloth_errs = []
    for row in data["PI08_convergenceAndOrder"]["clothoidS_EMS"]:
        e_tr2 = math.hypot(
            row["endState"]["trailers"][1]["tx"] - ref_cloth_ems["trailers"][1]["tx"],
            row["endState"]["trailers"][1]["ty"] - ref_cloth_ems["trailers"][1]["ty"]
        )
        cloth_errs.append({"ds": row["ds"], "tr2PosErrM": e_tr2})
    cloth_orders = [
        math.log2(cloth_errs[i]["tr2PosErrM"] / cloth_errs[i + 1]["tr2PosErrM"])
        for i in range(len(cloth_errs) - 2)
        if cloth_errs[i + 1]["tr2PosErrM"] > 1e-14
    ]

    ref_str_ems = integrate_maneuver_dop853(
        data["PI02_turn180"]["ems_megatruck_2525"]["vehicle"],
        {
            "startPose": {"x": 0, "y": 0, "headingDeg": 0, "initialArticulationDeg": 20.0},
            "segments": [{"type": "straight", "length": 16.0, "direction": 1}]
        }
    )
    str_errs = []
    for row in data["PI08_convergenceAndOrder"]["straightPert20_EMS"]:
        e_tr2 = math.hypot(
            row["endState"]["trailers"][1]["tx"] - ref_str_ems["trailers"][1]["tx"],
            row["endState"]["trailers"][1]["ty"] - ref_str_ems["trailers"][1]["ty"]
        )
        # Slip lateral en paso 1 del segundo remolque (verificación de corrección H-12 / C-12)
        s0_t2 = row["step0"]["trailers"][1]
        s1_t2 = row["step1"]["trailers"][1]
        dx2 = s1_t2["tx"] - s0_t2["tx"]
        dy2 = s1_t2["ty"] - s0_t2["ty"]
        ds2 = math.hypot(dx2, dy2)
        hm2 = wrap_angle(s0_t2["theading"] + 0.5 * wrap_angle(s1_t2["theading"] - s0_t2["theading"]))
        slip_step1 = abs(-dx2 * math.sin(hm2) + dy2 * math.cos(hm2)) / ds2 if ds2 > 1e-9 else 0.0
        str_errs.append({"ds": row["ds"], "tr2PosErrM": e_tr2, "step1Tr2SlipRatio": slip_step1})
    str_orders = [
        math.log2(str_errs[i]["tr2PosErrM"] / str_errs[i + 1]["tr2PosErrM"])
        for i in range(len(str_errs) - 2)
        if str_errs[i + 1]["tr2PosErrM"] > 1e-14
    ]

    # Spline front_axle sobre cuarto de circunferencia exacto R_f = 13.0 m -> R_rear = sqrt(13^2 - 3.8^2)
    lwb_ren = float(data["PI02_turn180"]["renault_t_4x2_sko"]["vehicle"]["tractor"]["wheelbase"])
    r_rear_13 = math.sqrt(13.0 ** 2 - lwb_ren ** 2)
    # Tractriz exacta de la tractora cuyo eje delantero recorre circunferencia R_f = 13.0 m desde (-Lwb, 0), heading=0:
    # Integramos ODE exacta de la tractora con DOP853: d(theta)/d(alpha) = (13 / Lwb) * cos(alpha - theta) ?
    # Eje delantero F(alpha) = (13 sin(alpha), 13(1 - cos(alpha))), F'(alpha) = (13 cos(alpha), 13 sin(alpha))
    # Condición sin deslizamiento trasero: d(theta)/d(alpha) = (-F'_x sin(theta) + F'_y cos(theta)) / Lwb = (13 / Lwb) * sin(alpha - theta)
    sol_front = solve_ivp(
        lambda a, th: np.array([(13.0 / lwb_ren) * math.sin(a - th[0])]),
        (0.0, 0.5 * math.pi),
        np.array([0.0]),
        method="DOP853",
        rtol=1e-13,
        atol=1e-13
    )
    th_f_exact = float(sol_front.y[0, -1])
    x_f_exact = 13.0 - lwb_ren * math.cos(th_f_exact)
    y_f_exact = 13.0 - lwb_ren * math.sin(th_f_exact)
    sp_front_errs = []
    for row in data["PI08_convergenceAndOrder"]["splineFrontAxleCircle_Rf13"]:
        es = row["endState"]
        sp_front_errs.append({
            "ds": row["ds"],
            "tractorPosErrM": math.hypot(es["x"] - x_f_exact, es["y"] - y_f_exact)
        })
    sp_front_orders = [
        math.log2(sp_front_errs[i]["tractorPosErrM"] / sp_front_errs[i + 1]["tractorPosErrM"])
        for i in range(len(sp_front_errs) - 1)
        if sp_front_errs[i + 1]["tractorPosErrM"] > 1e-14
    ]

    report["PI08_convergenceAndOrder"] = {
        "clothoidS_EMS": {"errors": cloth_errs, "empiricalOrders": cloth_orders},
        "straightPert20_EMS": {"errors": str_errs, "empiricalOrders": str_orders},
        "splineFrontAxleCircle_Rf13": {"errors": sp_front_errs, "empiricalOrders": sp_front_orders, "referenceRearRadiusEquivM": r_rear_13}
    }

    OUT_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"Fase 6 — Verificación matemática y geométrica completada: {OUT_JSON}")


if __name__ == "__main__":
    main()
