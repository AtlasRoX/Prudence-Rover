# Procedural Mars terrain, Jezero-crater-like: a seeded height field with a
# true material per grid vertex (bedrock, soil, sand, gravel, crust over soft
# sand), a render mesh coloured by material, a height-map collider that the
# depth sensor's rays hit, and a distant crater-rim backdrop (no collision).
#
# Grid: element [iz * n + ix] is at godot (x, z) = (-half + ix * RES_M,
# -half + iz * RES_M). Godot z = -world y.
extends Node3D

const SIZE_M := 64.0
const RES_M := 0.25
const START_FLAT_R := 3.0

# True ground material per vertex. CRUST is a thin duricrust over soft sand
# (Spirit at Troy, 2009): it looks like SOIL to any camera.
const MAT_BEDROCK := 1
const MAT_SOIL := 2
const MAT_SAND := 3
const MAT_GRAVEL := 4
const MAT_CRUST := 6

# Index = scenario id in exported worlds (mixed = 7). "demo" (14) and
# "lowpower" (15) are appended: never reorder, the ids are in exported files.
const SCENARIOS := ["flat", "rocky", "sand", "dunes", "narrow", "boulders", "crater", "mixed",
    "hidden", "lowconf", "slip", "percept", "multi", "impossible", "demo", "lowpower"]

const LEE_DEG := 30.0      # dune slip face, angle of repose
const MESA_LEDGE := 0.45   # impossible scenario: ledge height around the goal

var n := 0            # vertices per side
var half := SIZE_M * 0.5
var heights := PackedFloat32Array()
var material := PackedByteArray()
var ripple := PackedFloat32Array()    # 0..1: 1 on a sand ripple / TAR crest
var scenario := "mixed"
var params := {}
var goal_dir := NAN                   # world angle the goal must lie along (slip, hidden, multi)
var goal_fixed := Vector2(NAN, NAN)   # world goal position (impossible)
var hide_spots := PackedVector2Array()  # godot (x, z) just behind rises (hidden)
var crust_broken := {}                # vertex index -> true once a wheel broke through
var body: StaticBody3D

var _mesh_root: Node3D
const CHUNKS := 8          # render mesh split for frustum culling
var _backdrop: MeshInstance3D


static func scenario_id(name: String) -> int:
    var i := SCENARIOS.find(name)
    return i if i >= 0 else 7


# Generator weights per scenario. Rock cover k follows Golombek et al.
static func scenario_params(name: String) -> Dictionary:
    var p := {
        "undulation": 1.4, "craters": 4, "fresh": 1, "crater_big": 0, "outcrops": 2,
        "ridges": 1, "dunes": 1, "dune_r": 11.0, "sand": 0.18, "ripples": 0.55,
        "gravel": 0.10, "crusts": 2, "slip_band": 0, "rises": 0, "mesa": 0, "gates": 0,
        "rock_k": 0.07, "rock_dmax": 2.0,
        "conf_scale": 1.0, "confusion": 1.0, "fault_sand_bedrock": 0.0, "dropout": 0.0,
        "goal_dmin": 18.0, "goal_dmax": 26.0,
    }
    match name:
        "flat":
            p.merge({"undulation": 0.5, "craters": 0, "fresh": 0, "outcrops": 0, "ridges": 0,
                "dunes": 0, "sand": 0.08, "ripples": 0.0, "gravel": 0.03, "crusts": 0,
                "rock_k": 0.03}, true)
        "rocky":
            p.merge({"craters": 3, "fresh": 1, "outcrops": 3, "dunes": 0, "sand": 0.08,
                "gravel": 0.25, "crusts": 1, "rock_k": 0.17}, true)
        "sand":
            p.merge({"undulation": 0.9, "craters": 2, "fresh": 0, "outcrops": 0, "ridges": 0,
                "dune_r": 8.0, "sand": 0.6, "ripples": 0.85, "gravel": 0.03, "crusts": 3,
                "rock_k": 0.03}, true)
        "dunes":
            p.merge({"undulation": 0.8, "craters": 1, "fresh": 0, "outcrops": 0, "ridges": 0,
                "dunes": 2, "dune_r": 20.0, "sand": 0.3, "ripples": 0.6, "gravel": 0.02,
                "crusts": 1, "rock_k": 0.02}, true)
        "narrow":
            p.merge({"undulation": 0.8, "craters": 1, "fresh": 0, "outcrops": 1, "ridges": 0,
                "dunes": 0, "sand": 0.1, "ripples": 0.3, "gravel": 0.08, "crusts": 0,
                "gates": 1, "rock_k": 0.04}, true)
        "boulders":
            p.merge({"craters": 2, "fresh": 2, "outcrops": 1, "dunes": 0, "sand": 0.08,
                "gravel": 0.12, "crusts": 0, "rock_k": 0.19, "rock_dmax": 3.0}, true)
        "crater":
            p.merge({"craters": 3, "fresh": 2, "crater_big": 1, "outcrops": 0, "ridges": 0,
                "dunes": 0, "sand": 0.12, "crusts": 1, "rock_k": 0.08}, true)
        "hidden":
            p.merge({"undulation": 0.7, "craters": 1, "fresh": 0, "outcrops": 0, "ridges": 0,
                "dunes": 0, "sand": 0.1, "ripples": 0.3, "crusts": 0, "rises": 7,
                "rock_k": 0.03}, true)
        "lowconf":
            p.merge({"sand": 0.25, "conf_scale": 0.45, "confusion": 3.0}, true)
        "slip":
            p.merge({"undulation": 0.6, "craters": 1, "fresh": 0, "outcrops": 0, "ridges": 0,
                "dunes": 0, "sand": 0.1, "ripples": 0.4, "crusts": 1, "slip_band": 1,
                "rock_k": 0.03}, true)
        "percept":
            p.merge({"sand": 0.3, "fault_sand_bedrock": 0.2, "dropout": 0.12}, true)
        "multi":
            p.merge({"craters": 4, "fresh": 2, "outcrops": 2, "ridges": 1, "dunes": 1,
                "sand": 0.3, "gravel": 0.15, "crusts": 4, "slip_band": 1, "rises": 3,
                "rock_k": 0.10, "conf_scale": 0.8, "confusion": 1.5, "dropout": 0.04}, true)
        "impossible":
            p.merge({"undulation": 0.8, "craters": 1, "fresh": 0, "outcrops": 1, "dunes": 0,
                "mesa": 1, "crusts": 1, "rock_k": 0.05}, true)
        "demo":
            p.merge({"craters": 4, "fresh": 0, "outcrops": 1, "ridges": 0, "dunes": 0,
                "sand": 0.12, "ripples": 0.25, "gravel": 0.06, "crusts": 0, "rock_k": 0.05}, true)
        "lowpower":
            # Mild mixed terrain, goal ~25 m away: the hazard is the battery.
            p.merge({"undulation": 1.1, "craters": 2, "fresh": 0, "outcrops": 1, "ridges": 1,
                "dunes": 0, "sand": 0.14, "ripples": 0.4, "gravel": 0.08, "crusts": 0,
                "rock_k": 0.05, "goal_dmin": 23.5, "goal_dmax": 26.0}, true)
    return p


# Power defaults per scenario (power.gd); command-line options override them.
static func power_defaults(name: String) -> Dictionary:
    var d := {"sol_hour": 11.0, "battery": 0.85, "dust": 0.9, "timelapse": 1}
    if name == "lowpower":
        # Morning after a cold night: 9 % battery (below QNX's 10 % floor),
        # dusty air. QNX must park and charge to 20 % and check that the
        # night ahead is still survivable before it drives. (At 12:30, 13 %
        # and dust 0.35 no plan survives the night: that is a lost rover,
        # not a test of the planner.)
        d = {"sol_hour": 9.0, "battery": 0.09, "dust": 0.6, "timelapse": 60}
    return d


# Builds heights and materials. build_visuals = false for headless world export.
func generate(world_seed: int, scen: String = "mixed", build_visuals: bool = true) -> void:
    scenario = scen if SCENARIOS.has(scen) else "mixed"
    params = scenario_params(scenario)
    n = int(SIZE_M / RES_M) + 1
    heights.resize(n * n)
    material.resize(n * n)
    ripple.resize(n * n)
    crust_broken.clear()
    hide_spots.clear()
    goal_dir = NAN
    goal_fixed = Vector2(NAN, NAN)

    var rng := RandomNumberGenerator.new()
    rng.seed = world_seed * 7919 + 13
    var base := _noise(world_seed, 0.035, 4)
    var detail := _noise(world_seed + 101, 0.4, 2)
    var sand_n := _noise(world_seed + 202, 0.045, 3)
    var grav_n := _noise(world_seed + 303, 0.06, 2)
    var rip_n := _noise(world_seed + 404, 0.07, 2)
    var warp := _noise(world_seed + 505, 0.08, 2)
    var und: float = params["undulation"]

    if scenario in ["slip", "hidden", "multi", "dunes"]:
        goal_dir = rng.randf_range(-PI, PI)
    if int(params["mesa"]) > 0:
        var a := rng.randf_range(-PI, PI)
        goal_fixed = Vector2(cos(a), sin(a)) * 21.0

    # Coverage thresholds from quantiles, so "sand: 0.3" is 30 % of the map.
    var sand_thr := _quantile(sand_n, 1.0 - float(params["sand"]))
    var grav_thr := _quantile(grav_n, 1.0 - float(params["gravel"]))

    # Craters: (godot x, z, radius, depth) + fresh flag. Fresh simple craters
    # are deep (d/D ~ 0.2) with raised rims; degraded ones are shallow, sand floored.
    var craters: Array[Vector4] = []
    var fresh: Array[bool] = []
    var tries := 0
    while craters.size() < int(params["craters"]) and tries < 200:
        tries += 1
        var big := craters.size() < int(params["crater_big"])
        var r := rng.randf_range(5.0, 8.0) if big else rng.randf_range(2.0, 5.0)
        var c := Vector2(rng.randf_range(-27.0, 27.0), rng.randf_range(-27.0, 27.0))
        if c.length() < r + 6.0 or _near_goal(c, r + 5.0) or _on_goal_line(c, r):
            continue
        var is_fresh := craters.size() < int(params["fresh"])
        var depth := r * rng.randf_range(0.30, 0.40) if is_fresh else rng.randf_range(0.5, 1.2)
        craters.append(Vector4(c.x, c.y, r, depth))
        fresh.append(is_fresh)

    # Layered sedimentary outcrops: (x, z, rx, rz), angle, layer tops.
    var outcrops: Array[Vector4] = []
    var out_ang: Array[float] = []
    var out_layers: Array[PackedFloat32Array] = []
    tries = 0
    while outcrops.size() < int(params["outcrops"]) and tries < 200:
        tries += 1
        var rx := rng.randf_range(4.0, 8.0)
        var c := Vector2(rng.randf_range(-26.0, 26.0), rng.randf_range(-26.0, 26.0))
        if c.length() < rx + 6.0 or _near_goal(c, rx + 4.0) or _on_goal_line(c, rx + 2.0):
            continue
        outcrops.append(Vector4(c.x, c.y, rx, rx * rng.randf_range(0.45, 0.8)))
        out_ang.append(rng.randf_range(0.0, PI))
        var layers := PackedFloat32Array([0.0])
        var top := 0.0
        for k in rng.randi_range(2, 4):
            top += rng.randf_range(0.2, 0.6)
            layers.append(top)
        out_layers.append(layers)

    # Periodic bedrock ridges: one region.
    var ridge_c := Vector2(INF, INF)
    var ridge_r := 0.0
    var ridge_dir := Vector2.RIGHT
    var ridge_lam := 5.0
    var ridge_a := 0.4
    if int(params["ridges"]) > 0:
        for t in 50:
            var c := Vector2(rng.randf_range(-24.0, 24.0), rng.randf_range(-24.0, 24.0))
            ridge_r = rng.randf_range(8.0, 12.0)
            if c.length() > ridge_r + 5.0 and not _on_goal_line(c, ridge_r):
                ridge_c = c
                break
        var ra := rng.randf_range(0.0, PI)
        ridge_dir = Vector2(cos(ra), sin(ra))
        ridge_lam = rng.randf_range(4.0, 7.0)
        ridge_a = rng.randf_range(0.3, 0.55)

    # Dune field: asymmetric transverse dunes, stoss ~10 deg, lee 30 deg.
    var dune_c := Vector2(INF, INF)
    var dune_r: float = params["dune_r"]
    var dune_dir := Vector2.RIGHT
    var dune_lam := 10.0
    var dune_h := 1.0
    if int(params["dunes"]) > 0:
        var a := rng.randf_range(-PI, PI)
        var dist := rng.randf_range(dune_r + 4.0, dune_r + 10.0)
        if int(params["dunes"]) > 1:
            # Dune sea across the way to the goal.
            a = -goal_dir if not is_nan(goal_dir) else a   # godot angle of a world direction
            dist = dune_r * 0.75
        dune_c = Vector2(cos(a), sin(a)) * dist
        # Wind blows away from the start: the rover meets stoss slopes and
        # the slip faces hide on the far side of each crest.
        var wa := a + rng.randf_range(-0.4, 0.4)
        dune_dir = Vector2(cos(wa), sin(wa))
        dune_lam = rng.randf_range(8.0, 15.0)
        dune_h = rng.randf_range(0.8, 1.5)
    var rip_ang := rng.randf_range(0.0, PI)
    var rip_dir := Vector2(cos(rip_ang), sin(rip_ang))
    var rip_lam := rng.randf_range(2.5, 4.0)
    var rip_h := rng.randf_range(0.15, 0.35)
    var rip_thr := _quantile(rip_n, 1.0 - float(params["ripples"])) if float(params["ripples"]) > 0.0 else 9.0

    # Rises (hidden): soil swells whose far side hides boulders.
    var rises: Array[Vector4] = []   # x, z, angle of the radial, height
    for k in int(params["rises"]):
        var a := goal_dir if k == 0 and not is_nan(goal_dir) else rng.randf_range(-PI, PI)
        var dist := rng.randf_range(8.0, 13.0)
        var cw := Vector2(cos(a), sin(a)) * dist          # world
        var c := Vector2(cw.x, -cw.y)                      # godot
        rises.append(Vector4(c.x, c.y, atan2(c.y, c.x), rng.randf_range(0.8, 1.1)))
        for s in rng.randi_range(2, 3):
            var along := rng.randf_range(-3.5, 3.5)
            var back := rng.randf_range(1.3, 2.4)
            var rad := Vector2(c.x, c.y).normalized()
            var tang := Vector2(-rad.y, rad.x)
            if k == 0 and s == 0:
                along = 0.0   # one right on the goal line
            hide_spots.append(c + rad * back + tang * along)

    var h0 := base.get_noise_2d(0.0, 0.0) * und
    var mesa_c := Vector2(goal_fixed.x, -goal_fixed.y)
    var band_c := Vector2.ZERO
    var band_dir := Vector2.RIGHT
    if int(params["slip_band"]) > 0 and not is_nan(goal_dir):
        band_dir = Vector2(cos(goal_dir), -sin(goal_dir))
        band_c = band_dir * rng.randf_range(9.0, 11.0)

    for iz in n:
        for ix in n:
            var x := -half + ix * RES_M
            var z := -half + iz * RES_M
            var p := Vector2(x, z)
            var i := iz * n + ix
            var h := base.get_noise_2d(x, z) * und
            var det := detail.get_noise_2d(x, z) * 0.05
            var m := MAT_SOIL
            var rip := 0.0

            # Sand sheets, with TAR / ripple fields on part of them.
            var sv := sand_n.get_noise_2d(x, z)
            if sv > sand_thr:
                m = MAT_SAND
                det *= 0.2
                var rv := rip_n.get_noise_2d(x, z)
                var amp := smoothstep(rip_thr, rip_thr + 0.12, rv) * smoothstep(sand_thr, sand_thr + 0.06, sv)
                if amp > 0.0:
                    var ph := p.dot(rip_dir) / rip_lam + warp.get_noise_2d(x, z) * 0.6
                    var prof := pow(0.5 + 0.5 * cos(TAU * ph), 2.0)
                    h += rip_h * amp * prof
                    rip = prof * amp
            elif grav_n.get_noise_2d(x, z) > grav_thr:
                m = MAT_GRAVEL
                det *= 1.6
            h += det

            # Periodic bedrock ridges: sharp crests, sand in the troughs.
            if ridge_c.x < INF:
                var dr := p.distance_to(ridge_c)
                if dr < ridge_r:
                    var fade := 1.0 - smoothstep(ridge_r * 0.6, ridge_r, dr)
                    var ph := fposmod(p.dot(ridge_dir) / ridge_lam + warp.get_noise_2d(x * 0.5, z * 0.5) * 0.5, 1.0)
                    var tri := 1.0 - absf(ph - 0.5) * 2.0
                    h += ridge_a * fade * pow(tri, 3.0)
                    if fade > 0.3:
                        if tri > 0.62:
                            m = MAT_BEDROCK
                        elif tri < 0.22:
                            m = MAT_SAND
                        else:
                            m = MAT_SOIL

            # Craters.
            for ci in craters.size():
                var cr := craters[ci]
                var dx := x - cr.x
                var dz := z - cr.y
                var r2 := cr.z * cr.z * 4.0
                if dx * dx + dz * dz > r2:
                    continue
                var d := sqrt(dx * dx + dz * dz) / cr.z
                if fresh[ci]:
                    var rim := cr.w * 0.25
                    h += rim * exp(-pow((d - 1.0) * 4.0, 2.0))
                    if d < 1.0:
                        h += cr.w * (d * d - 1.0)
                    if d > 0.7 and d < 1.12:
                        m = MAT_BEDROCK
                    elif d >= 1.12 and d < 1.7 and m == MAT_SOIL:
                        m = MAT_GRAVEL   # blocky ejecta
                else:
                    h += cr.w * (-exp(-d * d * 1.8) + 0.35 * exp(-pow((d - 1.0) * 3.0, 2.0)))
                    if d < 0.55:
                        m = MAT_SAND     # wind-blown fill on the floor
                        rip = 0.0

            # Layered outcrops: height quantised into beds, ledge at each bed.
            for oi in outcrops.size():
                var oc := outcrops[oi]
                var dx := x - oc.x
                var dz := z - oc.y
                if dx * dx + dz * dz > oc.z * oc.z * 1.5:
                    continue
                var ca := cos(out_ang[oi])
                var sa := sin(out_ang[oi])
                var u := (dx * ca + dz * sa) / oc.z
                var v := (-dx * sa + dz * ca) / oc.w
                var e := sqrt(u * u + v * v) + warp.get_noise_2d(x * 1.5, z * 1.5) * 0.25
                if e >= 1.0:
                    continue
                var layers := out_layers[oi]
                var top: float = layers[layers.size() - 1]
                var up := top * clampf((1.0 - e) / 0.7, 0.0, 1.0)
                var q := 0.0
                for li in layers.size():
                    if up >= layers[li]:
                        q = layers[li]
                h += q + (up - q) * 0.12
                m = MAT_BEDROCK
                rip = 0.0

            # Dune field.
            if dune_c.x < INF:
                var dd := p.distance_to(dune_c)
                if dd < dune_r * 1.1:
                    var e := dd / dune_r + warp.get_noise_2d(x * 0.3, z * 0.3) * 0.2
                    var mask := 1.0 - smoothstep(0.7, 1.0, e)
                    if mask > 0.0:
                        var tang := Vector2(-dune_dir.y, dune_dir.x)
                        var u := p.dot(dune_dir) + warp.get_noise_2d(p.dot(tang) * 0.25, 7.0) * 2.5
                        var hh := dune_h * mask * (0.75 + 0.25 * sand_n.get_noise_2d(p.dot(tang) * 0.3, 3.0))
                        h = lerpf(h, h0 + (h - h0) * 0.3, mask) + _dune(fposmod(u, dune_lam), hh, dune_lam)
                        if mask > 0.25:
                            m = MAT_SAND
                            rip = 0.0

            # Rises with boulders hidden behind them.
            for rr in rises:
                var dx := x - rr.x
                var dz := z - rr.y
                if dx * dx + dz * dz > 64.0:
                    continue
                var rad := Vector2(cos(rr.z), sin(rr.z))
                var rp := dx * rad.x + dz * rad.y
                var tp := absf(-dx * rad.y + dz * rad.x)
                var prof := smoothstep(-6.0, 0.0, rp) if rp <= 0.0 else 1.0 - smoothstep(0.0, 4.0, rp)
                h += rr.w * prof * (1.0 - smoothstep(4.0, 6.5, tp))

            # Mesa around an unreachable goal: rings of bedrock ledges.
            if int(params["mesa"]) > 0:
                var dm := p.distance_to(mesa_c) + warp.get_noise_2d(x * 2.0, z * 2.0) * 0.3
                if dm < 6.0:
                    var lift := 0.0
                    for k in 3:
                        if dm < 4.6 - k * 0.6:
                            lift += MESA_LEDGE
                    h = lerpf(h, base.get_noise_2d(mesa_c.x, mesa_c.y) * und, 1.0 - smoothstep(4.6, 6.0, dm)) + lift
                    if dm < 4.9:
                        m = MAT_BEDROCK
                        rip = 0.0

            # Hidden crust across the straight line to the goal (slip).
            if int(params["slip_band"]) > 0 and not is_nan(goal_dir):
                var rel := p - band_c
                var al := rel.dot(band_dir)
                var ac := rel.dot(Vector2(-band_dir.y, band_dir.x))
                var edge := warp.get_noise_2d(x * 1.2, z * 1.2) * 0.5
                if absf(al) < 1.8 + edge and absf(ac) < 3.0 + edge:
                    m = MAT_CRUST
                    rip = 0.0

            # Start area: flat, plain soil.
            var r0 := p.length()
            var k0 := smoothstep(START_FLAT_R, START_FLAT_R + 3.0, r0)
            h = lerpf(h0, h, k0)
            if r0 < START_FLAT_R + 0.5:
                m = MAT_SOIL
                rip = 0.0
            heights[i] = h
            material[i] = m
            ripple[i] = rip

    _place_crusts(rng, warp)
    if build_visuals:
        _build_mesh(world_seed)
        _build_collider()
        _build_backdrop(world_seed)


func _noise(s: int, freq: float, octaves: int) -> FastNoiseLite:
    var f := FastNoiseLite.new()
    f.seed = s
    f.noise_type = FastNoiseLite.TYPE_SIMPLEX_SMOOTH
    f.frequency = freq
    f.fractal_octaves = octaves
    return f


# Value below which a fraction q of a noise field lies (sampled on a coarse grid).
func _quantile(f: FastNoiseLite, q: float) -> float:
    if q >= 1.0:
        return 9.0
    if q <= 0.0:
        return -9.0
    var vals := PackedFloat32Array()
    var x := -half
    while x <= half:
        var z := -half
        while z <= half:
            vals.append(f.get_noise_2d(x, z))
            z += 1.0
        x += 1.0
    vals.sort()
    return vals[clampi(int(q * vals.size()), 0, vals.size() - 1)]


func _near_goal(c_g: Vector2, r: float) -> bool:
    if is_nan(goal_fixed.x):
        return false
    return c_g.distance_to(Vector2(goal_fixed.x, -goal_fixed.y)) < r + 6.0


# Keep big features off the scripted goal line (slip / hidden), so the
# scenario tests what it is meant to.
func _on_goal_line(c_g: Vector2, r: float) -> bool:
    if is_nan(goal_dir):
        return false
    var d := Vector2(cos(goal_dir), -sin(goal_dir))
    var along := c_g.dot(d)
    var off := absf(c_g.dot(Vector2(-d.y, d.x)))
    return along > -r and along < 27.0 + r and off < r + 2.5


# Asymmetric transverse dune: s in [0, lam) along the wind.
func _dune(s: float, h: float, lam: float) -> float:
    if h <= 0.001:
        return 0.0
    var ll := h / tan(deg_to_rad(LEE_DEG))
    var ls := lam - ll
    if s < ls:
        var t := s / ls
        return h * (0.5 * t + 0.5 * t * t * (3.0 - 2.0 * t))
    return h * (1.0 - (s - ls) / ll)


# Hidden crust patches (2-5 m across) on plain soil, never near the start.
func _place_crusts(rng: RandomNumberGenerator, warp: FastNoiseLite) -> void:
    var want := int(params["crusts"])
    var placed := 0
    var tries := 0
    while placed < want and tries < 300:
        tries += 1
        var c := Vector2(rng.randf_range(-27.0, 27.0), rng.randf_range(-27.0, 27.0))
        var r := rng.randf_range(1.0, 2.5)
        if c.length() < 8.0 or material_at(c.x, c.y) != MAT_SOIL or slope_at(c.x, c.y) > 8.0:
            continue
        var i0 := _ix(c.x - r - 1.0)
        var i1 := _ix(c.x + r + 1.0)
        var j0 := _ix(c.y - r - 1.0)
        var j1 := _ix(c.y + r + 1.0)
        for iz in range(j0, j1 + 1):
            for ix in range(i0, i1 + 1):
                var x := -half + ix * RES_M
                var z := -half + iz * RES_M
                var d := Vector2(x, z).distance_to(c) / r + warp.get_noise_2d(x * 2.0, z * 2.0) * 0.3
                var i := iz * n + ix
                if d < 1.0 and material[i] == MAT_SOIL:
                    material[i] = MAT_CRUST
        placed += 1


func _ix(v: float) -> int:
    return clampi(int(round((v + half) / RES_M)), 0, n - 1)


# Bilinear height at a godot (x, z) position.
func height_at(x: float, z: float) -> float:
    var fx := clampf((x + half) / RES_M, 0.0, n - 1.001)
    var fz := clampf((z + half) / RES_M, 0.0, n - 1.001)
    var ix := int(fx)
    var iz := int(fz)
    var tx := fx - ix
    var tz := fz - iz
    var i := iz * n + ix
    var a := lerpf(heights[i], heights[i + 1], tx)
    var b := lerpf(heights[i + n], heights[i + n + 1], tx)
    return lerpf(a, b, tz)


# True material at the nearest grid vertex (godot x, z).
func material_at(x: float, z: float) -> int:
    return material[_ix(z) * n + _ix(x)]


func vertex_index(x: float, z: float) -> int:
    return _ix(z) * n + _ix(x)


func ripple_at(x: float, z: float) -> float:
    return ripple[_ix(z) * n + _ix(x)]


# Ground slope in degrees at a godot (x, z) position.
func slope_at(x: float, z: float) -> float:
    var e := RES_M
    var gx := (height_at(x + e, z) - height_at(x - e, z)) / (2.0 * e)
    var gz := (height_at(x, z + e) - height_at(x, z - e)) / (2.0 * e)
    return rad_to_deg(atan(sqrt(gx * gx + gz * gz)))


func inside(x: float, z: float, margin: float) -> bool:
    return absf(x) < half - margin and absf(z) < half - margin


func break_crust(i: int) -> bool:
    if material[i] != MAT_CRUST or crust_broken.has(i):
        return false
    crust_broken[i] = true
    return true


func _h(ix: int, iz: int) -> float:
    return heights[clampi(iz, 0, n - 1) * n + clampi(ix, 0, n - 1)]


func _build_mesh(world_seed: int) -> void:
    if _mesh_root:
        _mesh_root.queue_free()
    var low := _noise(world_seed + 11, 0.05, 2)
    var fine := _noise(world_seed + 12, 1.3, 1)
    var verts := PackedVector3Array()
    var normals := PackedVector3Array()
    var colors := PackedColorArray()
    verts.resize(n * n)
    normals.resize(n * n)
    colors.resize(n * n)
    # Base colour per material, blurred over ~1 m so patches blend like
    # wind-blown sand does; detail (ripples, beds, speckle) is added after.
    var base := PackedColorArray()
    base.resize(n * n)
    for iz in n:
        for ix in n:
            var i := iz * n + ix
            var lv := low.get_noise_2d(-half + ix * RES_M, -half + iz * RES_M)
            var t := 0.5 + 0.5 * lv
            match material[i]:
                MAT_SAND:
                    base[i] = Color(0.64, 0.52, 0.40).lerp(Color(0.70, 0.57, 0.44), t)
                MAT_BEDROCK:
                    base[i] = Color(0.46, 0.42, 0.39).lerp(Color(0.54, 0.49, 0.45), t)
                MAT_GRAVEL:
                    base[i] = Color(0.36, 0.30, 0.27).lerp(Color(0.31, 0.27, 0.25), t)
                _:   # soil, and crust that looks exactly like it
                    base[i] = Color(0.50, 0.37, 0.29).lerp(Color(0.57, 0.42, 0.32), t)
    base = _blur(_blur(base, 1, n), n, n)
    for iz in n:
        for ix in n:
            var i := iz * n + ix
            var h := heights[i]
            var nx := -(_h(ix + 1, iz) - _h(ix - 1, iz)) / (2.0 * RES_M)
            var nz := -(_h(ix, iz + 1) - _h(ix, iz - 1)) / (2.0 * RES_M)
            var normal := Vector3(nx, 1.0, nz).normalized()
            var x := -half + ix * RES_M
            var z := -half + iz * RES_M
            var c := base[i]
            var steep := 1.0 - normal.y
            match material[i]:
                MAT_SAND:
                    c = c.lightened(ripple[i] * 0.10)
                    c = c.darkened(clampf(steep * 0.6, 0.0, 0.15))   # slip faces a little darker
                MAT_BEDROCK:
                    var band := sin((h + low.get_noise_2d(x, z) * 0.12) * TAU / 0.32)
                    c = c.lightened(0.06 * band) if band > 0.0 else c.darkened(-0.09 * band)
                    c = c.darkened(clampf(steep * 1.5, 0.0, 0.35))  # ledge faces
                MAT_GRAVEL:
                    var sp := fine.get_noise_2d(x, z)
                    c = c.lightened(sp * 0.22) if sp > 0.0 else c.darkened(-sp * 0.3)
                _:
                    c = c.darkened(clampf(steep * 1.5, 0.0, 0.25))
            c = c.lightened(fine.get_noise_2d(x * 0.6, z * 0.6) * 0.03)
            verts[i] = Vector3(x, h, z)
            normals[i] = normal
            colors[i] = c
    var mat := StandardMaterial3D.new()
    mat.vertex_color_use_as_albedo = true
    mat.vertex_color_is_srgb = true
    mat.roughness = 1.0
    _mesh_root = Node3D.new()
    add_child(_mesh_root)
    var cs := (n - 1) / CHUNKS     # cells per chunk side
    for cz in CHUNKS:
        for cx in CHUNKS:
            var cv := PackedVector3Array()
            var cn := PackedVector3Array()
            var cc := PackedColorArray()
            for iz in range(cz * cs, cz * cs + cs + 1):
                for ix in range(cx * cs, cx * cs + cs + 1):
                    var i := iz * n + ix
                    cv.append(verts[i])
                    cn.append(normals[i])
                    cc.append(colors[i])
            var m := cs + 1
            var idx := PackedInt32Array()
            idx.resize(cs * cs * 6)
            var k := 0
            for iz in cs:
                for ix in cs:
                    var i0 := iz * m + ix
                    idx[k] = i0
                    idx[k + 1] = i0 + 1
                    idx[k + 2] = i0 + m
                    idx[k + 3] = i0 + 1
                    idx[k + 4] = i0 + m + 1
                    idx[k + 5] = i0 + m
                    k += 6
            var arr := []
            arr.resize(Mesh.ARRAY_MAX)
            arr[Mesh.ARRAY_VERTEX] = cv
            arr[Mesh.ARRAY_NORMAL] = cn
            arr[Mesh.ARRAY_COLOR] = cc
            arr[Mesh.ARRAY_INDEX] = idx
            var mesh := ArrayMesh.new()
            mesh.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arr)
            var mi := MeshInstance3D.new()
            mi.mesh = mesh
            mi.material_override = mat
            _mesh_root.add_child(mi)


# 5-tap box blur along one grid axis (stride 1 = x, stride n = z).
func _blur(src: PackedColorArray, stride: int, m: int) -> PackedColorArray:
    var out := PackedColorArray()
    out.resize(src.size())
    for i in src.size():
        var along := (i % m) if stride == 1 else (i / m)
        var acc := Color(0, 0, 0, 0)
        var w := 0
        for o in range(-2, 3):
            var a := along + o
            if a < 0 or a >= m:
                continue
            acc += src[i + o * stride]
            w += 1
        out[i] = acc / float(w)
    return out


# Height-map collider (cheaper than a trimesh at this resolution). The shape
# has 1 m spacing, so it is scaled by RES_M and fed heights / RES_M.
func _build_collider() -> void:
    if body:
        body.queue_free()
    var shape := HeightMapShape3D.new()
    shape.map_width = n
    shape.map_depth = n
    var data := PackedFloat32Array()
    data.resize(n * n)
    for i in n * n:
        data[i] = heights[i] / RES_M
    shape.map_data = data
    var col := CollisionShape3D.new()
    col.shape = shape
    col.scale = Vector3(RES_M, RES_M, RES_M)
    body = StaticBody3D.new()
    body.add_child(col)
    add_child(body)


# Apron around the 64 m map and a distant crater rim, hazed by the fog.
# Visual only: no collision.
func _build_backdrop(world_seed: int) -> void:
    if _backdrop:
        _backdrop.queue_free()
    var coords := PackedFloat32Array()
    var c := half
    var step := 2.0
    var outer := PackedFloat32Array()
    while c < 700.0:
        c += step
        outer.append(c)
        step *= 1.13
    for i in range(outer.size() - 1, -1, -1):
        coords.append(-outer[i])
    var v := -half
    while v <= half + 0.01:
        coords.append(v)
        v += 2.0
    for o in outer:
        coords.append(o)
    var far := _noise(world_seed + 77, 0.004, 4)
    var ridge := _noise(world_seed + 78, 0.012, 5)
    ridge.fractal_type = FastNoiseLite.FRACTAL_RIDGED
    var ang := _noise(world_seed + 79, 1.0, 3)
    var m := coords.size()
    var st := SurfaceTool.new()
    st.begin(Mesh.PRIMITIVE_TRIANGLES)
    var hs := PackedFloat32Array()
    hs.resize(m * m)
    for j in m:
        for i in m:
            var x := coords[i]
            var z := coords[j]
            var d := maxf(maxf(absf(x) - half, absf(z) - half), 0.0)
            var h_edge := height_at(clampf(x, -half, half), clampf(z, -half, half))
            var h := lerpf(h_edge, far.get_noise_2d(x, z) * 4.0, smoothstep(0.0, 60.0, d))
            if d <= 0.0:
                h -= 0.04
            var r := Vector2(x, z).length()
            var th := atan2(z, x)
            var rim_r := 380.0 + ang.get_noise_2d(cos(th) * 3.0, sin(th) * 3.0) * 70.0
            var rim_h := 45.0 + ang.get_noise_2d(cos(th) * 5.0 + 9.0, sin(th) * 5.0) * 30.0
            var w := 90.0 if r < rim_r else 160.0
            h += rim_h * exp(-pow((r - rim_r) / w, 2.0))
            h += ridge.get_noise_2d(x, z) * 10.0 * smoothstep(150.0, 330.0, r)
            hs[j * m + i] = h
    for j in m:
        for i in m:
            var hh := hs[j * m + i]
            var x := coords[i]
            var z := coords[j]
            var d := maxf(maxf(absf(x) - half, absf(z) - half), 0.0)
            var col := Color(0.64, 0.40, 0.26).lerp(Color(0.74, 0.52, 0.36), clampf(hh / 60.0, 0.0, 1.0))
            col = col.lerp(Color(0.66, 0.43, 0.29), smoothstep(0.0, 30.0, d) * 0.5)
            st.set_color(col)
            st.add_vertex(Vector3(x, hh, z))
    for j in m - 1:
        for i in m - 1:
            # Skip quads inside the map: the terrain mesh covers them.
            if coords[i] >= -half - 0.01 and coords[i + 1] <= half + 0.01 \
                    and coords[j] >= -half - 0.01 and coords[j + 1] <= half + 0.01:
                continue
            var i0 := j * m + i
            st.add_index(i0)
            st.add_index(i0 + 1)
            st.add_index(i0 + m)
            st.add_index(i0 + 1)
            st.add_index(i0 + m + 1)
            st.add_index(i0 + m)
    st.generate_normals()
    var mat := StandardMaterial3D.new()
    mat.vertex_color_use_as_albedo = true
    mat.vertex_color_is_srgb = true
    mat.roughness = 1.0
    mat.cull_mode = BaseMaterial3D.CULL_DISABLED
    _backdrop = MeshInstance3D.new()
    _backdrop.mesh = st.commit()
    _backdrop.material_override = mat
    _backdrop.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
    add_child(_backdrop)
