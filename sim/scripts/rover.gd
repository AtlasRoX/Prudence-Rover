# PRUDENCE rover: six-wheel rocker-bogie built from primitives, driven as a
# unicycle (v, omega) with acceleration limits. Kinematic but physical:
#  - each wheel rides the ground (terrain + any rock under it) at its own
#    contact point; bogie, rocker and differential bar set pitch and roll;
#  - a step > 0.30 m stops a wheel (collision), a ledge > 0.40 m drops it;
#  - the chassis underside (0.48 m) can rest on the ground (high-centred);
#  Suspension sized like NASA's rocker-bogie rovers: wheel diameter 0.40 m,
#  climbs steps of 3/4 of a wheel diameter (the design climbs about one
#  diameter; Curiosity is rated for 0.65 m on 0.50 m wheels), and belly
#  clearance of 1.2 wheel diameters (Curiosity: 0.60 m on 0.50 m wheels).
#  - wheel slip and sinkage depend on the material and the slope
#    (terramechanics-lite); a broken crust over soft sand can embed the
#    rover for good (Spirit at Troy); sharp rocks and gravel wear the wheels.
# Local frame: +X forward, +Y up, -Z left. Origin = wheel-contact plane centre.
extends Node3D

const Proto = preload("res://scripts/protocol.gd")
const T = preload("res://scripts/terrain.gd")
const R = preload("res://scripts/rocks.gd")

const V_MAX := 1.0          # m/s
const V_REVERSE := 0.3      # m/s
const W_MAX := 1.2          # rad/s
const A_MAX := 0.8          # m/s^2
const ALPHA_MAX := 2.5      # rad/s^2
const ESTOP_DECEL := 3.0    # m/s^2
const HALF_LEN := 0.45      # wheel base / 2
const HALF_TRACK := 0.48    # track / 2
const WHEEL_R := 0.20
const BODY_R := 0.6         # collision radius against rocks
const TIP_LIMIT := deg_to_rad(34.0)
const SENSOR_LOCAL := Vector3(0.42, 1.44, 0.0)
const BOGIE_X := -0.225     # bogie pivot, between the middle and rear wheels
const CLIMB_STEP := 0.30    # rise within 0.3 m that a wheel cannot climb
const DROP_STEP := 0.40     # fall within 0.3 m that drops a wheel
const BELLY_H := 0.48       # chassis underside above the wheel-contact plane
const EMBED_SINK := 0.12    # sinkage at which the rover is stuck for good
const CRUST_DIG := 0.02     # m of sinkage per m of wheel rotation, times slip
const SAND_DIG := 0.008     # same on loose sand when slip > 0.5 (Purgatory)
const TRACK_CELL := 0.5
# Wheel contact points (forward, left), metres: front, middle, rear per side.
const WHEELS := [Vector2(0.45, 0.48), Vector2(0.0, 0.48), Vector2(-0.45, 0.48),
    Vector2(0.45, -0.48), Vector2(0.0, -0.48), Vector2(-0.45, -0.48)]
const FOOT := [-0.12, -0.06, 0.0, 0.06, 0.12]   # wheel footprint samples

# State in the world frame (x east, y north, yaw CCW from east).
var x := 0.0
var y := 0.0
var z := 0.0
var yaw := 0.0
var roll := 0.0
var pitch := 0.0
var v := 0.0          # body speed over ground (visual odometry)
var omega := 0.0
var v_wheel := 0.0    # wheel rim speed (wheel odometry)
var slip := 0.0       # 1 - v / v_wheel, true value
var max_slip := 0.0
var sinkage := 0.0
var max_sink := 0.0       # deepest sinkage this run, for the RESULT line
var wheel_wear := 0.0
var collided := false
var tipped := false
var embedded := false
var belly := false
var fail_reason := ""
var ground := "SOIL"   # true material under the rover centre
var events: Array[String] = []   # for main.gd to log, then clear

var terrain
var rocks

var _w := 0.0
var _axle := PackedFloat32Array([0.17, 0.17, 0.17, 0.17, 0.17, 0.17])
var _wheel_rock := PackedInt32Array([-1, -1, -1, -1, -1, -1])
var _last_sharp := PackedInt32Array([-1, -1, -1, -1, -1, -1])
var _sink := PackedFloat32Array([0, 0, 0, 0, 0, 0])
var _soft := PackedFloat32Array([0, 0, 0, 0, 0, 0])
var _dig := 0.0
var _jolt_roll := 0.0
var _jolt_pitch := 0.0
var _spike := 0.0
var _slip_noise := 0.0
var _tracks := {}
var _rng := RandomNumberGenerator.new()

var _wheels: Array[MeshInstance3D] = []
var _hubs: Array[MeshInstance3D] = []
var _bars: Array[MeshInstance3D] = []   # per side: rocker front, rocker back, bogie front, bogie back

# NASA Curiosity model (visual only), split at load time into articulated
# parts. Everything is in the rover frame at rest; see _build_curiosity().
const CURIOSITY_GLB := "../models/nasa_curiosity/Curiosity_static.glb"
var _cur := false                    # true when the Curiosity model is shown
var _cur_wheel: Array[MeshInstance3D] = []   # per physics wheel k
var _cur_rocker: Array[MeshInstance3D] = []  # per side (0 left, 1 right)
var _cur_bogie: Array[MeshInstance3D] = []
var _cur_w0 := PackedVector3Array()  # rest wheel centres, per k
var _cur_rp := PackedVector3Array()  # rocker pivots (body), per side
var _cur_bp := PackedVector3Array()  # bogie pivots (rest), per side
var _cur_r := WHEEL_R                # visual wheel radius
var _spin := PackedFloat32Array([0, 0, 0, 0, 0, 0])


func _ready() -> void:
    var want := "curiosity"
    for a in OS.get_cmdline_user_args():
        if a.begins_with("--rover-model="):
            want = a.trim_prefix("--rover-model=")
    if want != "primitive" and _build_curiosity():
        _cur = true
    else:
        _build_model()


func reset_pose(px: float, py: float, pyaw: float) -> void:
    x = px
    y = py
    yaw = pyaw
    v = 0.0
    omega = 0.0
    v_wheel = 0.0
    _w = 0.0
    slip = 0.0
    max_slip = 0.0
    sinkage = 0.0
    max_sink = 0.0
    wheel_wear = 0.0
    collided = false
    tipped = false
    embedded = false
    belly = false
    fail_reason = ""
    events.clear()
    _dig = 0.0
    _jolt_roll = 0.0
    _jolt_pitch = 0.0
    _spike = 0.0
    _tracks.clear()
    _rng.seed = 99
    for k in 6:
        _sink[k] = 0.0
        _soft[k] = 0.0
        _last_sharp[k] = -1
    _place()


func stopped() -> bool:
    return collided or tipped or embedded or belly


# One physics step. Commands are clamped here, as a motor driver would.
func step(dt: float, v_cmd: float, w_cmd: float, estop: bool) -> void:
    if stopped():
        v = 0.0
        v_wheel = 0.0
        omega = 0.0
        _w = 0.0
        return
    v_cmd = clampf(v_cmd, -V_REVERSE, V_MAX)
    w_cmd = clampf(w_cmd, -W_MAX, W_MAX)
    var acc := A_MAX
    var alpha := ALPHA_MAX
    if estop:
        v_cmd = 0.0
        w_cmd = 0.0
        acc = ESTOP_DECEL
        alpha = ALPHA_MAX * 2.0
    v_wheel = move_toward(v_wheel, v_cmd, acc * dt)
    _w = move_toward(_w, w_cmd, alpha * dt)

    var drift := _terramechanics(dt)
    v = v_wheel * (1.0 - slip)
    omega = _w * (1.0 - 0.3 * clampf(slip, 0.0, 1.0))
    yaw = wrapf(yaw + omega * dt, -PI, PI)
    x += (v * cos(yaw) + drift.x) * dt
    y += (v * sin(yaw) + drift.y) * dt
    _jolt_roll = move_toward(_jolt_roll, 0.0, deg_to_rad(12.0) * dt)
    _jolt_pitch = move_toward(_jolt_pitch, 0.0, deg_to_rad(12.0) * dt)
    _spike = move_toward(_spike, 0.0, 0.8 * dt)
    _place()
    _check_contacts()
    _mark_track()
    for w in _wheels:
        w.rotate_object_local(Vector3.UP, -v_wheel * dt / WHEEL_R)
    if _cur:
        # Rim speed v_wheel on the visual wheel radius (no visual skid).
        for k in 6:
            _spin[k] = wrapf(_spin[k] - v_wheel * dt / _cur_r, -PI, PI)


# Slip, sinkage, wear. Returns the lateral drift velocity (world x, y).
func _terramechanics(dt: float) -> Vector2:
    var dir := 1.0 if v_wheel >= 0.0 else -1.0
    var theta := rad_to_deg(pitch) * dir   # uphill along the direction of travel
    var cross := rad_to_deg(roll)
    var travel := absf(v_wheel) * dt
    var s_sum := 0.0
    var f_sand := 0.0
    var f_soft := 0.0
    var f_gravel := 0.0
    for k in 6:
        var p := _wheel_xz(k)
        var m: int = terrain.material_at(p.x, p.y)
        var vi: int = terrain.vertex_index(p.x, p.y)
        var soft := false
        if m == T.MAT_CRUST:
            if travel > 0.0 and _break_crust_around(p):
                _event("crust broke under a wheel: soft sand below")
            soft = terrain.crust_broken.has(vi)
        var s := 0.0
        var up := maxf(theta, 0.0)
        match m:
            T.MAT_BEDROCK:
                s = 0.02 + 0.005 * up
            T.MAT_GRAVEL:
                s = 0.10 + 0.018 * maxf(theta - 5.0, 0.0)
            T.MAT_SAND:
                s = 0.10 + 0.0035 * up * up
                if terrain.ripple_at(p.x, p.y) > 0.55:
                    s += 0.15
            _:
                s = 0.05 + 0.018 * maxf(theta - 5.0, 0.0)
        if soft:
            s = maxf(0.10 + 0.0035 * up * up, 0.6)
        if theta < 0.0:
            s += 0.008 * theta   # downhill: body runs ahead of the wheels
        s = clampf(s, -0.1, 1.0)
        s_sum += s
        var sand_like := m == T.MAT_SAND or soft
        if m == T.MAT_SAND:
            f_sand += 1.0 / 6.0
        if soft:
            f_soft += 1.0 / 6.0
        if m == T.MAT_GRAVEL:
            f_gravel += 1.0 / 6.0
        # Wheel sinkage: a few cm in sand, more in broken crust.
        var target := 0.0
        if soft:
            target = 0.05
        elif m == T.MAT_SAND:
            target = 0.03 + 0.02 * clampf(s, 0.0, 1.0)
        elif m == T.MAT_SOIL or m == T.MAT_CRUST:
            target = 0.005
        _sink[k] = move_toward(_sink[k], target, (0.02 + 0.3 * absf(v_wheel)) * dt)
        _soft[k] = 1.0 if sand_like else 0.0
        # Sharp rocks under the wheel: one damage point per rock contact.
        var ri := _wheel_rock[k]
        if ri >= 0 and (rocks.flags[ri] & R.FLAG_SHARP) != 0 and ri != _last_sharp[k] and travel > 0.0:
            _last_sharp[k] = ri
            wheel_wear += 1.0
            _event("sharp rock under a wheel: wheel damage (wear %.0f)" % wheel_wear, "sharp")
        if ri >= 0 and (rocks.flags[ri] & R.FLAG_LOOSE) != 0 and travel > 0.0:
            var fwd := Vector3(cos(yaw), 0.0, -sin(yaw)) * dir
            if rocks.displace(ri, fwd):
                _jolt_roll += deg_to_rad(_rng.randf_range(3.0, 6.0)) * (1.0 if _rng.randf() < 0.5 else -1.0)
                _jolt_pitch += deg_to_rad(_rng.randf_range(2.0, 4.0)) * (1.0 if _rng.randf() < 0.5 else -1.0)
                _spike = 0.35
                _event("loose rock rolled under a wheel: jolt and slip")

    var s_avg := s_sum / 6.0
    _slip_noise = lerpf(_slip_noise, _rng.randfn(0.0, 0.04), 0.1)
    var s_now := s_avg + _slip_noise + _spike
    if v_wheel < 0.0 and _in_tracks() and s_now > 0.0:
        s_now *= 0.5    # reversing in your own fresh tracks
    if absf(v_wheel) < 0.02:
        s_now = 0.0
    slip = clampf(s_now, -0.1, 1.0)
    if absf(v_wheel) > 0.05:
        max_slip = maxf(max_slip, slip)

    # Digging in: spinning wheels in soft ground sink deeper; backing out
    # along the tracks with low slip lifts them out again.
    var s_pos := clampf(slip, 0.0, 1.0)
    if f_soft > 0.0 and (v_wheel > 0.0 or s_pos >= 0.5):
        _dig += CRUST_DIG * s_pos * travel * (f_soft * 6.0 / 3.0)
    elif f_sand > 0.0 and s_pos > 0.5 and v_wheel > 0.0:
        _dig += SAND_DIG * s_pos * travel * (f_sand * 6.0 / 3.0)
    if v_wheel < 0.0 and s_pos < 0.5:
        _dig -= 0.04 * travel
    if f_soft == 0.0 and f_sand == 0.0:
        _dig -= 0.1 * travel
    _dig = clampf(_dig, 0.0, 0.3)
    var total := 0.0
    for k in 6:
        total += _sink[k] + _dig * _soft[k]
    sinkage = total / 6.0
    max_sink = maxf(max_sink, sinkage)
    if sinkage >= EMBED_SINK:
        embedded = true
        fail_reason = "EMBEDDED: wheels sunk %.2f m in soft sand" % sinkage

    wheel_wear += 0.05 * travel * f_gravel
    var cm: int = terrain.material_at(x, -y)
    ground = {T.MAT_BEDROCK: "BEDROCK", T.MAT_SAND: "SAND", T.MAT_GRAVEL: "GRAVEL",
        T.MAT_CRUST: "CRUST"}.get(cm, "SOIL")

    # Cross-slope on sand: the rover drifts sideways downhill.
    if f_sand + f_soft > 0.0 and absf(cross) > 1.0:
        var mag := 0.3 * s_pos * sin(absf(roll)) * absf(v_wheel) * (f_sand + f_soft)
        var right := Vector2(sin(yaw), -cos(yaw))
        return right * mag * signf(roll)
    return Vector2.ZERO


# Report an event, at most once per 3 s per kind (so a crust patch or a
# gravel field does not flood the log).
var _event_ms := {}
func _event(text: String, kind: String = "") -> void:
    var key := kind if kind != "" else text
    var now := Time.get_ticks_msec()
    if now - int(_event_ms.get(key, -100000)) < 3000:
        return
    _event_ms[key] = now
    events.append(text)


func _break_crust_around(p: Vector2) -> bool:
    var any := false
    for ox in [-0.25, 0.0, 0.25]:
        for oz in [-0.25, 0.0, 0.25]:
            if terrain.break_crust(terrain.vertex_index(p.x + ox, p.y + oz)):
                any = true
    return any


func _track_key(px: float, py: float) -> int:
    return int(floor(px / TRACK_CELL)) * 100003 + int(floor(py / TRACK_CELL))


func _mark_track() -> void:
    if v_wheel > 0.0:
        _tracks[_track_key(x, y)] = true


func _in_tracks() -> bool:
    # The rear of the rover leads when reversing.
    var bx := x - cos(yaw) * HALF_LEN
    var by := y - sin(yaw) * HALF_LEN
    return _tracks.has(_track_key(bx, by)) or _tracks.has(_track_key(x, y))


# Godot positions of the middle wheels' contact points, for the rut strips.
func rut_points() -> Array:
    var out := []
    for k in [1, 4]:
        var p := _wheel_xz(k)
        out.append(Vector3(p.x, _axle[k] - WHEEL_R, p.y))
    return out


func sensor_transform() -> Transform3D:
    return global_transform * Transform3D(Basis(), SENSOR_LOCAL)


func world_pos() -> Vector3:
    return Vector3(x, y, z)


# Godot (x, z) of wheel k's contact point.
func _wheel_xz(k: int) -> Vector2:
    var w: Vector2 = WHEELS[k]
    var fwd := Vector2(cos(yaw), -sin(yaw))
    var left := Vector2(-sin(yaw), -cos(yaw))
    return Vector2(x, -y) + fwd * w.x + left * w.y


# Ground or rock surface height at godot (x, z).
func _ground_top(px: float, pz: float) -> float:
    var h: float = terrain.height_at(px, pz)
    if rocks:
        var t: float = rocks.top_at(px, pz)
        if t > h:
            return t
    return h


# Axle height of a wheel of radius WHEEL_R resting on the ground around p.
func _axle_height(k: int, p: Vector2, fwd: Vector2) -> float:
    var best := -INF
    _wheel_rock[k] = -1
    for dx in FOOT:
        var q: Vector2 = p + fwd * dx
        var h: float = terrain.height_at(q.x, q.y)
        var rid := -1
        if rocks:
            var t: float = rocks.top_at(q.x, q.y)
            if t > h:
                h = t
                rid = rocks.last_index
        var a: float = h + sqrt(WHEEL_R * WHEEL_R - dx * dx)
        if a > best:
            best = a
            _wheel_rock[k] = rid
    return best


func _place() -> void:
    if terrain == null:
        return
    var fwd := Vector2(cos(yaw), -sin(yaw))
    for k in 6:
        _axle[k] = _axle_height(k, _wheel_xz(k), fwd) - (_sink[k] + _dig * _soft[k])
    # Per side: bogie pivot between middle and rear axle, rocker from the
    # front axle to the bogie pivot, rocker pivot (body) at x = 0.
    var piv := PackedFloat32Array([0.0, 0.0])
    var ang := PackedFloat32Array([0.0, 0.0])
    for s in 2:
        var f := _axle[s * 3]
        var b := (_axle[s * 3 + 1] + _axle[s * 3 + 2]) * 0.5
        ang[s] = atan2(f - b, HALF_LEN - BOGIE_X)
        piv[s] = b + (f - b) * (0.0 - BOGIE_X) / (HALF_LEN - BOGIE_X)
    # Differential bar: body pitch is the mean rocker angle.
    pitch = (ang[0] + ang[1]) * 0.5 + _jolt_pitch
    roll = atan2(piv[0] - piv[1], 2.0 * HALF_TRACK) + _jolt_roll
    z = (piv[0] + piv[1]) * 0.5 - WHEEL_R

    var gx := x
    var gz := -y
    var f3d := Vector3(fwd.x, 0.0, fwd.y)
    var l3d := Vector3(-sin(yaw), 0.0, -cos(yaw))
    var f3 := (f3d * cos(pitch) + Vector3.UP * sin(pitch)).normalized()
    var l3 := (l3d * cos(roll) + Vector3.UP * sin(roll)).normalized()
    var up := f3.cross(l3).normalized()
    l3 = up.cross(f3).normalized()
    transform = Transform3D(Basis(f3, up, -l3), Vector3(gx, z, gz))
    _pose_suspension()


# Wheels at their own heights, rocker and bogie arms at their angles.
func _pose_suspension() -> void:
    if _wheels.is_empty() and not _cur:
        return
    var inv := transform.affine_inverse()
    var ly := PackedFloat32Array()
    ly.resize(6)
    for k in 6:
        var p := _wheel_xz(k)
        ly[k] = (inv * Vector3(p.x, _axle[k], p.y)).y
    if _cur:
        _pose_curiosity(ly)
        return
    for k in 6:
        var w: Vector2 = WHEELS[k]
        _wheels[k].position = Vector3(w.x, ly[k], -w.y)
        _hubs[k].position = _wheels[k].position
    for s in 2:
        var zs := -HALF_TRACK * (1.0 if s == 0 else -1.0) * 0.82
        var yf := ly[s * 3]
        var ym := ly[s * 3 + 1]
        var yr := ly[s * 3 + 2]
        var yb := (ym + yr) * 0.5
        var pivot := Vector3(0.0, yb + (yf - yb) / 3.0 + 0.22, zs)
        var bog := Vector3(BOGIE_X, yb + 0.10, zs)
        _bar(_bars[s * 4], Vector3(HALF_LEN, yf, zs), pivot)
        _bar(_bars[s * 4 + 1], pivot, bog)
        _bar(_bars[s * 4 + 2], Vector3(0.0, ym, zs), bog)
        _bar(_bars[s * 4 + 3], bog, Vector3(-HALF_LEN, yr, zs))


func _bar(mi: MeshInstance3D, a: Vector3, b: Vector3) -> void:
    var d := b - a
    var length := maxf(Vector2(d.x, d.y).length(), 0.01)
    var basis := Basis(Vector3.BACK, atan2(d.y, d.x)) * Basis.from_scale(Vector3(length, 1.0, 1.0))
    mi.transform = Transform3D(basis, (a + b) * 0.5)


# Curiosity: each side is a rigid chain. The rocker turns about its body
# pivot, the bogie about its pin on the rocker's rear end, the wheels on
# their axles. Angles come from the physics axle heights ly[k]: the bogie
# angle from its middle and rear wheels, the rocker angle from the front
# wheel and the bogie pivot. The visual wheel is smaller than WHEEL_R, so
# targets are taken at the contact point plus the visual radius.
func _pose_curiosity(ly: PackedFloat32Array) -> void:
    for s in 2:
        var kf := s * 3
        var t := PackedFloat32Array()
        for j in 3:
            t.append(ly[kf + j] - WHEEL_R + _cur_r)
        var f0 := _cur_w0[kf]
        var m0 := _cur_w0[kf + 1]
        var r0 := _cur_w0[kf + 2]
        var rp := _cur_rp[s]
        var bp := _cur_bp[s]
        var ab := atan2(t[1] - t[2], m0.x - r0.x) - atan2(m0.y - r0.y, m0.x - r0.x)
        var rb := Basis(Vector3.BACK, ab)
        var yb := 0.5 * ((t[1] - (rb * (m0 - bp)).y) + (t[2] - (rb * (r0 - bp)).y))
        var ar := atan2(t[0] - yb, f0.x - bp.x) - atan2(f0.y - bp.y, f0.x - bp.x)
        var rr := Basis(Vector3.BACK, ar)
        var rock := Transform3D(rr, rp - rr * rp)
        var bp1 := rock * bp
        var bog := Transform3D(rb, bp1 - rb * bp)
        # Our rocker pivot is not where the physics puts it (on the line from
        # the front wheel to the bogie pivot), and jolts tilt the body without
        # moving the wheels: lift the whole side chain by its mean height
        # error (the rocker slides a little at its pivot), then snap each
        # wheel onto its contact height (the hub hides the last few mm).
        var cs := [rock * f0, bog * m0, bog * r0]
        var dy := 0.0
        for j in 3:
            dy += (t[j] - (cs[j] as Vector3).y) / 3.0
        rock.origin.y += dy
        bog.origin.y += dy
        _cur_rocker[s].transform = rock
        _cur_bogie[s].transform = bog
        var arm := [ar, ab, ab]
        for j in 3:
            var k := kf + j
            var c: Vector3 = cs[j]
            c.y = t[j]
            var spin := Basis(Vector3.BACK, _spin[k] + float(arm[j]))
            _cur_wheel[k].transform = Transform3D(spin, c) * Transform3D(Basis(), -_cur_w0[k])


# Load the NASA Curiosity glTF (third-party, outside the repo's res://), and
# split its single mesh into body, 2 rockers, 2 bogies and 6 wheels. The
# thresholds below are in the model's own metres (times the fit scale) and
# are tuned for this model. Returns false (primitive model used) if the file
# is missing or does not look like a six-wheel rocker-bogie rover.
func _build_curiosity() -> bool:
    var path := (ProjectSettings.globalize_path("res://").path_join(CURIOSITY_GLB)).simplify_path()
    if not FileAccess.file_exists(path):
        return false
    var t0 := Time.get_ticks_msec()
    var doc := GLTFDocument.new()
    var st := GLTFState.new()
    if doc.append_from_file(path, st) != OK:
        return false
    var root := doc.generate_scene(st)
    if root == null:
        return false
    var mesh: Mesh = _find_mesh(root)
    root.free()
    if mesh == null or mesh.get_surface_count() == 0:
        return false

    var ns := mesh.get_surface_count()
    var arrs: Array = []
    var mats: Array = []
    var wsurf := -1
    var low := INF
    for i in ns:
        var a := mesh.surface_get_arrays(i)
        if (a[Mesh.ARRAY_INDEX] == null or (a[Mesh.ARRAY_INDEX] as PackedInt32Array).is_empty()):
            var seq := PackedInt32Array()
            for j in (a[Mesh.ARRAY_VERTEX] as PackedVector3Array).size():
                seq.append(j)
            a[Mesh.ARRAY_INDEX] = seq
        arrs.append(a)
        var m := mesh.surface_get_material(i)
        mats.append(m)
        if m and m.resource_name.to_lower() == "wheels":
            wsurf = i
    if wsurf < 0:   # no material name: the wheel surface is the lowest one
        for i in ns:
            var top := -INF
            for p in (arrs[i][Mesh.ARRAY_VERTEX] as PackedVector3Array):
                top = maxf(top, p.y)
            if top < low:
                low = top
                wsurf = i

    # Wheel centres: 2 x 3 k-means on the wheel surface, both orientations.
    var wv: PackedVector3Array = arrs[wsurf][Mesh.ARRAY_VERTEX]
    var aabb := AABB(wv[0], Vector3.ZERO)
    for p in wv:
        aabb = aabb.expand(p)
    var best_c := PackedVector3Array()
    var best_r := PackedFloat32Array()
    var best_e := INF
    var best_lat := true
    for lat_x in [true, false]:
        var res := _kmeans_wheels(wv, aabb, lat_x)
        if res[2] < best_e:
            best_e = res[2]
            best_lat = lat_x
            best_c = res[0]
            best_r = res[1]
    var rm := 0.0
    for r in best_r:
        rm += r / 6.0
    for r in best_r:
        if absf(r - rm) > 0.15 * rm:
            push_warning("Curiosity model: wheel radii do not match, primitive model used")
            return false
    var cen := Vector3.ZERO
    for c in best_c:
        cen += c / 6.0
    cen.y -= rm   # wheel-contact plane
    # Long axis: the one the three wheels of a side are spread along.
    var fwd := Vector3(0, 0, 1) if best_lat else Vector3(1, 0, 0)
    # Front: the end nearer the mast head (and the stowed arm), the highest
    # part of the model.
    var top_c := Vector3.ZERO
    var top_n := 0
    var ymax := -INF
    for i in ns:
        for p in (arrs[i][Mesh.ARRAY_VERTEX] as PackedVector3Array):
            ymax = maxf(ymax, p.y)
    for i in ns:
        for p in (arrs[i][Mesh.ARRAY_VERTEX] as PackedVector3Array):
            if p.y > ymax - 0.3:
                top_c += p
                top_n += 1
    top_c /= maxf(top_n, 1)
    if (top_c - cen).dot(fwd) < 0.0:
        fwd = -fwd
    var right := fwd.cross(Vector3.UP)
    var rot := Basis(fwd, Vector3.UP, right).transposed()   # model -> rover axes
    # Uniform scale: least squares fit of the wheel centres onto WHEELS.
    var order := _wheel_order(best_c, rot, cen)
    var num := 0.0
    var den := 0.0
    for k in 6:
        var a: Vector3 = rot * (best_c[order[k]] - cen)
        var w: Vector2 = WHEELS[k]
        num += a.x * w.x + a.z * (-w.y)
        den += a.x * a.x + a.z * a.z
    var sc := num / den
    var xf := Transform3D(rot.scaled(Vector3.ONE * sc), Vector3.ZERO)
    xf.origin = -(xf.basis * cen)
    var u := sc          # one model metre, in rover metres
    _cur_r = rm * sc
    _cur_w0.resize(6)
    for k in 6:
        _cur_w0[k] = xf * best_c[order[k]]
    var nrot := rot   # normals: rotation only

    # Move every surface into the rover frame.
    for i in ns:
        var a: Array = arrs[i]
        var pv: PackedVector3Array = a[Mesh.ARRAY_VERTEX]
        for j in pv.size():
            pv[j] = xf * pv[j]
        a[Mesh.ARRAY_VERTEX] = pv
        if a[Mesh.ARRAY_NORMAL] != null:
            var nv: PackedVector3Array = a[Mesh.ARRAY_NORMAL]
            for j in nv.size():
                nv[j] = nrot * nv[j]
            a[Mesh.ARRAY_NORMAL] = nv
        if a[Mesh.ARRAY_TANGENT] != null:
            var tv: PackedFloat32Array = a[Mesh.ARRAY_TANGENT]
            for j in range(0, tv.size(), 4):
                var tt := nrot * Vector3(tv[j], tv[j + 1], tv[j + 2])
                tv[j] = tt.x
                tv[j + 1] = tt.y
                tv[j + 2] = tt.z
            a[Mesh.ARRAY_TANGENT] = tv

    # Suspension: off to the side of the body, below the deck, between the
    # wheels. Per side, find the rocker and bogie pivot bosses by mean shift
    # from where a rocker-bogie has them.
    var yc := _cur_r
    var x_lo := minf(_cur_w0[2].x, _cur_w0[5].x) - 0.35 * u
    var x_hi := maxf(_cur_w0[0].x, _cur_w0[3].x) + 0.35 * u
    var y_hi := yc + 0.745 * u
    var lat := 0.70 * u
    var side_pts: Array = [[], []]
    for i in ns:
        if i == wsurf:
            continue
        for p in (arrs[i][Mesh.ARRAY_VERTEX] as PackedVector3Array):
            if absf(p.z) > lat and p.y < y_hi and p.x > x_lo and p.x < x_hi:
                side_pts[0 if p.z < 0.0 else 1].append(p)
    _cur_rp.resize(2)
    _cur_bp.resize(2)
    for s in 2:
        var xf_ := _cur_w0[s * 3].x
        var xm := _cur_w0[s * 3 + 1].x
        var xr := _cur_w0[s * 3 + 2].x
        var pts := PackedVector3Array(side_pts[s])
        var rp := _mean_shift(pts, Vector2(xm + 0.30 * (xf_ - xm), yc + 2.6 * _cur_r), 0.10 * u)
        var bp := _mean_shift(pts, Vector2(xm - 0.40 * (xm - xr), yc + 1.6 * _cur_r), 0.10 * u)
        if rp.z < 20.0 or bp.z < 20.0:
            push_warning("Curiosity model: suspension pivots not found, primitive model used")
            return false
        var zs := _cur_w0[s * 3].z * 0.8
        _cur_rp[s] = Vector3(rp.x, rp.y, zs)
        _cur_bp[s] = Vector3(bp.x, bp.y, zs)

    # Parts: 0..5 wheels (physics order), 6/7 rocker L/R, 8/9 bogie L/R, 10 body.
    var tris: Array = []   # [surface][part] -> PackedInt32Array of vertex indices
    for i in ns:
        var per: Array = []
        for p in 11:
            per.append([])
        var pv: PackedVector3Array = arrs[i][Mesh.ARRAY_VERTEX]
        var ix: PackedInt32Array = arrs[i][Mesh.ARRAY_INDEX]
        for j in range(0, ix.size() - 2, 3):
            var c := (pv[ix[j]] + pv[ix[j + 1]] + pv[ix[j + 2]]) / 3.0
            var part := 10
            if i == wsurf:
                var bd := INF
                for k in 6:
                    var d := Vector2(c.x - _cur_w0[k].x, c.z - _cur_w0[k].z).length_squared()
                    if d < bd:
                        bd = d
                        part = k
            elif absf(c.z) > lat and c.y < y_hi and c.x > x_lo and c.x < x_hi:
                var s := 0 if c.z < 0.0 else 1
                var rp := _cur_rp[s]
                var bp := _cur_bp[s]
                var line := bp.y + (rp.y - bp.y) * (c.x - bp.x) / (rp.x - bp.x)
                var rocker := c.x > bp.x + 0.06 * u \
                    and not (c.x < _cur_w0[s * 3 + 1].x + 0.18 * u and c.y < line - 0.08 * u)
                part = (6 if rocker else 8) + s
            var lst: Array = per[part]
            lst.append(ix[j])
            lst.append(ix[j + 1])
            lst.append(ix[j + 2])
        for p in 11:
            per[p] = PackedInt32Array(per[p])
        tris.append(per)

    var nodes: Array[MeshInstance3D] = []
    var counts := PackedInt32Array()
    for p in 11:
        var am := ArrayMesh.new()
        var n := 0
        for i in ns:
            var lst: PackedInt32Array = tris[i][p]
            if lst.is_empty():
                continue
            am.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, _sub_arrays(arrs[i], lst))
            am.surface_set_material(am.get_surface_count() - 1, mats[i])
            n += lst.size() / 3
        counts.append(n)
        var mi := MeshInstance3D.new()
        mi.mesh = am
        add_child(mi)
        nodes.append(mi)
    for k in 6:
        if counts[k] == 0:
            return false
    _cur_wheel.assign(nodes.slice(0, 6))
    _cur_rocker.assign(nodes.slice(6, 8))
    _cur_bogie.assign(nodes.slice(8, 10))

    print("rover model: NASA Curiosity, %d surfaces, loaded and split in %d ms" % [ns, Time.get_ticks_msec() - t0])
    print("  model forward axis %s (mast at the front), scale %.4f" % [fwd, sc])
    print("  wheel radius: model %.3f m, visual %.3f m, physics WHEEL_R %.2f m" % [rm, _cur_r, WHEEL_R])
    for k in 6:
        var w: Vector2 = WHEELS[k]
        print("  wheel %d: model centre %s -> rover %s (physics contact %.2f, %.2f)" % [
            k, best_c[order[k]], _cur_w0[k], w.x, -w.y])
    for s in 2:
        print("  side %d: rocker pivot %s, bogie pivot %s" % [s, _cur_rp[s], _cur_bp[s]])
    print("  triangles: wheels %s, rockers %d/%d, bogies %d/%d, body %d" % [
        counts.slice(0, 6), counts[6], counts[7], counts[8], counts[9], counts[10]])
    var head := (xf * Vector3(0, ymax, 0)).y
    print("  mast top %.2f m (SENSOR_LOCAL.y %.2f)" % [head, SENSOR_LOCAL.y])
    return true


func _find_mesh(n: Node) -> Mesh:
    if n is MeshInstance3D and (n as MeshInstance3D).mesh:
        return (n as MeshInstance3D).mesh
    if n is ImporterMeshInstance3D and (n as ImporterMeshInstance3D).mesh:
        return (n as ImporterMeshInstance3D).mesh.get_mesh()
    for c in n.get_children():
        var m := _find_mesh(c)
        if m:
            return m
    return null


# k-means of the wheel vertices into 2 sides x 3 wheels. lat_x: the sides
# lie along model x. Returns [centres, radii, error].
func _kmeans_wheels(pts: PackedVector3Array, box: AABB, lat_x: bool) -> Array:
    var lo := box.position
    var hi := box.end
    var seeds := PackedVector3Array()
    for a in [0.1, 0.9]:
        for b in [0.1, 0.5, 0.9]:
            var fa: float = a
            var fb: float = b
            if lat_x:
                seeds.append(Vector3(lerpf(lo.x, hi.x, fa), 0.0, lerpf(lo.z, hi.z, fb)))
            else:
                seeds.append(Vector3(lerpf(lo.x, hi.x, fb), 0.0, lerpf(lo.z, hi.z, fa)))
    var lab := PackedInt32Array()
    lab.resize(pts.size())
    var err := 0.0
    for it in 6:
        err = 0.0
        for j in pts.size():
            var bd := INF
            for k in 6:
                var d := Vector2(pts[j].x - seeds[k].x, pts[j].z - seeds[k].z).length_squared()
                if d < bd:
                    bd = d
                    lab[j] = k
            err += bd
        var lo_k: Array[AABB] = []
        var has: Array[bool] = []
        for k in 6:
            lo_k.append(AABB())
            has.append(false)
        for j in pts.size():
            var k := lab[j]
            if has[k]:
                lo_k[k] = lo_k[k].expand(pts[j])
            else:
                lo_k[k] = AABB(pts[j], Vector3.ZERO)
                has[k] = true
        for k in 6:
            seeds[k] = lo_k[k].get_center()
    var radii := PackedFloat32Array()
    var cens := PackedVector3Array()
    for k in 6:
        cens.append(seeds[k])
    # Radius: half the vertical extent of each cluster.
    var ylo := PackedFloat32Array([INF, INF, INF, INF, INF, INF])
    var yhi := PackedFloat32Array([-INF, -INF, -INF, -INF, -INF, -INF])
    for j in pts.size():
        ylo[lab[j]] = minf(ylo[lab[j]], pts[j].y)
        yhi[lab[j]] = maxf(yhi[lab[j]], pts[j].y)
    for k in 6:
        radii.append(0.5 * (yhi[k] - ylo[k]))
    return [cens, radii, err]


# Physics wheel k -> model wheel index: left side (rover -Z) is k 0..2,
# front to rear.
func _wheel_order(cens: PackedVector3Array, rot: Basis, cen: Vector3) -> PackedInt32Array:
    var left: Array = []
    var right: Array = []
    for i in 6:
        var r := rot * (cens[i] - cen)
        (left if r.z < 0.0 else right).append([r.x, i])
    left.sort_custom(func(a, b): return a[0] > b[0])
    right.sort_custom(func(a, b): return a[0] > b[0])
    var out := PackedInt32Array()
    for e in left + right:
        out.append(e[1])
    return out


# Mean shift in the side (x, y) plane. Returns (x, y, points in window).
func _mean_shift(pts: PackedVector3Array, start: Vector2, h: float) -> Vector3:
    var c := start
    var n := 0
    for it in 12:
        var acc := Vector2.ZERO
        n = 0
        for p in pts:
            if absf(p.x - c.x) < h and absf(p.y - c.y) < h:
                acc += Vector2(p.x, p.y)
                n += 1
        if n == 0:
            break
        c = acc / n
    return Vector3(c.x, c.y, n)


# The arrays of a surface restricted to some triangles, vertices compacted.
func _sub_arrays(src: Array, tri: PackedInt32Array) -> Array:
    var pv: PackedVector3Array = src[Mesh.ARRAY_VERTEX]
    var remap := PackedInt32Array()
    remap.resize(pv.size())
    remap.fill(-1)
    var keep := PackedInt32Array()
    var idx := PackedInt32Array()
    idx.resize(tri.size())
    for i in tri.size():
        var o := tri[i]
        var r := remap[o]
        if r < 0:
            r = keep.size()
            remap[o] = r
            keep.append(o)
        idx[i] = r
    var out := []
    out.resize(Mesh.ARRAY_MAX)
    var v3 := PackedVector3Array()
    v3.resize(keep.size())
    for j in keep.size():
        v3[j] = pv[keep[j]]
    out[Mesh.ARRAY_VERTEX] = v3
    if src[Mesh.ARRAY_NORMAL] != null:
        var sn: PackedVector3Array = src[Mesh.ARRAY_NORMAL]
        var n3 := PackedVector3Array()
        n3.resize(keep.size())
        for j in keep.size():
            n3[j] = sn[keep[j]]
        out[Mesh.ARRAY_NORMAL] = n3
    if src[Mesh.ARRAY_TANGENT] != null:
        var stg: PackedFloat32Array = src[Mesh.ARRAY_TANGENT]
        var t4 := PackedFloat32Array()
        t4.resize(keep.size() * 4)
        for j in keep.size():
            for q in 4:
                t4[j * 4 + q] = stg[keep[j] * 4 + q]
        out[Mesh.ARRAY_TANGENT] = t4
    if src[Mesh.ARRAY_COLOR] != null:
        var scol: PackedColorArray = src[Mesh.ARRAY_COLOR]
        var col := PackedColorArray()
        col.resize(keep.size())
        for j in keep.size():
            col[j] = scol[keep[j]]
        out[Mesh.ARRAY_COLOR] = col
    for slot in [Mesh.ARRAY_TEX_UV, Mesh.ARRAY_TEX_UV2]:
        if src[slot] != null:
            var suv: PackedVector2Array = src[slot]
            var uv := PackedVector2Array()
            uv.resize(keep.size())
            for j in keep.size():
                uv[j] = suv[keep[j]]
            out[slot] = uv
    out[Mesh.ARRAY_INDEX] = idx
    return out


func _check_contacts() -> void:
    if terrain and not terrain.inside(x, -y, 1.0):
        collided = true
        fail_reason = "left the map"
    if rocks and rocks.clearance(x, -y, BODY_R) < 0.0:
        collided = true
        fail_reason = "rock contact"
    if absf(roll) > TIP_LIMIT or absf(pitch) > TIP_LIMIT:
        tipped = true
        fail_reason = "tipped over (roll %.0f, pitch %.0f deg)" % [rad_to_deg(roll), rad_to_deg(pitch)]
    if absf(v_wheel) > 0.01 and not collided:
        _check_steps()
    if not collided and not tipped:
        _check_belly()


# Steps and ledges under the wheels, along the direction of travel.
func _check_steps() -> void:
    var dir := 1.0 if v_wheel >= 0.0 else -1.0
    var fwd := Vector2(cos(yaw), -sin(yaw)) * dir
    for k in 6:
        var w: Vector2 = WHEELS[k]
        if w.x * dir < -0.1:
            continue   # trailing wheels follow the leading ones
        var p := _wheel_xz(k)
        var hs := PackedFloat32Array()
        for j in 5:
            var q := p + fwd * (0.1 * j)
            hs.append(terrain.height_at(q.x, q.y))
        for i in 5:
            for j in range(i + 1, mini(i + 4, 5)):
                var dh := hs[j] - hs[i]
                if dh > CLIMB_STEP:
                    collided = true
                    fail_reason = "STEP %.2f m under a wheel: cannot climb" % dh
                    return
                if -dh > DROP_STEP:
                    collided = true
                    fail_reason = "WHEEL DROP: %.2f m ledge" % -dh
                    return


# High-centring: anything under the chassis reaching the underside.
func _check_belly() -> void:
    for lx in [-0.55, 0.0, 0.55]:
        for lz in [-0.36, 0.0, 0.36]:
            var p: Vector3 = transform * Vector3(lx, BELLY_H, lz)
            var g := _ground_top(p.x, p.z)
            if g >= p.y:
                belly = true
                fail_reason = "HIGH-CENTRED: chassis resting on the ground (%.2f m)" % (g - p.y)
                return


func _build_model() -> void:
    var white := _mat(Color(0.86, 0.86, 0.82), 0.6)
    var dark := _mat(Color(0.12, 0.12, 0.13), 0.9)
    var alu := _mat(Color(0.62, 0.62, 0.64), 0.4)
    var amber := _mat(Color(0.91, 0.64, 0.24), 0.5)
    var panel := _mat(Color(0.10, 0.16, 0.32), 0.3)
    var lens := _mat(Color(0.05, 0.05, 0.06), 0.1)

    _box(Vector3(1.1, 0.24, 0.72), Vector3(0.0, 0.60, 0.0), white)        # chassis
    _box(Vector3(1.12, 0.05, 0.74), Vector3(0.0, 0.50, 0.0), amber)       # belly stripe
    _box(Vector3(0.95, 0.03, 0.9), Vector3(-0.05, 0.74, 0.0), panel)      # solar deck
    _box(Vector3(0.3, 0.12, 0.3), Vector3(-0.32, 0.81, 0.22), white)      # RTG-style box
    _box(Vector3(0.06, 0.06, 0.9), Vector3(0.0, 0.74, 0.0), dark)          # differential bar

    for k in 6:
        var w := MeshInstance3D.new()
        var cyl := CylinderMesh.new()
        cyl.top_radius = WHEEL_R
        cyl.bottom_radius = WHEEL_R
        cyl.height = 0.13
        cyl.radial_segments = 14   # facets read as grousers when turning
        w.mesh = cyl
        w.material_override = dark
        var wp: Vector2 = WHEELS[k]
        w.position = Vector3(wp.x, WHEEL_R, -wp.y)
        w.rotation = Vector3(PI * 0.5, 0.0, 0.0)
        add_child(w)
        _wheels.append(w)
        var hub := MeshInstance3D.new()
        var hcyl := CylinderMesh.new()
        hcyl.top_radius = 0.07
        hcyl.bottom_radius = 0.07
        hcyl.height = 0.14
        hub.mesh = hcyl
        hub.material_override = amber
        hub.position = w.position
        hub.rotation = w.rotation
        add_child(hub)
        _hubs.append(hub)
    for i in 8:
        var b := MeshInstance3D.new()
        var bm := BoxMesh.new()
        bm.size = Vector3(1.0, 0.05, 0.05)
        b.mesh = bm
        b.material_override = alu
        add_child(b)
        _bars.append(b)

    # Mast with the depth sensor head.
    var mast := MeshInstance3D.new()
    var mcyl := CylinderMesh.new()
    mcyl.top_radius = 0.035
    mcyl.bottom_radius = 0.045
    mcyl.height = 0.7
    mast.mesh = mcyl
    mast.material_override = white
    mast.position = Vector3(0.38, 1.07, 0.0)
    add_child(mast)
    _box(Vector3(0.16, 0.14, 0.34), SENSOR_LOCAL + Vector3(-0.04, 0.0, 0.0), white)
    _box(Vector3(0.02, 0.07, 0.07), SENSOR_LOCAL + Vector3(0.05, 0.0, -0.09), lens)
    _box(Vector3(0.02, 0.07, 0.07), SENSOR_LOCAL + Vector3(0.05, 0.0, 0.09), lens)
    _box(Vector3(0.02, 0.03, 0.2), SENSOR_LOCAL + Vector3(0.05, 0.07, 0.0), amber)

    # Antenna.
    var ant := MeshInstance3D.new()
    var acyl := CylinderMesh.new()
    acyl.top_radius = 0.01
    acyl.bottom_radius = 0.01
    acyl.height = 0.5
    ant.mesh = acyl
    ant.material_override = dark
    ant.position = Vector3(-0.4, 1.07, -0.3)
    add_child(ant)


func _box(size: Vector3, pos: Vector3, mat: Material) -> void:
    var mi := MeshInstance3D.new()
    var bm := BoxMesh.new()
    bm.size = size
    mi.mesh = bm
    mi.material_override = mat
    mi.position = pos
    add_child(mi)


func _mat(c: Color, rough: float) -> StandardMaterial3D:
    var m := StandardMaterial3D.new()
    m.albedo_color = c
    m.roughness = rough
    return m
