# Seeded rocks drawn from the Golombek rock size-frequency model: cumulative
# fractional area covered by rocks wider than D is F(D) = k * exp(-q * D),
# q = 1.79 + 0.152 / k, with total rock cover k set by the scenario and
# modulated by the ground (few rocks on sand, many on bedrock and gravel).
#
# Rocks that stick out >= CLIMB_H are obstacles: individual meshes with
# convex colliders (the depth sensor sees them). Smaller rocks are drawn
# with MultiMeshes and have no collider; the rover's wheels still ride over
# them (top_at). Flags: sharp (pointed, embedded: wheel damage) and loose
# (moves when a wheel climbs it: jolt and slip spike).
extends Node3D

const T = preload("res://scripts/terrain.gd")

const KEEP_OUT_R := 3.5  # no rocks around the start position
const CLIMB_H := 0.30    # wheels (r 0.20 m, rocker-bogie) climb anything lower
const D_MIN := 0.10      # smallest rock modelled, metres
const D_BIN := 0.02
const MAX_OBSTACLES := 700
const MAX_SMALL := 4000
const FLAG_SHARP := 1
const FLAG_LOOSE := 2
const ROUND_VARIANTS := 6
const SHARP_VARIANTS := 3
const TILES := 3           # small rocks: MultiMesh per 16 m tile, so it can be culled
const SHADOW_D := 0.24     # only rocks wider than this cast shadows

var centers := PackedVector3Array()     # godot (x, ground height at the centre, z)
var radii := PackedFloat32Array()       # horizontal bounding radius, metres
var protrusion := PackedFloat32Array()  # rock top above the ground, metres
var flags := PackedInt32Array()
var displaced := PackedByteArray()      # loose rock already pushed aside

var _obstacles := PackedInt32Array()    # indices of rocks with protrusion >= CLIMB_H
var _hash: Array[PackedInt32Array] = []
var _hash_n := 0
var _half := 32.0
var _mm_of := PackedInt32Array()        # rock -> variant * 65536 + instance, -1 = mesh node
var _mms: Array[MultiMeshInstance3D] = []
var _lib: Array[ArrayMesh] = []
var _lib_pts: Array[PackedVector3Array] = []
var _lib_top := PackedFloat32Array()
var _lib_bot := PackedFloat32Array()
var _rng := RandomNumberGenerator.new()


# Golombek differential number density: rocks per m^2 per metre of diameter.
static func density(d: float, k: float) -> float:
    var q := 1.79 + 0.152 / k
    return 4.0 * k * q * exp(-q * d) / (PI * d * d)


func generate(world_seed: int, terrain, build_nodes: bool = true) -> void:
    for c in get_children():
        c.queue_free()
    centers.clear()
    radii.clear()
    protrusion.clear()
    flags.clear()
    displaced.clear()
    _obstacles.clear()
    _mm_of.clear()
    _mms.clear()
    _half = terrain.half
    _hash_n = int(_half * 2.0)
    _hash.clear()
    _hash.resize(_hash_n * _hash_n)
    for i in _hash.size():
        _hash[i] = PackedInt32Array()

    var rng := RandomNumberGenerator.new()
    rng.seed = world_seed * 31 + 7
    _rng.seed = world_seed * 17 + 3
    var p: Dictionary = terrain.params
    var k: float = p["rock_k"]
    var dmax: float = p["rock_dmax"]
    var fmax := 1.6
    var area: float = T.SIZE_M * T.SIZE_M
    var gx := Vector2(terrain.goal_fixed.x, -terrain.goal_fixed.y)

    # Scripted rocks first: boulders hidden behind rises, boulder walls with gaps.
    for s in terrain.hide_spots:
        _add(terrain, s.x, s.y, rng.randf_range(0.45, 0.65), rng.randf_range(0.45, 0.6), 0)
    var corridor: bool = terrain.scenario in ["slip", "hidden"] and not is_nan(terrain.goal_dir)
    var ring_r := 0.0
    if int(p["gates"]) > 0:
        ring_r = rng.randf_range(10.0, 12.0)
        _gate_ring(terrain, ring_r, rng)

    # Golombek sampling, largest bins first so the small-rock cap cuts pebbles.
    var nbins := int((dmax - D_MIN) / D_BIN)
    var small := 0
    for b in range(nbins - 1, -1, -1):
        var d0 := D_MIN + b * D_BIN
        var dm := d0 + D_BIN * 0.5
        var expect := density(dm, k * fmax) * D_BIN * area
        var count := int(expect)
        if rng.randf() < expect - count:
            count += 1
        for c in count:
            var x := rng.randf_range(-_half + 0.5, _half - 0.5)
            var z := rng.randf_range(-_half + 0.5, _half - 0.5)
            if Vector2(x, z).length() < KEEP_OUT_R:
                continue
            if not is_nan(gx.x) and Vector2(x, z).distance_to(gx) < 2.5:
                continue
            var m: int = terrain.material_at(x, z)
            var f := _ground_factor(m)
            if rng.randf() * density(dm, k * fmax) > density(dm, k * f):
                continue
            var d := rng.randf_range(d0, d0 + D_BIN)
            var prot := d * rng.randf_range(0.25, 0.55)
            var fl := 0
            if prot >= CLIMB_H:
                if _obstacles.size() >= MAX_OBSTACLES:
                    continue
                if ring_r > 0.0 and absf(Vector2(x, z).length() - ring_r) < 2.0:
                    continue   # keep the gates as built
                if corridor and _near_goal_line(terrain.goal_dir, x, z, 2.2):
                    continue   # slip / hidden: only the scripted hazard on the goal line
            else:
                if small >= MAX_SMALL:
                    continue
                var p_sharp := 0.6 if m == T.MAT_GRAVEL else (0.3 if m == T.MAT_BEDROCK else 0.04)
                if d < 0.4 and rng.randf() < p_sharp:
                    fl = FLAG_SHARP
                    prot = minf(prot, rng.randf_range(0.05, 0.15))
                elif d >= 0.12 and m != T.MAT_BEDROCK and rng.randf() < 0.2:
                    fl = FLAG_LOOSE
                small += 1
            _add(terrain, x, z, d * 0.5, prot, fl)

    if build_nodes:
        _build_nodes(world_seed, terrain)


func _near_goal_line(ang: float, x: float, z: float, w: float) -> bool:
    var d := Vector2(cos(ang), -sin(ang))
    var p := Vector2(x, z)
    var along := p.dot(d)
    return along > 0.0 and along < 28.0 and absf(p.dot(Vector2(-d.y, d.x))) < w


func _ground_factor(m: int) -> float:
    match m:
        3: return 0.12   # sand
        1: return 1.3    # bedrock
        4: return 1.6    # gravel
        6: return 0.5    # crust
    return 1.0


func _add(terrain, x: float, z: float, r: float, prot: float, fl: int) -> int:
    var i := centers.size()
    centers.append(Vector3(x, terrain.height_at(x, z), z))
    radii.append(r)
    protrusion.append(prot)
    flags.append(fl)
    displaced.append(0)
    if prot >= CLIMB_H:
        _obstacles.append(i)
    var c0 := _cell(x - r)
    var c1 := _cell(x + r)
    var r0 := _cell(z - r)
    var r1 := _cell(z + r)
    for cz in range(r0, r1 + 1):
        for cx in range(c0, c1 + 1):
            _hash[cz * _hash_n + cx].append(i)
    return i


func _cell(v: float) -> int:
    return clampi(int(floor(v + _half)), 0, _hash_n - 1)


# A ring of boulder walls around the start with gaps of mixed widths. The
# rover (body radius 0.62 m + 0.13 m margin) needs a gap wider than 1.5 m.
func _gate_ring(terrain, ring_r: float, rng: RandomNumberGenerator) -> void:
    var widths := [1.0, 1.3, 1.45, 1.7, 2.1, 2.7]
    widths.shuffle()
    var circ := TAU * ring_r
    var ng := widths.size()
    var a0 := rng.randf_range(0.0, TAU)
    var gaps: Array[Vector2] = []   # arc start, arc end
    for g in ng:
        var mid := circ * (float(g) + rng.randf_range(-0.2, 0.2)) / ng
        var w: float = widths[g]
        gaps.append(Vector2(mid - w * 0.5, mid + w * 0.5))
    for g in ng:
        var s_a: float = gaps[g].y
        var s_b: float = gaps[(g + 1) % ng].x + (circ if g == ng - 1 else 0.0)
        var r := rng.randf_range(0.45, 0.75)
        var s := s_a + r
        while true:
            var r_next := rng.randf_range(0.45, 0.75)
            if s + r > s_b:
                break
            var ang := a0 + s / ring_r
            var off := rng.randf_range(-0.15, 0.15)
            _add(terrain, cos(ang) * (ring_r + off), sin(ang) * (ring_r + off), r,
                rng.randf_range(0.45, 0.7), 0)
            s += r + r_next - 0.2
            r = r_next
            if s + r > s_b:
                # Close the wall exactly at the gap edge.
                r = rng.randf_range(0.45, 0.6)
                var ang2 := a0 + (s_b - r) / ring_r
                _add(terrain, cos(ang2) * ring_r, sin(ang2) * ring_r, r, rng.randf_range(0.45, 0.7), 0)
                break


# Highest rock surface at godot (x, z), or -INF. last_index = that rock.
var last_index := -1
func top_at(x: float, z: float) -> float:
    last_index = -1
    if _hash_n == 0:
        return -INF
    var best := -INF
    for i in _hash[_cell(z) * _hash_n + _cell(x)]:
        var c := centers[i]
        var dx := x - c.x
        var dz := z - c.z
        var r := radii[i]
        var d2 := (dx * dx + dz * dz) / (r * r)
        if d2 >= 1.0:
            continue
        var p := protrusion[i]
        var t := c.y + (p * (1.0 - sqrt(d2)) if (flags[i] & FLAG_SHARP) != 0 else p * sqrt(1.0 - d2))
        if t > best:
            best = t
            last_index = i
    return best


# A wheel climbed a loose rock: it rolls aside and settles. Returns true once.
func displace(i: int, push: Vector3) -> bool:
    if i < 0 or (flags[i] & FLAG_LOOSE) == 0 or displaced[i] != 0:
        return false
    displaced[i] = 1
    protrusion[i] *= 0.3
    var ref := _mm_of[i] if i < _mm_of.size() else -1
    if ref >= 0:
        var mmi := _mms[ref >> 16]
        var inst := ref & 0xFFFF
        var t := mmi.multimesh.get_instance_transform(inst)
        t.origin += push.normalized() * radii[i] * 0.8 + Vector3(0.0, -radii[i] * 0.3, 0.0)
        t.basis = t.basis.rotated(Vector3(push.z, 0.0, -push.x).normalized(), 0.9)
        mmi.multimesh.set_instance_transform(inst, t)
    return true


# Smallest horizontal gap between a circle at godot (x, z) and any rock
# that the wheels cannot climb.
func clearance(x: float, z: float, r: float) -> float:
    var best := INF
    for i in _obstacles:
        var c := centers[i]
        best = minf(best, Vector2(x - c.x, z - c.z).length() - radii[i] - r)
    return best


func summary() -> String:
    var big := 0
    var lo_big := INF
    var hi_small := 0.0
    var sharp := 0
    var loose := 0
    for i in protrusion.size():
        var h := protrusion[i]
        if h >= CLIMB_H:
            big += 1
            lo_big = minf(lo_big, h)
        else:
            hi_small = maxf(hi_small, h)
        if (flags[i] & FLAG_SHARP) != 0:
            sharp += 1
        if (flags[i] & FLAG_LOOSE) != 0:
            loose += 1
    return "%d rocks (lowest %.2f m), %d pebbles (highest %.2f m, %d sharp, %d loose)" % [
        big, lo_big, protrusion.size() - big, hi_small, sharp, loose]


# Description of the closest climb-proof rock, for collision reports.
func describe_nearest(x: float, z: float, r: float) -> String:
    var best := INF
    var bi := -1
    for i in _obstacles:
        var c := centers[i]
        var gap := Vector2(x - c.x, z - c.z).length() - radii[i] - r
        if gap < best:
            best = gap
            bi = i
    if bi < 0:
        return "no rock"
    var c := centers[bi]
    return "rock at (%.2f, %.2f) radius %.2f m, sticks out %.2f m, gap %.2f m" % [
        c.x, -c.z, radii[bi], protrusion[bi], best]


func _build_nodes(world_seed: int, terrain) -> void:
    var lr := RandomNumberGenerator.new()
    lr.seed = world_seed * 7 + 1
    _lib.clear()
    _lib_pts.clear()
    _lib_top.clear()
    _lib_bot.clear()
    for v in ROUND_VARIANTS:
        _make_variant(lr, false, false)
    for v in SHARP_VARIANTS:
        _make_variant(lr, true, false)
    for v in ROUND_VARIANTS:
        _make_variant(lr, false, true)   # low-poly twins for the small rocks
    var lo0 := ROUND_VARIANTS + SHARP_VARIANTS

    var shades: Array[StandardMaterial3D] = []
    for c in [Color(0.27, 0.23, 0.21), Color(0.34, 0.28, 0.24), Color(0.45, 0.37, 0.31), Color(0.22, 0.20, 0.20)]:
        var m := StandardMaterial3D.new()
        m.albedo_color = c
        m.roughness = 0.95
        shades.append(m)

    _mm_of.resize(centers.size())
    var groups := {}   # (variant, tile, shadow) -> PackedInt32Array of rocks
    for i in centers.size():
        var sharp := (flags[i] & FLAG_SHARP) != 0
        var v := ROUND_VARIANTS + _rng.randi() % SHARP_VARIANTS if sharp else _rng.randi() % ROUND_VARIANTS
        if protrusion[i] >= CLIMB_H:
            _mm_of[i] = -1
            var xf := _rock_xform(i, v)
            var mi := MeshInstance3D.new()
            mi.mesh = _lib[v]
            mi.material_override = shades[_rng.randi() % shades.size()]
            mi.transform = xf
            add_child(mi)
            var body := StaticBody3D.new()
            var col := CollisionShape3D.new()
            var shape := ConvexPolygonShape3D.new()
            var pts := PackedVector3Array()
            for q in _lib_pts[v]:
                pts.append(xf.basis * q)
            shape.points = pts
            col.shape = shape
            body.add_child(col)
            body.position = xf.origin
            add_child(body)
        else:
            if not sharp:
                v += lo0
            var c := centers[i]
            var tile := clampi(int((c.x + _half) / (2.0 * _half) * TILES), 0, TILES - 1) * TILES                 + clampi(int((c.z + _half) / (2.0 * _half) * TILES), 0, TILES - 1)
            var key := (v * TILES * TILES + tile) * 2 + (1 if radii[i] * 2.0 > SHADOW_D else 0)
            if not groups.has(key):
                groups[key] = PackedInt32Array()
            var list: PackedInt32Array = groups[key]
            list.append(i)
            groups[key] = list

    var mat := StandardMaterial3D.new()
    mat.vertex_color_use_as_albedo = true
    mat.roughness = 0.95
    for key in groups:
        var list: PackedInt32Array = groups[key]
        var v: int = (key >> 1) / (TILES * TILES)
        var g := _mms.size()
        var mm := MultiMesh.new()
        mm.transform_format = MultiMesh.TRANSFORM_3D
        mm.use_colors = true
        mm.mesh = _lib[v]
        mm.instance_count = list.size()
        for j in list.size():
            var i := list[j]
            _mm_of[i] = g * 65536 + j
            mm.set_instance_transform(j, _rock_xform(i, v))
            var base := Color(0.24, 0.21, 0.20) if v >= ROUND_VARIANTS and v < lo0 else Color(0.30, 0.25, 0.22)
            mm.set_instance_color(j, base.lightened(_rng.randf_range(-0.1, 0.35)))
        var mmi := MultiMeshInstance3D.new()
        mmi.multimesh = mm
        mmi.material_override = mat
        if (key & 1) == 0:
            mmi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
        add_child(mmi)
        _mms.append(mmi)


# Scale and place a unit library mesh so the rock's top is protrusion[i]
# above the ground and its bottom is buried.
func _rock_xform(i: int, v: int) -> Transform3D:
    var r := radii[i]
    var p := protrusion[i]
    var span := _lib_top[v] - _lib_bot[v]
    var sy := maxf(r * 0.9, (p + 0.05) / span)
    var c := centers[i]
    var b := Basis(Vector3.UP, _rng.randf_range(0.0, TAU)).scaled(Vector3(r, sy, r))
    if v >= ROUND_VARIANTS:
        b = Basis(Vector3(_rng.randf_range(-1, 1), 0, _rng.randf_range(-1, 1)).normalized(), _rng.randf_range(0.0, 0.35)) * b
    return Transform3D(b, Vector3(c.x, c.y + p - sy * _lib_top[v], c.z))


# Unit rock: horizontal bound radius 1. Round = noise-deformed squashed
# sphere; sharp = a jagged pyramid. Flat shading reads as rock.
func _make_variant(rng: RandomNumberGenerator, sharp: bool, low: bool) -> void:
    var arr: Array
    if sharp:
        var cone := CylinderMesh.new()
        cone.top_radius = 0.02
        cone.bottom_radius = 1.0
        cone.height = rng.randf_range(1.2, 1.8)
        cone.radial_segments = rng.randi_range(4, 6)
        cone.rings = 1
        arr = cone.get_mesh_arrays()
    else:
        var sphere := SphereMesh.new()
        sphere.radius = 1.0
        sphere.height = 2.0
        sphere.radial_segments = 7 if low else 12
        sphere.rings = 4 if low else 7
        arr = sphere.get_mesh_arrays()
    var verts: PackedVector3Array = arr[Mesh.ARRAY_VERTEX]
    var noise := FastNoiseLite.new()
    noise.seed = rng.randi()
    noise.frequency = 0.9
    var stretch := rng.randf_range(0.8, 1.25)
    var squash := rng.randf_range(0.55, 0.95)
    var amp := 0.18 if sharp else 0.3
    var bound := 0.0
    for i in verts.size():
        var q := verts[i]
        var d := 1.0 + amp * noise.get_noise_3dv(q * 1.7)
        q = Vector3(q.x * d * stretch, q.y * d * (1.0 if sharp else squash), q.z * d)
        verts[i] = q
        bound = maxf(bound, Vector2(q.x, q.z).length())
    var top := -INF
    var bot := INF
    var pts := PackedVector3Array()
    for i in verts.size():
        verts[i] /= bound
        top = maxf(top, verts[i].y)
        bot = minf(bot, verts[i].y)
        if not pts.has(verts[i]) and pts.size() < 200:
            pts.append(verts[i])
    arr[Mesh.ARRAY_VERTEX] = verts
    arr[Mesh.ARRAY_NORMAL] = null
    arr[Mesh.ARRAY_TANGENT] = null
    var raw := ArrayMesh.new()
    raw.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arr)
    var st := SurfaceTool.new()
    st.create_from(raw, 0)
    st.deindex()
    st.generate_normals()
    _lib.append(st.commit())
    _lib_pts.append(pts)
    _lib_top.append(top)
    _lib_bot.append(bot)
