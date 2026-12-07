# 3D overlay: AI proposal / verified / fallback paths, the routes QNX compared,
# recovery path and keep-out zones, the rover's actual track and wheel ruts,
# the goal flag, the QNX map and the live point cloud.
extends Node3D

const Proto = preload("res://scripts/protocol.gd")

const COL_ACCEPTED := Color(0.20, 0.95, 0.35)
const COL_REJECTED := Color(1.00, 0.18, 0.18)
const COL_FALLBACK := Color(1.00, 0.66, 0.10)
const COL_EXECUTED := Color(0.20, 0.95, 0.35)
const COL_TRACK := Color(0.95, 0.95, 0.95)
const COL_POINTS := Color(0.30, 0.85, 1.00)
const COL_ALT_OK := Color(1.00, 0.95, 0.55)
const COL_ALT_BAD := Color(0.62, 0.16, 0.16)
const COL_RECOVERY := Color(0.20, 0.95, 1.00)
const COL_KEEPOUT := Color(1.00, 0.15, 0.15)
const COL_RUT := Color(0.32, 0.20, 0.14, 0.75)
const KEEPOUT_R := 1.0
# Point colour by the classifier's terrain class: unknown, bedrock, soil, sand, gravel, rock.
const CLASS_COLORS := [Color(0.30, 0.85, 1.00), Color(0.80, 0.80, 0.88), Color(0.95, 0.50, 0.30),
    Color(1.00, 0.88, 0.40), Color(0.65, 0.50, 0.95), Color(0.30, 0.85, 1.00)]
const RUT_CHUNK := 60
const MAX_RUT_CHUNKS := 80
const MAX_POINTS := 4096
const MAX_TRACK := 3000
const MAX_MAP_CELLS := 80 * 80
# unknown (not drawn), free, obstacle, steep, caution (risky soil), uncertain
# Free cells are faint so the terrain shows through; hazards stand out.
const MAP_COLORS := [Color(0, 0, 0, 0), Color(0.3, 0.95, 0.45, 0.16), Color(1.0, 0.15, 0.15, 0.62),
    Color(1.0, 0.55, 0.1, 0.55), Color(1.0, 0.80, 0.15, 0.45), Color(0.62, 0.56, 0.78, 0.45)]

var terrain
var _map: MultiMeshInstance3D

var _paths := {}           # kind (or kind * 10 + verdict for alternatives) -> MeshInstance3D
var _track := PackedVector3Array()
var _track_mesh: MeshInstance3D
var _goal: Node3D
var _cloud: MultiMeshInstance3D
var _mat: StandardMaterial3D
var _rut_mat: StandardMaterial3D
var _rut_l := PackedVector3Array()
var _rut_r := PackedVector3Array()
var _rut_mesh: MeshInstance3D
var _rut_chunks: Array[MeshInstance3D] = []
var _scale := 1.0          # line width factor: grows with camera distance
var _last := {}            # path key -> [kind, verdict, points], to redraw at a new width


func _ready() -> void:
    _mat = StandardMaterial3D.new()
    _mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
    _mat.vertex_color_use_as_albedo = true
    _mat.vertex_color_is_srgb = true
    _mat.cull_mode = BaseMaterial3D.CULL_DISABLED

    # Ruts: darker, disturbed soil (unshaded, so it reads the same from any side).
    _rut_mat = StandardMaterial3D.new()
    _rut_mat.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
    _rut_mat.vertex_color_use_as_albedo = true
    _rut_mat.vertex_color_is_srgb = true
    _rut_mat.transparency = BaseMaterial3D.TRANSPARENCY_ALPHA
    _rut_mat.cull_mode = BaseMaterial3D.CULL_DISABLED
    _rut_mesh = _new_im()

    for key in [Proto.PATH_AI_PROPOSAL, Proto.PATH_EXECUTED, Proto.PATH_FALLBACK,
            Proto.PATH_ALTERNATIVE * 10 + Proto.VERDICT_ACCEPTED,
            Proto.PATH_ALTERNATIVE * 10 + Proto.VERDICT_REJECTED,
            Proto.PATH_RECOVERY, Proto.PATH_KEEPOUT]:
        _paths[key] = _new_im()
    _track_mesh = MeshInstance3D.new()
    _track_mesh.mesh = ImmediateMesh.new()
    _track_mesh.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
    add_child(_track_mesh)

    _goal = _make_goal()
    add_child(_goal)

    var mm := MultiMesh.new()
    mm.transform_format = MultiMesh.TRANSFORM_3D
    mm.use_colors = true
    var dot := BoxMesh.new()
    dot.size = Vector3(0.05, 0.05, 0.05)
    mm.mesh = dot
    mm.instance_count = MAX_POINTS
    mm.visible_instance_count = 0
    var pm := StandardMaterial3D.new()
    pm.shading_mode = BaseMaterial3D.SHADING_MODE_UNSHADED
    pm.albedo_color = Color.WHITE
    pm.vertex_color_use_as_albedo = true
    _cloud = MultiMeshInstance3D.new()
    _cloud.multimesh = mm
    _cloud.material_override = pm
    _cloud.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
    add_child(_cloud)

    # QNX elevation map tile: one translucent quad per known cell.
    var qm := MultiMesh.new()
    qm.transform_format = MultiMesh.TRANSFORM_3D
    qm.use_colors = true
    qm.mesh = PlaneMesh.new()
    qm.instance_count = MAX_MAP_CELLS
    qm.visible_instance_count = 0
    var mmat := ShaderMaterial.new()
    mmat.shader = _map_shader()
    _map = MultiMeshInstance3D.new()
    _map.multimesh = qm
    _map.material_override = mmat
    _map.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
    add_child(_map)


# QNX map cell: a soft-edged rounded tile with a brighter rim, so the grid
# reads as cells on the ground rather than a flat checkerboard. Colour and
# opacity come from the per-instance colour (sRGB, as in MAP_COLORS).
func _map_shader() -> Shader:
    var sh := Shader.new()
    sh.code = """
shader_type spatial;
render_mode unshaded, cull_disabled, depth_draw_never, shadows_disabled;
void vertex() {
    COLOR.rgb = mix(pow((COLOR.rgb + vec3(0.055)) * (1.0 / 1.055), vec3(2.4)),
        COLOR.rgb * (1.0 / 12.92), lessThan(COLOR.rgb, vec3(0.04045)));
}
void fragment() {
    vec2 d = abs(UV - 0.5) * 2.0;
    vec2 q = max(d - 0.72, 0.0);
    float r = length(q) / 0.28;        // rounded-square distance, 1 at the edge
    float edge = max(max(d.x, d.y), r);
    float fill = 1.0 - smoothstep(0.88, 1.0, edge);
    float rim = smoothstep(0.74, 0.90, edge) * fill;
    ALBEDO = mix(COLOR.rgb, min(COLOR.rgb * 1.2 + 0.03, vec3(1.0)), rim);
    ALPHA = COLOR.a * fill * (0.8 + 0.25 * rim);
}
"""
    return sh


func _new_im() -> MeshInstance3D:
    var mi := MeshInstance3D.new()
    mi.mesh = ImmediateMesh.new()
    mi.cast_shadow = GeometryInstance3D.SHADOW_CASTING_SETTING_OFF
    add_child(mi)
    return mi


func clear_all() -> void:
    for kind in _paths:
        (_paths[kind].mesh as ImmediateMesh).clear_surfaces()
    for c in _rut_chunks:
        c.queue_free()
    _rut_chunks.clear()
    _rut_l.clear()
    _rut_r.clear()
    (_rut_mesh.mesh as ImmediateMesh).clear_surfaces()
    _track.clear()
    (_track_mesh.mesh as ImmediateMesh).clear_surfaces()
    _cloud.multimesh.visible_instance_count = 0
    _map.multimesh.visible_instance_count = 0


# Map tile from QNX perception. Cells are row-major, row 0 = min world y.
func set_map_tile(t: Dictionary) -> void:
    var mm := _map.multimesh
    var cells: PackedByteArray = t["cells"]
    var w: int = t["w"]
    var h: int = t["h"]
    var cell: float = t["cell"]
    var x0: float = t["x0"]
    var y0: float = t["y0"]
    var basis := Basis().scaled(Vector3(cell * 0.46, 1.0, cell * 0.46))  # PlaneMesh is 2x2
    var k := 0
    for r in h:
        for c in w:
            var cls := cells[r * w + c]
            if cls == Proto.MAP_UNKNOWN or k >= MAX_MAP_CELLS:
                continue
            var wx := x0 + (c + 0.5) * cell
            var wy := y0 + (r + 0.5) * cell
            var gz := -wy
            var top: float = terrain.height_at(wx, gz)
            if cls != Proto.MAP_FREE:
                top = _surface_top(wx, gz, top)
            var pos := Vector3(wx, top + 0.05, gz)
            mm.set_instance_transform(k, Transform3D(basis, pos))
            mm.set_instance_color(k, MAP_COLORS[clampi(cls, 0, MAP_COLORS.size() - 1)])
            k += 1
    mm.visible_instance_count = k


# Highest surface (rock top or ground) at a godot (x, z): obstacle cells sit on rocks.
func _surface_top(x: float, z: float, ground: float) -> float:
    var q := PhysicsRayQueryParameters3D.create(Vector3(x, ground + 5.0, z), Vector3(x, ground - 1.0, z))
    var hit := get_world_3d().direct_space_state.intersect_ray(q)
    if hit.is_empty():
        return ground
    var p: Vector3 = hit["position"]
    return p.y


func set_map_visible(on: bool) -> void:
    _map.visible = on


func set_goal(x: float, y: float) -> void:
    _goal.position = Vector3(x, terrain.height_at(x, -y), -y)


# points: world (x, y). An accepted AI proposal and the executed path are
# green, a rejected AI proposal is red, the A* fallback is amber. Routes QNX
# compared (ALTERNATIVE, several polylines split at NaN points): thin pale
# yellow if feasible, dim red if they failed a check. RECOVERY (reverse
# along the tracks) is cyan; KEEPOUT points are centres of 1 m red rings.
# An empty message clears that path.
func set_path(kind: int, verdict: int, points: PackedVector2Array) -> void:
    var key := kind * 10 + verdict if kind == Proto.PATH_ALTERNATIVE else kind
    if not _paths.has(key):
        return
    var im: ImmediateMesh = _paths[key].mesh
    if points.is_empty():
        im.clear_surfaces()
        _last.erase(key)
        return
    _last[key] = [kind, verdict, points]
    var col := COL_EXECUTED
    var width := 0.22
    var lift := 0.12 + 0.02 * kind
    var lines: Array[PackedVector3Array] = []
    if kind == Proto.PATH_KEEPOUT:
        for c in points:
            if is_nan(c.x) or is_nan(c.y):
                continue
            var ring := PackedVector3Array()
            for a in 25:
                var t := TAU * a / 24.0
                ring.append(Vector3(c.x + cos(t) * KEEPOUT_R, 0.0, -(c.y + sin(t) * KEEPOUT_R)))
            lines.append(ring)
        _ribbon(im, lines, 0.09 * _scale, COL_KEEPOUT, 0.1)
        return
    var cur := PackedVector3Array()
    for p in points:
        if is_nan(p.x) or is_nan(p.y):
            if cur.size() > 1:
                lines.append(_densify(cur, 0.4))
            cur = PackedVector3Array()
            continue
        cur.append(Vector3(p.x, 0.0, -p.y))
    if cur.size() > 1:
        lines.append(_densify(cur, 0.4))
    match kind:
        Proto.PATH_AI_PROPOSAL:
            col = COL_REJECTED if verdict == Proto.VERDICT_REJECTED else COL_ACCEPTED
            width = 0.16
        Proto.PATH_FALLBACK:
            col = COL_FALLBACK
            width = 0.2
        Proto.PATH_ALTERNATIVE:
            col = COL_ALT_BAD if verdict == Proto.VERDICT_REJECTED else COL_ALT_OK
            width = 0.07
        Proto.PATH_RECOVERY:
            col = COL_RECOVERY
            width = 0.18
    # Rejected paths are dashed as well as red: the verdict does not rest on
    # telling red from green.
    if verdict == Proto.VERDICT_REJECTED and (kind == Proto.PATH_AI_PROPOSAL or kind == Proto.PATH_ALTERNATIVE):
        lines = _dashes(lines)
    _ribbon(im, lines, width * _scale, col, lift)


# Every other 0.4 m piece of each (densified) line.
func _dashes(lines: Array[PackedVector3Array]) -> Array[PackedVector3Array]:
    var out: Array[PackedVector3Array] = []
    for pts in lines:
        for i in range(0, pts.size() - 1, 2):
            out.append(PackedVector3Array([pts[i], pts[i + 1]]))
    return out


# Line width factor from the camera distance (main.gd). Paths and the track
# are redrawn only when it changes by more than 15%.
func set_line_scale(k: float) -> void:
    if absf(k - _scale) < 0.15 * _scale:
        return
    _scale = k
    for key in _last.keys():
        var a: Array = _last[key]
        set_path(a[0], a[1], a[2])
    if _track.size() > 1:
        _ribbon(_track_mesh.mesh, [_track], 0.07 * _scale, COL_TRACK, 0.06)


func add_track_point(gpos: Vector3) -> void:
    var flat := Vector3(gpos.x, 0.0, gpos.z)
    if _track.size() > 0 and _track[_track.size() - 1].distance_to(flat) < 0.15:
        return
    _track.append(flat)
    if _track.size() > MAX_TRACK:
        _track = _track.slice(_track.size() - MAX_TRACK)
    _ribbon(_track_mesh.mesh, [_track], 0.07 * _scale, COL_TRACK, 0.06)


# Wheel ruts: one dark strip per side, built in chunks so a long drive
# does not rebuild one huge mesh.
func add_ruts(left_g: Vector3, right_g: Vector3) -> void:
    var l := Vector3(left_g.x, 0.0, left_g.z)
    var r := Vector3(right_g.x, 0.0, right_g.z)
    var n := _rut_l.size()
    if n > 0 and _rut_l[n - 1].distance_to(l) < 0.12 and _rut_r[n - 1].distance_to(r) < 0.12:
        return
    _rut_l.append(l)
    _rut_r.append(r)
    _ribbon(_rut_mesh.mesh, [_rut_l, _rut_r], 0.13, COL_RUT, 0.02, _rut_mat)
    if _rut_l.size() >= RUT_CHUNK:
        _rut_chunks.append(_rut_mesh)
        if _rut_chunks.size() > MAX_RUT_CHUNKS:
            _rut_chunks.pop_front().queue_free()
        _rut_mesh = _new_im()
        _rut_l = PackedVector3Array([l])
        _rut_r = PackedVector3Array([r])


func set_points(points_g: PackedVector3Array, classes: PackedByteArray = PackedByteArray()) -> void:
    var n := mini(points_g.size(), MAX_POINTS)
    var mm := _cloud.multimesh
    for i in n:
        mm.set_instance_transform(i, Transform3D(Basis(), points_g[i]))
        var c: int = classes[i] if i < classes.size() else 0
        mm.set_instance_color(i, CLASS_COLORS[clampi(c, 0, CLASS_COLORS.size() - 1)])
    mm.visible_instance_count = n


func set_points_visible(on: bool) -> void:
    _cloud.visible = on


# Flat ribbons that follow the terrain at `lift` metres above it.
func _ribbon(im: ImmediateMesh, lines: Array, width: float, col: Color, lift: float, mat: Material = null) -> void:
    im.clear_surfaces()
    var verts := PackedVector3Array()
    for pts in lines:
        verts.append_array(_ribbon_verts(pts, width, lift))
    if verts.is_empty():
        return
    im.surface_begin(Mesh.PRIMITIVE_TRIANGLES, mat if mat else _mat)
    im.surface_set_color(col)
    im.surface_set_normal(Vector3.UP)
    for v in verts:
        im.surface_add_vertex(v)
    im.surface_end()


func _ribbon_verts(pts: PackedVector3Array, width: float, lift: float) -> PackedVector3Array:
    var verts := PackedVector3Array()
    for i in pts.size() - 1:
        var a := pts[i]
        var b := pts[i + 1]
        var d := Vector3(b.x - a.x, 0.0, b.z - a.z)
        if d.length() < 1e-4:
            continue
        var side := Vector3(-d.z, 0.0, d.x).normalized() * (width * 0.5)
        var a1 := _lift(a + side, lift)
        var a2 := _lift(a - side, lift)
        var b1 := _lift(b + side, lift)
        var b2 := _lift(b - side, lift)
        for v in [a1, b1, a2, b1, b2, a2]:
            verts.append(v)
    return verts


func _lift(p: Vector3, lift: float) -> Vector3:
    return Vector3(p.x, terrain.height_at(p.x, p.z) + lift, p.z)


func _densify(pts: PackedVector3Array, step: float) -> PackedVector3Array:
    var out := PackedVector3Array()
    for i in pts.size():
        if i > 0:
            var a := pts[i - 1]
            var b := pts[i]
            var k := int(a.distance_to(b) / step)
            for s in range(1, k):
                out.append(a.lerp(b, float(s) / k))
        out.append(pts[i])
    return out


func _make_goal() -> Node3D:
    var root := Node3D.new()
    var amber := StandardMaterial3D.new()
    amber.albedo_color = Color(0.91, 0.64, 0.24)
    amber.emission_enabled = true
    amber.emission = Color(0.91, 0.64, 0.24) * 0.4
    var pole := MeshInstance3D.new()
    var pc := CylinderMesh.new()
    pc.top_radius = 0.03
    pc.bottom_radius = 0.03
    pc.height = 2.0
    pole.mesh = pc
    pole.position = Vector3(0.0, 1.0, 0.0)
    pole.material_override = amber
    root.add_child(pole)
    var flag := MeshInstance3D.new()
    var fb := BoxMesh.new()
    fb.size = Vector3(0.6, 0.35, 0.02)
    flag.mesh = fb
    flag.position = Vector3(0.3, 1.8, 0.0)
    flag.material_override = amber
    root.add_child(flag)
    var ring := MeshInstance3D.new()
    var tm := TorusMesh.new()
    tm.inner_radius = 0.7
    tm.outer_radius = 0.8
    ring.mesh = tm
    ring.position = Vector3(0.0, 0.05, 0.0)
    ring.material_override = amber
    root.add_child(ring)
    return root
