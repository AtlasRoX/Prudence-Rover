# PRUDENCE rover: a six-wheel body built from primitives, driven as a
# unicycle (v, omega) with acceleration limits, posed on the terrain.
# Local frame: +X forward, +Y up, -Z left. Origin = ground contact centre.
extends Node3D

const Proto = preload("res://scripts/protocol.gd")

const V_MAX := 1.0          # m/s
const V_REVERSE := 0.3      # m/s
const W_MAX := 1.2          # rad/s
const A_MAX := 0.8          # m/s^2
const ALPHA_MAX := 2.5      # rad/s^2
const ESTOP_DECEL := 3.0    # m/s^2
const HALF_LEN := 0.45      # wheel base / 2
const HALF_TRACK := 0.48    # track / 2
const BODY_R := 0.6         # collision radius against rocks
const TIP_LIMIT := deg_to_rad(34.0)
const SENSOR_LOCAL := Vector3(0.42, 1.32, 0.0)

# State in the world frame (x east, y north, yaw CCW from east).
var x := 0.0
var y := 0.0
var z := 0.0
var yaw := 0.0
var roll := 0.0
var pitch := 0.0
var v := 0.0
var omega := 0.0
var collided := false
var tipped := false

var terrain
var rocks

var _wheels: Array[MeshInstance3D] = []


func _ready() -> void:
    _build_model()


func reset_pose(px: float, py: float, pyaw: float) -> void:
    x = px
    y = py
    yaw = pyaw
    v = 0.0
    omega = 0.0
    collided = false
    tipped = false
    _place()


# One physics step. Commands are clamped here, as a motor driver would.
func step(dt: float, v_cmd: float, w_cmd: float, estop: bool) -> void:
    if collided or tipped:
        v = 0.0
        omega = 0.0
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
    v = move_toward(v, v_cmd, acc * dt)
    omega = move_toward(omega, w_cmd, alpha * dt)
    yaw = wrapf(yaw + omega * dt, -PI, PI)
    x += v * cos(yaw) * dt
    y += v * sin(yaw) * dt
    _place()
    _check_contacts()
    for w in _wheels:
        w.rotate_object_local(Vector3.UP, -v * dt / 0.17)


func sensor_transform() -> Transform3D:
    return global_transform * Transform3D(Basis(), SENSOR_LOCAL)


func world_pos() -> Vector3:
    return Vector3(x, y, z)


func _place() -> void:
    if terrain == null:
        return
    var gx := x
    var gz := -y
    var fwd := Vector3(cos(yaw), 0.0, -sin(yaw))
    var left := Vector3(-sin(yaw), 0.0, -cos(yaw))
    var h_f: float = terrain.height_at(gx + fwd.x * HALF_LEN, gz + fwd.z * HALF_LEN)
    var h_b: float = terrain.height_at(gx - fwd.x * HALF_LEN, gz - fwd.z * HALF_LEN)
    var h_l: float = terrain.height_at(gx + left.x * HALF_TRACK, gz + left.z * HALF_TRACK)
    var h_r: float = terrain.height_at(gx - left.x * HALF_TRACK, gz - left.z * HALF_TRACK)
    var h_c: float = terrain.height_at(gx, gz)
    pitch = atan2(h_f - h_b, 2.0 * HALF_LEN)
    roll = atan2(h_l - h_r, 2.0 * HALF_TRACK)
    z = maxf((h_f + h_b + h_l + h_r) * 0.25, h_c)

    var f3 := (fwd * cos(pitch) + Vector3.UP * sin(pitch)).normalized()
    var l3 := (left * cos(roll) + Vector3.UP * sin(roll)).normalized()
    var up := f3.cross(l3).normalized()
    l3 = up.cross(f3).normalized()
    transform = Transform3D(Basis(f3, up, -l3), Vector3(gx, z, gz))


func _check_contacts() -> void:
    if terrain and not terrain.inside(x, -y, 1.0):
        collided = true
    if rocks and rocks.clearance(x, -y, BODY_R) < 0.0:
        collided = true
    if absf(roll) > TIP_LIMIT or absf(pitch) > TIP_LIMIT:
        tipped = true


func _build_model() -> void:
    var white := _mat(Color(0.86, 0.86, 0.82), 0.6)
    var dark := _mat(Color(0.12, 0.12, 0.13), 0.9)
    var amber := _mat(Color(0.91, 0.64, 0.24), 0.5)
    var panel := _mat(Color(0.10, 0.16, 0.32), 0.3)
    var lens := _mat(Color(0.05, 0.05, 0.06), 0.1)

    _box(Vector3(1.1, 0.24, 0.72), Vector3(0.0, 0.48, 0.0), white)        # chassis
    _box(Vector3(1.12, 0.05, 0.74), Vector3(0.0, 0.38, 0.0), amber)       # belly stripe
    _box(Vector3(0.95, 0.03, 0.9), Vector3(-0.05, 0.62, 0.0), panel)      # solar deck
    _box(Vector3(0.3, 0.12, 0.3), Vector3(-0.32, 0.69, 0.22), white)      # RTG-style box

    # Rocker arms and six wheels.
    for side in [-1.0, 1.0]:
        var zs: float = side * HALF_TRACK
        _box(Vector3(1.0, 0.06, 0.05), Vector3(0.0, 0.3, zs * 0.86), dark)
        for wx in [HALF_LEN, 0.0, -HALF_LEN]:
            var w := MeshInstance3D.new()
            var cyl := CylinderMesh.new()
            cyl.top_radius = 0.17
            cyl.bottom_radius = 0.17
            cyl.height = 0.13
            cyl.radial_segments = 16
            w.mesh = cyl
            w.material_override = dark
            w.position = Vector3(wx, 0.17, zs)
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

    # Mast with the depth sensor head.
    var mast := MeshInstance3D.new()
    var mcyl := CylinderMesh.new()
    mcyl.top_radius = 0.035
    mcyl.bottom_radius = 0.045
    mcyl.height = 0.7
    mast.mesh = mcyl
    mast.material_override = white
    mast.position = Vector3(0.38, 0.95, 0.0)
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
    ant.position = Vector3(-0.4, 0.95, -0.3)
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
