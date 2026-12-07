# Depth sensor modelled as a grid of rays from the mast head, plus a camera
# terrain classifier: every hit point gets a terrain class and a confidence.
# The classifier is realistic, not perfect: it confuses sand and soil (more
# with range), sees gravel as soil, cannot see soft sand under a crust (it
# looks like SOIL), and its confidence falls with range. Scenarios degrade it
# (lowconf: low confidence and more confusion; percept: sand reported as
# bedrock, depth dropouts). Points are godot coordinates with 1 cm range noise.
extends Node3D

const Proto = preload("res://scripts/protocol.gd")
const T = preload("res://scripts/terrain.gd")

const H_RAYS := 48
const V_RAYS := 24
const H_FOV := deg_to_rad(100.0)
const EL_MIN := deg_to_rad(-40.0)
const EL_MAX := deg_to_rad(8.0)
const RANGE_M := 15.0
const NOISE_M := 0.01

var terrain
var conf_scale := 1.0          # multiplies the confidence
var confusion := 1.0           # multiplies the confusion rate
var fault_sand_bedrock := 0.0  # fraction of sand points reported as confident bedrock
var dropout := 0.0             # fraction of rays that return nothing

# Hazard cameras (Hazcams), as on Curiosity and Perseverance: wide-angle
# stereo pairs low on the front and rear of the chassis, looking down at the
# ground next to the wheels, which the mast camera cannot see (its view
# reaches the ground only ~1.7 m ahead). Body-frame mounts, rays per camera.
const HAZ_MOUNTS := [Vector3(0.58, 0.52, 0.0), Vector3(-0.58, 0.52, 0.0)]
const HAZ_H_RAYS := 28
const HAZ_V_RAYS := 9
const HAZ_H_FOV := deg_to_rad(140.0)
const HAZ_EL_MIN := deg_to_rad(-80.0)
const HAZ_EL_MAX := deg_to_rad(-20.0)
const HAZ_RANGE_M := 4.0

var _dirs := PackedVector3Array()  # sensor-local unit vectors (+X forward, -Z left)
var _haz_dirs := PackedVector3Array()  # body-frame unit vectors, front camera
var _rng := RandomNumberGenerator.new()
var _sector := -1                  # columns of a dropout sector this scan


func _ready() -> void:
    _rng.seed = 4242
    for j in V_RAYS:
        var el := lerpf(EL_MIN, EL_MAX, float(j) / (V_RAYS - 1))
        for i in H_RAYS:
            var az := lerpf(-H_FOV * 0.5, H_FOV * 0.5, float(i) / (H_RAYS - 1))
            _dirs.append(Vector3(cos(el) * cos(az), sin(el), -cos(el) * sin(az)))
    for j in HAZ_V_RAYS:
        var el := lerpf(HAZ_EL_MIN, HAZ_EL_MAX, float(j) / (HAZ_V_RAYS - 1))
        for i in HAZ_H_RAYS:
            var az := lerpf(-HAZ_H_FOV * 0.5, HAZ_H_FOV * 0.5, float(i) / (HAZ_H_RAYS - 1))
            _haz_dirs.append(Vector3(cos(el) * cos(az), sin(el), -cos(el) * sin(az)))


func configure(params: Dictionary) -> void:
    conf_scale = params.get("conf_scale", 1.0)
    confusion = params.get("confusion", 1.0)
    fault_sand_bedrock = params.get("fault_sand_bedrock", 0.0)
    dropout = params.get("dropout", 0.0)


# Call from _physics_process only. Returns {points, terrain, conf}: the mast
# camera's points, then (if body_xf is given) the front and rear Hazcams'.
func scan(sensor_xf: Transform3D, body_xf = null) -> Dictionary:
    var pts := PackedVector3Array()
    var cls := PackedByteArray()
    var conf := PackedByteArray()
    var space := get_world_3d().direct_space_state
    var q := PhysicsRayQueryParameters3D.new()
    var origin := sensor_xf.origin
    var ground_body = terrain.body if terrain else null
    # Depth dropouts: random rays, and now and then a dead sector (dust, glare).
    _sector = -1
    if dropout > 0.0 and _rng.randf() < dropout * 2.0:
        _sector = _rng.randi_range(0, H_RAYS - 8)
    for k in _dirs.size():
        if dropout > 0.0:
            if _rng.randf() < dropout:
                continue
            var col := k % H_RAYS
            if _sector >= 0 and col >= _sector and col < _sector + 8:
                continue
        var d := _dirs[k]
        var dir := sensor_xf.basis * d
        q.from = origin
        q.to = origin + dir * RANGE_M
        var hit := space.intersect_ray(q)
        if hit.is_empty():
            continue
        var p: Vector3 = hit["position"]
        var rng_m := origin.distance_to(p)
        var truth := Proto.TERRAIN_ROCK
        if ground_body != null and hit["collider"] == ground_body:
            truth = _class_of(terrain.material_at(p.x, p.z))
        var c := _classify(truth, rng_m)
        pts.append(p + dir * _rng.randfn(0.0, NOISE_M))
        cls.append(c.x)
        conf.append(c.y)
    if body_xf != null:
        for cam in 2:
            var o: Vector3 = body_xf * HAZ_MOUNTS[cam]
            var flip := Basis(Vector3.UP, PI) if cam == 1 else Basis()
            for d in _haz_dirs:
                if dropout > 0.0 and _rng.randf() < dropout:
                    continue
                var dir: Vector3 = body_xf.basis * (flip * d)
                q.from = o
                q.to = o + dir * HAZ_RANGE_M
                var hit := space.intersect_ray(q)
                if hit.is_empty():
                    continue
                var p: Vector3 = hit["position"]
                var truth := Proto.TERRAIN_ROCK
                if ground_body != null and hit["collider"] == ground_body:
                    truth = _class_of(terrain.material_at(p.x, p.z))
                var c := _classify(truth, o.distance_to(p))
                pts.append(p + dir * _rng.randfn(0.0, NOISE_M))
                cls.append(c.x)
                conf.append(c.y)
    return {"points": pts, "terrain": cls, "conf": conf}


static func _class_of(m: int) -> int:
    match m:
        T.MAT_BEDROCK: return Proto.TERRAIN_BEDROCK
        T.MAT_SAND: return Proto.TERRAIN_SAND
        T.MAT_GRAVEL: return Proto.TERRAIN_GRAVEL
    return Proto.TERRAIN_SOIL   # soil, and crust: soft sand under it is invisible


# (class, confidence 0..255) as the classifier reports it.
func _classify(truth: int, range_m: float) -> Vector2i:
    var base := clampf(1.0 - range_m / 18.0, 0.2, 1.0) * conf_scale
    var out := truth
    if truth == Proto.TERRAIN_SAND and fault_sand_bedrock > 0.0 and _rng.randf() < fault_sand_bedrock:
        # Classifier fault: wrong and sure of itself.
        return Vector2i(Proto.TERRAIN_BEDROCK, clampi(int(_rng.randf_range(0.75, 0.95) * 255.0), 0, 255))
    var p_conf := (0.05 + 0.12 * clampf(range_m / RANGE_M, 0.0, 1.0)) * confusion
    if _rng.randf() < p_conf:
        match truth:
            Proto.TERRAIN_SAND: out = Proto.TERRAIN_SOIL
            Proto.TERRAIN_SOIL: out = Proto.TERRAIN_SAND
            Proto.TERRAIN_GRAVEL: out = Proto.TERRAIN_SOIL
            Proto.TERRAIN_BEDROCK: out = Proto.TERRAIN_SOIL if _rng.randf() < 0.7 else Proto.TERRAIN_ROCK
            Proto.TERRAIN_ROCK: out = Proto.TERRAIN_BEDROCK
        base *= 0.7     # confused points tend to be the less certain ones
    var c := clampf(base + _rng.randfn(0.0, 0.06), 0.02, 1.0)
    return Vector2i(out, int(c * 255.0))
