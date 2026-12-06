# Depth sensor modelled as a grid of rays from the mast head.
# Returns hit points in godot coordinates, with 1 cm range noise.
extends Node3D

const H_RAYS := 48
const V_RAYS := 24
const H_FOV := deg_to_rad(100.0)
const EL_MIN := deg_to_rad(-40.0)
const EL_MAX := deg_to_rad(8.0)
const RANGE_M := 15.0
const NOISE_M := 0.01

var _dirs := PackedVector3Array()  # sensor-local unit vectors (+X forward, -Z left)
var _rng := RandomNumberGenerator.new()


func _ready() -> void:
    _rng.seed = 4242
    for j in V_RAYS:
        var el := lerpf(EL_MIN, EL_MAX, float(j) / (V_RAYS - 1))
        for i in H_RAYS:
            var az := lerpf(-H_FOV * 0.5, H_FOV * 0.5, float(i) / (H_RAYS - 1))
            _dirs.append(Vector3(cos(el) * cos(az), sin(el), -cos(el) * sin(az)))


# Call from _physics_process only.
func scan(sensor_xf: Transform3D) -> PackedVector3Array:
    var pts := PackedVector3Array()
    var space := get_world_3d().direct_space_state
    var q := PhysicsRayQueryParameters3D.new()
    var origin := sensor_xf.origin
    for d in _dirs:
        var dir := sensor_xf.basis * d
        q.from = origin
        q.to = origin + dir * RANGE_M
        var hit := space.intersect_ray(q)
        if hit.is_empty():
            continue
        var p: Vector3 = hit["position"]
        pts.append(p + dir * _rng.randfn(0.0, NOISE_M))
    return pts
