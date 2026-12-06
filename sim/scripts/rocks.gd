# Seeded rocks: noise-deformed, flat-shaded meshes with convex colliders.
extends Node3D

const COUNT := 70
const KEEP_OUT_R := 3.5  # no rocks around the start position
const CLIMB_H := 0.20    # wheels (r 0.17 m, rocker-bogie) climb anything lower

var centers := PackedVector3Array()  # godot coordinates
var radii := PackedFloat32Array()    # horizontal bounding radius, metres
var protrusion := PackedFloat32Array()  # rock top above the ground, metres


func generate(world_seed: int, terrain) -> void:
    for c in get_children():
        c.queue_free()
    centers.clear()
    radii.clear()
    protrusion.clear()

    var rng := RandomNumberGenerator.new()
    rng.seed = world_seed * 31 + 7
    var mat := StandardMaterial3D.new()
    mat.albedo_color = Color(0.32, 0.25, 0.22)
    mat.roughness = 1.0

    var placed := 0
    var tries := 0
    while placed < COUNT and tries < COUNT * 20:
        tries += 1
        var x := rng.randf_range(-29.0, 29.0)
        var z := rng.randf_range(-29.0, 29.0)
        if Vector2(x, z).length() < KEEP_OUT_R:
            continue
        # Bimodal on purpose: pebbles the wheels climb (stick out < 0.2 m),
        # and steep-sided rocks that must be avoided (stick out >= ~0.25 m).
        var pebble := rng.randf() < 0.55
        var r := rng.randf_range(0.12, 0.2) if pebble else lerpf(0.45, 1.1, pow(rng.randf(), 1.5))
        var squash := rng.randf_range(0.5, 0.8) if pebble else rng.randf_range(0.7, 1.0)
        var bury := 0.25 if pebble else 0.15
        var mesh := _rock_mesh(rng, r, squash)
        var bound := 0.0
        var top := 0.0
        for v in mesh.surface_get_arrays(0)[Mesh.ARRAY_VERTEX]:
            bound = maxf(bound, Vector2(v.x, v.z).length())
            top = maxf(top, v.y)
        var ground: float = terrain.height_at(x, z)
        var pos := Vector3(x, ground - bury * r, z)

        var mi := MeshInstance3D.new()
        mi.mesh = mesh
        mi.material_override = mat
        mi.rotation.y = rng.randf_range(0.0, TAU)
        var body := StaticBody3D.new()
        var col := CollisionShape3D.new()
        col.shape = mesh.create_convex_shape(true, false)
        body.add_child(col)
        body.position = pos
        body.rotation.y = mi.rotation.y
        mi.position = pos
        add_child(mi)
        add_child(body)

        centers.append(pos)
        radii.append(bound)
        protrusion.append(pos.y + top - ground)
        placed += 1


# Smallest horizontal gap between a circle at godot (x, z) and any rock
# that the wheels cannot climb.
func clearance(x: float, z: float, r: float) -> float:
    var best := INF
    for i in centers.size():
        if protrusion[i] < CLIMB_H:
            continue
        var c := centers[i]
        best = minf(best, Vector2(x - c.x, z - c.z).length() - radii[i] - r)
    return best


func summary() -> String:
    var big := 0
    var lo_big := INF
    var hi_small := 0.0
    for h in protrusion:
        if h >= CLIMB_H:
            big += 1
            lo_big = minf(lo_big, h)
        else:
            hi_small = maxf(hi_small, h)
    return "%d rocks (lowest %.2f m), %d pebbles (highest %.2f m)" % [big, lo_big, protrusion.size() - big, hi_small]


# Description of the closest climb-proof rock, for collision reports.
func describe_nearest(x: float, z: float, r: float) -> String:
    var best := INF
    var bi := -1
    for i in centers.size():
        if protrusion[i] < CLIMB_H:
            continue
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


func _rock_mesh(rng: RandomNumberGenerator, r: float, squash: float) -> ArrayMesh:
    var sphere := SphereMesh.new()
    sphere.radius = 1.0
    sphere.height = 2.0
    sphere.radial_segments = 12
    sphere.rings = 7
    var arr := sphere.get_mesh_arrays()
    var verts: PackedVector3Array = arr[Mesh.ARRAY_VERTEX]
    var noise := FastNoiseLite.new()
    noise.seed = rng.randi()
    noise.frequency = 0.9
    var stretch := rng.randf_range(0.8, 1.25)
    for i in verts.size():
        var v := verts[i]
        var d := 1.0 + 0.3 * noise.get_noise_3dv(v * 1.7)
        verts[i] = Vector3(v.x * d * r * stretch, v.y * d * r * squash, v.z * d * r)
    arr[Mesh.ARRAY_VERTEX] = verts
    arr[Mesh.ARRAY_NORMAL] = null
    arr[Mesh.ARRAY_TANGENT] = null
    var raw := ArrayMesh.new()
    raw.add_surface_from_arrays(Mesh.PRIMITIVE_TRIANGLES, arr)

    # Flat shading reads as rock.
    var st := SurfaceTool.new()
    st.create_from(raw, 0)
    st.deindex()
    st.generate_normals()
    return st.commit()
