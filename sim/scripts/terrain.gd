# Procedural terrain: seeded height field with craters, a mesh, and a collider
# that the depth sensor's rays hit.
extends Node3D

const SIZE_M := 64.0
const RES_M := 0.5
const START_FLAT_R := 3.0

var n := 0            # vertices per side
var half := SIZE_M * 0.5
var heights := PackedFloat32Array()

var _mesh_instance: MeshInstance3D
var _body: StaticBody3D


func generate(world_seed: int) -> void:
    n = int(SIZE_M / RES_M) + 1
    heights.resize(n * n)

    var base := FastNoiseLite.new()
    base.seed = world_seed
    base.noise_type = FastNoiseLite.TYPE_SIMPLEX_SMOOTH
    base.frequency = 0.035
    base.fractal_octaves = 4
    var detail := FastNoiseLite.new()
    detail.seed = world_seed + 101
    detail.frequency = 0.4

    # Craters: (centre x, centre z, radius, depth). Steep walls exercise the slope check.
    var rng := RandomNumberGenerator.new()
    rng.seed = world_seed * 7919 + 13
    var craters: Array[Vector4] = []
    for i in 6:
        var c := Vector2(rng.randf_range(-26.0, 26.0), rng.randf_range(-26.0, 26.0))
        if c.length() < 8.0:
            continue
        craters.append(Vector4(c.x, c.y, rng.randf_range(2.5, 5.0), rng.randf_range(0.8, 1.6)))

    var h0 := base.get_noise_2d(0.0, 0.0) * 1.8
    for iz in n:
        for ix in n:
            var x := -half + ix * RES_M
            var z := -half + iz * RES_M
            var h := base.get_noise_2d(x, z) * 1.8 + detail.get_noise_2d(x, z) * 0.06
            for cr in craters:
                var d := Vector2(x, z).distance_to(Vector2(cr.x, cr.y)) / cr.z
                h += cr.w * (-exp(-d * d * 1.8) + 0.35 * exp(-pow((d - 1.0) * 3.0, 2.0)))
            # Keep the start area flat so every run begins on level ground.
            var k := smoothstep(START_FLAT_R, START_FLAT_R + 3.0, Vector2(x, z).length())
            heights[iz * n + ix] = lerpf(h0, h, k)

    _build_mesh()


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


func inside(x: float, z: float, margin: float) -> bool:
    return absf(x) < half - margin and absf(z) < half - margin


func _h(ix: int, iz: int) -> float:
    return heights[clampi(iz, 0, n - 1) * n + clampi(ix, 0, n - 1)]


func _build_mesh() -> void:
    if _mesh_instance:
        _mesh_instance.queue_free()
    if _body:
        _body.queue_free()

    var color_noise := FastNoiseLite.new()
    color_noise.frequency = 0.15
    var st := SurfaceTool.new()
    st.begin(Mesh.PRIMITIVE_TRIANGLES)
    for iz in n:
        for ix in n:
            var h := _h(ix, iz)
            var nx := -(_h(ix + 1, iz) - _h(ix - 1, iz)) / (2.0 * RES_M)
            var nz := -(_h(ix, iz + 1) - _h(ix, iz - 1)) / (2.0 * RES_M)
            var normal := Vector3(nx, 1.0, nz).normalized()
            var slope := 1.0 - normal.y
            var x := -half + ix * RES_M
            var z := -half + iz * RES_M
            var c := Color(0.66, 0.38, 0.22).lerp(Color(0.80, 0.55, 0.36), clampf(h * 0.25 + 0.5, 0.0, 1.0))
            c = c.lerp(Color(0.36, 0.20, 0.13), clampf(slope * 6.0, 0.0, 0.8))
            c = c.lightened(color_noise.get_noise_2d(x, z) * 0.08)
            st.set_color(c)
            st.set_normal(normal)
            st.add_vertex(Vector3(x, h, z))
    for iz in n - 1:
        for ix in n - 1:
            var i0 := iz * n + ix
            st.add_index(i0)
            st.add_index(i0 + 1)
            st.add_index(i0 + n)
            st.add_index(i0 + 1)
            st.add_index(i0 + n + 1)
            st.add_index(i0 + n)
    var mesh := st.commit()

    var mat := StandardMaterial3D.new()
    mat.vertex_color_use_as_albedo = true
    mat.vertex_color_is_srgb = true
    mat.roughness = 1.0
    mat.cull_mode = BaseMaterial3D.CULL_DISABLED
    _mesh_instance = MeshInstance3D.new()
    _mesh_instance.mesh = mesh
    _mesh_instance.material_override = mat
    add_child(_mesh_instance)

    var shape := mesh.create_trimesh_shape()
    shape.backface_collision = true
    var col := CollisionShape3D.new()
    col.shape = shape
    _body = StaticBody3D.new()
    _body.add_child(col)
    add_child(_body)
