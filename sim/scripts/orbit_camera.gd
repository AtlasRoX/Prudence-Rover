# Follow camera with views for different angles on the same run.
#   V cycles: free (right-drag orbits, wheel zooms), chase (behind the rover,
#   looking where it goes), side (beside it, to see wheels, tilt and
#   sinkage), cinematic (a slow circle around it).
#   C toggles the top-down view (the map and the routes) over any of them.
# Dragging with the right mouse button in any view switches to free.
extends Camera3D

enum View { FREE, CHASE, SIDE, CINEMATIC }
const VIEW_NAMES := ["free", "chase", "side", "cinematic"]

var target: Node3D
var top_down := false
var view := View.FREE

var _yaw := deg_to_rad(-135.0)
var _pitch := deg_to_rad(-28.0)
var _dist := 9.0
var _focus := Vector3.ZERO


# Optional start view for screenshots: --cam-dist=4 --cam-yaw=-135 --cam-pitch=-20
# --cam-view=chase
func _ready() -> void:
    for a in OS.get_cmdline_user_args():
        var kv := a.trim_prefix("--").split("=", true, 1)
        if kv.size() != 2:
            continue
        match kv[0]:
            "cam-dist": _dist = clampf(float(kv[1]), 1.5, 80.0)
            "cam-yaw": _yaw = deg_to_rad(float(kv[1]))
            "cam-pitch": _pitch = clampf(deg_to_rad(float(kv[1])), deg_to_rad(-85.0), deg_to_rad(-2.0))
            "cam-view":
                var i := VIEW_NAMES.find(kv[1])
                if i >= 0:
                    view = i as View


func cycle_view() -> String:
    view = ((view + 1) % VIEW_NAMES.size()) as View
    top_down = false
    return VIEW_NAMES[view]


func _unhandled_input(event: InputEvent) -> void:
    if event is InputEventMouseMotion and Input.is_mouse_button_pressed(MOUSE_BUTTON_RIGHT):
        view = View.FREE
        _yaw -= event.relative.x * 0.006
        _pitch = clampf(_pitch - event.relative.y * 0.006, deg_to_rad(-85.0), deg_to_rad(-5.0))
    elif event is InputEventMouseButton and event.pressed:
        if event.button_index == MOUSE_BUTTON_WHEEL_UP:
            _dist = maxf(3.0, _dist * 0.9)
        elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
            _dist = minf(80.0, _dist * 1.1)


func _process(delta: float) -> void:
    if target == null:
        return
    _focus = _focus.lerp(target.global_position, clampf(delta * 4.0, 0.0, 1.0))
    if top_down:
        var h := maxf(_dist * 3.0, 25.0)
        global_position = _focus + Vector3(0.0, h, 0.01)
        look_at(_focus, Vector3.FORWARD)
        return
    # Rover heading: world yaw, world y = -godot z. The orbit offset is
    # (cos p sin Y, -sin p, cos p cos Y), so "behind" is Y = atan2(-cos h, sin h).
    var h: float = target.get("yaw") if target.get("yaw") != null else 0.0
    var k := clampf(delta * 1.5, 0.0, 1.0)
    match view:
        View.CHASE:
            _yaw = lerp_angle(_yaw, atan2(-cos(h), sin(h)), k)
            _pitch = lerpf(_pitch, deg_to_rad(-16.0), k)
        View.SIDE:
            _yaw = lerp_angle(_yaw, atan2(-sin(h), -cos(h)), k)
            _pitch = lerpf(_pitch, deg_to_rad(-8.0), k)
        View.CINEMATIC:
            _yaw += delta * 0.12
            _pitch = lerpf(_pitch, deg_to_rad(-14.0), k)
    var off := Vector3(cos(_pitch) * sin(_yaw), -sin(_pitch), cos(_pitch) * cos(_yaw)) * _dist
    global_position = _focus + off
    look_at(_focus + Vector3(0.0, 0.6, 0.0), Vector3.UP)
