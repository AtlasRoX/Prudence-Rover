# Follow camera. Right-drag orbits, wheel zooms, C toggles chase / top-down.
extends Camera3D

var target: Node3D
var top_down := false

var _yaw := deg_to_rad(-135.0)
var _pitch := deg_to_rad(-28.0)
var _dist := 9.0
var _focus := Vector3.ZERO


# Optional start view for screenshots: --cam-dist=4 --cam-yaw=-135 --cam-pitch=-20
func _ready() -> void:
    for a in OS.get_cmdline_user_args():
        var kv := a.trim_prefix("--").split("=", true, 1)
        if kv.size() != 2:
            continue
        match kv[0]:
            "cam-dist": _dist = clampf(float(kv[1]), 1.5, 80.0)
            "cam-yaw": _yaw = deg_to_rad(float(kv[1]))
            "cam-pitch": _pitch = clampf(deg_to_rad(float(kv[1])), deg_to_rad(-85.0), deg_to_rad(-2.0))


func _unhandled_input(event: InputEvent) -> void:
    if event is InputEventMouseMotion and Input.is_mouse_button_pressed(MOUSE_BUTTON_RIGHT):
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
    else:
        var off := Vector3(cos(_pitch) * sin(_yaw), -sin(_pitch), cos(_pitch) * cos(_yaw)) * _dist
        global_position = _focus + off
        look_at(_focus + Vector3(0.0, 0.6, 0.0), Vector3.UP)
