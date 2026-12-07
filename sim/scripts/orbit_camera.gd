# Follow camera: one rover, seen from every useful angle.
#   V / Shift+V step through the views; C jumps to the top view and back.
#     chase      behind the rover, looking where it goes
#     side       beside it: wheels, tilt, sinkage
#     front      ahead of it, looking back at it
#     driver     a nav camera just ahead of the body: the ground the rover meets
#     overhead   steep, from above and behind, turning with the rover
#     top        straight down, north up: the QNX map, the routes, the track
#     cinematic  a slow, gently rising and falling circle
#     free       right-drag orbits, wheel zooms
#   Every change glides instead of cutting, and no view dips into the ground.
#   Right-dragging in any view switches to free from where the camera is.
extends Camera3D

enum View { CHASE, SIDE, FRONT, DRIVER, OVERHEAD, TOP, CINEMATIC, FREE }
const VIEW_NAMES := ["chase", "side", "front", "driver", "overhead", "top", "cinematic", "free"]
const GROUND_CLEAR := 0.6     # minimum height above the terrain, metres
const GLIDE := 5.0            # 1/s: how fast the camera moves to a new view

var target: Node3D
var view := View.FREE
## Old interface (main.gd, --top-view): true shows the top view, false
## returns to the view before it.
var top_down: bool:
    get:
        return view == View.TOP
    set(on):
        if on and view != View.TOP:
            _before_top = view
            view = View.TOP
        elif not on and view == View.TOP:
            view = _before_top

var _yaw := deg_to_rad(-135.0)
var _pitch := deg_to_rad(-28.0)
var _dist := 9.0
var _focus := Vector3.ZERO
var _look := Vector3.ZERO
var _before_top := View.FREE
var _started := false
var _t := 0.0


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


func view_name() -> String:
    return VIEW_NAMES[view]


# Next (step 1) or previous (step -1) view; returns its name.
func cycle_view(step := 1) -> String:
    view = posmod(view + step, VIEW_NAMES.size()) as View
    if view == View.FREE:
        _take_over()
    return VIEW_NAMES[view]


func _unhandled_input(event: InputEvent) -> void:
    if event is InputEventMouseMotion and Input.is_mouse_button_pressed(MOUSE_BUTTON_RIGHT):
        if view != View.FREE:
            _take_over()
            view = View.FREE
        _yaw -= event.relative.x * 0.006
        _pitch = clampf(_pitch - event.relative.y * 0.006, deg_to_rad(-85.0), deg_to_rad(-5.0))
    elif event is InputEventMouseButton and event.pressed:
        if event.button_index == MOUSE_BUTTON_WHEEL_UP:
            _dist = maxf(3.0, _dist * 0.9)
        elif event.button_index == MOUSE_BUTTON_WHEEL_DOWN:
            _dist = minf(80.0, _dist * 1.1)


# Free view starts where the camera is now, so taking the mouse never jumps.
func _take_over() -> void:
    var off := global_position - _focus
    var d := off.length()
    if d < 0.5:
        return
    _dist = clampf(d, 3.0, 80.0)
    _pitch = clampf(-asin(clampf(off.y / d, -1.0, 1.0)), deg_to_rad(-85.0), deg_to_rad(-5.0))
    _yaw = atan2(off.x, off.z)


func _process(delta: float) -> void:
    if target == null:
        return
    _t += delta
    _focus = _focus.lerp(target.global_position, clampf(delta * 4.0, 0.0, 1.0))
    # Rover heading: world yaw, world y = -godot z, so forward in godot is
    # (cos h, 0, -sin h). The orbit offset is (cos p sin Y, -sin p, cos p cos Y).
    var h: float = target.get("yaw") if target.get("yaw") != null else 0.0
    var fwd := Vector3(cos(h), 0.0, -sin(h))
    var k := clampf(delta * 1.5, 0.0, 1.0)
    var eye: Vector3
    var look := _focus + Vector3(0.0, 0.6, 0.0)
    match view:
        View.CHASE:
            _yaw = lerp_angle(_yaw, atan2(-cos(h), sin(h)), k)
            _pitch = lerpf(_pitch, deg_to_rad(-16.0), k)
            eye = _orbit()
            look = _focus + fwd * 2.0 + Vector3(0.0, 0.5, 0.0)
        View.SIDE:
            _yaw = lerp_angle(_yaw, atan2(-sin(h), -cos(h)), k)
            _pitch = lerpf(_pitch, deg_to_rad(-8.0), k)
            eye = _orbit(0.7)
            look = _focus + Vector3(0.0, 0.35, 0.0)
        View.FRONT:
            _yaw = lerp_angle(_yaw, atan2(cos(h), -sin(h)), k)
            _pitch = lerpf(_pitch, deg_to_rad(-12.0), k)
            eye = _orbit(0.75)
        View.DRIVER:
            # Ahead of the body, so neither model's mast is in the way.
            eye = _focus + fwd * 1.0 + Vector3(0.0, 0.85, 0.0)
            look = _focus + fwd * 9.0 + Vector3(0.0, 0.1, 0.0)
        View.OVERHEAD:
            eye = _focus - fwd * _dist * 0.45 + Vector3(0.0, _dist * 1.25, 0.0)
            look = _focus + fwd * 1.5
        View.TOP:
            # Low enough to read the rover and its routes; the wheel zooms.
            eye = _focus + Vector3(0.0, clampf(_dist * 2.2, 10.0, 70.0), 0.01)
            look = _focus
        View.CINEMATIC:
            _yaw += delta * 0.12
            _pitch = lerpf(_pitch, deg_to_rad(-14.0 - 8.0 * sin(_t * 0.2)), k)
            eye = _orbit(1.0 + 0.15 * sin(_t * 0.13))
        _:
            eye = _orbit()
    if view != View.TOP and view != View.DRIVER:
        eye.y = maxf(eye.y, _ground(eye) + GROUND_CLEAR)
    # Glide to the new view. Free view follows the mouse closely; the rest
    # move smoothly. The first frame jumps straight there.
    var g := 1.0 if not _started else 1.0 - exp(-delta * (20.0 if view == View.FREE or view == View.DRIVER else GLIDE))
    _started = true
    global_position = global_position.lerp(eye, g)
    _look = _look.lerp(look, g) if _look != Vector3.ZERO else look
    var dir := (_look - global_position).normalized()
    var up := Vector3.FORWARD if view == View.TOP else Vector3.UP
    if absf(dir.dot(up)) > 0.995:
        up = Vector3.FORWARD if up == Vector3.UP else Vector3.UP
    if dir.length() > 0.0:
        look_at(global_position + dir, up)


func _orbit(scale := 1.0) -> Vector3:
    return _focus + Vector3(cos(_pitch) * sin(_yaw), -sin(_pitch), cos(_pitch) * cos(_yaw)) * _dist * scale


func _ground(p: Vector3) -> float:
    var terr = target.get("terrain")
    if terr == null:
        return -INF
    return terr.height_at(p.x, p.z)
