# PRUDENCE simulator entry point. Builds the world, steps the rover, and talks
# to the QNX side over TCP. The sim never plans or verifies: it only executes
# whatever motor command QNX sends, like real hardware would.
#
# Command-line options (after "--"):
#   --host=127.0.0.1 --port=5555 --seed=42
#   --screenshot=path.png --shot-after=6   save one frame, for docs and CI
#   --quit-after=10                         exit after N seconds
#   --top-view=1                            start in the top-down camera
#   --freeze-at=12 --freeze-for=3           freeze the depth sensor (fault test)
#   --log=1                                 print a 1 s status line and every event
extends Node3D

const Proto = preload("res://scripts/protocol.gd")
const TerrainScript = preload("res://scripts/terrain.gd")
const RocksScript = preload("res://scripts/rocks.gd")
const RoverScript = preload("res://scripts/rover.gd")
const SensorScript = preload("res://scripts/depth_sensor.gd")
const OverlayScript = preload("res://scripts/overlay.gd")
const HudScript = preload("res://scripts/hud.gd")
const LinkScript = preload("res://scripts/link.gd")
const CameraScript = preload("res://scripts/orbit_camera.gd")

const CMD_TIMEOUT_MS := 200   # sim-side motor driver watchdog
const STATE_EVERY := 2        # physics ticks (100 Hz / 2 = 50 Hz)
const SCAN_EVERY := 10        # 10 Hz
const GOAL_RADIUS := 0.8

var host := "127.0.0.1"
var port := 5555
var world_seed := 42
var screenshot := ""
var shot_after := 6.0
var quit_after := 0.0
var top_view := false
var freeze_at := 0.0
var freeze_for := 3.0
var log_stdout := false

var terrain
var rocks
var rover
var sensor
var overlay
var hud
var link
var cam

var goal := Vector2.ZERO
var manual := false
var sensor_frozen := false
var points_visible := true
var map_visible := true

var _cmd_v := 0.0
var _cmd_w := 0.0
var _cmd_estop := false
var _last_cmd_ms := -100000
var _watchdog := false
var _tick := 0
var _collisions := 0
var _contact_reported := false
var _goal_reported := false
var _pending_click := Vector2(-1, -1)
var _status := {}
var _scan_count := 0
var _start_ms := 0
var _hud_t := 0.0
var _freeze_ms := -1          # when the sensor froze, for the e-stop latency
var _estop_seen := false
var _log_t := 0.0
var _unfreeze_at_ms := 0


func _ready() -> void:
    _parse_args()
    _start_ms = Time.get_ticks_msec()
    _build_environment()

    terrain = TerrainScript.new()
    add_child(terrain)
    rocks = RocksScript.new()
    add_child(rocks)
    overlay = OverlayScript.new()
    overlay.terrain = terrain
    add_child(overlay)
    rover = RoverScript.new()
    rover.terrain = terrain
    rover.rocks = rocks
    add_child(rover)
    sensor = SensorScript.new()
    add_child(sensor)
    hud = HudScript.new()
    add_child(hud)
    link = LinkScript.new()
    link.host = host
    link.port = port
    link.message.connect(_on_message)
    link.connection_changed.connect(_on_connection)
    add_child(link)
    cam = CameraScript.new()
    cam.target = rover
    cam.far = 400.0
    add_child(cam)
    cam.make_current()
    cam.top_down = top_view

    _new_world(world_seed)
    hud.log_event(0, "PRUDENCE sim ready, connecting to %s:%d" % [host, port])


func _parse_args() -> void:
    for a in OS.get_cmdline_user_args():
        var kv := a.trim_prefix("--").split("=", true, 1)
        if kv.size() != 2:
            continue
        match kv[0]:
            "host": host = kv[1]
            "port": port = int(kv[1])
            "seed": world_seed = int(kv[1])
            "screenshot": screenshot = kv[1]
            "shot-after": shot_after = float(kv[1])
            "quit-after": quit_after = float(kv[1])
            "top-view": top_view = kv[1] != "0"
            "freeze-at": freeze_at = float(kv[1])
            "freeze-for": freeze_for = float(kv[1])
            "log": log_stdout = kv[1] != "0"


func _build_environment() -> void:
    var sky_mat := ProceduralSkyMaterial.new()
    sky_mat.sky_top_color = Color(0.50, 0.38, 0.30)
    sky_mat.sky_horizon_color = Color(0.86, 0.66, 0.48)
    sky_mat.ground_bottom_color = Color(0.62, 0.38, 0.24)
    sky_mat.ground_horizon_color = Color(0.80, 0.56, 0.38)
    var sky := Sky.new()
    sky.sky_material = sky_mat
    var env := Environment.new()
    env.background_mode = Environment.BG_SKY
    env.sky = sky
    env.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
    env.ambient_light_color = Color(0.62, 0.52, 0.48)
    env.ambient_light_energy = 0.45
    env.tonemap_mode = Environment.TONE_MAPPER_FILMIC
    env.fog_enabled = false
    env.fog_light_color = Color(0.82, 0.62, 0.45)
    env.fog_density = 0.005
    var we := WorldEnvironment.new()
    we.environment = env
    add_child(we)

    var sun := DirectionalLight3D.new()
    sun.rotation = Vector3(deg_to_rad(-48.0), deg_to_rad(-35.0), 0.0)
    sun.light_color = Color(1.0, 0.93, 0.82)
    sun.light_energy = 1.1
    sun.shadow_enabled = true
    sun.directional_shadow_max_distance = 60.0
    add_child(sun)


func _new_world(s: int) -> void:
    world_seed = s
    terrain.generate(s)
    rocks.generate(s, terrain)
    overlay.clear_all()
    _restart_run()
    _pick_goal(s)
    hud.log_event(0, "world seed %d: %s" % [s, rocks.summary()])
    print("world seed %d: %s" % [s, rocks.summary()])
    if link.connected:
        link.send(Proto.RESET, Proto.reset(s))
        _send_hello()


func _restart_run() -> void:
    rover.reset_pose(0.0, 0.0, 0.0)
    overlay.clear_all()
    _contact_reported = false
    _goal_reported = false
    _cmd_v = 0.0
    _cmd_w = 0.0


func _pick_goal(s: int) -> void:
    var rng := RandomNumberGenerator.new()
    rng.seed = s * 977 + 5
    for i in 200:
        var ang := rng.randf_range(-PI, PI)
        var dist := rng.randf_range(18.0, 26.0)
        var gx := cos(ang) * dist
        var gy := sin(ang) * dist
        if rocks.clearance(gx, -gy, 0.6) > 0.8:
            _set_goal(gx, gy)
            return
    _set_goal(20.0, 0.0)


func _set_goal(x: float, y: float) -> void:
    goal = Vector2(x, y)
    _goal_reported = false
    overlay.set_goal(x, y)
    link.send(Proto.GOAL, Proto.goal(x, y))


func _send_hello() -> void:
    link.send(Proto.HELLO, Proto.hello(world_seed, TerrainScript.SIZE_M))
    link.send(Proto.GOAL, Proto.goal(goal.x, goal.y))


func _on_connection(up: bool) -> void:
    if up:
        hud.log_event(0, "link up %s:%d" % [host, port])
        _send_hello()
    else:
        hud.log_event(2, "link down")
        _last_cmd_ms = -100000


func _on_message(type: int, payload: PackedByteArray) -> void:
    match type:
        Proto.CMD:
            var c := Proto.parse_cmd(payload)
            if c.is_empty():
                hud.log_event(1, "malformed CMD dropped")
                return
            _cmd_v = c["v"]
            _cmd_w = c["omega"]
            _cmd_estop = c["estop"]
            if _cmd_estop and not _estop_seen:
                _estop_seen = true
                if _freeze_ms >= 0:
                    var ms := Time.get_ticks_msec() - _freeze_ms
                    hud.log_event(2, "E-STOP %d ms after sensor freeze" % ms)
                    print("E-STOP %d ms after sensor freeze" % ms)
            elif not _cmd_estop:
                _estop_seen = false
            _last_cmd_ms = Time.get_ticks_msec()
        Proto.PATH:
            var p := Proto.parse_path(payload)
            if not p.is_empty():
                overlay.set_path(p["kind"], p["verdict"], p["points"])
        Proto.STATUS:
            # Several QNX processes report; each owns its own keys.
            _status.merge(Proto.parse_status(payload), true)
        Proto.MAP:
            var t := Proto.parse_map(payload)
            if t.is_empty():
                hud.log_event(1, "malformed MAP dropped")
            else:
                overlay.set_map_tile(t)
        Proto.EVENT:
            var e := Proto.parse_event(payload)
            if not e.is_empty():
                hud.log_event(e["level"], e["text"])
                if log_stdout:
                    print("[%.1f] QNX: %s" % [_elapsed(), e["text"]])
        _:
            hud.log_event(1, "unknown message type %d" % type)


func _unhandled_input(event: InputEvent) -> void:
    if event is InputEventMouseButton and event.pressed and event.button_index == MOUSE_BUTTON_LEFT:
        _pending_click = event.position
    elif event is InputEventKey and event.pressed and not event.echo:
        match event.keycode:
            KEY_R:
                _new_world(randi() % 100000)
            KEY_T:
                _restart_run()
                hud.log_event(0, "run restarted")
            KEY_C:
                cam.top_down = not cam.top_down
            KEY_P:
                points_visible = not points_visible
                overlay.set_points_visible(points_visible)
            KEY_G:
                map_visible = not map_visible
                overlay.set_map_visible(map_visible)
            KEY_H:
                hud.toggle_help()
            KEY_M:
                manual = not manual
                hud.log_event(1, "manual drive %s" % ("ON (bypasses QNX)" if manual else "OFF"))
            KEY_F:
                _set_frozen(not sensor_frozen)
            KEY_L:
                link.drop_for(3.0)
                hud.log_event(2, "FAULT: link dropped for 3 s")


func _physics_process(dt: float) -> void:
    _tick += 1
    if _pending_click.x >= 0.0:
        _handle_click(_pending_click)
        _pending_click = Vector2(-1, -1)

    # Decide what reaches the wheels.
    var v_cmd := 0.0
    var w_cmd := 0.0
    var estop := false
    if manual:
        v_cmd = (1.0 if Input.is_key_pressed(KEY_W) else 0.0) - (0.3 if Input.is_key_pressed(KEY_S) else 0.0)
        w_cmd = (1.0 if Input.is_key_pressed(KEY_A) else 0.0) - (1.0 if Input.is_key_pressed(KEY_D) else 0.0)
        _watchdog = false
    else:
        _watchdog = Time.get_ticks_msec() - _last_cmd_ms > CMD_TIMEOUT_MS
        if not _watchdog:
            v_cmd = _cmd_v
            w_cmd = _cmd_w
            estop = _cmd_estop
    rover.step(dt, v_cmd, w_cmd, estop or _watchdog)
    overlay.add_track_point(rover.global_position)

    if (rover.collided or rover.tipped) and not _contact_reported:
        _contact_reported = true
        _collisions += 1
        var what: String = "COLLISION: " + rocks.describe_nearest(rover.x, -rover.y, RoverScript.BODY_R)
        if rover.tipped:
            what = "TIPPED OVER"
        hud.log_event(2, what)
        print(what, " rover at (%.2f, %.2f) yaw %.1f" % [rover.x, rover.y, rad_to_deg(rover.yaw)])
    var at_goal := Vector2(rover.x, rover.y).distance_to(goal) < GOAL_RADIUS
    if at_goal and not _goal_reported:
        _goal_reported = true
        hud.log_event(0, "goal reached")

    if _tick % STATE_EVERY == 0:
        var flags := 0
        if rover.collided: flags |= Proto.STATE_COLLIDED
        if rover.tipped: flags |= Proto.STATE_TIPPED
        if _watchdog and not manual: flags |= Proto.STATE_SIM_WATCHDOG
        if manual: flags |= Proto.STATE_MANUAL
        if at_goal: flags |= Proto.STATE_GOAL_REACHED
        link.send(Proto.STATE, Proto.state(Time.get_ticks_usec(), rover.world_pos(),
            rover.roll, rover.pitch, rover.yaw, rover.v, rover.omega, flags))

    if _tick % SCAN_EVERY == 0 and not sensor_frozen:
        var pts: PackedVector3Array = sensor.scan(rover.sensor_transform())
        _scan_count += 1
        overlay.set_points(pts)
        link.send(Proto.SCAN, Proto.scan(Time.get_ticks_usec(), rover.x, rover.y, rover.yaw, pts))


func _process(delta: float) -> void:
    _hud_t += delta
    if _hud_t >= 0.1:
        _hud_t = 0.0
        _update_hud()

    var elapsed := _elapsed()
    if freeze_at > 0.0 and elapsed >= freeze_at and not sensor_frozen:
        freeze_at = 0.0
        _set_frozen(true)
        _unfreeze_at_ms = Time.get_ticks_msec() + int(freeze_for * 1000.0)
    if _unfreeze_at_ms > 0 and Time.get_ticks_msec() >= _unfreeze_at_ms:
        _unfreeze_at_ms = 0
        if sensor_frozen:
            _set_frozen(false)
    if log_stdout:
        _log_t += delta
        if _log_t >= 1.0:
            _log_t = 0.0
            print("[%.1f] pose=(%.2f, %.2f) v=%.2f %s nav=%s src=%s supervisor=%s motor=%s collisions=%d" % [
                elapsed, rover.x, rover.y, rover.v,
                "WATCHDOG" if _watchdog else ("ESTOP" if _cmd_estop else "run"),
                _status.get("nav", "-"), _status.get("source", "-"),
                _status.get("supervisor", "-"), _status.get("motor", "-"), _collisions])
    if screenshot != "" and elapsed >= shot_after:
        var path := screenshot
        screenshot = ""
        await RenderingServer.frame_post_draw
        get_viewport().get_texture().get_image().save_png(path)
        print("screenshot saved: ", path)
    if quit_after > 0.0 and elapsed >= quit_after:
        print("quit: link=%s rx=%d tx=%d scans=%d collisions=%d pose=(%.2f, %.2f) goal=(%.1f, %.1f)" % [
            link.connected, link.rx_msgs, link.tx_msgs, _scan_count, _collisions,
            rover.x, rover.y, goal.x, goal.y])
        get_tree().quit()


func _elapsed() -> float:
    return (Time.get_ticks_msec() - _start_ms) / 1000.0


# Sensor-freeze fault: scans stop, state keeps flowing. QNX must notice.
func _set_frozen(on: bool) -> void:
    sensor_frozen = on
    _freeze_ms = Time.get_ticks_msec() if on else -1
    _estop_seen = _cmd_estop
    var text := "FAULT: sensor frozen" if on else "sensor restored"
    hud.log_event(2 if on else 0, text)
    if log_stdout:
        print("[%.1f] %s" % [_elapsed(), text])


func _handle_click(pos: Vector2) -> void:
    var from: Vector3 = cam.project_ray_origin(pos)
    var to: Vector3 = from + cam.project_ray_normal(pos) * 500.0
    var hit := get_world_3d().direct_space_state.intersect_ray(PhysicsRayQueryParameters3D.create(from, to))
    if hit.is_empty():
        return
    var p: Vector3 = hit["position"]
    _set_goal(p.x, -p.z)
    hud.log_event(0, "goal set to (%.1f, %.1f)" % [p.x, -p.z])


func _update_hud() -> void:
    var link_txt := "DOWN"
    if link.is_dropped():
        link_txt = "DROPPED (fault)"
    elif link.connected:
        link_txt = "UP"
    var mode := "MANUAL (dev)" if manual else "QNX"
    hud.set_left("\n".join([
        "PRUDENCE  zero-trust rover on QNX 8.0",
        "link     %s  %s:%d   rx %d  tx %d" % [link_txt, host, port, link.rx_msgs, link.tx_msgs],
        "control  %s" % mode,
        "pose     x %6.2f  y %6.2f  yaw %5.1f deg" % [rover.x, rover.y, rad_to_deg(rover.yaw)],
        "speed    v %5.2f m/s   w %5.2f rad/s" % [rover.v, rover.omega],
        "tilt     roll %4.1f  pitch %4.1f deg" % [rad_to_deg(rover.roll), rad_to_deg(rover.pitch)],
        "goal     (%.1f, %.1f)  dist %.1f m" % [goal.x, goal.y, Vector2(rover.x, rover.y).distance_to(goal)],
        "world    seed %d   collisions %d   scans %d" % [world_seed, _collisions, _scan_count],
    ]))

    var lines: Array[String] = ["QNX STATUS"]
    if _status.is_empty():
        lines.append("(no status yet)")
    for k in _status:
        lines.append("%s  %s" % [k, _status[k]])
    hud.set_right("\n".join(lines))

    if rover.collided:
        hud.set_banner("COLLISION", Color(1, 0.3, 0.3))
    elif rover.tipped:
        hud.set_banner("TIPPED OVER", Color(1, 0.3, 0.3))
    elif _cmd_estop and not manual and not _watchdog:
        hud.set_banner("E-STOP (QNX)", Color(1, 0.3, 0.3))
    elif _watchdog and not manual:
        hud.set_banner("NO COMMAND: WHEELS STOPPED", Color(1, 0.75, 0.25))
    elif _goal_reported:
        hud.set_banner("GOAL REACHED", Color(0.3, 1, 0.45))
    else:
        hud.set_banner("", Color.WHITE)
