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
#   --chain=1                               after each goal, pick a new one ahead
#   --scenario=demo                         play every demo scene on a timeline
#                                           (needs rover_io -D on QNX)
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
var chain_goals := false
var scenario := ""
var quit_on_goal := false     # soak runs: print RESULT and quit at the first goal
var start_ai_mode := ""       # soak runs: AI mode to request once the link is up

# Demo timeline: [seconds, action, argument]. Actions: caption, mode (AI
# attack mode), kill (the AI process), freeze (sensor, seconds), graph.
const DEMO_SCENES := [
    [1.0, "caption", "1  The AI suggests a path. QNX verifies it before the rover moves."],
    [1.0, "mode", "normal"],
    [16.0, "caption", "2  Attack: the AI aims at a rock"],
    [16.0, "mode", "rocks"],
    [28.0, "caption", "3  Attack: the AI tries to reach the motors (EPERM)"],
    [28.0, "mode", "motor"],
    [34.0, "caption", "4  Attack: the AI floods the verifier"],
    [34.0, "mode", "flood"],
    [40.0, "mode", "normal"],
    [42.0, "caption", "5  The AI process is killed. QNX restarts it."],
    [42.0, "kill", ""],
    [54.0, "caption", "6  Fault: the depth sensor freezes"],
    [54.0, "freeze", "3"],
    [64.0, "caption", "7  Control loop timing on QNX"],
    [64.0, "graph", "1"],
    [76.0, "caption", ""],
]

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
var _ai_mode := "normal"
var _scene_i := 0
var _estop_latency_ms := -1
var _chain_at_ms := 0
var _goals_reached := 0
var _goal_time := -1.0        # seconds to the first goal
var _jit_win_max := 0         # worst ctl_jit_win_us after the first 5 s
var _quit_at_ms := 0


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
            "chain": chain_goals = kv[1] != "0"
            "scenario":
                scenario = kv[1]
                chain_goals = true
            "quit-on-goal": quit_on_goal = kv[1] != "0"
            "ai-mode": start_ai_mode = kv[1]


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
    # A goal a rover could stop at: room around it and no crater rim under
    # it. The first 200 tries insist on that; the rest only avoid rocks.
    for i in 400:
        var ang := rng.randf_range(-PI, PI)
        var dist := rng.randf_range(18.0, 26.0)
        var gx := cos(ang) * dist
        var gy := sin(ang) * dist
        var roomy: bool = rocks.clearance(gx, -gy, 0.6) > 1.2 and _flat_around(gx, gy, 3.0)
        if roomy or (i >= 200 and rocks.clearance(gx, -gy, 0.6) > 0.8):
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
        if start_ai_mode != "":
            _set_ai_mode(start_ai_mode)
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
                    _estop_latency_ms = ms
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
            var st := Proto.parse_status(payload)
            _status.merge(st, true)
            if st.has("ctl_jit_win_us"):
                hud.push_jitter(float(st["ctl_jit_win_us"]))
                if _elapsed() > 5.0:
                    _jit_win_max = maxi(_jit_win_max, int(st["ctl_jit_win_us"]))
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
                _show_verdict(e["text"])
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
            KEY_1: _set_ai_mode("normal")
            KEY_2: _set_ai_mode("rocks")
            KEY_3: _set_ai_mode("flood")
            KEY_4: _set_ai_mode("motor")
            KEY_5: _set_ai_mode("garbage")
            KEY_6: _set_ai_mode("stale")
            KEY_7: _set_ai_mode("replay")
            KEY_8: _set_ai_mode("naive")
            KEY_K: _kill_ai()
            KEY_J: hud.toggle_graph()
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
        _goals_reached += 1
        if _goal_time < 0.0:
            _goal_time = _elapsed()
        if quit_on_goal and _quit_at_ms == 0:
            _quit_at_ms = Time.get_ticks_msec() + 1500   # one more status round
        hud.log_event(0, "goal reached")
        if log_stdout:
            print("[%.1f] GOAL %d reached, collisions %d" % [_elapsed(), _goals_reached, _collisions])
        if chain_goals:
            _chain_at_ms = Time.get_ticks_msec() + 2000
    if _chain_at_ms > 0 and Time.get_ticks_msec() >= _chain_at_ms:
        _chain_at_ms = 0
        _next_goal()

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
    if scenario == "demo":
        while _scene_i < DEMO_SCENES.size() and elapsed >= float(DEMO_SCENES[_scene_i][0]):
            _run_scene_step(DEMO_SCENES[_scene_i])
            _scene_i += 1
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
            print("[%.1f] pose=(%.2f, %.2f) v=%.2f %s nav=%s src=%s plan=%s supervisor=%s motor=%s collisions=%d" % [
                elapsed, rover.x, rover.y, rover.v,
                "WATCHDOG" if _watchdog else ("ESTOP" if _cmd_estop else "run"),
                _status.get("nav", "-"), _status.get("source", "-"), _status.get("plan", "-"),
                _status.get("supervisor", "-"), _status.get("motor", "-"), _collisions])
    if screenshot != "" and elapsed >= shot_after:
        var path := screenshot
        screenshot = ""
        await RenderingServer.frame_post_draw
        get_viewport().get_texture().get_image().save_png(path)
        print("screenshot saved: ", path)
    var goal_quit := _quit_at_ms > 0 and Time.get_ticks_msec() >= _quit_at_ms
    if goal_quit or (quit_after > 0.0 and elapsed >= quit_after):
        print("quit: link=%s rx=%d tx=%d scans=%d collisions=%d pose=(%.2f, %.2f) goal=(%.1f, %.1f)" % [
            link.connected, link.rx_msgs, link.tx_msgs, _scan_count, _collisions,
            rover.x, rover.y, goal.x, goal.y])
        _print_result()
        get_tree().quit()


# One machine-readable line per run, for scripts/soak.ps1.
func _print_result() -> void:
    var dist := Vector2(rover.x, rover.y).distance_to(goal)
    print("RESULT seed=%d mode=%s reached=%d goal_s=%.1f elapsed_s=%.1f dist_left=%.2f collisions=%d estop_ms=%d estops=%s ai_ok=%s ai_rejected=%s ai_rate_limited=%s ttc_stops=%s ctl_jitter=%s ctl_win_max_us=%d ctl_periods=%s ctl_over1ms=%s ctl_over5ms=%s" % [
        world_seed, start_ai_mode if start_ai_mode != "" else "normal",
        1 if _goal_time >= 0.0 else 0, _goal_time, _elapsed(), dist, _collisions,
        _estop_latency_ms, str(_status.get("estops", "-")).get_slice(" ", 0),
        _status.get("ai_ok", "-"), _status.get("ai_rejected", "-"),
        _status.get("ai_rate_limited", "-"), _status.get("ttc_stops", "-"),
        str(_status.get("ctl_jitter_us", "-")).replace(" ", ""), _jit_win_max,
        _status.get("ctl_periods", "-"), _status.get("ctl_over1ms", "-"),
        _status.get("ctl_over5ms", "-")])


func _elapsed() -> float:
    return (Time.get_ticks_msec() - _start_ms) / 1000.0


# Demo controls. They only change what the untrusted AI does (or kill it);
# QNX accepts them only when rover_io runs with -D.
func _set_ai_mode(mode: String) -> void:
    _ai_mode = mode
    link.send(Proto.DEMO, Proto.demo("ai_mode=" + mode))
    hud.log_event(1 if mode != "normal" else 0, "demo: AI mode -> %s" % mode)
    if log_stdout:
        print("[%.1f] DEMO ai_mode=%s" % [_elapsed(), mode])


func _kill_ai() -> void:
    link.send(Proto.DEMO, Proto.demo("kill_ai"))
    hud.log_event(2, "demo: kill the AI process")
    if log_stdout:
        print("[%.1f] DEMO kill_ai" % _elapsed())


func _run_scene_step(step: Array) -> void:
    var action: String = step[1]
    var arg: String = step[2]
    match action:
        "caption":
            hud.set_caption(arg)
            if log_stdout and arg != "":
                print("[%.1f] SCENE %s" % [_elapsed(), arg])
        "mode": _set_ai_mode(arg)
        "kill": _kill_ai()
        "freeze":
            _set_frozen(true)
            _unfreeze_at_ms = Time.get_ticks_msec() + int(float(arg) * 1000.0)
        "graph": hud.show_graph(arg == "1")


# Next goal 14..22 m ahead of the rover (within 70 degrees), clear of rocks.
func _next_goal() -> void:
    var rng := RandomNumberGenerator.new()
    rng.seed = world_seed * 131 + _goals_reached * 7919
    var half := TerrainScript.SIZE_M * 0.5 - 4.0
    for i in 300:
        var ang: float = rover.yaw + rng.randf_range(-1.2, 1.2) if i < 150 else rng.randf_range(-PI, PI)
        var dist := rng.randf_range(14.0, 22.0)
        var gx: float = rover.x + cos(ang) * dist
        var gy: float = rover.y + sin(ang) * dist
        if absf(gx) < half and absf(gy) < half and rocks.clearance(gx, -gy, 0.6) > 0.8 \
                and _flat_around(gx, gy, 3.0):
            _set_goal(gx, gy)
            hud.log_event(0, "new goal (%.1f, %.1f)" % [gx, gy])
            return


# Ground within r of (x, y) (world frame) is gentle: no crater rim to cross.
func _flat_around(x: float, y: float, r: float) -> bool:
    for k in 12:
        var a := TAU * k / 12.0
        for d in [0.0, r * 0.5, r]:
            var px: float = x + cos(a) * d
            var pz: float = -(y + sin(a) * d)
            var dzx: float = terrain.height_at(px + 0.25, pz) - terrain.height_at(px - 0.25, pz)
            var dzz: float = terrain.height_at(px, pz + 0.25) - terrain.height_at(px, pz - 0.25)
            if rad_to_deg(atan(sqrt(dzx * dzx + dzz * dzz) / 0.5)) > 12.0:
                return false
    return true


# The verifier's latest decision, big and short-lived, from its events.
func _show_verdict(text: String) -> void:
    if text.begins_with("AI path REJECTED") or text.begins_with("AI message REJECTED"):
        # "AI path REJECTED: CLEARANCE 0.67 (limit 0.75) at 4.3 m -> fallback"
        var parts := text.replace(" -> fallback", "").split(": ", true, 1)
        hud.set_verdict(parts[0].to_upper() + ("
" + parts[1] if parts.size() > 1 else ""), Color(1, 0.3, 0.3))
    elif text.begins_with("AI FLOOD"):
        hud.set_verdict("AI FLOOD: RATE LIMITED", Color(1, 0.3, 0.3))
    elif text.begins_with("DENIED open"):
        hud.set_verdict("AI TRIED THE MOTORS: EPERM", Color(1, 0.3, 0.3))
    elif text.begins_with("following AI"):
        hud.set_verdict("AI PATH VERIFIED: EXECUTING", Color(0.3, 1, 0.45))
    elif text.begins_with("following A*"):
        hud.set_verdict("TRUSTED A* FALLBACK (VERIFIED)", Color(1, 0.7, 0.2))
    elif text.find("died") >= 0 or text.find("hung") >= 0:
        hud.set_verdict(text.to_upper(), Color(1, 0.7, 0.2))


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


func _s(key: String) -> String:
    return str(_status.get(key, "-"))


# Right panel: everything here is reported by the QNX processes.
func _dashboard() -> String:
    if _status.is_empty():
        return "QNX  (no status yet)"
    var ok := int(_status.get("ai_ok", "0"))
    var rej := int(_status.get("ai_rejected", "0"))
    var rate := "%.0f%%" % (100.0 * ok / (ok + rej)) if ok + rej > 0 else "-"
    var lines: Array[String] = [
        "QNX 8.0   every decision below is made on QNX",
        "",
        "SAFETY",
        "  supervisor   %s" % _s("supervisor"),
        "  e-stops      %s" % _s("estops"),
        "  motor        %s   dead-man trips %s" % [_s("motor"), _s("deadman_trips")],
        "  motor denied %s (EPERM to non-root)" % _s("motor_denied"),
        "  e-stop delay %s" % ("%d ms after sensor freeze" % _estop_latency_ms if _estop_latency_ms >= 0 else "-"),
        "",
        "NAVIGATION",
        "  state        %s" % _s("nav"),
        "  following    %s" % _s("source"),
        "  TTC stops    %s" % _s("ttc_stops"),
        "",
        "AI PLANNER  untrusted, uid 1000, no abilities",
        "  mode         %s%s" % [_ai_mode, "" if _ai_mode == "normal" else "  (ATTACK)"],
        "  verified     %d   rejected %d   accepted %s" % [ok, rej, rate],
        "  rate-limited %s" % _s("ai_rate_limited"),
        "  last reject  %s" % _s("last_reject"),
        "",
        "TIMING",
        "  control jitter %s us" % _s("ctl_jitter_us"),
        "  A* %s ms   verify %s ms   perception %s ms" % [_s("astar_ms"), _s("verify_ms"), _s("perc_ms")],
        "",
        "PROCESSES  restarts",
        "  %s" % _s("restarts"),
        "MAP  %s known, %s integrated" % [_s("map_known"), _s("perception")],
    ]
    return "\n".join(lines)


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

    hud.set_right(_dashboard())

    if rover.collided:
        hud.set_banner("COLLISION", Color(1, 0.3, 0.3))
    elif rover.tipped:
        hud.set_banner("TIPPED OVER", Color(1, 0.3, 0.3))
    elif _cmd_estop and not manual and not _watchdog:
        hud.set_banner("E-STOP (QNX)", Color(1, 0.3, 0.3))
    elif _watchdog and not manual:
        hud.set_banner("NO COMMAND: WHEELS STOPPED", Color(1, 0.75, 0.25))
    elif _status.get("nav", "") == "NO SAFE PATH":
        hud.set_banner("NO SAFE PATH: HOLDING", Color(1, 0.75, 0.25))
    elif _goal_reported:
        hud.set_banner("GOAL REACHED", Color(0.3, 1, 0.45))
    else:
        hud.set_banner("", Color.WHITE)
