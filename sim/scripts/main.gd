# PRUDENCE simulator entry point. Builds the world, steps the rover, and talks
# to the QNX side over TCP. The sim never plans or verifies: it only executes
# whatever motor command QNX sends, like real hardware would.
#
# Command-line options (after "--"):
#   --host=127.0.0.1 --port=5555 --seed=42
#   --screenshot=path.png --shot-after=6   save one frame, for docs and CI
#   --record=dir --record-from=10 --record-for=12 --record-fps=12
#                                           save JPEG frames, for the README GIF
#   --quit-after=10                         exit after N seconds
#   --top-view=1                            start in the top-down camera
#   --freeze-at=12 --freeze-for=3           freeze the depth sensor (fault test)
#   --log=1                                 print a 1 s status line and every event
#   --chain=1                               after each goal, pick a new one ahead
#   --scenario=demo                         play every demo scene on a timeline
#                                           (needs rover_io -D on QNX)
#   --scenario=<world>                      world type: flat rocky sand dunes narrow
#                                           boulders crater mixed (default) hidden
#                                           lowconf slip percept multi impossible
#                                           lowpower (low battery, dusty panels)
#   --sol-hour=11.0 --battery=0.85 --dust=0.9  power start: local solar time,
#                                           battery charge (fraction of capacity),
#                                           panel output vs clean (scenario defaults)
#   --hud=full                              HUD detail: full (default), compact, clean (video)
#   --map=0 --points=0                      start with the QNX map / scan points hidden (G, P)
#   --sun-elev=30 --sun-az=-35              sun position for the lighting, degrees (video shots)
#   --rover-model=primitive                 draw the built-in rover, not the NASA model
#   --timelapse=1                           sol clock and energy run N times faster
#                                           while parked (> 2 s); driving is real time
#   --export-worlds=<dir> --export-from=<seed> --export-count=<n>
#                                           write world_<seed>.bin files for AI
#                                           training and quit (see _export_worlds)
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
const PowerScript = preload("res://scripts/power.gd")

const CMD_TIMEOUT_MS := 200   # sim-side motor driver watchdog
const STATE_EVERY := 2        # physics ticks (100 Hz / 2 = 50 Hz)
const SCAN_EVERY := 10        # 10 Hz
const GOAL_RADIUS := 0.8
const POWER_EVERY_S := 1.0    # SIM_POWER rate

var host := "127.0.0.1"
var port := 5555
var world_seed := 42
var screenshot := ""
var shot_after := 6.0
var record_dir := ""            # --record: frame folder (docs GIF)
var record_from := 0.0
var record_for := 10.0
var record_fps := 12.0
var _rec_t := 0.0
var _rec_n := 0
var quit_after := 0.0
var top_view := false
var freeze_at := 0.0
var freeze_for := 3.0
var log_stdout := false
var chain_goals := false
var scenario := ""
var quit_on_goal := false     # soak runs: print RESULT and quit at the first goal
var start_ai_mode := ""       # soak runs: AI mode to request once the link is up
var send_orbital := true      # send the orbital map after HELLO (--orbital=0: plan blind)
var export_dir := ""
var export_from := 1
var export_count := 1
# Power start values from the command line; NAN / 0 = scenario default.
var arg_sol_hour := NAN
var arg_battery := NAN
var arg_dust := NAN
var arg_timelapse := 0
var arg_hud := ""              # clean, compact or full (default)
var arg_sun_elev := 30.0       # sun height above the horizon, degrees
var arg_sun_az := -35.0        # sun direction (light yaw), degrees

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
var _env: Environment
var hud
var link
var cam
var power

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
# Path efficiency to the first goal: distance driven against the straight
# line (a lower bound; obstacles can make the best real path longer).
var _path_m := 0.0
var _straight_m := -1.0
var _last_xy := Vector2.ZERO
var _jit_win_max := 0         # worst ctl_jit_win_us after the first 5 s
var _quit_at_ms := 0
var _embedded := false
var _belly := false
var _fail_reported := false
var _conf_avg := -1.0         # mean classifier confidence of the last scan, 0..1
var _perf_frames := 0
var _perf_frame_s := 0.0
var _perf_phys_us := 0
var _perf_phys_n := 0
var _perf_phys_max_us := 0
var _power_t := 0.0


func _ready() -> void:
    _parse_args()
    _start_ms = Time.get_ticks_msec()
    if export_dir != "":
        _export_worlds()
        get_tree().quit()
        return
    _fit_window()
    _build_environment()

    terrain = TerrainScript.new()
    add_child(terrain)
    rocks = RocksScript.new()
    add_child(rocks)
    overlay = OverlayScript.new()
    overlay.terrain = terrain
    add_child(overlay)
    overlay.set_map_visible(map_visible)
    overlay.set_points_visible(points_visible)
    rover = RoverScript.new()
    rover.terrain = terrain
    rover.rocks = rocks
    add_child(rover)
    sensor = SensorScript.new()
    sensor.terrain = terrain
    add_child(sensor)
    hud = HudScript.new()
    add_child(hud)
    if arg_hud != "":
        hud.set_mode_name(arg_hud)
    link = LinkScript.new()
    link.host = host
    link.port = port
    link.message.connect(_on_message)
    link.connection_changed.connect(_on_connection)
    add_child(link)
    cam = CameraScript.new()
    cam.target = rover
    cam.far = 1500.0
    add_child(cam)
    cam.make_current()
    if top_view:
        cam.top_down = true
    hud.set_view_name(cam.view_name())
    power = PowerScript.new()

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
            "record": record_dir = kv[1]
            "record-from": record_from = float(kv[1])
            "record-for": record_for = float(kv[1])
            "record-fps": record_fps = maxf(1.0, float(kv[1]))
            "quit-after": quit_after = float(kv[1])
            "top-view": top_view = kv[1] != "0"
            "freeze-at": freeze_at = float(kv[1])
            "freeze-for": freeze_for = float(kv[1])
            "log": log_stdout = kv[1] != "0"
            "chain": chain_goals = kv[1] != "0"
            "scenario":
                scenario = kv[1]
                if scenario == "demo":
                    chain_goals = true
            "export-worlds": export_dir = kv[1]
            "export-from": export_from = int(kv[1])
            "export-count": export_count = int(kv[1])
            "quit-on-goal": quit_on_goal = kv[1] != "0"
            "ai-mode": start_ai_mode = kv[1]
            "orbital": send_orbital = kv[1] != "0"
            "sol-hour": arg_sol_hour = float(kv[1])
            "battery": arg_battery = float(kv[1])
            "dust": arg_dust = float(kv[1])
            "timelapse": arg_timelapse = int(kv[1])
            "hud": arg_hud = kv[1]
            "sun-elev": arg_sun_elev = clampf(float(kv[1]), 3.0, 89.0)
            "sun-az": arg_sun_az = float(kv[1])
            "map": map_visible = kv[1] != "0"
            "points": points_visible = kv[1] != "0"


# Far and high views: wider lines and thinner dust haze, so the routes stay
# readable from the top view as from close up.
func _view_aids() -> void:
    if cam == null or rover == null:
        return
    var d: float = cam.global_position.distance_to(rover.global_position)
    var k := clampf(d / 9.0, 1.0, 6.0)   # 1 at the normal 9 m view distance
    overlay.set_line_scale(k)
    var h: float = cam.global_position.y - rover.global_position.y
    var f := clampf((h - 6.0) / 14.0, 0.0, 1.0)
    _env.fog_density = lerpf(0.0042, 0.0010, f)
    _env.fog_height_density = lerpf(0.04, 0.0, f)


# The window is 1600 x 900; on a smaller screen it would open partly off
# screen and cut the HUD. Shrink it to the usable screen area (16:9 kept).
# Screenshot runs keep the full size, so saved images match.
func _fit_window() -> void:
    if DisplayServer.get_name() == "headless" or screenshot != "" or record_dir != "":
        return
    var scr := DisplayServer.window_get_current_screen()
    var r := DisplayServer.screen_get_usable_rect(scr)
    var w := DisplayServer.window_get_size()
    var room := Vector2i(r.size.x - 16, r.size.y - 48)   # borders and title bar
    if w.x <= room.x and w.y <= room.y:
        return
    var k := minf(float(room.x) / w.x, float(room.y) / w.y)
    var nw := Vector2i(int(w.x * k), int(w.y * k))
    DisplayServer.window_set_size(nw)
    DisplayServer.window_set_position(r.position + (r.size - nw) / 2)


func _build_environment() -> void:
    # Dusty butterscotch Mars sky, paler at the horizon.
    var sky_mat := ProceduralSkyMaterial.new()
    sky_mat.sky_top_color = Color(0.56, 0.42, 0.31)
    sky_mat.sky_horizon_color = Color(0.84, 0.70, 0.56)
    sky_mat.sky_curve = 0.12
    sky_mat.ground_bottom_color = Color(0.55, 0.36, 0.24)
    sky_mat.ground_horizon_color = Color(0.86, 0.68, 0.50)
    sky_mat.sun_angle_max = 8.0
    var sky := Sky.new()
    sky.sky_material = sky_mat
    var env := Environment.new()
    _env = env
    env.background_mode = Environment.BG_SKY
    env.sky = sky
    env.ambient_light_source = Environment.AMBIENT_SOURCE_COLOR
    env.ambient_light_color = Color(0.66, 0.56, 0.48)
    env.ambient_light_energy = 0.45
    # Post-processing. The sim uses the Compatibility renderer (it shares the
    # machine with the QNX VM), so there is no SSAO or volumetric fog: the
    # look comes from tonemapping, glow, grading, layered fog and a vignette
    # (hud.gd).
    # AgX keeps the bright sky and sunlit sand from clipping to flat white.
    env.tonemap_mode = Environment.TONE_MAPPER_AGX
    env.tonemap_exposure = 1.0
    # Soft bloom on the sunlit sky and the overlay lines.
    env.glow_enabled = true
    env.glow_intensity = 0.35
    env.glow_strength = 0.9
    env.glow_bloom = 0.04
    env.glow_hdr_threshold = 0.9
    env.glow_blend_mode = Environment.GLOW_BLEND_MODE_SOFTLIGHT
    # Grade: a little contrast, slightly muted saturation (dusty light).
    env.adjustment_enabled = true
    env.adjustment_brightness = 1.0
    env.adjustment_contrast = 1.12
    env.adjustment_saturation = 0.98
    # Suspended dust: distance haze that swallows the far crater rim, warmer
    # toward the sun, plus a thin ground layer that settles in low terrain.
    env.fog_enabled = true
    env.fog_light_color = Color(0.80, 0.66, 0.52)
    env.fog_light_energy = 1.0
    env.fog_sun_scatter = 0.25
    env.fog_density = 0.0042
    env.fog_sky_affect = 0.35
    env.fog_height = -0.5
    env.fog_height_density = 0.04
    var we := WorldEnvironment.new()
    we.environment = env
    add_child(we)

    var sun := DirectionalLight3D.new()
    # Mid-afternoon sun, low enough for long soft shadows on ripples and ledges.
    # --sun-elev / --sun-az move it (a low sun for video shots); the light is
    # warmer the lower it is. Rendering only: the power model has its own sun.
    sun.rotation = Vector3(deg_to_rad(-arg_sun_elev), deg_to_rad(arg_sun_az), 0.0)
    var low := clampf((30.0 - arg_sun_elev) / 22.0, 0.0, 1.0)
    sun.light_color = Color(1.0, 0.94, 0.86).lerp(Color(1.0, 0.80, 0.58), low)
    sun.light_energy = lerpf(0.95, 1.15, low)
    sun.shadow_enabled = true
    sun.shadow_blur = 1.5
    sun.directional_shadow_max_distance = 45.0
    sun.directional_shadow_mode = DirectionalLight3D.SHADOW_PARALLEL_2_SPLITS
    add_child(sun)


func _world_type() -> String:
    if scenario == "":
        return "mixed"
    if not TerrainScript.SCENARIOS.has(scenario):
        push_warning("unknown scenario '%s', using mixed" % scenario)
        return "mixed"
    return scenario


func _new_world(s: int) -> void:
    world_seed = s
    var t0 := Time.get_ticks_msec()
    terrain.generate(s, _world_type())
    rocks.generate(s, terrain)
    sensor.configure(terrain.params)
    overlay.clear_all()
    _restart_run()
    _pick_goal(s)
    _configure_power()
    var gen_ms := Time.get_ticks_msec() - t0
    hud.log_event(0, "world seed %d (%s): %s" % [s, terrain.scenario, rocks.summary()])
    print("world seed %d scenario %s: %s (generated in %d ms)" % [s, terrain.scenario, rocks.summary(), gen_ms])
    if link.connected:
        link.send(Proto.RESET, Proto.reset(s))
        _send_hello()


func _restart_run() -> void:
    rover.reset_pose(0.0, 0.0, 0.0)
    overlay.clear_all()
    _contact_reported = false
    _fail_reported = false
    _goal_reported = false
    _cmd_v = 0.0
    _cmd_w = 0.0


func _pick_goal(s: int) -> void:
    var g := _choose_goal(s)
    _set_goal(g.x, g.y)


# World-frame goal for a freshly generated world. Pure: also used by the export.
func _choose_goal(s: int) -> Vector2:
    if not is_nan(terrain.goal_fixed.x):
        return terrain.goal_fixed    # impossible: on top of a ledge-ringed mesa
    var rng := RandomNumberGenerator.new()
    rng.seed = s * 977 + 5
    var along_dir: bool = not is_nan(terrain.goal_dir)
    # A goal a rover could stop at: room around it and no crater rim under
    # it. The first 200 tries insist on that; the rest only avoid rocks.
    for i in 400:
        var ang := rng.randf_range(-PI, PI)
        if along_dir:
            # slip / hidden: the scripted hazard lies across this line.
            ang = terrain.goal_dir + rng.randf_range(-0.08, 0.08)
        var dist := rng.randf_range(float(terrain.params.get("goal_dmin", 18.0)),
            float(terrain.params.get("goal_dmax", 26.0)))
        var gx := cos(ang) * dist
        var gy := sin(ang) * dist
        if absf(gx) > TerrainScript.SIZE_M * 0.5 - 3.0 or absf(gy) > TerrainScript.SIZE_M * 0.5 - 3.0:
            continue
        var roomy: bool = rocks.clearance(gx, -gy, 0.6) > 1.2 and _flat_around(gx, gy, 3.0)
        if roomy or (i >= 200 and rocks.clearance(gx, -gy, 0.6) > 0.8):
            return Vector2(gx, gy)
    return Vector2(20.0, 0.0)


func _set_goal(x: float, y: float) -> void:
    goal = Vector2(x, y)
    _goal_reported = false
    overlay.set_goal(x, y)
    link.send(Proto.GOAL, Proto.goal(x, y))


func _send_hello() -> void:
    link.send(Proto.HELLO, Proto.hello(world_seed, TerrainScript.SIZE_M))
    if send_orbital:
        _send_orbital()
    link.send(Proto.GOAL, Proto.goal(goal.x, goal.y))
    _send_power()


# The orbital map, as an orbiter would have made it: 1 m cells, the mean
# height of each cell and its most common terrain type as seen from above.
# No rocks (smaller than a cell), and crusted sand looks like soil. It only
# guides route choice on QNX; what the rover drives on is verified against
# its own sensors.
func _send_orbital() -> void:
    var cell := 1.0
    var w := int(TerrainScript.SIZE_M / cell)
    var x0 := -TerrainScript.SIZE_M * 0.5
    var z_cm := PackedInt32Array()
    var terr := PackedByteArray()
    z_cm.resize(w * w)
    terr.resize(w * w)
    for j in w:
        for i in w:
            var cx := x0 + (i + 0.5) * cell
            var cy := x0 + (j + 0.5) * cell
            var hsum := 0.0
            var votes := [0, 0, 0, 0, 0, 0]
            for s in 4:
                var px := cx + (0.25 if s & 1 else -0.25)
                var py := cy + (0.25 if s & 2 else -0.25)
                hsum += terrain.height_at(px, -py)
                votes[_orbital_class(terrain.material_at(px, -py))] += 1
            var best := Proto.TERRAIN_SOIL
            for k in votes.size():
                if votes[k] > votes[best]:
                    best = k
            z_cm[j * w + i] = int(round(hsum / 4.0 * 100.0))
            terr[j * w + i] = best
    link.send(Proto.ORBITAL, Proto.orbital(x0, x0, cell, w, w, z_cm, terr))


static func _orbital_class(m: int) -> int:
    match m:
        TerrainScript.MAT_BEDROCK: return Proto.TERRAIN_BEDROCK
        TerrainScript.MAT_SAND: return Proto.TERRAIN_SAND
        TerrainScript.MAT_GRAVEL: return Proto.TERRAIN_GRAVEL
    return Proto.TERRAIN_SOIL   # soil, and crust: soft sand under it is invisible


# Fresh battery and sol clock for a new world: scenario defaults, then CLI.
func _configure_power() -> void:
    var d: Dictionary = TerrainScript.power_defaults(terrain.scenario)
    power.configure(
        arg_sol_hour if not is_nan(arg_sol_hour) else float(d["sol_hour"]),
        arg_battery if not is_nan(arg_battery) else float(d["battery"]),
        arg_dust if not is_nan(arg_dust) else float(d["dust"]),
        arg_timelapse if arg_timelapse > 0 else int(d["timelapse"]))
    _power_t = 0.0


func _send_power() -> void:
    link.send(Proto.POWER, Proto.power(Time.get_ticks_usec(), power.battery_wh, PowerScript.CAP_WH,
        power.solar_w, power.load_w, power.drive_w, power.sun_elev_deg, power.dust,
        power.sol_hour, power.night_load_w(), power.flags()))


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
                if log_stdout:   # worst control-period error since the last status (docs/metrics chart)
                    print("[%.1f] JIT %d" % [_elapsed(), int(st["ctl_jit_win_us"])])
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
                _new_world(randi() % 100000)   # same world type, new seed
            KEY_T:
                _restart_run()
                hud.log_event(0, "run restarted")
            KEY_C:
                cam.top_down = not cam.top_down
                hud.set_view_name(cam.view_name())
            KEY_V:
                hud.set_view_name(cam.cycle_view(-1 if event.shift_pressed else 1))
            KEY_P:
                points_visible = not points_visible
                overlay.set_points_visible(points_visible)
            KEY_G:
                map_visible = not map_visible
                overlay.set_map_visible(map_visible)
            KEY_H:
                hud.toggle_help()
            KEY_TAB:
                hud.log_event(0, "HUD: %s" % hud.cycle_mode())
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
            KEY_9: _hog_attack()
            KEY_K: _kill_ai()
            KEY_J: hud.toggle_graph()
            KEY_F:
                _set_frozen(not sensor_frozen)
            KEY_L:
                link.drop_for(3.0)
                hud.log_event(2, "FAULT: link dropped for 3 s")


func _physics_process(dt: float) -> void:
    if rover == null:
        return   # world export: nothing to simulate
    var t_us := Time.get_ticks_usec()
    _physics_body(dt)
    var used := Time.get_ticks_usec() - t_us
    _perf_phys_us += used
    _perf_phys_n += 1
    if _elapsed() > 3.0:
        _perf_phys_max_us = maxi(_perf_phys_max_us, used)


func _physics_body(dt: float) -> void:
    _tick += 1
    var xy := Vector2(rover.x, rover.y)
    if _straight_m < 0.0:
        _straight_m = xy.distance_to(goal)
        _last_xy = xy
    elif _goal_time < 0.0:
        _path_m += xy.distance_to(_last_xy)
    _last_xy = xy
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
    if power.brownout:
        v_cmd = 0.0   # battery empty: no current for the wheel motors
        w_cmd = 0.0
    rover.step(dt, v_cmd, w_cmd, estop or _watchdog)
    if power.step(dt, rover, not sensor_frozen):
        hud.log_event(2, "BROWNOUT: battery empty")
        print("[%.1f] BROWNOUT: battery empty (%.1f Wh, sol %.2f h)" % [_elapsed(), power.battery_wh, power.sol_hour])
    _power_t += dt
    if _power_t >= POWER_EVERY_S:
        _power_t -= POWER_EVERY_S
        _send_power()
    overlay.add_track_point(rover.global_position)
    if absf(rover.v_wheel) > 0.01:
        var ruts: Array = rover.rut_points()
        overlay.add_ruts(ruts[0], ruts[1])
    for e in rover.events:
        hud.log_event(1, "SIM: " + e)
        if log_stdout:
            print("[%.1f] SIM %s" % [_elapsed(), e])
    rover.events.clear()

    # collisions = rock / body contacts, steps, wheel drops and tip-overs.
    # Embedded and high-centred are reported on their own.
    if (rover.collided or rover.tipped) and not _contact_reported:
        _contact_reported = true
        _collisions += 1
        var what: String = "COLLISION: " + rocks.describe_nearest(rover.x, -rover.y, RoverScript.BODY_R)
        if rover.fail_reason != "rock contact" and rover.fail_reason != "":
            what = "COLLISION: " + rover.fail_reason
        if rover.tipped:
            what = "TIPPED OVER"
        hud.log_event(2, what)
        print(what, " rover at (%.2f, %.2f) yaw %.1f" % [rover.x, rover.y, rad_to_deg(rover.yaw)])
    if (rover.embedded or rover.belly) and not _fail_reported:
        _fail_reported = true
        _embedded = _embedded or rover.embedded
        _belly = _belly or rover.belly
        hud.log_event(2, rover.fail_reason)
        print(rover.fail_reason, " rover at (%.2f, %.2f) yaw %.1f" % [rover.x, rover.y, rad_to_deg(rover.yaw)])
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
        if rover.embedded: flags |= Proto.STATE_EMBEDDED
        if rover.belly: flags |= Proto.STATE_BELLY
        link.send(Proto.STATE, Proto.state(Time.get_ticks_usec(), rover.world_pos(),
            rover.roll, rover.pitch, rover.yaw, rover.v, rover.omega, rover.v_wheel, flags))

    if _tick % SCAN_EVERY == 0 and not sensor_frozen:
        var sc: Dictionary = sensor.scan(rover.sensor_transform(), rover.global_transform)
        var pts: PackedVector3Array = sc["points"]
        var cls: PackedByteArray = sc["terrain"]
        var conf: PackedByteArray = sc["conf"]
        _scan_count += 1
        var csum := 0
        for c in conf:
            csum += c
        _conf_avg = csum / 255.0 / conf.size() if conf.size() > 0 else -1.0
        overlay.set_points(pts, cls)
        link.send(Proto.SCAN, Proto.scan(Time.get_ticks_usec(), rover.x, rover.y, rover.yaw, pts, cls, conf))


func _process(delta: float) -> void:
    if export_dir != "":
        return
    if _elapsed() > 3.0:
        _perf_frames += 1
        _perf_frame_s += delta
    _hud_t += delta
    if _hud_t >= 0.1:
        _hud_t = 0.0
        _update_hud()
    _view_aids()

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
            print("[%.1f] pose=(%.2f, %.2f) yaw=%.0f v=%.2f cmd=(%.2f, %.2f) %s nav=%s src=%s plan=%s supervisor=%s motor=%s collisions=%d v_wheel=%.2f slip=%.2f sink=%.3f ground=%s qnx_slip=%s" % [
                elapsed, rover.x, rover.y, rad_to_deg(rover.yaw), rover.v, _cmd_v, _cmd_w,
                "WATCHDOG" if _watchdog else ("ESTOP" if _cmd_estop else "run"),
                _status.get("nav", "-"), _status.get("source", "-"), _status.get("plan", "-"),
                _status.get("supervisor", "-"), _status.get("motor", "-"), _collisions,
                rover.v_wheel, rover.slip, rover.sinkage, rover.ground, _status.get("slip", "-")])
    if screenshot != "" and elapsed >= shot_after:
        var path := screenshot
        screenshot = ""
        await RenderingServer.frame_post_draw
        get_viewport().get_texture().get_image().save_png(path)
        print("screenshot saved: ", path)
    if record_dir != "" and elapsed >= record_from and elapsed < record_from + record_for:
        _rec_t += delta
        if _rec_n == 0 or _rec_t >= 1.0 / record_fps:
            _rec_t = 0.0
            get_viewport().get_texture().get_image().save_jpg("%s/f_%04d.jpg" % [record_dir, _rec_n], 0.92)
            _rec_n += 1
    var goal_quit := _quit_at_ms > 0 and Time.get_ticks_msec() >= _quit_at_ms
    if goal_quit or (quit_after > 0.0 and elapsed >= quit_after):
        print("quit: link=%s rx=%d tx=%d scans=%d collisions=%d pose=(%.2f, %.2f) goal=(%.1f, %.1f)" % [
            link.connected, link.rx_msgs, link.tx_msgs, _scan_count, _collisions,
            rover.x, rover.y, goal.x, goal.y])
        _print_perf()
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
        _status.get("ctl_over5ms", "-")]
        + " scenario=%s embedded=%d belly=%d wheel_wear=%.1f max_slip=%.2f slip_stops=%s recoveries=%s refused=%d tilt_stops=%s guard_stops=%s" % [
        terrain.scenario if scenario != "demo" else "demo", 1 if _embedded else 0, 1 if _belly else 0,
        rover.wheel_wear, rover.max_slip, _status.get("slip_stops", "-"), _status.get("recoveries", "-"),
        1 if _status.get("nav", "") == "NO SAFE PATH" else 0,
        _status.get("tilt_stops", "-"), _status.get("guard_stops", "-")]
        + " energy_wh=%.2f drive_wh=%.2f solar_wh=%.2f min_soc=%.3f brownout=%d low_power_stops=%s dig_in_stops=%s retraces=%s belly_rejects=%s" % [
        power.used_wh, power.drive_wh, power.solar_wh, power.min_soc, 1 if power.brownouts > 0 else 0,
        _status.get("low_power_stops", "-"), _status.get("dig_in_stops", "-"),
        _status.get("retraces", "-"), _status.get("belly_rejects", "-")]
        + " path_m=%.2f straight_m=%.2f path_eff=%.3f ai_inefficient=%s sink_max=%s qnx_sink_max=%s" % [
        _path_m, _straight_m,
        clampf((_straight_m - GOAL_RADIUS) / _path_m, 0.0, 1.0) if _goal_time >= 0.0 and _path_m > 0.1 else 0.0,
        _status.get("ai_inefficient", "-"), "%.3f" % rover.max_sink, _status.get("sink_max", "-")])


func _print_perf() -> void:
    var fms := 1000.0 * _perf_frame_s / maxi(_perf_frames, 1)
    var pms := 0.001 * _perf_phys_us / maxi(_perf_phys_n, 1)
    print("PERF frames=%d avg_frame_ms=%.2f fps=%.1f avg_physics_ms=%.3f max_physics_ms=%.2f" % [
        _perf_frames, fms, 1000.0 / maxf(fms, 0.001), pms, _perf_phys_max_us / 1000.0])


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


# The AI raises itself to the highest priority it can get and spins on every
# CPU. Back to normal after a second, so the restarted AI does not repeat it.
func _hog_attack() -> void:
    _set_ai_mode("hog")
    get_tree().create_timer(1.0).timeout.connect(func(): _set_ai_mode("normal"))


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
    # Parked (holding or charging): the AI keeps proposing and QNX keeps
    # rejecting, but the banner already says why the rover is not moving.
    # The event log still lists every rejection.
    var parked: bool = _status.get("nav", "") in ["NO SAFE PATH", "LOW POWER"]
    if text.begins_with("AI path REJECTED") and parked:
        return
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
    if log_stdout:
        print("[%.1f] goal set by click to (%.1f, %.1f)" % [_elapsed(), p.x, -p.z])
    # Path efficiency is measured from here to the new goal.
    _straight_m = -1.0
    _path_m = 0.0


func _s(key: String) -> String:
    return str(_status.get(key, "-"))


# A value QNX sends as -1 when it has none (no route yet): show "-".
func _s_opt(key: String) -> String:
    var v: String = _s(key)
    return "-" if v.begins_with("-") else v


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
        "  TTC stops    %s   slip stops %s   recoveries %s" % [_s("ttc_stops"), _s("slip_stops"), _s("recoveries")],
        "",
        "MOBILITY     QNX estimate          sim truth",
        "  slip       %-6s max %-6s    %4.2f  max %4.2f" % [_s("slip"), _s("slip_max"), rover.slip, rover.max_slip],
        "  terrain    %-20s  %s  conf %s" % [_s("terrain"), rover.ground, "%.2f" % _conf_avg if _conf_avg >= 0.0 else "-"],
        "  speed cap  %s m/s   route risk %s   keep-outs %s" % [_s_opt("speed_cap"), _s_opt("risk"), _s("keepouts")],
        "  routes     %s" % _s("routes"),
        "  why        %s" % _s("route_why"),
        "  sinkage    %s m     %.2f m   wheel wear %.1f   %s" % ["%.3f" % maxf(0.0, float(_s("sink_est"))) if _status.has("sink_est") else "-", rover.sinkage, rover.wheel_wear,
            "EMBEDDED" if rover.embedded else ("HIGH-CENTRED" if rover.belly else "free")],
        "",
        "AI PLANNER  untrusted, uid 1000, no abilities",
        "  mode         %s%s" % [_ai_mode, "" if _ai_mode == "normal" else "  (ATTACK)"],
        "  verified     %d   rejected %d   accepted %s" % [ok, rej, rate],
        "  rate-limited %s" % _s("ai_rate_limited"),
        "  last reject  %s" % _s("last_reject"),
        "",
        "TIMING",
        "  control jitter %s µs" % _s("ctl_jitter_us"),
        "  A* %s ms   verify %s ms   perception %s ms" % [_s("astar_ms"), _s("verify_ms"), _s("perc_ms")],
        "",
    ]
    lines.append_array(_qnx_energy_lines())
    lines.append_array([
        "PROCESSES  restarts",
        "  %s" % _s("restarts"),
        "MAP  %s known, %s integrated" % [_s("map_known"), _s("perception")],
    ])
    return "\n".join(lines)


# Right panel, COMPACT HUD: the values that tell the story, from QNX.
func _dashboard_compact() -> String:
    if _status.is_empty():
        return "QNX  (no status yet)"
    var lines: Array[String] = [
        "QNX 8.0   every decision below is made on QNX",
        "",
        "SAFETY",
        "  supervisor   %s   motor %s" % [_s("supervisor"), _s("motor")],
        "  e-stops      %s" % _s("estops"),
        "NAVIGATION",
        "  state        %s" % _s("nav"),
        "  following    %s" % _s("source"),
        "  routes       %s" % _s("routes"),
        "AI PLANNER  untrusted, uid 1000",
        "  mode         %s%s" % [_ai_mode, "" if _ai_mode == "normal" else "  (ATTACK)"],
        "  accepted     %s   rejected %s" % [_ai_rate(), _s("ai_rejected")],
        "  last reject  %s" % _s("last_reject"),
        "REAL TIME",
        "  jitter       %s µs" % _s("ctl_jitter_us"),
    ]
    if _status.has("soc"):
        lines.append("  energy plan  %s, route %s Wh" % [_s("power_mode"), _s("route_wh")])
    return "\n".join(lines)


func _ai_rate() -> String:
    var ok := int(_status.get("ai_ok", "0"))
    var rej := int(_status.get("ai_rejected", "0"))
    return "%.0f%%" % (100.0 * ok / (ok + rej)) if ok + rej > 0 else "-"


# Bottom strip, CLEAN HUD (video): one line, the essentials.
func _update_strip(link_txt: String, dist: float) -> void:
    var items: Array[String] = ["link %s" % link_txt]
    if not _status.is_empty():
        items.append_array([
            "nav %s" % _s("nav"),
            "following %s" % _s("source"),
            "AI %s, %s accepted" % [_ai_mode, _ai_rate()],
            "jitter %s µs" % _s("ctl_jitter_us"),
        ])
    items.append_array(["goal %.1f m" % dist, "battery %.0f%%" % (100.0 * power.soc())])
    hud.set_strip(items)


# QNX energy planning keys, shown once QNX reports any of them.
func _qnx_energy_lines() -> Array[String]:
    var keys := ["power_mode", "soc", "route_wh", "forecast_wh", "reserve_wh", "low_power_stops",
        "dig_in_stops", "retraces", "belly_rejects", "wear_est"]
    var any := false
    for k in keys:
        any = any or _status.has(k)
    if not any:
        return []
    return [
        "ENERGY (QNX plan)",
        "  mode         %s   soc %s" % [_s("power_mode"), _s("soc")],
        "  route %s Wh   forecast %s Wh   reserve %s Wh" % [_s("route_wh"), _s("forecast_wh"), _s("reserve_wh")],
        "  low-power stops %s   dig-in stops %s   retraces %s" % [_s("low_power_stops"), _s("dig_in_stops"), _s("retraces")],
        "  belly rejects %s   wear est %s" % [_s("belly_rejects"), _s("wear_est")],
        "",
    ]


func _update_hud() -> void:
    var link_txt := "DOWN"
    if link.is_dropped():
        link_txt = "DROPPED (fault)"
    elif link.connected:
        link_txt = "UP"
    var mode := "MANUAL (dev)" if manual else "QNX"
    var dist := Vector2(rover.x, rover.y).distance_to(goal)
    if hud.mode == HudScript.Mode.CLEAN:
        _update_strip(link_txt, dist)
    elif hud.mode == HudScript.Mode.COMPACT:
        hud.set_left("\n".join([
            "SIMULATOR  the true rover state (ground truth)",
            "link     %s  %s:%d   control %s" % [link_txt, host, port, mode],
            "drive    %.2f m/s   goal %.1f m   tilt %.0f / %.0f deg" % [
                rover.v, dist, rad_to_deg(rover.roll), rad_to_deg(rover.pitch)],
            "battery  %.0f%%   solar %.0f W   load %.0f W" % [100.0 * power.soc(), power.solar_w, power.load_w],
            "world    seed %d (%s)   collisions %d" % [world_seed, terrain.scenario, _collisions],
        ]))
        hud.set_right(_dashboard_compact())
    else:
        _update_full_panels(link_txt, mode, dist)
    _update_banner()


func _update_full_panels(link_txt: String, mode: String, dist: float) -> void:
    hud.set_left("\n".join([
        "SIMULATOR  the true rover state (ground truth)",
        "link     %s  %s:%d   rx %d  tx %d" % [link_txt, host, port, link.rx_msgs, link.tx_msgs],
        "control  %s" % mode,
        "pose     x %6.2f  y %6.2f  yaw %5.1f deg" % [rover.x, rover.y, rad_to_deg(rover.yaw)],
        "speed    v %5.2f m/s (wheels %5.2f)   w %5.2f rad/s" % [rover.v, rover.v_wheel, rover.omega],
        "tilt     roll %4.1f  pitch %4.1f deg" % [rad_to_deg(rover.roll), rad_to_deg(rover.pitch)],
        "goal     (%.1f, %.1f)  dist %.1f m" % [goal.x, goal.y, dist],
        "world    seed %d (%s)   collisions %d   scans %d" % [world_seed, terrain.scenario, _collisions, _scan_count],
        "",
    ] + _energy_lines()))

    hud.set_right(_dashboard())


func _update_banner() -> void:
    var nav: String = _status.get("nav", "")
    if power.brownout:
        hud.set_banner("BROWNOUT: BATTERY EMPTY", Color(1, 0.3, 0.3))
    elif rover.collided:
        hud.set_banner("COLLISION", Color(1, 0.3, 0.3))
    elif rover.tipped:
        hud.set_banner("TIPPED OVER", Color(1, 0.3, 0.3))
    elif rover.embedded:
        hud.set_banner("EMBEDDED IN SOFT SAND", Color(1, 0.3, 0.3))
    elif rover.belly:
        hud.set_banner("HIGH-CENTRED", Color(1, 0.3, 0.3))
    elif _cmd_estop and not manual and not _watchdog:
        hud.set_banner("E-STOP (QNX)", Color(1, 0.3, 0.3))
    elif _watchdog and not manual:
        hud.set_banner("NO COMMAND: WHEELS STOPPED", Color(1, 0.75, 0.25))
    elif nav == "NO SAFE PATH":
        hud.set_banner("NO SAFE PATH: HOLDING", Color(1, 0.75, 0.25))
    elif nav == "LOW POWER":
        hud.set_banner("LOW POWER: %s" % str(_status.get("power_mode", "")), Color(1, 0.75, 0.25))
    elif nav == "SLIP STOP" or nav == "RECOVERING" or nav == "TILT STOP" or nav == "DIG-IN STOP":
        hud.set_banner(nav, Color(1, 0.75, 0.25))
    elif _goal_reported:
        hud.set_banner("GOAL REACHED", Color(0.3, 1, 0.45))
    else:
        hud.set_banner("", Color.WHITE)


# Left panel: sim truth of the energy system (what SIM_POWER reports).
func _energy_lines() -> Array[String]:
    var h := int(power.sol_hour)
    var m := int((power.sol_hour - h) * 60.0)
    var tags: Array[String] = []
    if power.heaters:
        tags.append("HEATERS")
    if power.brownout:
        tags.append("BROWNOUT")
    var out: Array[String] = [
        "ENERGY   battery %3.0f%%  %5.1f / %.0f Wh   min %.0f%%" % [
            100.0 * power.soc(), power.battery_wh, PowerScript.CAP_WH, 100.0 * power.min_soc],
        "         solar %5.1f W   load %5.1f W (drive %5.1f W)" % [power.solar_w, power.load_w, power.drive_w],
        "         sol %02d:%02d   sun %5.1f deg   dust %3.0f%%   %s" % [
            h, m, power.sun_elev_deg, 100.0 * power.dust, " ".join(tags) if not tags.is_empty() else "day"],
        "         used %.1f Wh (drive %.2f)   harvested %.1f Wh" % [power.used_wh, power.drive_wh, power.solar_wh],
    ]
    if power.timelapse_active:
        out.append("         TIME-LAPSE x%d (parked)" % power.timelapse)
    elif power.timelapse > 1:
        out.append("         time-lapse x%d when parked" % power.timelapse)
    return out


# Headless world export for AI training. One file per seed:
#   <dir>/world_<seed>.bin, little-endian:
#     u32  magic 0x44575250 ("PRWD")
#     u32  version 1
#     u32  seed
#     u32  scenario id (index into TerrainScript.SCENARIOS: flat 0, rocky 1,
#          sand 2, dunes 3, narrow 4, boulders 5, crater 6, mixed 7, hidden 8,
#          lowconf 9, slip 10, percept 11, multi 12, impossible 13, demo 14,
#          lowpower 15)
#     f32  size_m (64)
#     f32  res_m (0.25)
#     u32  n, vertices per side (257)
#     f32  heights[n * n]   metres, world z
#     u8   material[n * n]  true material: 1 bedrock, 2 soil, 3 sand,
#                           4 gravel, 6 crust (thin crust over soft sand)
#     u32  rock_count
#     rock_count x { f32 x, f32 y (world frame), f32 radius (horizontal
#                    bound), f32 protrusion (top above ground),
#                    u32 flags (1 sharp, 2 loose) }
#     f32  goal_x, f32 goal_y (world frame)
#   Grid: element [iy * n + ix] is at world x = -size/2 + ix * res,
#   world y = -size/2 + iy * res (godot z = -world y, so rows are flipped
#   relative to the terrain's internal godot-z order).
func _export_worlds() -> void:
    terrain = TerrainScript.new()
    add_child(terrain)
    rocks = RocksScript.new()
    add_child(rocks)
    DirAccess.make_dir_recursive_absolute(export_dir)
    var wt := _world_type()
    for k in export_count:
        var s := export_from + k
        var t0 := Time.get_ticks_msec()
        terrain.generate(s, wt, false)
        rocks.generate(s, terrain, false)
        var g := _choose_goal(s)
        var n: int = terrain.n
        var hs := PackedFloat32Array()
        hs.resize(n * n)
        var mats := PackedByteArray()
        mats.resize(n * n)
        for iy in n:
            var iz := n - 1 - iy
            for ix in n:
                hs[iy * n + ix] = terrain.heights[iz * n + ix]
                mats[iy * n + ix] = terrain.material[iz * n + ix]
        var path := export_dir.path_join("world_%d.bin" % s)
        var f := FileAccess.open(path, FileAccess.WRITE)
        if f == null:
            push_error("cannot write %s" % path)
            return
        f.big_endian = false
        f.store_32(0x44575250)
        f.store_32(1)
        f.store_32(s)
        f.store_32(TerrainScript.scenario_id(wt))
        f.store_float(TerrainScript.SIZE_M)
        f.store_float(TerrainScript.RES_M)
        f.store_32(n)
        f.store_buffer(hs.to_byte_array())
        f.store_buffer(mats)
        var nr: int = rocks.centers.size()
        f.store_32(nr)
        for i in nr:
            var c: Vector3 = rocks.centers[i]
            f.store_float(c.x)
            f.store_float(-c.z)
            f.store_float(rocks.radii[i])
            f.store_float(rocks.protrusion[i])
            f.store_32(rocks.flags[i])
        f.store_float(g.x)
        f.store_float(g.y)
        var size := f.get_position()
        f.close()
        print("exported %s: scenario %s, %d rocks, goal (%.1f, %.1f), %d bytes, %d ms" % [
            path, wt, nr, g.x, g.y, size, Time.get_ticks_msec() - t0])
