# Screen overlay: link and rover state, the QNX dashboard, event log, banners,
# the AI verdict line, a scene caption, a control-jitter graph and the legend.
# Layout is computed every frame from the viewport size.
extends CanvasLayer

const LOG_LINES := 9
const MARGIN := 16.0
const LEVEL_COLORS := [Color(0.85, 0.9, 0.95), Color(1.0, 0.75, 0.25), Color(1.0, 0.35, 0.35)]
const VERDICT_SECONDS := 2.5


# Control-loop timing on QNX: the worst period error in each 0.5 s window.
class JitterGraph extends Control:
    const SAMPLES := 120          # 60 s of history
    var values: Array[float] = [] # microseconds
    var font: Font

    func push(us: float) -> void:
        values.append(us)
        if values.size() > SAMPLES:
            values.pop_front()
        queue_redraw()

    func _draw() -> void:
        var r := Rect2(Vector2.ZERO, size)
        draw_rect(r, Color(0.05, 0.06, 0.08, 0.72))
        var top := 2000.0   # 2 ms full scale, grows if needed
        for v in values:
            top = maxf(top, v * 1.15)
        var plot := Rect2(8, 22, size.x - 16, size.y - 30)
        # 1 ms grid line: the control period is 10 ms, so 1 ms is 10 %.
        var y1 := plot.end.y - plot.size.y * 1000.0 / top
        draw_line(Vector2(plot.position.x, y1), Vector2(plot.end.x, y1), Color(1, 1, 1, 0.18), 1.0)
        draw_string(font, Vector2(plot.end.x - 40, y1 - 3), "1 ms", HORIZONTAL_ALIGNMENT_LEFT, -1, 11, Color(1, 1, 1, 0.5))
        var last := values[-1] if not values.is_empty() else 0.0
        var peak := 0.0
        for v in values:
            peak = maxf(peak, v)
        draw_string(font, Vector2(8, 15), "QNX control loop jitter (100 Hz)   now %.2f ms   peak %.2f ms" % [last / 1000.0, peak / 1000.0],
            HORIZONTAL_ALIGNMENT_LEFT, -1, 12, Color(0.92, 0.94, 0.96))
        if values.size() < 2:
            return
        var pts := PackedVector2Array()
        for i in values.size():
            var x := plot.position.x + plot.size.x * float(i + SAMPLES - values.size()) / float(SAMPLES - 1)
            var y := plot.end.y - plot.size.y * clampf(values[i] / top, 0.0, 1.0)
            pts.append(Vector2(x, y))
        draw_polyline(pts, Color(0.35, 0.85, 1.0), 2.0, true)


var _left: Label
var _right: Label
var _log: RichTextLabel
var _banner: Label
var _verdict: Label
var _caption: Label
var _help: Label
var _graph: JitterGraph
var _log_lines: Array[String] = []
var _font: SystemFont
var _verdict_t := 0.0


func _ready() -> void:
    _font = SystemFont.new()
    _font.font_names = PackedStringArray(["Consolas", "DejaVu Sans Mono", "monospace"])

    _left = _label(15)
    _right = _label(13)
    _help = _label(13)
    _help.text = "\n".join([
        "LEGEND  green: AI path verified    red: AI path rejected",
        "        amber: trusted A* fallback  white: actual track",
        "        thin yellow / dim red: routes compared (feasible / failed)",
        "        cyan: recovery (reverse in tracks)   red rings: keep-out zones",
        "QNX MAP red: obstacle  orange: too steep  amber: risky soil",
        "        violet: terrain uncertain   faint green: free",
        "POINTS  grey bedrock  red soil  yellow sand  violet gravel  blue rock",
        "",
        "click: set goal   right-drag: orbit   wheel: zoom   C: top view",
        "R: new world   T: restart run   P: point cloud   G: QNX map   H: hide help",
        "AI      1 normal  2 rocks  3 flood  4 escape  5 garbage  6 stale  7 replay  8 naive  9 hog",
        "faults  K: kill AI   F: freeze sensor   L: drop link 3 s   J: jitter graph",
        "dev     M: manual drive (WASD, bypasses QNX)",
    ])

    _log = RichTextLabel.new()
    _log.bbcode_enabled = true
    _log.fit_content = true
    _log.scroll_active = false
    _log.autowrap_mode = TextServer.AUTOWRAP_OFF
    _log.custom_minimum_size = Vector2(760, 0)
    _log.add_theme_font_override("normal_font", _font)
    _log.add_theme_font_size_override("normal_font_size", 14)
    _log.add_theme_stylebox_override("normal", _panel_style())
    add_child(_log)

    _banner = _big_label(34)
    _verdict = _big_label(22)
    _caption = _big_label(20)
    _caption.add_theme_color_override("font_color", Color(0.95, 0.95, 0.95))

    _graph = JitterGraph.new()
    _graph.font = _font
    _graph.custom_minimum_size = Vector2(420, 120)
    _graph.size = Vector2(420, 120)
    _graph.visible = true   # drawn from the start: a first draw later would stall a frame
    add_child(_graph)


func _process(delta: float) -> void:
    var vp := get_viewport().get_visible_rect().size
    _left.position = Vector2(MARGIN, MARGIN)
    _right.position = Vector2(vp.x - _right.size.x - MARGIN, MARGIN)
    _help.position = Vector2(vp.x - _help.size.x - MARGIN, vp.y - _help.size.y - MARGIN)
    _log.visible = not _log_lines.is_empty()
    _log.position = Vector2(MARGIN, vp.y - _log.size.y - MARGIN)
    # Centre the big texts in the gap between the two top panels.
    var cx := (_left.position.x + _left.size.x + _right.position.x) * 0.5
    _caption.position = Vector2(cx - _caption.size.x * 0.5, MARGIN)
    _banner.position = Vector2(cx - _banner.size.x * 0.5, 80.0)
    _verdict.position = Vector2(cx - _verdict.size.x * 0.5, 132.0)
    # Jitter graph on the left, under the rover panel: the right panel is tall.
    _graph.position = Vector2(MARGIN, _left.position.y + _left.size.y + 10.0)
    if _verdict_t > 0.0:
        _verdict_t -= delta
        _verdict.modulate.a = clampf(_verdict_t / 0.6, 0.0, 1.0)


func set_left(text: String) -> void:
    _left.text = text
    _left.reset_size()


func set_right(text: String) -> void:
    _right.text = text
    _right.reset_size()


func set_banner(text: String, col: Color) -> void:
    if _banner.text == text:
        return
    _banner.text = text
    _banner.add_theme_color_override("font_color", col)
    _banner.reset_size()


# A short-lived line under the banner: the verifier's latest decision.
func set_verdict(text: String, col: Color) -> void:
    _verdict.text = text
    _verdict.add_theme_color_override("font_color", col)
    _verdict.reset_size()
    _verdict_t = VERDICT_SECONDS


# What the viewer is looking at (demo scenes); "" hides it.
func set_caption(text: String) -> void:
    _caption.text = text
    _caption.visible = text != ""
    _caption.reset_size()


func push_jitter(us: float) -> void:
    _graph.push(us)


func toggle_graph() -> void:
    _graph.visible = not _graph.visible


func show_graph(on: bool) -> void:
    _graph.visible = on


func toggle_help() -> void:
    _help.visible = not _help.visible


func log_event(level: int, text: String) -> void:
    var c: Color = LEVEL_COLORS[clampi(level, 0, 2)]
    var stamp := Time.get_time_string_from_system()
    _log_lines.append("[color=#%s]%s  %s[/color]" % [c.to_html(false), stamp, text.replace("[", "[lb]")])
    if _log_lines.size() > LOG_LINES:
        _log_lines = _log_lines.slice(_log_lines.size() - LOG_LINES)
    _log.text = "\n".join(_log_lines)
    _log.reset_size()


func _label(size: int) -> Label:
    var l := Label.new()
    l.add_theme_font_override("font", _font)
    l.add_theme_font_size_override("font_size", size)
    l.add_theme_color_override("font_color", Color(0.92, 0.94, 0.96))
    l.add_theme_stylebox_override("normal", _panel_style())
    add_child(l)
    return l


func _big_label(size: int) -> Label:
    var l := Label.new()
    l.add_theme_font_size_override("font_size", size)
    l.add_theme_color_override("font_outline_color", Color(0, 0, 0))
    l.add_theme_constant_override("outline_size", 8)
    l.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
    add_child(l)
    return l


func _panel_style() -> StyleBoxFlat:
    var s := StyleBoxFlat.new()
    s.bg_color = Color(0.05, 0.06, 0.08, 0.72)
    s.set_corner_radius_all(6)
    s.content_margin_left = 10
    s.content_margin_right = 10
    s.content_margin_top = 6
    s.content_margin_bottom = 6
    return s
