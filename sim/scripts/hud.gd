# Screen overlay: link and rover state, the QNX dashboard, event log, banners,
# the AI verdict line, a scene caption, a control-jitter graph and the legend.
# Layout is computed every frame from the viewport size, so nothing leaves the
# screen: the UI scales up on large windows, the QNX panel shrinks its font
# when the window is short, and the left column (rover panel, jitter graph,
# legend, log) stacks without overlap.
#
# Panel text comes from main.gd as plain lines. A line with no indent that
# starts with a capital word is a section heading; in an indented line the
# key runs up to the first double space. Headings and keys get their own
# colours here, so main.gd needs no markup. State words in values (OK, UP,
# E-STOP, REJECTED, ...) are tinted green, amber or red; the word itself
# always stays, so colour is never the only cue.
extends CanvasLayer

const Overlay = preload("res://scripts/overlay.gd")

# How much the HUD shows (Tab cycles): FULL every value QNX reports (default),
# CLEAN the scene with banners and a one-line status strip (for video),
# COMPACT the key values.
enum Mode { CLEAN, COMPACT, FULL }
const MODE_NAMES := ["clean", "compact", "full"]

const LOG_LINES := 7          # kept; COMPACT shows the last LOG_LINES_COMPACT
const LOG_LINES_COMPACT := 4
const MARGIN := 16.0
const GAP := 10.0
const BASE_H := 900.0         # the layout is designed for a 1600 x 900 window
const LOG_MAX_W := 760.0
const RIGHT_FONT_MAX := 13
const RIGHT_FONT_MIN := 10

const INK := Color(0.937, 0.937, 0.937)      # values
const INK_DIM := Color(0.62, 0.64, 0.67)     # keys
const ACCENT := Color(0.95, 0.58, 0.32)      # section headings (Mars orange)
const TITLE := Color(1.0, 0.80, 0.55)        # panel titles
const PANEL_BG := Color(0.06, 0.065, 0.075, 0.80)
const PANEL_EDGE := Color(1, 1, 1, 0.09)
const GOOD := Color(0.37, 0.83, 0.55)
const WARN := Color(0.94, 0.71, 0.24)
const BAD := Color(1.0, 0.42, 0.42)
const LEVEL_COLORS := [Color(0.85, 0.9, 0.95), WARN, BAD]
# State words tinted in panel values (whole words, case-sensitive).
const GOOD_WORDS := "OK|UP|DRIVING|GOAL REACHED|normal|ok|free|verified"
const WARN_WORDS := "ATTACK|A\\* fallback|fallback|STALE|HOLDING|LOW POWER|SLIP STOP|RECOVERING|TILT STOP|" + \
    "DIG-IN STOP|NO SAFE PATH|DROPPED|MANUAL|HIGH-CENTRED|low|critical|quarantined|WAIT LINK|probation"
const BAD_WORDS := "DOWN|E-STOP|ESTOP|REJECTED|EMBEDDED|COLLISION|TIPPED|FAULT|BROWNOUT|refused"
const VERDICT_SECONDS := 2.5

const HELP_SHORT := [["H", "legend and keys"], ["Tab", "detail"], ["V", "camera: %s"],
    ["1-9", "AI attacks"], ["K F L", "faults"], ["R", "new world"]]
# Legend rows: [label, [[colour, text], ...]]; each entry gets a colour swatch.
# The dashed look of rejected paths is named too, for colour-blind viewers.
const LEGEND := [
    ["paths", [[Overlay.COL_ACCEPTED, "AI path verified"], [Overlay.COL_REJECTED, "AI path rejected (dashed)"]]],
    ["", [[Overlay.COL_FALLBACK, "trusted A* fallback"], [Overlay.COL_TRACK, "actual track"]]],
    ["routes", [[Overlay.COL_ALT_OK, "feasible"], [Overlay.COL_ALT_BAD, "failed (dashed)"],
        [Overlay.COL_RECOVERY, "recovery"]]],
    ["", [[Overlay.COL_KEEPOUT, "keep-out ring"]]],
    ["QNX map", [[Overlay.MAP_COLORS[2], "obstacle"], [Overlay.MAP_COLORS[3], "too steep"],
        [Overlay.MAP_COLORS[4], "risky soil"]]],
    ["", [[Overlay.MAP_COLORS[5], "uncertain"], [Overlay.MAP_COLORS[1], "free"]]],
    ["points", [[Overlay.CLASS_COLORS[1], "bedrock"], [Overlay.CLASS_COLORS[2], "soil"],
        [Overlay.CLASS_COLORS[3], "sand"], [Overlay.CLASS_COLORS[4], "gravel"], [Overlay.CLASS_COLORS[5], "rock"]]],
]
const KEYS := [
    "KEYS",
    "  HUD      Tab full / clean / compact   H this legend   J jitter graph",
    "  camera   V next view, Shift+V back: chase, side, front, driver,",
    "           overhead, top, cinematic, free   C top view and back",
    "           right-drag orbit   wheel zoom   click: new goal",
    "  world    R new world   T restart run   P points   G QNX map",
    "  AI       1 normal  2 rocks  3 flood  4 escape  5 garbage",
    "           6 stale  7 replay  8 naive  9 CPU hog",
    "  faults   K kill AI   F freeze sensor   L drop link 3 s",
    "  dev      M manual drive (WASD, bypasses QNX)",
]


# Control-loop timing on QNX: the worst period error in each 0.5 s window.
class JitterGraph extends Control:
    const SAMPLES := 120          # 60 s of history
    const LINE := Color(0.20, 0.55, 0.93)    # #338ced
    const GRID := Color(1, 1, 1, 0.12)
    var values: Array[float] = [] # microseconds
    var font: Font

    func push(us: float) -> void:
        values.append(us)
        if values.size() > SAMPLES:
            values.pop_front()
        queue_redraw()

    func _draw() -> void:
        var r := Rect2(Vector2.ZERO, size)
        draw_style_box(_style(), r)
        var top := 2000.0   # 2 ms full scale, grows if needed
        for v in values:
            top = maxf(top, v * 1.15)
        # Axis labels sit in a left gutter, so the line never runs over them.
        var plot := Rect2(52, 30, size.x - 64, size.y - 46)
        # 1 ms reference: the control period is 10 ms, so 1 ms is 10 %.
        var y1 := plot.end.y - plot.size.y * 1000.0 / top
        draw_line(Vector2(plot.position.x, y1), Vector2(plot.end.x, y1), GRID, 1.0)
        draw_line(Vector2(plot.position.x, plot.end.y), Vector2(plot.end.x, plot.end.y), GRID, 1.0)
        draw_line(Vector2(plot.position.x, plot.position.y), Vector2(plot.end.x, plot.position.y), GRID * Color(1, 1, 1, 0.5), 1.0)
        if plot.end.y - y1 > 12.0:   # else it would sit on the "0" label
            draw_string(font, Vector2(12, y1 + 4), "1 ms", HORIZONTAL_ALIGNMENT_LEFT, -1, 11, INK_DIM)
        draw_string(font, Vector2(12, plot.position.y + 4), "%.0f ms" % (top / 1000.0) if top >= 10000.0 else "%.1f ms" % (top / 1000.0),
            HORIZONTAL_ALIGNMENT_LEFT, -1, 11, INK_DIM)
        draw_string(font, Vector2(12, plot.end.y + 4), "0", HORIZONTAL_ALIGNMENT_LEFT, -1, 11, INK_DIM)
        draw_string(font, Vector2(plot.position.x, size.y - 4), "60 s ago", HORIZONTAL_ALIGNMENT_LEFT, -1, 10, INK_DIM)
        draw_string(font, Vector2(plot.end.x - 22, size.y - 4), "now", HORIZONTAL_ALIGNMENT_LEFT, -1, 10, INK_DIM)
        var last := values[-1] if not values.is_empty() else 0.0
        var peak := 0.0
        var peak_i := -1
        for i in values.size():
            if values[i] > peak:
                peak = values[i]
                peak_i = i
        draw_string(font, Vector2(12, 19), "CONTROL JITTER", HORIZONTAL_ALIGNMENT_LEFT, -1, 12, ACCENT)
        draw_string(font, Vector2(130, 19), "100 Hz loop   now %.2f ms   peak %.2f ms" % [last / 1000.0, peak / 1000.0],
            HORIZONTAL_ALIGNMENT_LEFT, -1, 12, INK)
        if values.size() < 2:
            return
        var pts := PackedVector2Array()
        for i in values.size():
            var x := plot.position.x + plot.size.x * float(i + SAMPLES - values.size()) / float(SAMPLES - 1)
            var y := plot.end.y - plot.size.y * clampf(values[i] / top, 0.0, 1.0)
            pts.append(Vector2(x, y))
        draw_polyline(pts, LINE, 2.0, true)
        draw_circle(pts[-1], 3.0, LINE)
        # Mark the peak, so a spike reads as one event, not a broken line.
        if peak_i >= 0 and peak > 1000.0:
            draw_arc(pts[peak_i], 4.5, 0.0, TAU, 16, WARN, 1.5, true)

    func _style() -> StyleBoxFlat:
        var s := StyleBoxFlat.new()
        s.bg_color = PANEL_BG
        s.set_corner_radius_all(8)
        s.set_border_width_all(1)
        s.border_color = PANEL_EDGE
        return s


var _left: RichTextLabel
var _right: RichTextLabel
var _log: RichTextLabel
var _banner: Label
var _verdict: Label
var _caption: Label
var _help: RichTextLabel
var _graph: JitterGraph
var _vignette: ColorRect
var _log_lines: Array[String] = []
var _tint_on := true
var _log_key := ""            # last event with its numbers removed
var _log_repeat := 1          # how many times in a row it came
var _num_re := RegEx.create_from_string("[0-9]+([.][0-9]+)?")
var _good_re := RegEx.create_from_string("\\b(" + GOOD_WORDS + ")\\b")
var _warn_re := RegEx.create_from_string("(?<![A-Za-z])(" + WARN_WORDS + ")\\b")
var _bad_re := RegEx.create_from_string("\\b(" + BAD_WORDS + ")\\b")
var _font: SystemFont
var _font_bold: SystemFont
var _verdict_t := 0.0
var _help_long := false
var _view_name := "free"
var _graph_on := true
var _strip: RichTextLabel
var mode := Mode.FULL
var _right_font := RIGHT_FONT_MAX


func _ready() -> void:
    _font = SystemFont.new()
    _font.font_names = PackedStringArray(["Consolas", "DejaVu Sans Mono", "monospace"])
    _font_bold = SystemFont.new()
    _font_bold.font_names = _font.font_names
    _font_bold.font_weight = 700

    _vignette = _make_vignette()

    _left = _panel(14)
    _right = _panel(_right_font)
    _help = _panel(12)
    _set_help()

    _log = _panel(13)
    _log.autowrap_mode = TextServer.AUTOWRAP_WORD_SMART
    _log.fit_content = true
    _strip = _panel(14)
    _strip.visible = false

    _banner = _big_label(34)
    _verdict = _big_label(22)
    _caption = _big_label(20)
    _caption.add_theme_color_override("font_color", Color(0.95, 0.95, 0.95))

    _graph = JitterGraph.new()
    _graph.font = _font
    _graph.custom_minimum_size = Vector2(420, 118)
    _graph.size = Vector2(420, 118)
    _graph.visible = true   # drawn from the start: a first draw later would stall a frame
    add_child(_graph)


func _process(delta: float) -> void:
    var px := get_viewport().get_visible_rect().size
    # Scale up on big windows; small windows keep 1:1 and shrink fonts instead.
    var s := clampf(px.y / BASE_H, 1.0, 2.0)
    scale = Vector2(s, s)
    var vp := px / s
    _vignette.size = vp

    var clean := mode == Mode.CLEAN
    _left.visible = not clean
    _right.visible = not clean
    _strip.visible = clean
    if clean:
        _strip.reset_size()
        _strip.position = Vector2((vp.x - _strip.size.x) * 0.5, vp.y - _strip.size.y - MARGIN)

    _fit_right(vp.y - 2.0 * MARGIN)
    var right_x := vp.x - _right.size.x - MARGIN if not clean else vp.x - MARGIN
    _right.position = Vector2(right_x, MARGIN)

    # Left column, top down: rover panel, jitter graph.
    _left.position = Vector2(MARGIN, MARGIN)
    var y := _left.position.y + _left.size.y + GAP
    var graph_y := y
    _graph.size = Vector2(clampf(_left.size.x, 380.0, 460.0), 118 if mode == Mode.FULL else 92)
    _graph.position = Vector2(MARGIN, graph_y)
    var graph_on := _graph_on and not clean
    if graph_on:
        y = graph_y + _graph.size.y + GAP

    # Left column, bottom up: event log, then the legend above it. The log
    # never runs under the QNX panel.
    var bottom := vp.y - MARGIN
    var log_w := minf(LOG_MAX_W, right_x - 2.0 * MARGIN)
    _log.visible = not _log_lines.is_empty() and not clean
    _help.visible = not clean
    if _log.visible:
        _log.custom_minimum_size = Vector2(log_w, 0)
        _log.size = Vector2(log_w, _log.get_combined_minimum_size().y)
        _log.position = Vector2(MARGIN, bottom - _log.size.y)
        bottom = _log.position.y - GAP
    # On a short window the full legend covers the jitter graph rather than
    # the log; the one-line hint always fits.
    _help.reset_size()
    var hy := bottom - _help.size.y
    var covered := graph_on and _help.visible and hy < y
    if covered:
        hy = maxf(graph_y, hy)
    else:
        hy = maxf(y, hy)
    _help.position = Vector2(MARGIN, hy)
    _graph.visible = graph_on and not covered

    # Centre the big texts in the gap between the two top panels; scale a
    # text down when it is wider than the gap.
    var gx0 := _left.position.x + _left.size.x + GAP if not clean else MARGIN
    var gw := right_x - GAP - gx0
    _center(_caption, gx0, gw, MARGIN)
    _center(_banner, gx0, gw, 80.0)
    _center(_verdict, gx0, gw, 132.0)
    if _verdict_t > 0.0:
        _verdict_t -= delta
        _verdict.modulate.a = clampf(_verdict_t / 0.6, 0.0, 1.0)


func _center(l: Label, x0: float, w: float, y: float) -> void:
    var k := clampf(w / maxf(l.size.x, 1.0), 0.4, 1.0)
    l.scale = Vector2(k, k)
    l.position = Vector2(x0 + (w - l.size.x * k) * 0.5, y)


# Shrink the QNX panel font until it fits the window height; grow it back
# when there is room again.
func _fit_right(avail: float) -> void:
    var h := _right.size.y
    var f := _right_font
    if h > avail and f > RIGHT_FONT_MIN:
        f -= 1
    elif f < RIGHT_FONT_MAX and h * float(f + 1) / float(f) < avail * 0.97:
        f += 1
    if f != _right_font:
        _right_font = f
        _right.add_theme_font_size_override("normal_font_size", f)
        _right.add_theme_font_size_override("bold_font_size", f)
        _right.reset_size()


func set_left(text: String) -> void:
    var t := _rich(text, true)
    if _left.text == t:
        return
    _left.text = t
    _left.reset_size()


func set_right(text: String) -> void:
    var t := _rich(text, true)
    if _right.text == t:
        return
    _right.text = t
    _right.reset_size()


# CLEAN mode: one line of the most important QNX values, bottom centre.
# Items are "label value"; the label is dimmed.
func set_strip(items: Array[String]) -> void:
    var parts := PackedStringArray()
    for it in items:
        var sp := it.find(" ")
        var label := it.substr(0, sp) if sp > 0 else it
        var value := it.substr(sp) if sp > 0 else ""
        parts.append("[color=#%s]%s[/color][color=#%s]%s[/color]" % [
            INK_DIM.to_html(false), label.replace("[", "[lb]"), INK.to_html(false), _tint(value.replace("[", "[lb]"))])
    var t := "[b][color=#%s]QNX 8.0[/color][/b]     " % TITLE.to_html(false) + "     ".join(parts)
    if _strip.text == t:
        return
    _strip.text = t
    _strip.reset_size()


func set_mode(m: int) -> void:
    mode = clampi(m, Mode.CLEAN, Mode.FULL) as Mode
    _show_log()


func set_mode_name(n: String) -> void:
    var i := MODE_NAMES.find(n)
    if i >= 0:
        set_mode(i)


func cycle_mode() -> String:
    set_mode((mode + 1) % MODE_NAMES.size())
    return MODE_NAMES[mode]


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
    _graph_on = not _graph_on


func show_graph(on: bool) -> void:
    _graph_on = on


# The camera view, shown in the one-line key hint.
func set_view_name(n: String) -> void:
    _view_name = n
    _set_help()


# H: one-line key hint <-> full legend and key list.
func toggle_help() -> void:
    _help_long = not _help_long
    _set_help()


# Events that repeat with only their numbers changed (an attacking AI is
# rejected several times a second) share one line: the latest values and a
# repeat count, so older, different events stay on screen. The console
# (--log=1) still prints every event.
func log_event(level: int, text: String) -> void:
    var c: Color = LEVEL_COLORS[clampi(level, 0, 2)]
    var stamp := Time.get_time_string_from_system()
    var key := "%d %s" % [level, _num_re.sub(text, "#", true)]
    var again := key == _log_key and not _log_lines.is_empty()
    _log_repeat = _log_repeat + 1 if again else 1
    _log_key = key
    var count := "  [color=#%s]x%d[/color]" % [WARN.to_html(false), _log_repeat] if _log_repeat > 1 else ""
    var line := "[color=#%s]%s[/color]  [color=#%s]%s[/color]%s" % [
        INK_DIM.to_html(false), stamp, c.to_html(false), text.replace("[", "[lb]"), count]
    if again:
        _log_lines[-1] = line
    else:
        _log_lines.append(line)
    if _log_lines.size() > LOG_LINES:
        _log_lines = _log_lines.slice(_log_lines.size() - LOG_LINES)
    _show_log()


func _show_log() -> void:
    var n := LOG_LINES if mode == Mode.FULL else LOG_LINES_COMPACT
    _log.text = "\n".join(_log_lines.slice(maxi(0, _log_lines.size() - n)))
    _log.reset_size()


func _set_help() -> void:
    if _help_long:
        _tint_on = false   # key names such as "free" or "normal" are not states
        _help.text = _legend_bbcode() + "\n" + _rich("\n".join(KEYS), false)
        _tint_on = true
    else:
        var parts := PackedStringArray()
        for kv in HELP_SHORT:
            var label: String = kv[1] % _view_name if "%s" in kv[1] else kv[1]
            parts.append("[b][color=#%s]%s[/color][/b] [color=#%s]%s[/color]" % [
                TITLE.to_html(false), kv[0], INK_DIM.to_html(false), label])
        _help.text = "    ".join(parts)
    _help.reset_size()


func _legend_bbcode() -> String:
    var out := PackedStringArray(["[b][color=#%s]LEGEND[/color][/b]" % ACCENT.to_html(false)])
    for row in LEGEND:
        var items := PackedStringArray()
        for e in row[1]:
            var col: Color = e[0]
            col.a = 1.0
            items.append("[color=#%s]\u25a0[/color] [color=#%s]%s[/color]" % [col.to_html(false), INK.to_html(false), e[1]])
        out.append("[color=#%s]  %-9s[/color]%s" % [INK_DIM.to_html(false), row[0], "   ".join(items)])
    return "\n".join(out)


# State words in green / amber / red, inside a value that is already escaped.
func _tint(v: String) -> String:
    if not _tint_on:
        return v
    v = _bad_re.sub(v, "[b][color=#%s]$1[/color][/b]" % BAD.to_html(false), true)
    v = _warn_re.sub(v, "[color=#%s]$1[/color]" % WARN.to_html(false), true)
    v = _good_re.sub(v, "[color=#%s]$1[/color]" % GOOD.to_html(false), true)
    return v


# Plain panel text -> BBCode: the first line is the panel title, unindented
# capitalised lines are section headings, and in indented lines the key (up
# to the first double space) is dimmed.
func _rich(text: String, first_is_title: bool) -> String:
    var out := PackedStringArray()
    var lines := text.split("\n")
    for i in lines.size():
        var l: String = lines[i].replace("[", "[lb]")
        if l.strip_edges() == "":
            out.append("")
        elif i == 0 and first_is_title:
            out.append("[b][color=#%s]%s[/color][/b]" % [TITLE.to_html(false), l])
        elif not l.begins_with(" ") and _is_heading(l):
            out.append(_heading(l))
        else:
            out.append(_key_value(l))
    return "\n".join(out)


func _is_heading(l: String) -> bool:
    var w := l.split(" ", false)[0]
    return w.length() >= 2 and w == w.to_upper() and w.to_lower() != w


# Heading word(s) in the accent colour. After a double space comes either a
# subtitle or column names (dim) or live values such as the battery (bright).
func _heading(l: String) -> String:
    var cut := l.find("  ")
    if cut < 0:
        return "[b][color=#%s]%s[/color][/b]" % [ACCENT.to_html(false), l]
    var rest := l.substr(cut)
    var has_digit := false
    for ch in rest:
        has_digit = has_digit or (ch >= "0" and ch <= "9")
    return "[b][color=#%s]%s[/color][/b][color=#%s]%s[/color]" % [
        ACCENT.to_html(false), l.substr(0, cut), (INK if has_digit else INK_DIM).to_html(false), _tint(rest)]


func _key_value(l: String) -> String:
    var lead := l.length() - l.lstrip(" ").length()
    var cut := l.find("  ", lead)
    if cut < 0:
        return "[color=#%s]%s[/color]" % [INK.to_html(false), _tint(l)]
    return "[color=#%s]%s[/color][color=#%s]%s[/color]" % [
        INK_DIM.to_html(false), l.substr(0, cut), INK.to_html(false), _tint(l.substr(cut))]


func _panel(font_size: int) -> RichTextLabel:
    var l := RichTextLabel.new()
    l.bbcode_enabled = true
    l.fit_content = true
    l.scroll_active = false
    l.autowrap_mode = TextServer.AUTOWRAP_OFF
    l.mouse_filter = Control.MOUSE_FILTER_IGNORE
    l.add_theme_font_override("normal_font", _font)
    l.add_theme_font_override("bold_font", _font_bold)
    l.add_theme_font_size_override("normal_font_size", font_size)
    l.add_theme_font_size_override("bold_font_size", font_size)
    l.add_theme_color_override("default_color", INK)
    l.add_theme_constant_override("line_separation", 2)
    l.add_theme_stylebox_override("normal", _panel_style())
    add_child(l)
    return l


func _big_label(size: int) -> Label:
    var l := Label.new()
    l.add_theme_font_size_override("font_size", size)
    l.add_theme_color_override("font_outline_color", Color(0, 0, 0))
    l.add_theme_constant_override("outline_size", 8)
    l.horizontal_alignment = HORIZONTAL_ALIGNMENT_CENTER
    l.mouse_filter = Control.MOUSE_FILTER_IGNORE
    add_child(l)
    return l


func _panel_style() -> StyleBoxFlat:
    var s := StyleBoxFlat.new()
    s.bg_color = PANEL_BG
    s.set_corner_radius_all(8)
    s.set_border_width_all(1)
    s.border_color = PANEL_EDGE
    s.content_margin_left = 12
    s.content_margin_right = 12
    s.content_margin_top = 8
    s.content_margin_bottom = 8
    return s


# Screen-edge darkening: draws the eye to the rover and lifts the panels off
# the scene. Drawn first, so it sits under every panel.
func _make_vignette() -> ColorRect:
    var sh := Shader.new()
    sh.code = """
shader_type canvas_item;
void fragment() {
    vec2 d = UV - 0.5;
    d.x *= 1.25;
    float v = smoothstep(0.38, 0.85, length(d));
    COLOR = vec4(0.04, 0.02, 0.01, v * 0.55);
}
"""
    var m := ShaderMaterial.new()
    m.shader = sh
    var r := ColorRect.new()
    r.material = m
    r.mouse_filter = Control.MOUSE_FILTER_IGNORE
    add_child(r)
    return r
