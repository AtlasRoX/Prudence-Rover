# Screen overlay: link and rover state, QNX status, event log, banners, legend.
# Layout is computed every frame from the viewport size.
extends CanvasLayer

const LOG_LINES := 9
const MARGIN := 16.0
const LEVEL_COLORS := [Color(0.85, 0.9, 0.95), Color(1.0, 0.75, 0.25), Color(1.0, 0.35, 0.35)]

var _left: Label
var _right: Label
var _log: RichTextLabel
var _banner: Label
var _help: Label
var _log_lines: Array[String] = []
var _font: SystemFont


func _ready() -> void:
    _font = SystemFont.new()
    _font.font_names = PackedStringArray(["Consolas", "DejaVu Sans Mono", "monospace"])

    _left = _label(15)
    _right = _label(15)
    _right.horizontal_alignment = HORIZONTAL_ALIGNMENT_RIGHT
    _help = _label(13)
    _help.text = "\n".join([
        "LEGEND  green: AI path verified    red: AI path rejected",
        "        amber: trusted A* fallback  white: actual track",
        "QNX MAP red: obstacle   orange: too steep   faint green: free",
        "",
        "click: set goal   right-drag: orbit   wheel: zoom   C: top view",
        "R: new world   T: restart run   P: point cloud   G: QNX map   H: hide help",
        "faults  F: freeze sensor   L: drop link 3 s",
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

    _banner = Label.new()
    _banner.add_theme_font_size_override("font_size", 40)
    _banner.add_theme_color_override("font_outline_color", Color(0, 0, 0))
    _banner.add_theme_constant_override("outline_size", 8)
    add_child(_banner)


func _process(_delta: float) -> void:
    var vp := get_viewport().get_visible_rect().size
    _left.position = Vector2(MARGIN, MARGIN)
    _right.position = Vector2(vp.x - _right.size.x - MARGIN, MARGIN)
    _help.position = Vector2(vp.x - _help.size.x - MARGIN, vp.y - _help.size.y - MARGIN)
    _log.visible = not _log_lines.is_empty()
    _log.position = Vector2(MARGIN, vp.y - _log.size.y - MARGIN)
    _banner.position = Vector2((vp.x - _banner.size.x) * 0.5, 90.0)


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


func _panel_style() -> StyleBoxFlat:
    var s := StyleBoxFlat.new()
    s.bg_color = Color(0.05, 0.06, 0.08, 0.72)
    s.set_corner_radius_all(6)
    s.content_margin_left = 10
    s.content_margin_right = 10
    s.content_margin_top = 6
    s.content_margin_bottom = 6
    return s
