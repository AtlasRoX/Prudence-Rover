# Solar panels and a battery: the rover's only energy, like Spirit and
# Opportunity (no RTG, no fuel). Nights need survival heaters from the battery.
# main.gd steps this from its physics tick and sends a snapshot to QNX as
# SIM_POWER at 1 Hz. The sim only reports energy; QNX plans with it.
#
# Time-lapse: once the rover has been parked for PARK_S (real time), the sol
# clock and the energy integration run `timelapse` times faster, like Mars ops
# parking for hours to recharge. Driving is always real time. While
# time-lapsed the rover naps, as Spirit and Opportunity did between
# communication passes: the load is SLEEP_W (+ heaters at night).
extends RefCounted

const CAP_WH := 500.0          # MER-class Li-ion
const PANEL_M2 := 1.3
const PANEL_EFF := 0.28
const SOLAR_W_M2 := 590.0      # Mars mean solar constant
const ATM_T := 0.75            # atmospheric transmission, tau ~0.5
const LAT_DEG := 18.4          # Jezero
const SOL_S := 88775.244       # one sol (24 Mars hours) in seconds
const AVIONICS_W := 35.0       # avionics + computer awake
const SENSING_W := 8.0         # cameras while scanning
const HEATER_W := 15.0         # survival heaters, sun below the horizon
const SLEEP_W := 6.0           # asleep at night (without heaters)
const MASS_KG := 185.0
const G_MARS := 3.71
const MOTOR_EFF := 0.55
const TURN_W := 25.0           # per rad/s of yaw rate (skid steering)
const SINK_CRR := 2.0          # bulldozing: rolling resistance per metre of sinkage
const DRIVE_MAX_W := 900.0     # motor controller limit (keeps load_w <= 1000)
const BROWNOUT_FRAC := 0.01    # motors cut at or below 1 % of capacity
const RECOVER_FRAC := 0.03     # and come back above 3 % (hysteresis)
const PARK_S := 2.0
const CRR := {"BEDROCK": 0.04, "SOIL": 0.08, "CRUST": 0.08, "GRAVEL": 0.10, "SAND": 0.15}

# Settings (configure)
var timelapse := 1
var dust := 0.9

# State, all reported to QNX
var battery_wh := CAP_WH * 0.85
var sol_hour := 11.0
var solar_w := 0.0
var load_w := 0.0
var drive_w := 0.0
var sun_elev_deg := 0.0
var heaters := false
var brownout := false
var timelapse_active := false

# Run totals, for the RESULT line
var used_wh := 0.0
var drive_wh := 0.0
var solar_wh := 0.0
var min_soc := 1.0
var brownouts := 0

var _parked_s := 0.0


func configure(sol_h: float, battery_frac: float, dust_f: float, lapse: int) -> void:
    sol_hour = fposmod(sol_h, 24.0)
    battery_wh = clampf(battery_frac, 0.0, 1.0) * CAP_WH
    dust = clampf(dust_f, 0.0, 1.0)
    timelapse = maxi(lapse, 1)
    used_wh = 0.0
    drive_wh = 0.0
    solar_wh = 0.0
    min_soc = soc()
    brownouts = 0
    brownout = battery_wh <= BROWNOUT_FRAC * CAP_WH
    _parked_s = 0.0
    timelapse_active = false
    _update_sun()
    solar_w = _solar()
    heaters = sun_elev_deg < 0.0
    drive_w = 0.0
    load_w = AVIONICS_W + SENSING_W + (HEATER_W if heaters else 0.0)


func soc() -> float:
    return battery_wh / CAP_WH


# Asleep at night: what QNX must budget per night hour.
func night_load_w() -> float:
    return SLEEP_W + HEATER_W


# One physics tick, after rover.step(). Returns true when a brownout begins.
func step(dt: float, rover, sensing: bool) -> bool:
    var parked: bool = absf(rover.v) < 0.01 and absf(rover.omega) < 0.01 and absf(rover.v_wheel) < 0.01
    _parked_s = _parked_s + dt if parked else 0.0
    timelapse_active = timelapse > 1 and _parked_s > PARK_S
    var dt_e := dt * (timelapse if timelapse_active else 1)

    sol_hour = fposmod(sol_hour + dt_e * 24.0 / SOL_S, 24.0)
    _update_sun()
    solar_w = _solar()
    heaters = sun_elev_deg < 0.0
    drive_w = _drive(rover)
    if timelapse_active:
        load_w = SLEEP_W + (HEATER_W if heaters else 0.0)
    else:
        load_w = minf(AVIONICS_W + (SENSING_W if sensing else 0.0) + (HEATER_W if heaters else 0.0) + drive_w, 1000.0)

    # Energy actually delivered: an empty battery cannot supply more than the panels.
    var used := minf(load_w * dt_e / 3600.0, battery_wh + solar_w * dt_e / 3600.0)
    battery_wh = clampf(battery_wh + (solar_w - load_w) * dt_e / 3600.0, 0.0, CAP_WH)
    used_wh += used
    drive_wh += drive_w * dt_e / 3600.0
    solar_wh += solar_w * dt_e / 3600.0
    min_soc = minf(min_soc, soc())

    if not brownout and battery_wh <= BROWNOUT_FRAC * CAP_WH:
        brownout = true
        brownouts += 1
        return true
    if brownout and battery_wh > RECOVER_FRAC * CAP_WH:
        brownout = false
    return false


# Equinox (declination 0): sin(elev) = cos(lat) cos(H), H = 15 deg per hour from noon.
func _update_sun() -> void:
    var h := deg_to_rad((sol_hour - 12.0) * 15.0)
    sun_elev_deg = rad_to_deg(asin(clampf(cos(deg_to_rad(LAT_DEG)) * cos(h), -1.0, 1.0)))


func _solar() -> float:
    var s := maxf(0.0, sin(deg_to_rad(sun_elev_deg)))
    return clampf(PANEL_M2 * PANEL_EFF * SOLAR_W_M2 * ATM_T * dust * s, 0.0, 1000.0)


# Wheel motors: rolling resistance + climbing at rim speed (slip wastes
# energy), plus skid-steer turning, through the motor/gear efficiency.
# Downhill gives no regeneration.
func _drive(rover) -> float:
    var vw: float = absf(rover.v_wheel)
    var dir := 1.0 if rover.v_wheel >= 0.0 else -1.0
    var grade := maxf(0.0, sin(rover.pitch) * dir)   # uphill along the travel direction
    var crr: float = float(CRR.get(rover.ground, 0.08)) + SINK_CRR * float(rover.sinkage)
    var p: float = MASS_KG * G_MARS * (crr + grade) * vw + TURN_W * absf(rover.omega)
    if vw < 0.001 and absf(rover.omega) < 0.001:
        return 0.0
    return clampf(p / MOTOR_EFF, 0.0, DRIVE_MAX_W)


func flags() -> int:
    return (1 if heaters else 0) | (2 if brownout else 0)
