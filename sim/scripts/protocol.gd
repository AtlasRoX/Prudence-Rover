# PRUDENCE simulator link protocol, version 1.
# Mirrors qnx/common/sim_protocol.h. Keep both (and scripts/fake_qnx.py) in sync.
#
# World frame: x = east, y = north, z = up. Godot is y-up with -z = north, so
#   world (x, y, z)  <->  godot (x, z, -y)
extends RefCounted

const MAGIC := 0x4E445250  # bytes "PRDN"
const VERSION := 2
const HEADER_SIZE := 16
const MAX_PAYLOAD := 65536

# simulator -> QNX
const HELLO := 1
const STATE := 2
const SCAN := 3
const GOAL := 4
const RESET := 5
const DEMO := 6   # demo control text, only if rover_io runs with -D
const POWER := 7  # battery, solar panels, loads, 1 Hz
const ORBITAL := 8  # orbital map of the area (heights and terrain types), after HELLO
# QNX -> simulator
const CMD := 101
const PATH := 102
const STATUS := 103
const EVENT := 104
const MAP := 105

const MAP_UNKNOWN := 0
const MAP_FREE := 1
const MAP_OBSTACLE := 2
const MAP_STEEP := 3
const MAP_CAUTION := 4     # traversable but risky soil (sand, sharp gravel)
const MAP_UNCERTAIN := 5   # terrain type not confidently known

# Terrain type per scan point (camera terrain classifier). Keep in sync with
# enum sim_terrain in qnx/common/sim_protocol.h.
const TERRAIN_UNKNOWN := 0
const TERRAIN_BEDROCK := 1
const TERRAIN_SOIL := 2
const TERRAIN_SAND := 3
const TERRAIN_GRAVEL := 4
const TERRAIN_ROCK := 5

const STATE_COLLIDED := 1 << 0
const STATE_TIPPED := 1 << 1
const STATE_SIM_WATCHDOG := 1 << 2
const STATE_MANUAL := 1 << 3
const STATE_GOAL_REACHED := 1 << 4
const STATE_EMBEDDED := 1 << 5   # stuck in soft sand for good
const STATE_BELLY := 1 << 6      # chassis underside resting on a rock

const CMD_ESTOP := 1 << 0

const POWER_HEATERS := 1 << 0    # survival heaters on
const POWER_BROWNOUT := 1 << 1   # battery empty: the sim cut the motors

const PATH_AI_PROPOSAL := 0
const PATH_EXECUTED := 1
const PATH_FALLBACK := 2
const PATH_ALTERNATIVE := 3   # other routes QNX compared
const PATH_RECOVERY := 4      # reverse along the rover's own tracks
const PATH_KEEPOUT := 5       # keep-out zone centres, 1 m radius each

const VERDICT_ACCEPTED := 0
const VERDICT_REJECTED := 1


static func g2w(p: Vector3) -> Vector3:
    return Vector3(p.x, -p.z, p.y)


static func w2g(x: float, y: float, z: float) -> Vector3:
    return Vector3(x, z, -y)


static func header(type: int, seq: int, payload_len: int) -> PackedByteArray:
    var h := PackedByteArray()
    h.resize(HEADER_SIZE)
    h.encode_u32(0, MAGIC)
    h.encode_u16(4, type)
    h.encode_u16(6, VERSION)
    h.encode_u32(8, seq)
    h.encode_u32(12, payload_len)
    return h


static func hello(world_seed: int, world_size_m: float) -> PackedByteArray:
    var b := StreamPeerBuffer.new()
    b.put_u32(world_seed)
    b.put_float(world_size_m)
    return b.data_array


static func state(t_us: int, pos_w: Vector3, roll: float, pitch: float, yaw: float,
        v: float, omega: float, v_wheel: float, flags: int) -> PackedByteArray:
    var b := StreamPeerBuffer.new()
    b.put_u64(t_us)
    b.put_float(pos_w.x)
    b.put_float(pos_w.y)
    b.put_float(pos_w.z)
    b.put_float(roll)
    b.put_float(pitch)
    b.put_float(yaw)
    b.put_float(v)          # over ground (visual odometry)
    b.put_float(omega)
    b.put_float(v_wheel)    # wheel odometry: slip = 1 - v / v_wheel
    b.put_u32(flags)
    return b.data_array


# points_g: hit points in godot coordinates; sent in the world frame.
# terrain / conf: one byte each per point (classifier output), same order.
static func scan(t_us: int, x: float, y: float, yaw: float, points_g: PackedVector3Array,
        terrain: PackedByteArray, conf: PackedByteArray) -> PackedByteArray:
    var n := points_g.size()
    var out := PackedByteArray()
    out.resize(24 + n * 16)
    out.encode_u64(0, t_us)
    out.encode_float(8, x)
    out.encode_float(12, y)
    out.encode_float(16, yaw)
    out.encode_u32(20, n)
    var o := 24
    for i in n:
        var p := points_g[i]
        out.encode_float(o, p.x)
        out.encode_float(o + 4, -p.z)
        out.encode_float(o + 8, p.y)
        out.encode_u8(o + 12, terrain[i] if i < terrain.size() else TERRAIN_UNKNOWN)
        out.encode_u8(o + 13, conf[i] if i < conf.size() else 0)
        o += 16
    return out


static func goal(x: float, y: float) -> PackedByteArray:
    var b := StreamPeerBuffer.new()
    b.put_float(x)
    b.put_float(y)
    return b.data_array


static func reset(world_seed: int) -> PackedByteArray:
    var b := StreamPeerBuffer.new()
    b.put_u32(world_seed)
    return b.data_array


# sim_map_hdr_t + w*h sim_orbital_cell_t (int16 z_cm, uint8 terrain, pad).
static func orbital(x0: float, y0: float, cell_m: float, w: int, h: int,
        z_cm: PackedInt32Array, terr: PackedByteArray) -> PackedByteArray:
    var b := StreamPeerBuffer.new()
    b.put_float(x0)
    b.put_float(y0)
    b.put_float(cell_m)
    b.put_u16(w)
    b.put_u16(h)
    for i in w * h:
        b.put_16(clampi(z_cm[i], -32768, 32767))
        b.put_u8(terr[i])
        b.put_u8(0)
    return b.data_array


# sim_power_t, 48 bytes.
static func power(t_us: int, battery_wh: float, cap_wh: float, solar_w: float, load_w: float,
        drive_w: float, sun_elev_deg: float, dust: float, sol_hour: float,
        night_load_w: float, flags: int) -> PackedByteArray:
    var b := StreamPeerBuffer.new()
    b.put_u64(t_us)
    b.put_float(battery_wh)
    b.put_float(cap_wh)
    b.put_float(solar_w)
    b.put_float(load_w)
    b.put_float(drive_w)
    b.put_float(sun_elev_deg)
    b.put_float(dust)
    b.put_float(sol_hour)
    b.put_float(night_load_w)
    b.put_u32(flags)
    return b.data_array


# "ai_mode=<mode>" or "kill_ai"
static func demo(text: String) -> PackedByteArray:
    return text.to_ascii_buffer()


# Returns {v, omega, estop, t_us} or {} if the payload is malformed.
static func parse_cmd(p: PackedByteArray) -> Dictionary:
    if p.size() != 20:
        return {}
    var v := p.decode_float(8)
    var w := p.decode_float(12)
    if is_nan(v) or is_nan(w) or is_inf(v) or is_inf(w):
        return {}
    return {
        "t_us": p.decode_u64(0),
        "v": v,
        "omega": w,
        "estop": (p.decode_u32(16) & CMD_ESTOP) != 0,
    }


# Returns {kind, verdict, points: PackedVector2Array (world x, y)} or {}.
static func parse_path(p: PackedByteArray) -> Dictionary:
    if p.size() < 4:
        return {}
    var n := p.decode_u16(2)
    if p.size() != 4 + n * 8:
        return {}
    var pts := PackedVector2Array()
    pts.resize(n)
    for i in n:
        pts[i] = Vector2(p.decode_float(4 + i * 8), p.decode_float(8 + i * 8))
    return {"kind": p.decode_u8(0), "verdict": p.decode_u8(1), "points": pts}


# "a=1;b=2" -> {"a": "1", "b": "2"}
static func parse_status(p: PackedByteArray) -> Dictionary:
    var out := {}
    for part in p.get_string_from_utf8().split(";", false):
        var kv := part.split("=", true, 1)
        if kv.size() == 2:
            out[kv[0].strip_edges()] = kv[1].strip_edges()
    return out


# Returns {level, text} or {}.
static func parse_event(p: PackedByteArray) -> Dictionary:
    if p.size() < 1:
        return {}
    return {"level": p.decode_u8(0), "text": p.slice(1).get_string_from_utf8()}


# Returns {x0, y0, cell, w, h, cells: PackedByteArray} or {}.
static func parse_map(p: PackedByteArray) -> Dictionary:
    if p.size() < 16:
        return {}
    var w := p.decode_u16(12)
    var h := p.decode_u16(14)
    if w == 0 or h == 0 or p.size() != 16 + w * h:
        return {}
    var cell := p.decode_float(8)
    if not (cell > 0.01 and cell < 10.0):
        return {}
    return {
        "x0": p.decode_float(0),
        "y0": p.decode_float(4),
        "cell": cell,
        "w": w,
        "h": h,
        "cells": p.slice(16),
    }
