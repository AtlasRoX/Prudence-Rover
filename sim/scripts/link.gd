# TCP client to the QNX side. Reconnects on its own; frames and unframes messages.
extends Node

const Proto = preload("res://scripts/protocol.gd")

signal message(type: int, payload: PackedByteArray)
signal connection_changed(connected: bool)

var host := "127.0.0.1"
var port := 5555

var connected := false
var bad_frames := 0
var rx_msgs := 0
var tx_msgs := 0

var _tcp := StreamPeerTCP.new()
var _rx := PackedByteArray()
var _seq := 0
var _retry_at_ms := 0
var _drop_until_ms := 0


# Fault injection: cut the link and refuse to reconnect for `seconds`.
func drop_for(seconds: float) -> void:
    _drop_until_ms = Time.get_ticks_msec() + int(seconds * 1000.0)
    _close()


func is_dropped() -> bool:
    return Time.get_ticks_msec() < _drop_until_ms


func send(type: int, payload: PackedByteArray) -> void:
    if not connected:
        return
    var frame := Proto.header(type, _seq, payload.size())
    frame.append_array(payload)
    _seq = (_seq + 1) & 0xFFFFFFFF
    if _tcp.put_data(frame) != OK:
        _close()
        return
    tx_msgs += 1


func _process(_delta: float) -> void:
    var now := Time.get_ticks_msec()
    if now < _drop_until_ms:
        return

    _tcp.poll()
    var status := _tcp.get_status()
    if status == StreamPeerTCP.STATUS_CONNECTED:
        if not connected:
            connected = true
            _rx.clear()
            _tcp.set_no_delay(true)
            connection_changed.emit(true)
        _read()
    elif status == StreamPeerTCP.STATUS_CONNECTING:
        pass
    else:
        if connected:
            _close()
        if now >= _retry_at_ms:
            _retry_at_ms = now + 1000
            _tcp = StreamPeerTCP.new()
            _tcp.connect_to_host(host, port)


func _read() -> void:
    var n := _tcp.get_available_bytes()
    if n <= 0:
        return
    var res := _tcp.get_partial_data(n)
    if res[0] != OK:
        _close()
        return
    _rx.append_array(res[1])
    _parse()


func _parse() -> void:
    while _rx.size() >= Proto.HEADER_SIZE:
        if _rx.decode_u32(0) != Proto.MAGIC:
            # Lost sync: skip one byte and look for the next header.
            bad_frames += 1
            _rx = _rx.slice(1)
            continue
        var plen := _rx.decode_u32(12)
        if plen > Proto.MAX_PAYLOAD:
            bad_frames += 1
            _rx = _rx.slice(1)
            continue
        if _rx.size() < Proto.HEADER_SIZE + plen:
            return
        var type := _rx.decode_u16(4)
        var payload := _rx.slice(Proto.HEADER_SIZE, Proto.HEADER_SIZE + plen)
        _rx = _rx.slice(Proto.HEADER_SIZE + plen)
        rx_msgs += 1
        message.emit(type, payload)


func _close() -> void:
    _tcp.disconnect_from_host()
    _rx.clear()
    if connected:
        connected = false
        connection_changed.emit(false)
