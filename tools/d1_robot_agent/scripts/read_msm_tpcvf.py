#!/usr/bin/env python3
"""盛世物联 MSM-TPCVF 多合一气体模组（UART 9600 8N1，Type-C/CP210x 转串口）。

说明书 V2.2.1：出厂默认 424D 被动查询；拨码 S2=ON 为 Modbus-RTU（地址 0x01）。
在狗上输出单行 GAS_JSON=... 供控制台解析。
"""
from __future__ import annotations

import glob
import json
import os
import struct
import sys
import time

REQ_424D = bytes([0x42, 0x4D, 0xAC, 0x00, 0x00, 0x01, 0x3B])
BAUD = 9600


def _fail(msg: str, **extra) -> None:
    out = {"ok": False, "error": msg, "model": "MSM-TPCVF", **extra}
    print("GAS_JSON=" + json.dumps(out, ensure_ascii=False))
    raise SystemExit(1)


def _pick_port() -> str:
    env = (os.environ.get("GAS_SERIAL") or "").strip()
    if env:
        return env
    patterns = (
        "/dev/serial/by-id/usb-Silicon_Labs_CP210x*",
        "/dev/serial/by-id/*CP210*",
        "/dev/ttyUSB*",
        "/dev/ttyACM*",
    )
    for pat in patterns:
        paths = sorted(glob.glob(pat))
        for p in paths:
            # Odin 2207 避免误选：仅当唯一 CP210 或显式 GAS_SERIAL
            if "CP210" in p or "ttyUSB" in p:
                return p
        if paths:
            return paths[0]
    _fail("no_serial_port", hint="export GAS_SERIAL=/dev/ttyUSB0; ls /dev/ttyUSB*; lsusb|grep 10c4")


def _u16(be_hi: int, be_lo: int) -> int:
    return (be_hi << 8) | be_lo


def parse_424d_frame(buf: bytes) -> dict | None:
    if len(buf) < 42 or buf[0] != 0x42 or buf[1] != 0x4D:
        return None
    return {
        "pm1_cf_ugm3": _u16(buf[4], buf[5]),
        "pm25_cf_ugm3": _u16(buf[6], buf[7]),
        "pm10_cf_ugm3": _u16(buf[8], buf[9]),
        "pm1_atm_ugm3": _u16(buf[10], buf[11]),
        "pm25_atm_ugm3": _u16(buf[12], buf[13]),
        "pm10_atm_ugm3": _u16(buf[14], buf[15]),
        "tvoc_ppm": _u16(buf[28], buf[29]) / 100.0,
        "tvoc_mg_m3": _u16(buf[30], buf[31]) / 100.0,
        "hcho_mg_m3": _u16(buf[32], buf[33]) / 100.0,
        "co2_ppm": _u16(buf[34], buf[35]),
        "temp_c": _u16(buf[36], buf[37]) / 10.0,
        "humidity_pct": _u16(buf[38], buf[39]) / 10.0,
        "protocol": "424d",
    }


def _modbus_crc(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def read_modbus(ser, addr: int = 1) -> dict:
    # 读 0x00-0x11 共 18 个保持寄存器
    pdu = bytes([addr, 0x03, 0x00, 0x00, 0x00, 0x12])
    crc = _modbus_crc(pdu)
    frame = pdu + struct.pack("<H", crc)
    ser.reset_input_buffer()
    ser.write(frame)
    time.sleep(0.15)
    resp = ser.read(256)
    if len(resp) < 5 or resp[0] != addr or resp[1] != 0x03:
        _fail("modbus_no_response", raw=resp[:64].hex())
    byte_count = resp[2]
    data = resp[3 : 3 + byte_count]
    if len(data) < 36:
        _fail("modbus_short", byte_count=byte_count)

    def reg(i: int) -> int:
        o = i * 2
        return _u16(data[o], data[o + 1])

    return {
        "pm1_cf_ugm3": reg(0),
        "pm25_cf_ugm3": reg(1),
        "pm10_cf_ugm3": reg(2),
        "pm1_atm_ugm3": reg(3),
        "pm25_atm_ugm3": reg(4),
        "pm10_atm_ugm3": reg(5),
        "tvoc_ppm": reg(12) / 100.0,
        "tvoc_mg_m3": reg(13) / 100.0,
        "hcho_mg_m3": reg(14) / 100.0,
        "co2_ppm": reg(15),
        "temp_c": reg(16) / 10.0,
        "humidity_pct": reg(17) / 10.0,
        "protocol": "modbus",
    }


def read_424d_poll(ser) -> dict:
    ser.reset_input_buffer()
    ser.write(REQ_424D)
    time.sleep(0.3)
    buf = ser.read(64)
    # 被动模式可能需稍等
    if len(buf) < 42:
        time.sleep(0.5)
        buf += ser.read(64)
    parsed = parse_424d_frame(buf)
    if parsed:
        return parsed
    # 主动 424D：在缓冲区内找帧头
    idx = buf.find(b"\x42\x4D")
    if idx >= 0:
        parsed = parse_424d_frame(buf[idx:])
        if parsed:
            return parsed
    _fail("424d_parse_failed", raw_len=len(buf), raw_hex=buf[:48].hex())


def main() -> None:
    try:
        import serial
    except ImportError:
        _fail("pyserial_not_installed", hint="pip install pyserial on D1 agent venv")

    port = _pick_port()
    mode = (os.environ.get("GAS_MODE") or "424d_poll").strip().lower()
    addr = int(os.environ.get("GAS_MODBUS_ADDR") or "1")

    try:
        ser = serial.Serial(port, BAUD, timeout=1.0)
    except Exception as exc:
        _fail("serial_open_failed", port=port, detail=str(exc))

    try:
        if mode.startswith("modbus"):
            payload = read_modbus(ser, addr)
        else:
            payload = read_424d_poll(ser)
        out = {
            "ok": True,
            "model": "MSM-TPCVF",
            "port": port,
            "ts": time.time(),
            **payload,
        }
        print("GAS_JSON=" + json.dumps(out, ensure_ascii=False))
    finally:
        ser.close()


if __name__ == "__main__":
    main()