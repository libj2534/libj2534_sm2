#!/usr/bin/env python3
"""ISO14230 on one K pin through libj2534_sm2.so, for a splitter with another K-line tester or ECU.
Messages are header + data, the driver adds and checks the checksum.

    python3 test_k.py PIN listen SECS        print every message for SECS
    python3 test_k.py PIN send HEX...        send each message, print what comes back
    python3 test_k.py PIN fast HEX [HEX...]  FAST_INIT with HEX as StartCommunication, then send the rest
    python3 test_k.py PIN ecu ADDR SECS      answer every request to ADDR positively for SECS
"""
import ctypes as C
import os
import sys
import time

ISO14230_PS, PASS_FILTER, SET_CONFIG, FAST_INIT, TX_MSG_TYPE, RX_BREAK = 0x8003, 1, 2, 5, 1, 4
DATA_RATE, LOOPBACK, P3_MIN, P4_MIN, J1962_PINS = 1, 3, 0x0A, 0x0C, 0x8001
lib = C.CDLL(os.path.join(os.path.dirname(os.path.abspath(__file__)), "libj2534_sm2.so"))


class Msg(C.Structure):
    _fields_ = [("ProtocolID", C.c_uint32), ("RxStatus", C.c_uint32), ("TxFlags", C.c_uint32),
                ("Timestamp", C.c_uint32), ("DataSize", C.c_uint32), ("ExtraDataIndex", C.c_uint32),
                ("Data", C.c_uint8 * 4128)]


class SConfig(C.Structure):
    _fields_ = [("Parameter", C.c_uint32), ("Value", C.c_uint32)]


class SConfigList(C.Structure):
    _fields_ = [("NumOfParams", C.c_uint32), ("ConfigPtr", C.POINTER(SConfig))]


def ok(rc, what):
    if rc:
        b = C.create_string_buffer(80)
        lib.PassThruGetLastError(b)
        sys.exit(f"FAIL {what}: rc={rc:#x} {b.value.decode()}")


def msg(data=b""):
    m = Msg(ProtocolID=ISO14230_PS, DataSize=len(data))
    C.memmove(m.Data, data, len(data))
    return m


def setcfg(ch, **kv):
    for name, v in kv.items():
        cfg = SConfig(globals()[name], v)
        ok(lib.PassThruIoctl(ch, SET_CONFIG, C.byref(SConfigList(1, C.pointer(cfg))), None), f"{name} {v}")


def read(ch, timeout_ms):
    m, n = Msg(), C.c_uint32(1)
    if lib.PassThruReadMsgs(ch, C.byref(m), C.byref(n), timeout_ms) or not n.value:
        return None
    return m


def show(m, t0):
    tag = "echo" if m.RxStatus & TX_MSG_TYPE else "brk " if m.RxStatus & RX_BREAK else "rx  "
    print(f"{tag} {(time.time() - t0) * 1000:8.1f} ms {bytes(m.Data[:m.DataSize]).hex(' ')}", flush=True)


def write(ch, h):
    m, n = msg(bytes.fromhex(h)), C.c_uint32(1)
    ok(lib.PassThruWriteMsgs(ch, C.byref(m), C.byref(n), 1000), f"write {h}")


def drain(ch, secs, t0):
    end = time.time() + secs
    while time.time() < end:
        m = read(ch, 50)
        if m:
            show(m, t0)


def ecu(ch, addr, secs, t0):
    end = time.time() + secs
    while time.time() < end:
        m = read(ch, 50)
        if not m or m.RxStatus & TX_MSG_TYPE:
            continue
        d = bytes(m.Data[:m.DataSize])
        show(m, t0)
        if not d:
            continue
        hl = 3 + (not d[0] & 0x3F)  # format, target, source (+ length byte)
        if len(d) <= hl or d[1] != addr:
            continue
        sid = d[hl]
        data = bytes([0xC1, 0xEF, 0x8F]) if sid == 0x81 else bytes([sid + 0x40])
        write(ch, bytes([0x80 | len(data), d[2], addr]).hex() + data.hex())
        print(f"     {(time.time() - t0) * 1000:8.1f} ms answered {data.hex(' ')}", flush=True)


def main():
    pin, mode, a = int(sys.argv[1]), sys.argv[2], sys.argv[3:]
    dev, ch, fid = C.c_uint32(), C.c_uint32(), C.c_uint32()
    ok(lib.PassThruOpen(None, C.byref(dev)), "PassThruOpen")
    try:
        ok(lib.PassThruConnect(dev, ISO14230_PS, 0, 10400, C.byref(ch)), "Connect ISO14230_PS")
        setcfg(ch, J1962_PINS=pin << 8, P4_MIN=0, P3_MIN=40 if mode == "ecu" else 110)
        zero = msg(b"\0")
        ok(lib.PassThruStartMsgFilter(ch, PASS_FILTER, C.byref(zero), C.byref(zero), None, C.byref(fid)), "filter")
        print(f"K on pin {pin}, 10400", flush=True)
        t0 = time.time()
        if mode == "listen":
            drain(ch, float(a[0]), t0)
        elif mode == "ecu":
            ecu(ch, int(a[0], 16), float(a[1]), t0)
        elif mode == "fast":
            req, resp = msg(bytes.fromhex(a[0])), Msg()
            ok(lib.PassThruIoctl(ch, FAST_INIT, C.byref(req), C.byref(resp)), "FAST_INIT")
            print(f"fast init answer {bytes(resp.Data[:resp.DataSize]).hex(' ')}", flush=True)
            for h in a[1:]:
                write(ch, h)
                drain(ch, 0.4, t0)
        else:
            for h in a:
                write(ch, h)
                drain(ch, 0.4, t0)
        lib.PassThruDisconnect(ch)
    finally:
        lib.PassThruClose(dev)


if __name__ == "__main__":
    main()
