#!/usr/bin/env python3
"""J1850 VPW on pin 2 through libj2534_sm2.so, for a splitter with another VPW node.

    python3 test_vpw.py [4x] listen SECS      print every frame for SECS
    python3 test_vpw.py [4x] send HEX...      send each frame (no CRC), print what comes back for 1 s
    4x connects at 41600, live4x connects at 10400 and switches with SET_CONFIG DATA_RATE
"""
import ctypes as C
import os
import sys
import time

J1850VPW, PASS_FILTER, SET_CONFIG, DATA_RATE, LOOPBACK, TX_MSG_TYPE = 1, 1, 2, 1, 3, 1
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
    m = Msg(ProtocolID=J1850VPW, DataSize=len(data))
    C.memmove(m.Data, data, len(data))
    return m


def show(ch, secs):
    end, m, n = time.time() + secs, Msg(), C.c_uint32()
    while time.time() < end:
        n.value = 1
        if lib.PassThruReadMsgs(ch, C.byref(m), C.byref(n), 100) or not n.value:
            continue
        d = bytes(m.Data[:m.DataSize])
        tag = "echo" if m.RxStatus & TX_MSG_TYPE else "rx  "
        print(f"{tag} ts={m.Timestamp} st={m.RxStatus:#x} edi={m.ExtraDataIndex} {d.hex(' ')}", flush=True)


def main():
    a = sys.argv[1:]
    live = a[0] == "live4x"
    rate = 41600 if a[0] == "4x" else 10400
    a = a[1:] if a[0] in ("4x", "live4x") else a
    dev, ch, fid = C.c_uint32(), C.c_uint32(), C.c_uint32()
    ok(lib.PassThruOpen(None, C.byref(dev)), "PassThruOpen")
    try:
        ok(lib.PassThruConnect(dev, J1850VPW, 0, rate, C.byref(ch)), f"Connect J1850VPW {rate}")
        zero = msg(b"\0")
        ok(lib.PassThruStartMsgFilter(ch, PASS_FILTER, C.byref(zero), C.byref(zero), None, C.byref(fid)), "filter")
        cfg = SConfig(LOOPBACK, 1)
        ok(lib.PassThruIoctl(ch, SET_CONFIG, C.byref(SConfigList(1, C.pointer(cfg))), None), "LOOPBACK")
        if live:
            cfg = SConfig(DATA_RATE, 41600)
            ok(lib.PassThruIoctl(ch, SET_CONFIG, C.byref(SConfigList(1, C.pointer(cfg))), None), "DATA_RATE 41600")
            rate = 41600
        print(f"connected {rate}", flush=True)
        if a[0] == "listen":
            show(ch, float(a[1]))
        else:
            for h in a[1:]:
                m, n = msg(bytes.fromhex(h)), C.c_uint32(1)
                t = time.time()
                ok(lib.PassThruWriteMsgs(ch, C.byref(m), C.byref(n), 1000), f"write {h}")
                print(f"sent {h} in {(time.time() - t) * 1000:.1f} ms", flush=True)
                show(ch, 0.3)
            show(ch, 1)
        lib.PassThruDisconnect(ch)
    finally:
        lib.PassThruClose(dev)


if __name__ == "__main__":
    main()
