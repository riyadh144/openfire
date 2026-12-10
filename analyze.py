#!/usr/bin/env python3
"""
analyze.py - make sense of a capture.py session (USBPcap .pcap / .pcapng files).

Runs anywhere (Windows, Mac, Linux), standard library only.

  python analyze.py SESSION devices                 every USB device seen, VID/PID, endpoints, traffic
  python analyze.py SESSION steps                   traffic summary per test step
  python analyze.py SESSION dump [--step jog_xp*]   decoded packets (repeats collapsed)
  python analyze.py SESSION fields [--step ...]     which byte offsets are constant / changing
  python analyze.py SESSION compare jog_xp_slow jog_xm_slow
                                                    byte offsets that differ between two steps
  python analyze.py SESSION csv out.csv             every packet of the target device, for Excel etc.

SESSION is a folder made by capture.py, or a single .pcap/.pcapng file.
The target device is taken from --vid/--pid, else session.json, else the device with the
most non-control traffic (a warning is printed).
"""

import argparse
import collections
import csv
import fnmatch
import json
import struct
import sys
from pathlib import Path

LINKTYPE_USBPCAP = 249
TTYPE = {0: "iso", 1: "intr", 2: "ctrl", 3: "bulk", 0xFE: "irp", 0xFF: "?"}  # USBPcap numbering
EP_TYPE = {0: "ctrl", 1: "iso", 2: "bulk", 3: "intr"}        # endpoint descriptor numbering
USB_CLASS = {0x00: "per-interface", 0x02: "CDC", 0x03: "HID", 0x08: "mass-storage", 0x09: "hub",
             0x0A: "CDC-data", 0xFF: "vendor-specific"}
STD_REQ = {0: "GET_STATUS", 1: "CLEAR_FEATURE", 3: "SET_FEATURE", 5: "SET_ADDRESS",
           6: "GET_DESCRIPTOR", 7: "SET_DESCRIPTOR", 8: "GET_CONFIGURATION",
           9: "SET_CONFIGURATION", 10: "GET_INTERFACE", 11: "SET_INTERFACE"}
HID_REQ = {1: "GET_REPORT", 2: "GET_IDLE", 3: "GET_PROTOCOL", 9: "SET_REPORT", 10: "SET_IDLE",
           11: "SET_PROTOCOL"}
USBPCAP_HDR = struct.Struct("<HQIHBHHBBI")  # 27 bytes, little endian, packed


# =============================================================================== reading
def read_records(path):
    buf = Path(path).read_bytes()
    if len(buf) < 24:
        return
    if buf[:4] == b"\x0a\x0d\x0d\x0a":
        yield from _read_pcapng(buf)
    else:
        yield from _read_pcap(buf)


def _read_pcap(buf):
    for e in ("<", ">"):
        magic = struct.unpack(e + "I", buf[:4])[0]
        if magic in (0xA1B2C3D4, 0xA1B23C4D):
            break
    else:
        raise ValueError("not a pcap/pcapng file")
    scale = 1e-9 if magic == 0xA1B23C4D else 1e-6
    linktype = struct.unpack(e + "I", buf[20:24])[0]
    off = 24
    while off + 16 <= len(buf):
        sec, frac, incl, _orig = struct.unpack(e + "IIII", buf[off:off + 16])
        off += 16
        data = buf[off:off + incl]
        off += incl
        if len(data) < incl:  # file cut off mid-packet (capture was killed) - stop cleanly
            break
        yield sec + frac * scale, linktype, data


def _read_pcapng(buf):
    off, e, ifaces = 0, "<", []
    while off + 12 <= len(buf):
        btype_raw = buf[off:off + 4]
        if btype_raw == b"\x0a\x0d\x0d\x0a":
            e = "<" if buf[off + 8:off + 12] == b"\x4d\x3c\x2b\x1a" else ">"
            ifaces = []
        btype = struct.unpack(e + "I", btype_raw)[0]
        blen = struct.unpack(e + "I", buf[off + 4:off + 8])[0]
        if blen < 12 or off + blen > len(buf):
            break
        body = buf[off + 8:off + blen - 4]
        if btype == 1:  # Interface Description Block
            lt = struct.unpack(e + "H", body[:2])[0]
            res, o = 1e-6, 8
            while o + 4 <= len(body):
                code, ln = struct.unpack(e + "HH", body[o:o + 4])
                o += 4
                if code == 0:
                    break
                if code == 9 and ln >= 1:
                    v = body[o]
                    res = 2.0 ** -(v & 0x7F) if v & 0x80 else 10.0 ** -v
                o += (ln + 3) & ~3
            ifaces.append((lt, res))
        elif btype == 6 and ifaces:  # Enhanced Packet Block
            iid, th, tl, cap, _orig = struct.unpack(e + "IIIII", body[:20])
            lt, res = ifaces[iid] if iid < len(ifaces) else ifaces[0]
            yield ((th << 32) | tl) * res, lt, body[20:20 + cap]
        off += blen


# =============================================================================== decoding
class Pkt:
    __slots__ = ("t", "bus", "dev", "ep", "tt", "info", "stage", "status", "irp", "kind", "data", "step")

    def __init__(self, **kw):
        for k in self.__slots__:
            setattr(self, k, kw.get(k))

    @property
    def epn(self):
        return self.ep & 0x7F


def decode(ts, data):
    """USBPcap record -> Pkt, or None. kind is OUT / IN / SETUP / ERR / None (no payload)."""
    if len(data) < USBPCAP_HDR.size:
        return None
    hl, irp, status, _func, info, bus, dev, ep, tt, dlen = USBPCAP_HDR.unpack_from(data)
    stage = data[27] if tt == 2 and hl >= 28 and len(data) > 27 else None
    payload = bytes(data[hl:hl + dlen])
    completion = bool(info & 1)
    kind = None
    if completion and status != 0:
        kind = "ERR"
    elif tt == 2:
        if not completion and stage == 0 and len(payload) == 8:
            kind = "SETUP"
        elif payload:
            kind = "IN" if completion else "OUT"
    elif tt in (1, 3) and payload:
        if ep & 0x80 and completion:
            kind = "IN"
        elif not (ep & 0x80) and not completion:
            kind = "OUT"
    elif tt == 0 and payload:
        kind = "IN" if ep & 0x80 else "OUT"
    return Pkt(t=ts, bus=bus, dev=dev, ep=ep, tt=tt, info=info, stage=stage, status=status,
               irp=irp, kind=kind, data=payload)


class Device:
    def __init__(self, key):
        self.key = key
        self.vid = self.pid = None
        self.dev_class = None
        self.interfaces = []  # (num, class, subclass, protocol)
        self.endpoints = {}   # addr -> (type, maxpacket, interval)
        self.strings = {}
        self.pkts = []

    @property
    def name(self):
        vp = f"{self.vid:04X}:{self.pid:04X}" if self.vid is not None else "????:????"
        return f"bus{self.key[0]}.dev{self.key[1]} [{vp}]"

    def absorb_descriptor(self, d):
        if len(d) >= 18 and d[0] == 18 and d[1] == 1:
            self.dev_class = d[4]
            self.vid, self.pid = struct.unpack_from("<HH", d, 8)
        elif len(d) >= 9 and d[0] == 9 and d[1] == 2:
            o = 0
            while o + 2 <= len(d):
                ln, typ = d[o], d[o + 1]
                if ln < 2:
                    break
                if typ == 4 and ln >= 9 and o + 9 <= len(d):
                    iface = (d[o + 2], d[o + 5], d[o + 6], d[o + 7])
                    if iface not in self.interfaces:
                        self.interfaces.append(iface)
                elif typ == 5 and ln >= 7 and o + 7 <= len(d):
                    addr, attr = d[o + 2], d[o + 3]
                    mps = struct.unpack_from("<H", d, o + 4)[0]
                    self.endpoints[addr] = (EP_TYPE[attr & 3], mps, d[o + 6])
                o += ln


def load(paths):
    devices = {}
    pending_setup = {}
    for p in paths:
        for ts, lt, raw in read_records(p):
            if lt != LINKTYPE_USBPCAP:
                continue
            pk = decode(ts, raw)
            if pk is None:
                continue
            key = (pk.bus, pk.dev)
            dv = devices.get(key) or devices.setdefault(key, Device(key))
            if pk.kind == "SETUP":
                pending_setup[(key, pk.irp)] = pk.data
            if pk.tt == 2 and pk.kind == "IN":
                setup = pending_setup.get((key, pk.irp))
                d = pk.data
                if setup and setup[1] == 6 and (setup[3] == 3) and len(d) > 2 and d[1] == 3:
                    try:
                        dv.strings[setup[2]] = d[2:d[0]].decode("utf-16-le", "replace")
                    except Exception:
                        pass
                else:
                    dv.absorb_descriptor(d)
            if pk.kind:
                dv.pkts.append(pk)
    for dv in devices.values():
        dv.pkts.sort(key=lambda x: x.t)
    return devices


# =============================================================================== session
def session_files(target):
    target = Path(target)
    if target.is_file():
        return [target], None, []
    pcaps = sorted(list(target.glob("*.pcap")) + list(target.glob("*.pcapng")))
    if not pcaps:
        sys.exit(f"No .pcap/.pcapng files in {target}")
    sess = json.loads((target / "session.json").read_text()) if (target / "session.json").exists() else None
    steps = []
    mf = target / "markers.jsonl"
    if mf.exists():
        open_ = {}
        for line in mf.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            m = json.loads(line)
            k = (m.get("label"), m.get("attempt", 1))
            if m["event"] == "start":
                open_[k] = m
            elif m["event"] == "end" and k in open_:
                s = open_.pop(k)
                steps.append({"label": k[0], "attempt": k[1], "t0": s["t"], "t1": m["t"],
                              "note": m.get("note", ""), "description": s.get("description", "")})
    return pcaps, sess, steps


def step_name(s):
    return s["label"] + (f"#{s['attempt']}" if s["attempt"] > 1 else "")


def assign_steps(pkts, steps):
    for pk in pkts:
        pk.step = "-"
        for s in steps:
            if s["t0"] <= pk.t <= s["t1"]:
                pk.step = step_name(s)
                break


def pick_target(devices, args, sess):
    vid = int(args.vid, 16) if args.vid else None
    pid = int(args.pid, 16) if args.pid else None
    if vid is None and sess and sess.get("target"):
        vid, pid = int(sess["target"]["vid"], 16), int(sess["target"]["pid"], 16)
    if args.bus is not None and args.device is not None:
        return [d for k, d in devices.items() if k == (args.bus, args.device)]
    if vid is not None:
        hit = [d for d in devices.values() if d.vid == vid and (pid is None or d.pid == pid)]
        if hit:
            return hit
        print(f"warning: no device with VID {vid:04X}" + (f" PID {pid:04X}" if pid is not None else "")
              + " in the capture (descriptors missing?). Falling back to a guess.", file=sys.stderr)

    def score(d):
        return sum(1 for p in d.pkts if p.tt != 2 and p.kind in ("IN", "OUT"))
    cands = sorted(devices.values(), key=score, reverse=True)
    if not cands or score(cands[0]) == 0:
        sys.exit("No device with data traffic found.")
    print(f"warning: guessing target = {cands[0].name} (most non-control traffic). "
          f"Use --vid/--pid to choose.", file=sys.stderr)
    return [cands[0]]


def select(pkts, patterns):
    if not patterns:
        return pkts
    return [p for p in pkts if any(fnmatch.fnmatch(p.step, pat) for pat in patterns)]


# =============================================================================== formatting
def hx(b, limit=None):
    s = " ".join(f"{x:02x}" for x in (b if limit is None else b[:limit]))
    return s + (" ..." if limit is not None and len(b) > limit else "")


def ascii_hint(b):
    if not b:
        return ""
    printable = sum(1 for x in b if 32 <= x < 127 or x in (9, 10, 13))
    if printable / len(b) > 0.8:
        return "  |" + "".join(chr(x) if 32 <= x < 127 else "." for x in b) + "|"
    return ""


def describe_setup(d):
    bm, req = d[0], d[1]
    wv, wi, wl = struct.unpack_from("<HHH", d, 2)
    typ = (bm >> 5) & 3
    dirn = "IN " if bm & 0x80 else "OUT"
    if typ == 0:
        name = STD_REQ.get(req, f"std_req_{req}")
    elif typ == 1:
        name = "class:" + HID_REQ.get(req, f"req_{req}")
    elif typ == 2:
        name = f"VENDOR req=0x{req:02x}"
    else:
        name = f"reserved req=0x{req:02x}"
    return f"{dirn} {name} wValue=0x{wv:04x} wIndex=0x{wi:04x} wLength={wl}"


def label(pk):
    return f"{pk.kind:5} ep{pk.epn:02x} {TTYPE.get(pk.tt, '?'):4}"


# =============================================================================== commands
def cmd_devices(devices, target, steps, args):
    tkeys = {d.key for d in target}
    for dv in sorted(devices.values(), key=lambda d: d.key):
        mark = "  <== TARGET" if dv.key in tkeys else ""
        print(f"\n{dv.name}{mark}")
        if dv.strings:
            print("  strings  : " + ", ".join(f"{v!r}" for _, v in sorted(dv.strings.items())))
        if dv.dev_class is not None:
            print(f"  class    : {USB_CLASS.get(dv.dev_class, hex(dv.dev_class))}")
        for num, c, sc, pr in dv.interfaces:
            print(f"  interface: #{num} class={USB_CLASS.get(c, hex(c))} sub=0x{sc:02x} proto=0x{pr:02x}")
        for addr, (t, mps, iv) in sorted(dv.endpoints.items()):
            print(f"  endpoint : 0x{addr:02x} {'IN ' if addr & 0x80 else 'OUT'} {t:4} maxpacket={mps} interval={iv}")
        c = collections.Counter((p.kind, p.epn, p.tt) for p in dv.pkts)
        for (kind, epn, tt), n in sorted(c.items(), key=lambda x: -x[1]):
            nbytes = sum(len(p.data) for p in dv.pkts if (p.kind, p.epn, p.tt) == (kind, epn, tt))
            print(f"  traffic  : {kind:5} ep{epn:02x} {TTYPE.get(tt, f"t{tt}"):4} {n:8,} pkts {nbytes:10,} bytes")


def cmd_steps(devices, target, steps, args):
    pkts = [p for d in target for p in d.pkts]
    if not steps:
        print("No markers.jsonl - nothing to split by. Use 'dump' on the whole capture.")
        return
    order = [step_name(s) for s in steps] + ["-"]
    by = collections.defaultdict(list)
    for p in pkts:
        by[p.step].append(p)
    smap = {step_name(s): s for s in steps}
    for name in order:
        ps = by.get(name, [])
        s = smap.get(name)
        dur = f"{s['t1'] - s['t0']:6.1f}s" if s else "      "
        print(f"\n{name:22} {dur}  {len(ps):7,} pkts" + (f"   note: {s['note']}" if s and s['note'] else ""))
        c = collections.Counter((p.kind, p.epn, p.tt) for p in ps)
        for (kind, epn, tt), n in sorted(c.items()):
            grp = [p for p in ps if (p.kind, p.epn, p.tt) == (kind, epn, tt)]
            uniq = collections.Counter(p.data for p in grp)
            lens = sorted({len(p.data) for p in grp})
            print(f"    {kind:5} ep{epn:02x} {TTYPE.get(tt, f"t{tt}"):4} {n:6,} pkts  {len(uniq):5,} unique  len={lens[:6]}"
                  + ("..." if len(lens) > 6 else ""))
            for data, k in uniq.most_common(args.top):
                print(f"        x{k:<6} {hx(data, 32)}")


def cmd_dump(devices, target, steps, args):
    pkts = select([p for d in target for p in d.pkts], args.step)
    if not pkts:
        print("No packets match.")
        return
    t0 = pkts[0].t
    cur_step = None
    i, shown = 0, 0
    while i < len(pkts):
        p = pkts[i]
        if p.step != cur_step:
            cur_step = p.step
            print(f"\n----- step: {cur_step} -----")
        j = i + 1
        if not args.raw:
            while (j < len(pkts) and pkts[j].step == p.step and pkts[j].kind == p.kind
                   and pkts[j].ep == p.ep and pkts[j].data == p.data):
                j += 1
        n = j - i
        rel = p.t - t0
        if p.kind == "SETUP":
            body = describe_setup(p.data) + "   [" + hx(p.data) + "]"
        elif p.kind == "ERR":
            body = f"status=0x{p.status:08x}"
        else:
            body = f"len={len(p.data):3}  {hx(p.data, args.width)}{ascii_hint(p.data)}"
        rep = ""
        if n > 1:
            span = pkts[j - 1].t - p.t
            rep = f"   x{n} over {span:.3f}s" + (f" (~{1000 * span / (n - 1):.1f} ms apart)" if span else "")
        print(f"{rel:10.4f}  {label(p)}  {body}{rep}")
        shown += 1
        if args.limit and shown >= args.limit:
            print(f"... stopped after {args.limit} lines (--limit)")
            break
        i = j


def groups(pkts):
    g = collections.defaultdict(list)
    for p in pkts:
        if p.kind in ("IN", "OUT"):
            g[(p.kind, p.epn, len(p.data))].append(p.data)
    return g


def cmd_fields(devices, target, steps, args):
    pkts = select([p for d in target for p in d.pkts], args.step)
    for (kind, epn, ln), datas in sorted(groups(pkts).items()):
        if len(datas) < 2 or ln == 0:
            continue
        print(f"\n{kind} ep{epn:02x} len={ln}  ({len(datas)} packets, {len(set(datas))} unique)")
        const_row, varying = [], []
        for o in range(ln):
            col = [d[o] for d in datas]
            vals = set(col)
            if len(vals) == 1:
                const_row.append(f"{col[0]:02x}")
            else:
                const_row.append("**")
                diffs = [(b - a) & 0xFF for a, b in zip(col, col[1:]) if a != b]
                counter = diffs and sum(1 for x in diffs if x == 1) / len(diffs) > 0.8
                seq = []
                for v in col:  # first few distinct values in order of appearance
                    if not seq or seq[-1] != v:
                        seq.append(v)
                    if len(seq) >= 10:
                        break
                varying.append((o, len(vals), min(vals), max(vals), counter, seq))
        for k in range(0, ln, 16):
            print(f"  {k:4}: " + " ".join(const_row[k:k + 16]))
        for o, nv, lo, hi, counter, seq in varying:
            tag = "  <- looks like a counter" if counter else ""
            print(f"    offset {o:3}: {nv:4} values  min={lo:02x} max={hi:02x}  "
                  f"seq: {' '.join(f'{v:02x}' for v in seq)}{tag}")


def cmd_compare(devices, target, steps, args):
    allp = [p for d in target for p in d.pkts]
    ga = groups(select(allp, [args.a]))
    gb = groups(select(allp, [args.b]))
    if not ga or not gb:
        sys.exit(f"No data packets in one of the steps ({args.a}: {len(ga)} groups, {args.b}: {len(gb)} groups). "
                 "Check names with the 'steps' command.")
    for key in sorted(set(ga) | set(gb)):
        kind, epn, ln = key
        if key not in ga or key not in gb:
            where = args.a if key in ga else args.b
            n = len(ga.get(key, gb.get(key)))
            print(f"\n{kind} ep{epn:02x} len={ln}: only in {where} ({n} pkts)")
            for d in sorted(set(ga.get(key, gb.get(key))))[:5]:
                print(f"    {hx(d, 48)}")
            continue
        da, db = ga[key], gb[key]
        diffs = []
        for o in range(ln):
            sa, sb = {d[o] for d in da}, {d[o] for d in db}
            if sa != sb:
                diffs.append((o, sa, sb))
        if not diffs:
            continue
        print(f"\n{kind} ep{epn:02x} len={ln}  ({len(da)} vs {len(db)} pkts) - {len(diffs)} offsets differ")
        for o, sa, sb in diffs[:args.max]:
            fa = " ".join(f"{v:02x}" for v in sorted(sa)[:8]) + (" .." if len(sa) > 8 else "")
            fb = " ".join(f"{v:02x}" for v in sorted(sb)[:8]) + (" .." if len(sb) > 8 else "")
            print(f"    offset {o:3}:  {args.a}: {fa:28}  {args.b}: {fb}")


def cmd_csv(devices, target, steps, args):
    pkts = [p for d in target for p in d.pkts]
    t0 = pkts[0].t if pkts else 0
    with open(args.out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_s", "rel_s", "step", "device", "kind", "endpoint", "transfer", "len", "status", "hex"])
        for p in pkts:
            w.writerow([f"{p.t:.6f}", f"{p.t - t0:.6f}", p.step, f"{p.bus}.{p.dev}", p.kind,
                        f"0x{p.ep:02x}", TTYPE.get(p.tt), len(p.data), f"0x{p.status:08x}", p.data.hex(" ")])
    print(f"Wrote {len(pkts):,} packets to {args.out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("session", help="capture session folder or a .pcap/.pcapng file")
    ap.add_argument("--vid", help="target vendor id, hex (e.g. 0483)")
    ap.add_argument("--pid", help="target product id, hex")
    ap.add_argument("--bus", type=int, help="target bus number (with --device)")
    ap.add_argument("--device", type=int, help="target device address (with --bus)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("devices")
    s = sub.add_parser("steps")
    s.add_argument("--top", type=int, default=3, help="most common payloads to show per group")
    d = sub.add_parser("dump")
    d.add_argument("--step", nargs="*", help="step names / wildcards, e.g. jog_x* torch_on")
    d.add_argument("--raw", action="store_true", help="do not collapse repeated packets")
    d.add_argument("--width", type=int, default=64, help="max bytes of hex per line")
    d.add_argument("--limit", type=int, default=0, help="stop after N lines")
    f = sub.add_parser("fields")
    f.add_argument("--step", nargs="*")
    c = sub.add_parser("compare")
    c.add_argument("a")
    c.add_argument("b")
    c.add_argument("--max", type=int, default=64, help="max offsets listed per group")
    o = sub.add_parser("csv")
    o.add_argument("out")
    args = ap.parse_args()

    pcaps, sess, steps = session_files(args.session)
    devices = load(pcaps)
    if not devices:
        sys.exit("No USBPcap packets found (is this a USBPcap capture?).")
    target = pick_target(devices, args, sess)
    for dv in devices.values():
        assign_steps(dv.pkts, steps)
    {"devices": cmd_devices, "steps": cmd_steps, "dump": cmd_dump, "fields": cmd_fields,
     "compare": cmd_compare, "csv": cmd_csv}[args.cmd](devices, target, steps, args)


if __name__ == "__main__":
    main()
