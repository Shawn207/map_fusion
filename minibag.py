"""Minimal ROS1 bag (v2.0) reader: no ROS / rosbags dependency."""
import bz2
import struct

try:
    import lz4.frame as _lz4
except Exception:  # pragma: no cover
    _lz4 = None


def _hdr(buf):
    out, i = {}, 0
    while i < len(buf):
        (n,) = struct.unpack_from("<I", buf, i)
        i += 4
        k, v = buf[i:i + n].split(b"=", 1)
        out[k.decode()] = v
        i += n
    return out


def _records(buf, pos=0, end=None):
    end = len(buf) if end is None else end
    while pos < end:
        (hl,) = struct.unpack_from("<I", buf, pos)
        h = _hdr(buf[pos + 4:pos + 4 + hl])
        pos += 4 + hl
        (dl,) = struct.unpack_from("<I", buf, pos)
        yield h, pos + 4, dl
        pos += 4 + dl


def _decomp(kind, data):
    if kind == b"none":
        return data
    if kind == b"bz2":
        return bz2.decompress(data)
    if kind == b"lz4":
        return _lz4.decompress(data)
    raise ValueError(kind)


class Bag:
    def __init__(self, path):
        self.f = open(path, "rb")
        assert self.f.readline().startswith(b"#ROSBAG V2.0")
        import mmap
        self.m = mmap.mmap(self.f.fileno(), 0, access=mmap.ACCESS_READ)
        self.start = self.f.tell()
        self.conns = {}      # conn id -> dict(topic, type, md5, msgdef)
        self.counts = {}     # conn id -> count
        self.chunks = []     # (pos, start_ns, end_ns)
        it = _records(self.m, self.start)
        h, dpos, dl = next(it)
        assert h["op"] == b"\x03"
        (index_pos,) = struct.unpack("<q", h["index_pos"])
        for h, dpos, dl in _records(self.m, index_pos):
            op = h["op"][0]
            if op == 7:
                c = struct.unpack("<I", h["conn"])[0]
                d = _hdr(self.m[dpos:dpos + dl])
                self.conns[c] = dict(topic=h["topic"].decode(), type=d["type"].decode(),
                                     md5=d["md5sum"].decode(),
                                     msgdef=d.get("message_definition", b"").decode(errors="replace"))
            elif op == 6:
                cpos = struct.unpack("<q", h["chunk_pos"])[0]
                st = struct.unpack("<II", h["start_time"])
                et = struct.unpack("<II", h["end_time"])
                self.chunks.append((cpos, st[0] * 10**9 + st[1], et[0] * 10**9 + et[1]))
                n = struct.unpack("<I", h["count"])[0]
                for j in range(n):
                    c, k = struct.unpack_from("<II", self.m, dpos + 8 * j)
                    self.counts[c] = self.counts.get(c, 0) + k
        self.chunks.sort()
        self.t0 = min(c[1] for c in self.chunks) if self.chunks else 0
        self.t1 = max(c[2] for c in self.chunks) if self.chunks else 0

    def topics(self):
        out = {}
        for c, d in self.conns.items():
            e = out.setdefault(d["topic"], dict(type=d["type"], n=0))
            e["n"] += self.counts.get(c, 0)
        return out

    def messages(self, topics=None):
        """Yield (topic, t_ns, raw_bytes) in chunk order (approx. time order)."""
        want = {c for c, d in self.conns.items() if topics is None or d["topic"] in topics}
        for cpos, _, _ in self.chunks:
            (hl,) = struct.unpack_from("<I", self.m, cpos)
            h = _hdr(self.m[cpos + 4:cpos + 4 + hl])
            (dl,) = struct.unpack_from("<I", self.m, cpos + 4 + hl)
            data = _decomp(h["compression"], self.m[cpos + 8 + hl:cpos + 8 + hl + dl])
            for rh, dpos, rdl in _records(data):
                if rh["op"][0] != 2:
                    continue
                c = struct.unpack("<I", rh["conn"])[0]
                if c not in want:
                    continue
                s, ns = struct.unpack("<II", rh["time"])
                yield self.conns[c]["topic"], s * 10**9 + ns, data[dpos:dpos + rdl]


# ---- tiny deserializers -------------------------------------------------
class R:
    def __init__(self, b):
        self.b, self.i = b, 0

    def u(self, fmt):
        v = struct.unpack_from("<" + fmt, self.b, self.i)
        self.i += struct.calcsize("<" + fmt)
        return v if len(v) > 1 else v[0]

    def s(self):
        n = self.u("I")
        v = bytes(self.b[self.i:self.i + n])
        self.i += n
        return v.decode(errors="replace")

    def header(self):
        seq = self.u("I")
        sec, nsec = self.u("II")
        return dict(seq=seq, stamp=sec + nsec * 1e-9, frame=self.s())


def parse_odometry(b):
    r = R(b)
    h = r.header()
    child = r.s()
    p = r.u("3d")
    q = r.u("4d")  # x y z w
    return dict(h, child=child, p=p, q=q)


def parse_pose_stamped(b):
    r = R(b)
    h = r.header()
    return dict(h, p=r.u("3d"), q=r.u("4d"))


def parse_pc2_meta(b):
    r = R(b)
    h = r.header()
    height, width = r.u("II")
    nf = r.u("I")
    fields = []
    for _ in range(nf):
        name = r.s()
        off, dt, cnt = r.u("IBI")
        fields.append((name, off, dt, cnt))
    be = r.u("B")
    point_step, row_step = r.u("II")
    n = r.u("I")
    data_off = r.i
    return dict(h, height=height, width=width, fields=fields, point_step=point_step,
                npts=n // max(point_step, 1), data_off=data_off, data_len=n)


def parse_tf(b):
    r = R(b)
    out = []
    for _ in range(r.u("I")):
        h = r.header()
        child = r.s()
        out.append(dict(h, child=child, p=r.u("3d"), q=r.u("4d")))
    return out
