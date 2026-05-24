"""Read a .pcd point cloud (ascii, binary or binary_compressed) as an (N, 3) float array.

No PCL or Open3D needed: binary_compressed is LZF, decoded here in plain Python (about
half a minute for a 200 MB town).
"""
import numpy as np

_TYPES = {("F", 4): np.float32, ("F", 8): np.float64, ("U", 1): np.uint8, ("U", 2): np.uint16,
          ("U", 4): np.uint32, ("I", 1): np.int8, ("I", 2): np.int16, ("I", 4): np.int32}


def _lzf_decompress(src, out_len):
    out = bytearray(out_len)
    i = o = 0
    n = len(src)
    while i < n:
        ctrl = src[i]
        i += 1
        if ctrl < 32:                       # literal run of ctrl + 1 bytes
            run = ctrl + 1
            out[o:o + run] = src[i:i + run]
            i += run
            o += run
        else:                               # back reference
            length = ctrl >> 5
            if length == 7:
                length += src[i]
                i += 1
            ref = o - ((ctrl & 0x1F) << 8) - src[i] - 1
            i += 1
            length += 2
            if ref + length <= o:           # no overlap: one slice copy
                out[o:o + length] = out[ref:ref + length]
            else:                           # overlapping run repeats the last bytes
                for k in range(length):
                    out[o + k] = out[ref + k]
            o += length
    if o != out_len:
        raise ValueError(f"LZF: decoded {o} bytes, expected {out_len}")
    return bytes(out)


def read_pcd(path, carla_frame=False):
    """(N, 3) float64 x, y, z; points with a non-finite coordinate are dropped.
    carla_frame: the file is in CARLA's left-handed frame (CARLA's own HDMaps/*.pcd);
    y is negated to the right-handed ROS / Autoware frame the map is built in."""
    with open(path, "rb") as f:
        header = {}
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f"{path}: no DATA line")
            words = line.decode("ascii", "replace").split()
            if not words or words[0].startswith("#"):
                continue
            header[words[0].upper()] = words[1:]
            if words[0].upper() == "DATA":
                break
        body = f.read()
    fields = header["FIELDS"]
    sizes = [int(s) for s in header["SIZE"]]
    types = header["TYPE"]
    counts = [int(c) for c in header.get("COUNT", ["1"] * len(fields))]
    n = int(header["POINTS"][0])
    kind = header["DATA"][0].lower()
    dtypes = [np.dtype(_TYPES[(t, s)]) for t, s in zip(types, sizes)]
    cols = {}
    if kind == "ascii":
        data = np.loadtxt(body.decode("ascii").splitlines(), ndmin=2)
        k = 0
        for name, c in zip(fields, counts):
            cols[name] = data[:, k]
            k += c
    elif kind == "binary":
        rec = np.dtype([(name, dt, (c,)) if c > 1 else (name, dt)
                        for name, dt, c in zip(fields, dtypes, counts)])
        arr = np.frombuffer(body[:n * rec.itemsize], rec)
        cols = {name: arr[name] for name in fields}
    elif kind == "binary_compressed":
        packed, raw = np.frombuffer(body[:8], "<u4")
        data = _lzf_decompress(body[8:8 + int(packed)], int(raw))
        off = 0                             # field by field, each over all points
        for name, dt, c in zip(fields, dtypes, counts):
            size = n * c * dt.itemsize
            cols[name] = np.frombuffer(data[off:off + size], dt).reshape(n, c)[:, 0]
            off += size
    else:
        raise ValueError(f"{path}: unsupported DATA {kind}")
    xyz = np.stack([cols["x"], cols["y"], cols["z"]], axis=1).astype(np.float64)
    if carla_frame:
        xyz[:, 1] *= -1.0
    return xyz[np.isfinite(xyz).all(axis=1)]
