#!/usr/bin/env python3
"""Make a camera's colour tuning out of the phone's HyperOS tuning file.

The input is the vendor's Parameter Parser V6.0.7 tuned binary from HyperOS
(/odm/lib64/camera/com.qti.tuned.<phone>_<maker>_<sensor>_<camera>.bin).  The
output is the RWCISP02 file components/camera/src/camera_isp.c loads.  Neither
the vendor's binary nor this derived file is part of the repository.

usage: camtuning_v6.py [--camera front|ultra|wide|tele] TUNED.bin OUT.isp

The camera is read from the file name (`_front_`, `_ultra_`, `_wide_`,
`_tele_`); --camera is for callers that already know it.

The V6 file is a "QTI Chromatix Header" with hashed modules.  Only three are
needed, all from their first (default) module instance:

  cc15_ipe_v2      the colour matrices (three modules' CCMs);
  lsc51_ofe_v2     the lens shading (four 17 x 13 channel grids);
  AWB references   ten R/G, B/G points, in the order in REFERENCE_CCTS.

Each module's trigger tree is a tree of 28-byte records:
    size, start, end, child_count, child_symbol, leaf_count, leaf_symbol
The leaf data is a length-delimited float array.  The matrices and shading are
sampled at the same lux/CCT points and with the same fixed branches as the
camtuning.py (V3) tool uses, then packed as RWCISP02.
"""
import argparse
import os
import struct
import sys

REFERENCE_CCTS = (10000, 7500, 6500, 5000, 4150, 4000, 3800, 2850, 2300, 1900)
CCT_RANGES = ((1000, 2500), (2500, 3500), (3500, 4500), (4500, 5750), (5750, 7000), (7000, 12000))
CCT_SAMPLES = (2000, 3000, 4000, 5000, 6500, 8000)

CCM_HASH = 0xFD3550F2CFF5DFAC          # cc15_ipe_v2
LSC_HASH = 0xD3BBC32851AB9C3B          # lsc51_ofe_v2
AWB_REFS_HASH = 0xC6DE541C4DF9EF94

# (lux trigger depth, CCT trigger depth, fixed triggers at the earlier depths)
CAMERAS = {
    "front": {
        "sensor": "ov50m", "output": "camera-ov50m-front.isp",
        "ccm": (4, 5, {0: 0.0, 1: 2.0, 2: 8.0, 3: 0.0}),
        "lsc": (4, 5, {0: 50.0, 1: 50.0, 2: 8.0, 3: 0.0}),
    },
    "ultra": {
        "sensor": "ov50m", "output": "camera-ov50m-ultra.isp",
        "ccm": (4, 5, {0: 0.0, 1: 2.0, 2: 8.0, 3: 0.0}),
        "lsc": (4, 5, {0: 50.0, 1: 50.0, 2: 8.0, 3: 0.0}),
    },
    "wide": {
        "sensor": "stx9500u", "output": "camera-stx9500u.isp",
        "ccm": (3, 4, {0: 2.0, 1: 2.0, 2: 0.0}),
        "lsc": (4, 5, {0: 50.0, 1: 50.0, 2: 8.0, 3: 0.0}),
    },
    "tele": {
        "sensor": "s5kgn8", "output": "camera-s5kgn8.isp",
        "ccm": (3, 4, {0: 50.0, 1: 50.0, 2: 50.0, 5: 5.0}),
        "lsc": (4, 5, {0: 50.0, 1: 50.0, 2: 8.0, 3: 0.0}),
    },
}


class TuningFile:
    def __init__(self, data):
        if not data.startswith(b"QTI Chromatix Header") or b"Parameter Parser V6." not in data[:0x60]:
            raise ValueError("not a Parameter Parser V6 tuned file")
        if struct.unpack_from("<I", data, 0x1C)[0] != len(data) - 8:
            raise ValueError("declared body size differs from the file size")
        _, directory, count = struct.unpack_from("<QII", data, 0x98)
        if count != 4:
            raise ValueError("not a four-section Chromatix container")
        sections = {}
        for i in range(count):
            kind, start, length = struct.unpack_from("<III", data, directory + i * 12)
            sections[kind] = (start, length)
        self.data_start, self.data_size = sections[1]
        self.data = data[self.data_start:self.data_start + self.data_size]
        sym_start, sym_size = sections[3]
        if sym_size % 12:
            raise ValueError("bad symbol table size")
        self.symbols = list(struct.iter_unpack("<III", data[sym_start:sym_start + sym_size]))
        mod_start, mod_size = sections[0]
        if mod_size % 32:
            raise ValueError("bad module directory size")
        self.modules = {}
        for name, _version, _type, mode, offset, size, _gid in struct.iter_unpack(
                "<Q6I", data[mod_start:mod_start + mod_size]):
            self.modules.setdefault(name, []).append((offset, size, mode))
        self._nodes = {}

    def symbol(self, sid):
        off, size, _ = self.symbols[sid]
        if off + size > len(self.data):
            raise ValueError(f"symbol {sid} outside the data section")
        return self.data[off:off + size]

    def module(self, name, size=None):
        entries = self.modules.get(name, [])
        if not entries:
            raise ValueError(f"module 0x{name:016X} is not in this tuning file")
        off, length, _mode = entries[0]
        if size is not None and length != size:
            raise ValueError(f"module 0x{name:016X} has size {length}, expected {size}")
        return self.data[off:off + length]

    def nodes(self, sid):
        nodes = self._nodes.get(sid)
        if nodes is None:
            data = self.symbol(sid)
            if not data or len(data) % 28:
                raise ValueError(f"symbol {sid} is not a trigger tree")
            nodes = []
            for off in range(0, len(data), 28):
                record = struct.unpack_from("<IffIIII", data, off)
                if record[0] != 24:
                    raise ValueError(f"trigger node {sid}+{off} has size {record[0]}, expected 24")
                nodes.append(record)
            nodes.sort(key=lambda r: (r[1], r[2]))
            self._nodes[sid] = nodes
        return nodes

    def leaf(self, sid, count):
        data = self.symbol(sid)
        floats = []
        offset = 4
        while len(floats) < count:
            if offset + 4 > len(data):
                raise ValueError(f"leaf {sid} is too short")
            length = struct.unpack_from("<I", data, offset)[0]
            offset += 4
            if length % 4 or offset + length > len(data):
                raise ValueError(f"leaf {sid} has a bad array length {length}")
            floats.extend(struct.unpack_from(f"<{length // 4}f", data, offset))
            offset += length
        return floats[:count]

    def evaluate(self, sid, values, level, count):
        nodes = self.nodes(sid)
        value = values[level]
        inside = [n for n in nodes if n[1] <= value <= n[2]]
        if inside:
            return self._node_value(inside[0], values, level, count)
        below = [n for n in nodes if n[2] < value]
        above = [n for n in nodes if n[1] > value]
        if not below:
            return self._node_value(above[0], values, level, count)
        if not above:
            return self._node_value(below[-1], values, level, count)
        low, high = below[-1], above[0]
        part = (value - low[2]) / max(high[1] - low[2], 1e-9)
        low_values = self._node_value(low, values, level, count)
        high_values = self._node_value(high, values, level, count)
        return [(1 - part) * a + part * b for a, b in zip(low_values, high_values)]

    def _node_value(self, node, values, level, count):
        _size, _start, _end, children, child_sid, leaves, leaf_sid = node
        if children:
            return self.evaluate(child_sid, values, level + 1, count)
        if leaves != 1:
            raise ValueError(f"trigger node has {leaves} leaves, expected 1")
        return self.leaf(leaf_sid, count)

    def paths(self, sid, path=()):
        for node in self.nodes(sid):
            here = path + ((node[1], node[2]),)
            if node[3]:
                yield from self.paths(node[4], here)
            else:
                yield here

    def tree(self, module_hash, config, count):
        lux_level, cct_level, fixed = config
        module = self.module(module_hash)
        root = struct.unpack_from("<I", module, len(module) - 4)[0]
        lights = sorted({path[lux_level] for path in self.paths(root)})
        out = bytearray(struct.pack("<I", len(lights)))
        for lux_from, lux_to in lights:
            lux = (lux_from + lux_to) * 0.5
            out += struct.pack("<ffI", lux_from, lux_to, len(CCT_SAMPLES))
            for (cct_min, cct_max), cct in zip(CCT_RANGES, CCT_SAMPLES):
                values = [50.0] * (max([lux_level, cct_level] + list(fixed)) + 1)
                for index, value in fixed.items():
                    values[index] = value
                values[lux_level] = lux
                values[cct_level] = float(cct)
                data = self.evaluate(root, values, 0, count)
                out += struct.pack("<ff", float(cct_min), float(cct_max))
                out += struct.pack(f"<{count}f", *data[:count])
        return bytes(out)

    def awb_references(self):
        module = self.module(AWB_REFS_HASH)
        pairs = []
        offset = 0x24
        while len(pairs) < len(REFERENCE_CCTS):
            if offset + 12 > len(module):
                raise ValueError("the AWB reference list is too short")
            length = struct.unpack_from("<I", module, offset)[0]
            if length != 8:
                raise ValueError("unexpected AWB reference element size")
            red_green, blue_green = struct.unpack_from("<ff", module, offset + 4)
            if red_green and blue_green:
                pairs.append((red_green, blue_green))
            offset += 12
        out = bytearray(struct.pack("<I", len(pairs)))
        for (red_green, blue_green), cct in zip(pairs, REFERENCE_CCTS):
            out += struct.pack("<3f", red_green, blue_green, float(cct))
        return bytes(out)


def camera_role(path):
    name = os.path.basename(path).lower()
    for role in CAMERAS:
        if f"_{role}_" in name:
            return role
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("tuned", help="HyperOS com.qti.tuned.*.bin (Parameter Parser V6.0.7)")
    parser.add_argument("out", help="RWCISP02 output file")
    parser.add_argument("--camera", choices=sorted(CAMERAS), help="camera role (otherwise read from the file name)")
    args = parser.parse_args()
    role = args.camera or camera_role(args.tuned)
    if role is None:
        sys.exit("camtuning_v6.py: cannot tell the camera from the file name; pass --camera front|ultra|wide|tele")
    config = CAMERAS[role]
    if config["sensor"] not in os.path.basename(args.tuned).lower():
        sys.exit(f"camtuning_v6.py: {args.tuned} is not a {config['sensor']} {role} tuning file")
    try:
        tuning = TuningFile(open(args.tuned, "rb").read())
        blob = b"RWCISP02"
        blob += tuning.tree(CCM_HASH, config["ccm"], 9)
        blob += tuning.tree(LSC_HASH, config["lsc"], 884)
        blob += tuning.awb_references()
        with open(args.out, "wb") as out:
            out.write(blob)
    except (OSError, ValueError, struct.error) as exc:
        sys.exit(f"camtuning_v6.py: {exc}")
    print(f"camtuning_v6.py: {os.path.basename(args.tuned)} -> {args.out} ({len(blob)} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
