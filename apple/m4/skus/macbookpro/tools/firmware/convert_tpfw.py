#!/usr/bin/env python3
"""Convert an Apple J604/J700-family Multitouch.im4p into HIDF tpmtfw firmware.

The conversion follows Asahi/Gravity's firmware collector: extract the IM4P
'mtfw' payload (decompressing LZFSE when needed), resolve the plist ID/IDREF
references, re-encode each C1FD/C1FE trackpad entry as the CBOR-like HIDF blob
with an interface-number placeholder, and wrap it in the 32-byte HIDF header
consumed by mtphid/DockChannel-HID.
"""
import base64
import ctypes
import ctypes.util
import hashlib
import struct
import sys
import xml.etree.ElementTree as ET


class ConversionError(Exception):
    pass


def der_parse(data):
    pos = 0
    out = []
    while pos < len(data):
        first = data[pos]
        pos += 1
        tag_class = first >> 6
        constructed = bool(first & 0x20)
        number = first & 0x1F
        if number == 0x1F:
            number = 0
            for i in range(5):
                if pos >= len(data):
                    raise ConversionError("truncated DER tag")
                b = data[pos]
                pos += 1
                if i == 0 and (b & 0x7F) == 0:
                    raise ConversionError("non-canonical DER tag")
                number = (number << 7) | (b & 0x7F)
                if not (b & 0x80):
                    break
            else:
                raise ConversionError("DER tag number too large")
        if pos >= len(data):
            raise ConversionError("truncated DER length")
        length = data[pos]
        pos += 1
        if length & 0x80:
            nbytes = length & 0x7F
            if not 1 <= nbytes <= 4 or pos + nbytes > len(data):
                raise ConversionError("invalid DER length")
            length = int.from_bytes(data[pos:pos + nbytes], "big")
            pos += nbytes
            if length < 128:
                raise ConversionError("non-canonical DER length")
        if pos + length > len(data):
            raise ConversionError("truncated DER value")
        out.append((tag_class, constructed, number, data[pos:pos + length]))
        pos += length
    return out


def ident_tag(node, ident):
    tag_class, constructed, number, _ = node
    return (tag_class == (ident >> 6) and
            constructed == bool(ident & 0x20) and
            number == (ident & 0x1F))


def der_integer(payload):
    if not payload or len(payload) > 8 or (payload[0] & 0x80):
        raise ConversionError("invalid DER integer")
    return int.from_bytes(payload, "big")


def lzfse_decompress(src, size):
    lib = ctypes.CDLL("/usr/lib/libcompression.dylib")
    lib.compression_decode_buffer.restype = ctypes.c_size_t
    lib.compression_decode_buffer.argtypes = [
        ctypes.c_void_p, ctypes.c_size_t,
        ctypes.c_void_p, ctypes.c_size_t,
        ctypes.c_void_p, ctypes.c_int,
    ]
    dst = ctypes.create_string_buffer(size)
    src_buf = ctypes.create_string_buffer(src, len(src))
    # COMPRESSION_LZFSE == 0x801
    count = lib.compression_decode_buffer(dst, size, src_buf, len(src), None, 0x801)
    if count != size:
        raise ConversionError("LZFSE decompression failed")
    return dst.raw[:size]


def im4p_extract(data):
    nodes = der_parse(data)
    if len(nodes) != 1 or not ident_tag(nodes[0], 0x30):
        raise ConversionError("expected one DER sequence")
    children = der_parse(nodes[0][3])
    if len(children) < 4:
        raise ConversionError("invalid IM4P")
    if not all(ident_tag(children[i], 0x16) for i in range(3)):
        raise ConversionError("invalid IM4P tags")
    if children[0][3] != b"IM4P":
        raise ConversionError("invalid IM4P magic")
    name = children[1][3]
    payload = children[3][3]
    if len(children) == 4:
        return name, payload
    comp = children[4]
    if not ident_tag(comp, 0x30):
        raise ConversionError("invalid IM4P compression metadata")
    cchildren = der_parse(comp[3])
    if len(cchildren) != 2 or not ident_tag(cchildren[0], 2) or not ident_tag(cchildren[1], 2):
        raise ConversionError("invalid IM4P compression metadata")
    if der_integer(cchildren[0][3]) != 1:
        raise ConversionError("unsupported IM4P compression")
    size = der_integer(cchildren[1][3])
    if not 0 < size <= 1073741824:
        raise ConversionError("invalid IM4P decompressed size")
    return name, lzfse_decompress(payload, size)


def strip_tag(elem):
    tag = elem.tag
    if "}" in tag:
        tag = tag.rsplit("}", 1)[1]
    return tag


def resolve_element(elem, ids, depth=0):
    if depth > 64:
        raise ConversionError("multitouch plist reference nesting exceeds limit")
    idref = elem.get("IDREF")
    if idref is not None:
        if idref not in ids:
            raise ConversionError(f"missing multitouch plist reference {idref}")
        return resolve_element(ids[idref], ids, depth + 1)
    return elem


def parse_value(elem, ids, depth=0):
    elem = resolve_element(elem, ids, depth)
    tag = strip_tag(elem)
    if tag == "dict":
        children = list(elem)
        if len(children) % 2:
            raise ConversionError("odd element count in plist dict")
        result = {}
        for i in range(0, len(children), 2):
            k_elem = resolve_element(children[i], ids, depth + 1)
            if strip_tag(k_elem) != "key":
                raise ConversionError("plist dict key is not <key>")
            key = k_elem.text or ""
            result[key] = parse_value(children[i + 1], ids, depth + 1)
        return result
    if tag == "array":
        return [parse_value(child, ids, depth + 1) for child in list(elem)]
    if tag in ("key", "string"):
        return elem.text or ""
    if tag == "data":
        text = "".join((elem.text or "").split())
        try:
            return base64.b64decode(text, validate=True)
        except Exception as exc:
            raise ConversionError("invalid plist data") from exc
    if tag == "integer":
        text = (elem.text or "").strip()
        try:
            return int(text, 0) if text.lower().startswith(("0x", "-0x")) else int(text, 10)
        except ValueError as exc:
            raise ConversionError("invalid plist integer") from exc
    if tag == "real":
        return float((elem.text or "").strip())
    if tag == "true":
        return True
    if tag == "false":
        return False
    if tag == "null":
        return None
    raise ConversionError(f"unsupported plist tag <{tag}>")


def load_plist_payload(payload):
    xml = payload.rstrip(b"\x00")
    try:
        root = ET.fromstring(xml)
    except ET.ParseError as exc:
        raise ConversionError("invalid multitouch plist XML") from exc
    if strip_tag(root) == "plist":
        if len(root) != 1:
            raise ConversionError("expected plist root dictionary")
        root = root[0]
    elif strip_tag(root) != "dict":
        raise ConversionError("expected plist root dictionary")
    ids = {}
    for elem in root.iter():
        ident = elem.get("ID")
        if ident is not None:
            ids[ident] = elem
    value = parse_value(root, ids)
    if not isinstance(value, dict):
        raise ConversionError("expected a property list dictionary")
    return value


def trackpad_binary(values):
    blob = bytearray()
    interface_offset = None

    def encode(value):
        nonlocal interface_offset
        if value is None:
            if interface_offset is not None:
                raise ConversionError("multiple trackpad interface placeholders")
            interface_offset = len(blob)
            blob.append(0)
            return
        if isinstance(value, (bytes, bytearray)):
            if len(value) > 65535:
                raise ConversionError("trackpad payload too large")
            while (len(blob) + 3) % 4 != 0:
                blob.append(0xD3)
            blob.append(0x59)
            blob.append((len(value) >> 8) & 0xFF)
            blob.append(len(value) & 0xFF)
            blob.extend(value)
            return
        if isinstance(value, str):
            raw = value.encode("utf-8") + b"\x00"
            if len(raw) > 255:
                raise ConversionError("trackpad string too long")
            if len(raw) < 24:
                blob.append(0x60 + len(raw))
            else:
                blob.extend((0x78, len(raw)))
            blob.extend(raw)
            return
        if isinstance(value, bool):
            if not value:
                raise ConversionError("unsupported trackpad boolean false")
            blob.append(0xF5)
            return
        if isinstance(value, int):
            if value < 0 or value > 0xFFFFFFFF:
                raise ConversionError("trackpad integer overflow")
            if value < 24:
                blob.append(value)
            elif value <= 255:
                blob.extend((0x18, value))
            elif value <= 65535:
                blob.extend((0x19, (value >> 8) & 0xFF, value & 0xFF))
            else:
                blob.append(0x1A)
                blob.extend(struct.pack(">I", value))
            return
        if isinstance(value, list):
            if len(value) >= 24:
                raise ConversionError("trackpad array too large")
            blob.append(0x80 + len(value))
            for item in value:
                encode(item)
            return
        if isinstance(value, dict):
            if isinstance(value.get("Interface Config"), list) and all(
                    isinstance(c, dict) for c in value["Interface Config"]):
                configs = []
                for config in value["Interface Config"]:
                    config = dict(config)
                    if "HIDRecorder Descriptor" not in config:
                        config["bInterfaceNumber"] = None
                    configs.append(config)
                value = dict(value)
                value["Interface Config"] = configs
            if len(value) >= 16:
                raise ConversionError("trackpad dictionary too large")
            blob.append(0xA0 + len(value))
            for key in sorted(value.keys()):
                encode(key)
                encode(value[key])
            return
        raise ConversionError(f"unsupported trackpad plist value {type(value).__name__}")

    encode(values)
    if interface_offset is None:
        raise ConversionError("missing trackpad interface placeholder")
    header = b"HIDF" + struct.pack("<IIII", 1, 32, len(blob), interface_offset)
    header += b"\x00" * 12
    return header + bytes(blob), interface_offset


def convert_file(src_path, dst_path):
    with open(src_path, "rb") as f:
        im4p_data = f.read()
    name, payload = im4p_extract(im4p_data)
    if name != b"mtfw":
        raise ConversionError(f"unexpected IM4P payload name {name!r}")
    values = load_plist_payload(payload)
    output = None
    keys = sorted(k for k in values.keys() if k.startswith(("C1FD", "C1FE")))
    if not keys:
        raise ConversionError("no C1FD/C1FE trackpad entry found")
    # The J604/J700 Multitouch.im4p carries a single trackpad C1FD/C1FE entry.
    if len(keys) != 1:
        raise ConversionError(f"multiple trackpad entries found: {keys}")
    entry = values[keys[0]]
    if not isinstance(entry, list):
        raise ConversionError("trackpad entry is not an array")
    output, iface_off = trackpad_binary(entry)
    with open(dst_path, "wb") as f:
        f.write(output)
    print(f"wrote {dst_path} ({len(output)} bytes)")
    print(f"payload entry {keys[0]}, data_length={len(output) - 32}, iface_offset={iface_off}")
    print(f"sha256 {hashlib.sha256(output).hexdigest()}")


def main():
    if len(sys.argv) != 3:
        print("usage: convert_tpfw.py <J604_Multitouch.im4p> <tpmtfw-j604.bin>", file=sys.stderr)
        return 2
    try:
        convert_file(sys.argv[1], sys.argv[2])
    except (ConversionError, OSError) as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
