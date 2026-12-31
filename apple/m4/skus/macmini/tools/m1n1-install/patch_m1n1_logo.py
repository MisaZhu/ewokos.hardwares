import struct, zlib, sys

def read_png(path):
    b = open(path, 'rb').read()
    assert b[:8] == b'\x89PNG\r\n\x1a\n'
    pos = 8; idat = b''; w = h = bd = ct = None
    while pos < len(b):
        ln, = struct.unpack('>I', b[pos:pos+4]); typ = b[pos+4:pos+8]; dat = b[pos+8:pos+8+ln]; pos += 12 + ln
        if typ == b'IHDR':
            w, h, bd, ct, _, _, il = struct.unpack('>IIBBBBB', dat)
            assert bd == 8 and ct == 6 and il == 0, (bd, ct, il)
        elif typ == b'IDAT':
            idat += dat
        elif typ == b'IEND':
            break
    raw = zlib.decompress(idat); stride = w * 4; rows = []; prev = bytearray(stride); p = 0
    for y in range(h):
        f = raw[p]; p += 1; line = bytearray(raw[p:p+stride]); p += stride
        if f == 1:
            for i in range(4, stride): line[i] = (line[i] + line[i-4]) & 255
        elif f == 2:
            for i in range(stride): line[i] = (line[i] + prev[i]) & 255
        elif f == 3:
            for i in range(stride): line[i] = (line[i] + (((line[i-4] if i >= 4 else 0) + prev[i]) >> 1)) & 255
        elif f == 4:
            for i in range(stride):
                a = line[i-4] if i >= 4 else 0; bb = prev[i]; c = prev[i-4] if i >= 4 else 0
                pa = abs(bb-c); pb = abs(a-c); pc = abs(a+bb-2*c)
                pr = a if (pa <= pb and pa <= pc) else (bb if pb <= pc else c)
                line[i] = (line[i] + pr) & 255
        rows.append(line); prev = line
    return rows, w, h

def flatten(path):
    rows, w, h = read_png(path)
    out = []
    for y in range(h):
        row = rows[y]
        fr = bytearray(w * 3)
        for x in range(w):
            r, g, b, a = row[x*4:x*4+4]
            if a != 255:
                r = (r * a + 127) // 255
                g = (g * a + 127) // 255
                b = (b * a + 127) // 255
            fr[x*3:x*3+3] = bytes((r, g, b))
        out.append(fr)
    return out, w, h

def resize_area(src, w, h, nw, nh):
    assert w % nw == 0 and h % nh == 0, (w,h,nw,nh)
    fx, fy = w // nw, h // nh
    dst = []
    for y in range(nh):
        row = bytearray(nw * 3)
        for x in range(nw):
            sr = sg = sb = 0
            for yy in range(y*fy, (y+1)*fy):
                srow = src[yy]
                for xx in range(x*fx, (x+1)*fx):
                    i = xx*3
                    sr += srow[i]; sg += srow[i+1]; sb += srow[i+2]
            n = fx * fy
            row[x*3:x*3+3] = bytes(((sr+n//2)//n, (sg+n//2)//n, (sb+n//2)//n))
        dst.append(row)
    return dst

def to_rgba(rows, w, h):
    out = bytearray()
    for y in range(h):
        row = rows[y]
        for x in range(w):
            out += row[x*3:x*3+3] + b'\xff'
    return bytes(out)

def make_logo_bytes(png_path):
    flat, w, h = flatten(png_path)
    out = b''
    for size in (256, 128):
        rows = resize_area(flat, w, h, size, size)
        out += to_rgba(rows, size, size)
    return out


def patch_stage2(binary_path, png_path, out_path):
    data = bytearray(open(binary_path, 'rb').read())
    marker = b'STACKBOTm1n1_logo_256128'
    pos = data.rfind(marker)
    if pos < 0:
        raise SystemExit('STACKBOTm1n1_logo_256128 marker not found in stage2 binary')
    off = pos + len(marker)
    logo = make_logo_bytes(png_path)
    if off + len(logo) > len(data):
        raise SystemExit('stage2 logo payload extends past EOF')
    if data[off + len(logo):off + len(logo) + 4] != b'\xd0\x0d\xfe\xed':
        raise SystemExit('unexpected bytes after stage2 logo payload (FDT magic missing)')
    data[off:off + len(logo)] = logo
    open(out_path, 'wb').write(data)
    return off, len(logo)


if __name__ == '__main__':
    import argparse, hashlib, os
    ap = argparse.ArgumentParser(description='Patch m1n1 stage2 /m1n1/boot.bin boot logo from a PNG')
    ap.add_argument('--stage2', required=True, help='input m1n1-boot.bin stage2 binary')
    ap.add_argument('--png', default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                    '../../../../../docs/images/ewokos_boot_logo_inverted.png'),
                    help='RGBA PNG flattened on black')
    ap.add_argument('--out', required=True, help='output stage2 binary')
    a = ap.parse_args()
    off, n = patch_stage2(a.stage2, a.png, a.out)
    h = hashlib.sha256(open(a.out, 'rb').read()).hexdigest()
    print(f'patched stage2 logo at {off} ({n} bytes): {a.out} sha256={h}')
