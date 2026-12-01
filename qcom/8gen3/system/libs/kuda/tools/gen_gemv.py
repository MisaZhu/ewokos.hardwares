#!/usr/bin/env python3
# Generates the quantized GEMV compute shaders:
#   gen_gemv.py q4k|q6k|q4k3|q6k3 <weight words per lane> <rows per lane group> <out.comp> [ksplit]
# ksplit lane groups of a workgroup share the same rows and split each row's blocks,
# which shortens a wave (the per-launch floor) without adding x loads per row.
# The shipped shaders (W x R x ksplit picked by board measurement; Q4_K takes W=1 only):
#   q4k 1 4 shaders/q4k_gemv.comp 2      q4k3 1 8 shaders/q4k_gemv3.comp 1
#   q6k 1 4 shaders/q6k_gemv.comp 4      q6k3 1 4 shaders/q6k_gemv3.comp 4
# Q8B_ALIAS=1 makes every row read the first 16 rows (cache-resident bandwidth probe);
# Q8B_NO_RPG=1 drops the rows-per-group tag so a bench can choose the workgroup count.
import sys, os, re
ALIAS = os.environ.get('Q8B_ALIAS') == '1'
NO_RPG = os.environ.get('Q8B_NO_RPG') == '1'
def rowidx(r):
    return f'((rb + {r}u) & 15u)' if ALIAS else f'min(rb + {r}u, last)'
def tree(t):
    while len(t) > 1:
        t = ['(%s + %s)' % (t[i], t[i+1]) if i+1 < len(t) else t[i] for i in range(0, len(t), 2)]
    return t[0]
HEAD = '''#version 310 es
layout(local_size_x = 64) in;
layout(std430, binding = 0) readonly buffer W { uint w[]; };
layout(std430, binding = 1) readonly buffer X { float x[]; };
layout(std430, binding = 2) writeonly buffer Y { float y[]; };
uniform int p3;
uniform int p4;
'''
def tail(A, R, LG, S):
    """row sums in stages (a wave runs one instruction for all lanes at a time, so a
    long single-lane loop stalls the other 63): R entries per lane, then one lane per
    lane group, then one per row"""
    assert R > 1 and LG % R == 0
    for r in range(R): A(f'        red[li * {R}u + {r}u] = a{r};')
    A('        barrier();')
    A(f'        uint pr = lane % {R}u;')
    A(f'        uint pb = (li - pr) * {R}u + pr;')
    A('        float ps = %s;' % tree([f'red[pb + {c * R}u]' for c in range(R)]))
    A(f'        red[li * {R}u + pr] = ps;')
    A('        barrier();')
    part = tree([f'red[sb + {j * R * R}u]' for j in range(LG // R)])
    if S > 1:
        A(f'        if (lane < {R}u) {{')
        A(f'            uint sb = li * {R}u + lane;')
        A(f'            float pg = {part};')
        A('            red[sb] = pg;')
        A('        }')
        A('        barrier();')
        part = tree([f'red[sb + {g * LG * R}u]' for g in range(S)])
    A(f'        if ({"" if S == 1 else "seg == 0u && "}lane < {R}u) {{')
    A('            uint row = rb + lane;')
    A('            if (row < n) {')
    A(f'                uint sb = li * {R}u + lane;')
    A(f'                y[row] = {part};')
    A('            }')
    A('        }')
    A('        barrier();')
    A('    }')
    A('}')
def split(A, S, R, wstride):
    """rows of this lane group and its share [b0, b1) of each row's blocks"""
    if S == 1:
        A(f'        uint rb = base + grp * {R}u;')
        return 'uint b = 0u; b < unb', 'xbase', '0u'
    A(f'        uint rb = base + (grp / {S}u) * {R}u;')
    A(f'        uint b0 = seg * unb / {S}u;')
    A(f'        uint b1 = (seg + 1u) * unb / {S}u;')
    return 'uint b = b0; b < b1', 'xbase + b0 * 256u', f'b0 * {wstride}u'
Q4_CHUNK = 2    # blocks whose headers are decoded together (2 measured best of 2/4/8)
def q4k(W, R, S=1):
    """The scale/min header of a (row, block, sub-block pair) is decoded once by
    one lane into shared memory, a chunk of blocks at a time, and the 8 lanes that
    share the sub-block pair read the four products back."""
    C = Q4_CHUNK
    LG = 32 // W; RPW = (64 // LG // S) * R
    T = R * C * 4                      # header tuples per lane group and chunk
    NT = T // LG                       # tuples one lane decodes per chunk
    assert W == 1 and T % LG == 0 and LG % (4 * C) == 0
    NSH = max(64 * R, (64 // LG) * T * 4)
    s = [HEAD.rstrip('\n')] + ([] if NO_RPG else [f'// q8b_rows_per_group {RPW}']) + [f'shared float red[{NSH}];', 'void main() {']; A = s.append
    A('    uint li = gl_LocalInvocationID.x;')
    A(f'    uint lane = li % {LG}u;'); A(f'    uint grp = li / {LG}u;')
    A(f'    uint seg = grp % {S}u;')
    A('    uint unb = uint(p4) / 256u;'); A('    uint groups = gl_NumWorkGroups.x;')
    A('    uint m = lane >> 3;')
    A('    uint xbase = m * 64u + (lane & 7u) * 4u;')
    A('    uint n = uint(p3);'); A('    uint last = n - 1u;')
    A(f'    uint nch = ((unb + {S - 1}u) / {S}u + {C - 1}u) / {C}u;')
    A(f'    uint tbase = grp * {T * 4}u;')
    # the header tuple this lane decodes: sub-block pair, block within the chunk, row.
    # scale/min are 6 bits of one byte (pair < 2) or 4 bits + the top 2 of another
    A('    uint tm = lane & 3u;'); A('    uint sha = (tm & 1u) * 16u;'); A('    bool hi = tm >= 2u;')
    A('    uint smask = hi ? 15u : 63u;'); A('    uint hmask = hi ? 48u : 0u;')
    A(f'    uint tbl = (lane >> 2) & {C - 1}u;'); A(f'    uint trl = lane / {4 * C}u;')
    A(f'    for (uint base = gl_WorkGroupID.x * {RPW}u; base < n; base += groups * {RPW}u) {{')
    A(f'        uint rb = base + (grp / {S}u) * {R}u;')
    A(f'        uint b0 = seg * unb / {S}u;')
    A(f'        uint b1 = (seg + 1u) * unb / {S}u;')
    for r in range(R):
        A(f'        uint o{r} = {rowidx(r)} * unb * 36u;'); A(f'        float a{r} = 0.0;')
    for i in range(NT):
        A(f'        uint pt{i} = {rowidx(f"trl + {i * LG // (4 * C)}")} * unb * 36u;')
    A('        uint xo = xbase + b0 * 256u;'); A('        uint bo = b0 * 36u;')
    A('        for (uint ch = 0u; ch < nch; ch++) {')
    A(f'            uint cb = b0 + ch * {C}u;')
    # past this lane group's share the entry is never read: any block of the row will do
    A('            uint tblk = min(cb + tbl, unb - 1u) * 36u;')
    for i in range(NT):
        A('            {')
        A(f'                uint p = pt{i} + tblk;')
        A('                uint h0 = w[p], h1 = w[p + 1u], h2 = w[p + 2u], h3 = w[p + 3u];')
        A('                uint ca = h1 >> sha, cb2 = h2 >> sha, cc = h3 >> sha;')
        A('                uint xs = hi ? cc : ca;')
        A('                uint xn = hi ? cc >> 4 : cb2;')
        A('                uint s0 = (xs & smask) | ((ca >> 2) & hmask);')
        A('                uint n0 = (xn & smask) | ((cb2 >> 2) & hmask);')
        A('                uint s1 = ((xs >> 8) & smask) | ((ca >> 10) & hmask);')
        A('                uint n1 = ((xn >> 8) & smask) | ((cb2 >> 10) & hmask);')
        A('                float d = unpackHalf2x16(h0 & 65535u).x;')
        A('                float dmin = unpackHalf2x16(h0 >> 16).x;')
        A(f'                uint tq = tbase + (lane + {i * LG}u) * 4u;')
        A('                red[tq] = d * float(int(s0)); red[tq + 1u] = d * float(int(s1));')
        A('                red[tq + 2u] = dmin * float(int(n0)); red[tq + 3u] = dmin * float(int(n1));')
        A('            }')
    A('            barrier();')
    A(f'            uint cend = min(cb + {C}u, b1);')
    A('            uint tp = tbase + m * 4u;')
    A('            for (uint b = cb; b < cend; b++) {')
    for i in range(4): A(f'                float xl{i} = x[xo + {i}u];')
    for i in range(4): A(f'                float xh{i} = x[xo + {32+i}u];')
    A('                float sxl = %s;' % tree([f'xl{i}' for i in range(4)]))
    A('                float sxh = %s;' % tree([f'xh{i}' for i in range(4)]))
    for r in range(R):
        A('                {')
        A(f'                    uint q = w[o{r} + bo + 4u + lane];')
        A(f'                    uint tq = tp + {r * C * 16}u;')
        t0 = [f'float(int((q >> {8*i}u) & 15u)) * xl{i}' for i in range(4)]
        t1 = [f'float(int((q >> {8*i+4}u) & 15u)) * xh{i}' for i in range(4)]
        A('                    float t0 = %s;' % tree(t0)); A('                    float t1 = %s;' % tree(t1))
        A(f'                    a{r} += (red[tq] * t0 + red[tq + 1u] * t1) -')
        A('                          (red[tq + 2u] * sxl + red[tq + 3u] * sxh);')
        A('                }')
    A('                xo += 256u; bo += 36u; tp += 16u;')
    A('            }')
    A('            barrier();')
    A('        }')
    tail(A, R, LG, S)
    return '\n'.join(s) + '\n'
def q6k(Wq, R, S=1, fused=False):
    LG = 16 // Wq; RPW = (64 // LG // S) * R
    s = [HEAD.rstrip('\n')] + ([] if NO_RPG else [f'// q8b_rows_per_group {RPW}']) + [f'shared float red[{64*R}];', 'void main() {']; A = s.append
    A('    uint li = gl_LocalInvocationID.x;')
    A(f'    uint lane = li % {LG}u;'); A(f'    uint grp = li / {LG}u;')
    if S > 1: A(f'    uint seg = grp % {S}u;')
    A('    uint unb = uint(p4) / 256u;'); A('    uint groups = gl_NumWorkGroups.x;')
    A(f'    uint pw = lane * {Wq}u;')          # position-word index 0..15 within block
    A('    uint g = pw >> 3;'); A('    uint l0 = (pw & 7u) * 4u;')
    A('    uint xbase = g * 128u + l0;')
    A('    uint aoff = g * 16u + (pw & 7u);')        # words: ql low run
    A('    uint hoff = 32u + g * 8u + (pw & 7u);')   # words: qh run
    A('    uint soff = 48u + g * 2u;')               # words: scales run
    A('    uint ssh = (l0 >> 4) * 8u;')
    A('    uint n = uint(p3);'); A('    uint last = n - 1u;')
    # the fused shader is faster with the block split computed up front (37.6 against
    # 32.1 GB/s for q/k/v), the single one is not (44.4 against 45.7 GB/s): measured
    if fused and S > 1:
        A(f'    uint b0 = seg * unb / {S}u;'); A(f'    uint b1 = (seg + 1u) * unb / {S}u;')
        A(f'    uint rbo = (grp / {S}u) * {R}u;'); A('    uint xo0 = xbase + b0 * 256u;'); A('    uint bo0 = b0 * 210u;')
        A(f'    for (uint base = gl_WorkGroupID.x * {RPW}u; base < n; base += groups * {RPW}u) {{')
        A('        uint rb = base + rbo;')
        loop, x0, w0off = 'uint b = b0; b < b1', 'xo0', 'bo0'
    else:
        A(f'    for (uint base = gl_WorkGroupID.x * {RPW}u; base < n; base += groups * {RPW}u) {{')
        loop, x0, w0off = split(A, S, R, 210)
    if ALIAS:
        for r in range(R):
            A(f'        uint o{r} = {rowidx(r)} * unb * 210u;'); A(f'        float a{r} = 0.0;')
    else:
        # one 32-bit multiply for the row offsets instead of two per row
        A('        uint U = unb * 210u;'); A('        uint ob = rb * U;'); A('        uint oL = last * U;')
        for r in range(R):
            A(f'        uint o{r} = min(ob + {r}u * U, oL);'); A(f'        float a{r} = 0.0;')
    A(f'        uint xo = {x0};'); A(f'        uint bo = {w0off};')
    A(f'        for ({loop}; b++) {{')
    for sl in range(4):
        for i in range(4*Wq): A(f'            float x{sl}_{i} = x[xo + {sl*32+i}u];')
        A(f'            float sx{sl} = %s;' % tree([f'x{sl}_{i}' for i in range(4*Wq)]))
    for r in range(R):
        A('            {'); A(f'                uint blk = o{r} + bo;')
        A('                uint p = blk >> 2;'); A('                bool odd = (blk & 2u) != 0u;')
        for nm, off in (('qa', 'aoff'), ('qb', 'aoff + 8u'), ('qh', 'hoff')):
            for k in range(Wq+1): A(f'                uint {nm}r{k} = w[p + {off} + {k}u];')
            for k in range(Wq):
                A(f'                uint {nm}{k} = odd ? ({nm}r{k} >> 16) | ({nm}r{k+1} << 16) : {nm}r{k};')
        for k in range(3): A(f'                uint sr{k} = w[p + soff + {k}u];')
        for k in range(2): A(f'                uint sc{k} = odd ? (sr{k} >> 16) | (sr{k+1} << 16) : sr{k};')
        A('                uint dw = w[p + 52u];')
        A('                float d = unpackHalf2x16(odd ? dw >> 16 : dw & 65535u).x;')
        A('                sc0 >>= ssh; sc1 >>= ssh;')
        # scale index within group: 2*slot + (l0>>4): slot0 -> byte0(+ssh), slot1 -> byte2, slot2 -> byte4, slot3 -> byte6
        A('                float f0 = d * float((int(sc0) << 24) >> 24);')
        A('                float f1 = d * float((int(sc0) << 8) >> 24);')
        A('                float f2 = d * float((int(sc1) << 24) >> 24);')
        A('                float f3 = d * float((int(sc1) << 8) >> 24);')
        for sl in range(4):
            src = 'qa' if sl in (0, 2) else 'qb'; nib = 4 if sl >= 2 else 0
            for k in range(Wq):
                A(f'                uint v{sl}_{k} = (({src}{k} >> {nib}u) & 0x0f0f0f0fu) | (((qh{k} >> {2*sl}u) << 4) & 0x30303030u);')
            t = [f'float(int((v{sl}_{k} >> {8*i}u) & 63u)) * x{sl}_{4*k+i}' for k in range(Wq) for i in range(4)]
            A(f'                float t{sl} = %s;' % tree(t))
        A(f'                a{r} += (f0 * (t0 - 32.0 * sx0) + f1 * (t1 - 32.0 * sx1)) +')
        A('                      (f2 * (t2 - 32.0 * sx2) + f3 * (t3 - 32.0 * sx3));')
        A('            }')
    A('            xo += 256u;'); A('            bo += 210u;'); A('        }')
    tail(A, R, LG, S)
    return '\n'.join(s) + '\n'
HEAD3 = '''#version 310 es
layout(local_size_x = 64) in;
layout(std430, binding = 0) readonly buffer WA { uint wa[]; };
layout(std430, binding = 1) writeonly buffer YA { float ya[]; };
layout(std430, binding = 2) readonly buffer WB { uint wb[]; };
layout(std430, binding = 3) writeonly buffer YB { float yb[]; };
layout(std430, binding = 4) readonly buffer WC { uint wc[]; };
layout(std430, binding = 5) writeonly buffer YC { float yc[]; };
layout(std430, binding = 6) readonly buffer X { float x[]; };
uniform int p2;
uniform int p5;
uniform int p8;
uniform int p10;
uniform int q8b_null_mask;
'''
def fused3(single):
    """three weights against one x: each workgroup serves one weight's rows"""
    lines = single.split('\n')
    rpw = int(re.search(r'q8b_rows_per_group (\d+)', single).group(1))
    m0 = lines.index('void main() {')
    lf = next(i for i, l in enumerate(lines) if l.startswith('    for (uint base'))
    shared = next(l for l in lines if l.startswith('shared '))
    pre = [l.replace('uint(p4)', 'uint(p10)') for l in lines[m0 + 1:lf]
           if 'uint n = ' not in l and 'groups' not in l and 'uint last = ' not in l]
    assert not any('p3' in l or 'p4' in l for l in pre)
    body = lines[lf + 1:-3]          # drop the loop close, main close, trailing ''
    assert lines[-3] == '    }' and lines[-2] == '}' and body[-1].strip() == 'barrier();'
    out = [HEAD3.rstrip('\n'), f'// q8b_rows_per_group {rpw}', shared, 'void main() {'] + pre
    A = out.append
    A('    uint rowsA = (q8b_null_mask & 1) != 0 ? 0u : uint(p2);')
    A('    uint rowsB = (q8b_null_mask & 4) != 0 ? 0u : uint(p5);')
    A('    uint rowsC = (q8b_null_mask & 16) != 0 ? 0u : uint(p8);')
    A(f'    uint grpA = (rowsA + {rpw - 1}u) / {rpw}u;')
    A(f'    uint grpB = (rowsB + {rpw - 1}u) / {rpw}u;')
    A('    uint gid = gl_WorkGroupID.x;')
    for k, (cond, n, g) in enumerate((('if (gid < grpA)', 'rowsA', 'gid'),
                                      ('else if (gid < grpA + grpB)', 'rowsB', '(gid - grpA)'),
                                      ('else', 'rowsC', '(gid - grpA - grpB)'))):
        wn, yn = 'w' + 'abc'[k], 'y' + 'abc'[k]
        A(f'    {cond} {{')
        A(f'        uint n = {n};'); A(f'        uint base = {g} * {rpw}u;')
        A('        if (base < n) {')
        A('        uint last = n - 1u;')
        for l in body:
            A(re.sub(r'\by\[', yn + '[', re.sub(r'\bw\[', wn + '[', l)))
        A('        }')
        A('    }')
    A('}')
    return '\n'.join(out) + '\n'
if __name__ == '__main__':
    kind, a, b, out = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4]
    ksplit = int(sys.argv[5]) if len(sys.argv) > 5 else 1
    src = q4k(a, b, ksplit) if kind.startswith('q4k') else q6k(a, b, ksplit, kind.endswith('3'))
    open(out, 'w').write(fused3(src) if kind.endswith('3') else src)
