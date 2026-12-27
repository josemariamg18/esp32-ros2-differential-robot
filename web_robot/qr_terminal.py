#!/usr/bin/env python3
"""Generador ligero de códigos QR (ISO 18004, Nivel L, Modo Byte) en Python puro
para imprimir la URL del servidor en la terminal con bloques UTF-8 sin dependencias."""

# Tablas GF(256) para polinomio primitivo x^8 + x^4 + x^3 + x^2 + 1 (0x11D)
_EXP = [0] * 512
_LOG = [0] * 256
_x = 1
for _i in range(255):
    _EXP[_i] = _x
    _LOG[_x] = _i
    _x <<= 1
    if _x & 0x100:
        _x ^= 0x11D
for _i in range(255, 512):
    _EXP[_i] = _EXP[_i - 255]


def _gf_mul(a: int, b: int) -> int:
    if a == 0 or b == 0:
        return 0
    return _EXP[_LOG[a] + _LOG[b]]


def _rs_gen_poly(deg: int) -> list[int]:
    poly = [1]
    for i in range(deg):
        nxt = [0] * (len(poly) + 1)
        root = _EXP[i]
        for j, c in enumerate(poly):
            nxt[j] ^= c
            nxt[j + 1] ^= _gf_mul(c, root)
        poly = nxt
    return poly


def _rs_encode(data: list[int], n_ec: int) -> list[int]:
    gen = _rs_gen_poly(n_ec)
    rem = data + [0] * n_ec
    for i in range(len(data)):
        coef = rem[i]
        if coef != 0:
            for j in range(1, len(gen)):
                rem[i + j] ^= _gf_mul(gen[j], coef)
    return rem[len(data):]


# Parámetros por versión (Nivel L, 1 solo bloque hasta v5)
# (version, size, total_data_bytes, ec_bytes, align_positions)
_VERSIONS = [
    (1, 21, 19,  7, []),
    (2, 25, 34, 10, [6, 18]),
    (3, 29, 55, 15, [6, 22]),
    (4, 33, 80, 20, [6, 26]),
    (5, 37, 108, 26, [6, 30]),
]

# Cadenas de formato precalculadas para Nivel L (01) y máscaras 0..7 (BCH 15,5 + XOR 0x5412)
_FORMAT_BITS = [
    0x77C4, 0x72F3, 0x7DAA, 0x789D, 0x662F, 0x6318, 0x6C41, 0x6976
]


def make_qr_matrix(text: str) -> list[list[bool]]:
    raw = text.encode("utf-8")
    chosen = None
    for v in _VERSIONS:
        # 4 bits mode + 8 bits len + 8*len data <= total_data_bytes*8
        if len(raw) + 2 <= v[2]:
            chosen = v
            break
    if chosen is None:
        raise ValueError("Texto demasiado largo para QR v1-v5")

    ver, size, n_data, n_ec, align = chosen

    # 1. Flujo de bits en modo Byte (0100)
    bits: list[int] = []
    def push_bits(val: int, count: int):
        for k in range(count - 1, -1, -1):
            bits.append((val >> k) & 1)

    push_bits(0b0100, 4)
    push_bits(len(raw), 8)
    for b in raw:
        push_bits(b, 8)
    # Terminador y relleno a múltiplos de 8
    rem_bits = n_data * 8 - len(bits)
    push_bits(0, min(4, rem_bits))
    while len(bits) % 8 != 0:
        bits.append(0)

    data_bytes = []
    for i in range(0, len(bits), 8):
        val = 0
        for b in bits[i:i + 8]:
            val = (val << 1) | b
        data_bytes.append(val)

    pad_cycle = [0xEC, 0x11]
    p_idx = 0
    while len(data_bytes) < n_data:
        data_bytes.append(pad_cycle[p_idx % 2])
        p_idx += 1

    codewords = data_bytes + _rs_encode(data_bytes, n_ec)
    cw_bits = []
    for cw in codewords:
        for k in range(7, -1, -1):
            cw_bits.append((cw >> k) & 1)

    # 2. Construcción de matriz base y reserva de patrones funcionales
    mat = [[False] * size for _ in range(size)]
    func = [[False] * size for _ in range(size)]

    def set_func(r: int, c: int, val: bool):
        if 0 <= r < size and 0 <= c < size:
            mat[r][c] = val
            func[r][c] = True

    # Patrones de búsqueda (3 esquinas) + separadores
    for r0, c0 in ((0, 0), (0, size - 7), (size - 7, 0)):
        for dr in range(-1, 8):
            for dc in range(-1, 8):
                r, c = r0 + dr, c0 + dc
                if 0 <= r < size and 0 <= c < size:
                    in_outer = 0 <= dr <= 6 and 0 <= dc <= 6
                    on_border = dr in (0, 6) or dc in (0, 6)
                    in_core = 2 <= dr <= 4 and 2 <= dc <= 4
                    set_func(r, c, in_outer and (on_border or in_core))

    # Patrones de alineamiento
    for r0 in align:
        for c0 in align:
            if func[r0][c0]:
                continue
            for dr in range(-2, 3):
                for dc in range(-2, 3):
                    val = max(abs(dr), abs(dc)) != 1
                    set_func(r0 + dr, c0 + dc, val)

    # Líneas de sincronización (timing)
    for i in range(8, size - 8):
        set_func(6, i, i % 2 == 0)
        set_func(i, 6, i % 2 == 0)

    # Módulo oscuro fijo y reserva de áreas de formato
    set_func(size - 8, 8, True)
    for i in range(9):
        if not func[8][i]:
            func[8][i] = True
        if not func[i][8]:
            func[i][8] = True
    for i in range(8):
        func[8][size - 1 - i] = True
        func[size - 1 - i][8] = True

    # 3. Colocación de datos en zigzag + máscara 0: (r + c) % 2 == 0
    mask_id = 0
    bit_idx = 0
    col = size - 1
    up = True
    while col > 0:
        if col == 6:
            col -= 1
        rows = range(size - 1, -1, -1) if up else range(size)
        for r in rows:
            for dc in (0, -1):
                c = col + dc
                if not func[r][c]:
                    bit = cw_bits[bit_idx] if bit_idx < len(cw_bits) else 0
                    bit_idx += 1
                    if (r + c) % 2 == 0:
                        bit ^= 1
                    mat[r][c] = bool(bit)
        col -= 2
        up = not up

    # 4. Escribir bits de formato (nivel L, máscara 0)
    fmt = _FORMAT_BITS[mask_id]
    f_bits = [(fmt >> i) & 1 for i in range(14, -1, -1)]
    coords_a = [(8, 0), (8, 1), (8, 2), (8, 3), (8, 4), (8, 5), (8, 7), (8, 8),
                (7, 8), (5, 8), (4, 8), (3, 8), (2, 8), (1, 8), (0, 8)]
    coords_b = [(size - 1, 8), (size - 2, 8), (size - 3, 8), (size - 4, 8),
                (size - 5, 8), (size - 6, 8), (size - 7, 8),
                (8, size - 8), (8, size - 7), (8, size - 6), (8, size - 5),
                (8, size - 4), (8, size - 3), (8, size - 2), (8, size - 1)]
    for b, (r, c) in zip(f_bits, coords_a):
        mat[r][c] = bool(b)
    for b, (r, c) in zip(f_bits, coords_b):
        mat[r][c] = bool(b)

    return mat


def render_qr_utf8(text: str, border: int = 2) -> str:
    """Devuelve el QR con medios bloques UTF-8 (fondo blanco para lectura en terminal oscura)."""
    mat = make_qr_matrix(text)
    n = len(mat)
    # Invertimos visualmente en terminal oscura: blanco = módulo claro (█), negro = módulo oscuro ( )
    grid = [[False] * (n + 2 * border) for _ in range(n + 2 * border)]
    for r in range(n):
        for c in range(n):
            grid[r + border][c + border] = mat[r][c]

    lines = []
    h = len(grid)
    w = len(grid[0])
    for r in range(0, h, 2):
        row_chars = []
        for c in range(w):
            top_dark = grid[r][c]
            bot_dark = grid[r + 1][c] if (r + 1 < h) else False
            # En terminales oscuras, pintar 'claro' con █ (foreground blanco) y 'oscuro' con espacio
            top_light = not top_dark
            bot_light = not bot_dark
            if top_light and bot_light:
                row_chars.append("█")
            elif top_light and not bot_light:
                row_chars.append("▀")
            elif not top_light and bot_light:
                row_chars.append("▄")
            else:
                row_chars.append(" ")
        lines.append("".join(row_chars))
    return "\n".join(lines)


if __name__ == "__main__":
    print(render_qr_utf8("http://robot-host.local:8000"))
