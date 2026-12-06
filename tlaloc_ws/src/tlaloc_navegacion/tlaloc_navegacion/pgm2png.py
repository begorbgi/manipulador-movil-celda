"""Convierte un mapa .pgm (map_saver) a .png para verlo en cualquier computadora.

Uso: ros2 run tlaloc_navegacion pgm2png ~/mapas/celda_v1.pgm
"""
import sys, zlib, struct
def leer_pgm(ruta):
    d = open(ruta, 'rb').read()
    tokens, i = [], 0
    while len(tokens) < 4:
        while d[i:i+1].isspace(): i += 1
        if d[i:i+1] == b'#':
            while d[i:i+1] not in (b'\n', b''): i += 1
            continue
        j = i
        while not d[j:j+1].isspace(): j += 1
        tokens.append(d[i:j]); i = j
    i += 1
    assert tokens[0] == b'P5', 'no es PGM binario'
    w, h = int(tokens[1]), int(tokens[2])
    return w, h, d[i:i + w * h]
def png(ruta, w, h, px):
    filas = b''.join(b'\x00' + px[y*w:(y+1)*w] for y in range(h))
    def chunk(t, c): return struct.pack('>I', len(c)) + t + c + struct.pack('>I', zlib.crc32(t + c) & 0xffffffff)
    open(ruta, 'wb').write(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 0, 0, 0, 0))
                           + chunk(b'IDAT', zlib.compress(filas, 9)) + chunk(b'IEND', b''))


def main():
    if len(sys.argv) < 2:
        print('Uso: ros2 run tlaloc_navegacion pgm2png <mapa.pgm>')
        sys.exit(1)
    w, h, px = leer_pgm(sys.argv[1])
    salida = sys.argv[1].rsplit('.', 1)[0] + '.png'
    png(salida, w, h, px)
    print('Imagen:', salida, f'({w}x{h} pixeles)')


if __name__ == '__main__':
    main()
