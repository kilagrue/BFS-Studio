"""Generate an original RGBA UV test pattern using the Python standard library."""
import struct
import zlib
from pathlib import Path

def pattern(file):
    def chunk(tag, data):
        return struct.pack(">I", len(data))+tag+data+struct.pack(">I", zlib.crc32(tag+data))
    def pixel(x, y):
        u, v = abs(x-255.5)/512, y/255
        diamond = u/.072 + abs(v-.43)/.255
        if diamond < .44:
            return bytes((255,251,220,255))
        if .68 < diamond < 1 or .075<v<.135 or .835<v<.89:
            return bytes((255,184,62,255))
        if .16<v<.185 or .91<v<.935:
            return bytes((255,249,227,240))
        if .28<v<.58 and diamond>1.12:
            return bytes((20,40,88,200))
        return bytes((0,0,0,0))
    rows = b''.join(b'\0'+b''.join(pixel(x,y) for x in range(512)) for y in range(256))
    file.write_bytes(b'\x89PNG\r\n\x1a\n'+chunk(b'IHDR',struct.pack('>IIBBBBB',512,256,8,6,0,0,0))
                     +chunk(b'IDAT',zlib.compress(rows,9))+chunk(b'IEND',b''))

if __name__ == '__main__':
    pattern(Path('pattern.png'))
