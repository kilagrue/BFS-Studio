"""Bundle one BFS4 model and its referenced PNGs without copying unrelated files."""
import json
from pathlib import Path
import re
import sys
import zipfile

def pack(model, destination):
    if not re.fullmatch(r'[A-Za-z0-9_-]{1,80}\.bfs4', model.name):
        raise ValueError("Expected a BFS4 filename")
    if model.stat().st_size > 262144:
        raise ValueError("Model too large")
    doc = json.loads(model.read_text(encoding='utf-8'))
    if doc['format'] != 'BFS4':
        raise ValueError("Not BFS4")
    files = {skin['texture']['file'] for skin in doc['model']['skins'] if 'texture' in skin}
    if len(files)>64 or len({name.lower() for name in files})!=len(files):
        raise ValueError("Too many files or case-insensitive name collision")
    paths = [model]
    pixels = 0
    for name in sorted(files):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,80}\.png', name):
            raise ValueError("Invalid texture name")
        path = model.parent/name
        if path.is_symlink() or not path.is_file() or path.stat().st_size>16777216:
            raise ValueError(f"Missing or unsupported texture: {name}")
        with path.open('rb') as source:
            header = source.read(24)
        w,h = (int.from_bytes(header[k:k+4],'big') for k in (16,20))
        pixels += w*h
        if (header[:8]!=b'\x89PNG\r\n\x1a\n' or not 1<=w<=2048 or not 1<=h<=2048
                or pixels>8388608):
            raise ValueError(f"Invalid PNG header or texture budget exceeded: {name}")
        paths.append(path)
    with zipfile.ZipFile(destination,'x',zipfile.ZIP_DEFLATED) as archive:
        for path in paths:
            archive.write(path, path.name)

if __name__ == '__main__':
    pack(Path(sys.argv[1]),Path(sys.argv[2]))
