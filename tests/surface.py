"""Check a fused mesh independently of the rasterizer."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

with tempfile.TemporaryDirectory() as directory:
    requests = Path(sys.argv[2]).read_text().splitlines()
    requests += [
        '{"apiVersion":1,"requestId":"bad","op":"export","surface":"fused","file":"bad.bfs"}',
        '{"apiVersion":1,"requestId":"wrong","op":"render","surface":"x","file":"bad.png"}',
        '{"apiVersion":1,"requestId":"check","op":"diagnose"}'
    ]
    result = subprocess.run([sys.argv[1]], cwd=directory, text=True, check=True,
                            input="\n".join(requests)+"\n", capture_output=True)
    replies = list(map(json.loads, result.stdout.splitlines()))
    assert [r['ok'] for r in replies] == [True]*4+[False, False, True]
    assert replies[0]['result'] == replies[-1]['result']
    assert all(r['revision']==1 for r in replies)
    info = replies[3]['result']
    assert replies[2]['result']['triangles']==info['triangles']
    edges = set()
    parent = {}
    def root(i):
        while parent[i]!=i:
            parent[i]=parent[parent[i]]
            i=parent[i]
        return i
    with (Path(directory)/'body.obj').open() as mesh:
        for line in mesh:
            if line.startswith('v '):
                i=len(parent)+1
                parent[i]=i
            if line.startswith('f '):
                a,b,c=map(int,line.split()[1:])
                for i,j in ((a,b),(b,c),(c,a)):
                    assert i!=j and (i,j) not in edges
                    edges.add((i,j))
                    parent[root(i)]=root(j)
    assert len(parent)==info['vertices']
    assert len(edges)==3*info['triangles']
    assert all((j,i) in edges for i,j in edges)
    assert len({root(i) for i in parent})==1
    assert len(parent)-len(edges)//2+info['triangles']==2
