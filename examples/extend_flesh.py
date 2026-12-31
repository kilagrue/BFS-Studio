"""Plan a connected softHex sweep from outward quads, then compile and cover it."""
import json
import math
from pathlib import Path
import sys
from cover import cover


def plan(model, spec, revision):
    units,points = model['units'],model['points']
    prefix = spec['prefix']
    sections = spec['sections']
    center = spec.get('center',[0,0,0])
    if not isinstance(prefix,str) or not prefix.strip() or not sections or not spec['faces']:
        raise ValueError('empty sweep')
    def vector(v):
        if len(v)!=3 or not all(math.isfinite(x) for x in v):
            raise ValueError('invalid vector')
        return v
    vector(center)
    add,vertices = {},{}
    source = {}
    bases = set()
    for face in spec['faces']:
        ids = face['points']
        if len(ids)!=4 or len(set(ids))!=4:
            raise ValueError('expected a quad')
        for p in ids:
            source.setdefault(p,len(source))
        if frozenset(ids) in bases:
            raise ValueError('duplicate base')
        bases.add(frozenset(ids))
    keys = set(points)|set(units)
    def fresh(name):
        if name in keys:
            raise ValueError('ID conflict: '+name)
        keys.add(name)
        return name
    prev = {p:p for p in source}
    parents = {}
    for layer,section in enumerate(sections):
        shift = vector(section['offset'])
        scale = section.get('scale',1)
        if not math.isfinite(scale) or scale<=0:
            raise ValueError('bad scale')
        end = {}
        for p,n in source.items():
            name = fresh(f'{prefix}L{layer}P{n}')
            end[p] = name
            vertices[name] = [c+(x-c)*scale+d for x,c,d in zip(points[p],center,shift)]
        for i,face in enumerate(spec['faces']):
            name = fresh(f'{prefix}L{layer}C{i}')
            ids = [plane[p] for plane in (prev,end) for p in face['points']]
            cell = dict(type='softHex',points=ids,bone=face['bone'],density=spec['density'])
            if 'material' in spec:
                cell['material'] = spec['material']
            if layer:
                cell['under'] = parents[i]
            elif 'secondBone' in face:
                cell['secondBone'] = face['secondBone']
            add[name] = cell
            parents[i] = name
        prev = end
    for k,u in units.items():
        if u['type']=='quad' and frozenset(u['points']) in bases:
            add[k] = None
    return dict(op='patch',revision=revision,changes=dict(points=vertices,units=add))


def extend(binary,model,specs):
    """Each stage starts a fresh revision-1 session and retains stable IDs."""
    reports = []
    for spec in specs:
        patch = plan(model,spec,1)
        model,skin = cover(binary,model,patch)
        changes = patch['changes']
        reports.append(dict(prefix=spec['prefix'],points=len(changes['points']),
                            cells=len(spec['faces'])*len(spec['sections']),
                            removedSkin=sum(v is None for v in changes['units'].values()),
                            addedSkin=skin['missing']))
    return model,reports


if __name__=='__main__':
    if len(sys.argv)<5:
        raise SystemExit('extend_flesh.py binary model spec [spec ...] output')
    binary,src,*files,dest = map(Path,sys.argv[1:])
    model = json.loads(src.read_text())
    output,reports = extend(binary.resolve(),model,[json.loads(f.read_text()) for f in files])
    with dest.open('x') as f:
        json.dump(output,f,indent=2)
    print(json.dumps(reports))
