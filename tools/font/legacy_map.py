"""Adapter from the reviewed TPM-2 map to fontprof's raw measurements."""
from hashlib import sha256
from pathlib import Path
from statistics import median

from fontTools.ttLib import TTFont
from fontTools.pens.transformPen import TransformPen
import fontprof as fp
import inventory as inv
import glyphvar as gv
from glyphgeom import glyph_geom


class Transformed:
    def __init__(self, base, matrix):
        self.base, self.matrix = base, matrix
        self.width = base.width * matrix[0]

    def draw(self, pen):
        self.base.draw(TransformPen(pen, self.matrix))


class Contour:
    def __init__(self, geom, width):
        self.geom, self.width = geom, width

    def draw(self, pen):
        for ring in [self.geom.exterior, *self.geom.interiors]:
            pts = list(ring.coords)
            pen.moveTo(pts[0])
            for point in pts[1:-1]:
                pen.lineTo(point)
            pen.closePath()


class MappedGlyphs:
    def __init__(self, original):
        self.original = original
        self.extra = {}

    def add(self, name, glyph, matrix=(1, 0, 0, 1, 0, 0)):
        self.extra[name] = Transformed(self[glyph], matrix)

    def __getitem__(self, name):
        return self.extra[name] if name in self.extra else self.original[name]

    def __contains__(self, name):
        return name in self.extra or name in self.original

    def keys(self):
        return list(self.original.keys()) + list(self.extra)


def codepoint(cp):
    return f'U+{cp:04X}'


def middle(bounds):
    return (bounds[0]+bounds[2])/2


def raw_from_map(path, mapping):
    if sha256(Path(path).read_bytes()).hexdigest() != mapping['sha256']:
        raise ValueError(f'The map and font differ: {path}')
    f=TTFont(path)
    gs=MappedGlyphs(f.getGlyphSet())
    cm=f.getBestCmap()
    cells=mapping['cells']

    def source(entry):
        src=entry['source']
        n=cm[int(src['codepoint'][2:],16)]
        if (n,f.getGlyphID(n))!=(src['glyph'],src['gid']):
            raise ValueError(src)
        return n

    short_height=median(fp._bounds(gs,source(cells[codepoint(cp)]))[3]
        for cp,_ in inv.TENGWAR if 0xe000 <= cp <= 0xe007 or 0xe010 <= cp <= 0xe017)
    nominal_mm_per_unit=fp.ALCARIN_BODY*fp.EM_MM/short_height
    result=dict(path=path,ok=True,name=mapping['display_name'],upm=f['head'].unitsPerEm,
                gs=gs,T=[],M=[],NP=[],body=short_height/f['head'].unitsPerEm,anchored=0,combo={})
    by_cp={}
    for cp,name in inv.TENGWAR:
        entry=cells[codepoint(cp)]
        t=dict(cp=cp,name=name)
        if entry['status']=='missing':
            t['missing']=True
        else:
            g=source(entry)
            recipe=entry.get('recipe',{})
            if recipe.get('operation')=='retain_lowest_component':
                geom=glyph_geom(gs,g)
                loc=min(geom.geoms,key=lambda q:q.bounds[1])
                gs.extra['tpm_telco']=Contour(loc,gs[g].width)
                g='tpm_telco'
            if recipe.get('operation')=='recenter_advancing_glyph':
                bb=fp._bounds(gs,g)
                gs.add('tpm_sa_rince',g,(1,0,0,1,-middle(bb)+fp.U_MM*2/nominal_mm_per_unit,0))
                g='tpm_sa_rince'
                adv=recipe['min_advance_u']*fp.U_MM/nominal_mm_per_unit
            else:
                adv=gs[g].width
            geom=glyph_geom(gs,g)
            x=fp._ink_centre(geom,short_height,(.45,1.05),True)
            y=fp._ink_centre(geom,short_height,(-.02,.30),True)
            x=adv/2 if x is None else min(adv,max(0,x))
            y=x if y is None else min(adv,max(0,y))
            t.update(glyph=g,adv=adv,bbox=fp._bounds(gs,g),top=(x,0.0),bot=(y,0.0))
        result['T'].append(t)
        by_cp[cp]=t

    marks={}
    for key,_,kind,role in inv.MARKS:
        entry=cells['mark:'+key]
        mark=dict(key=key,kind=kind,role=role)
        if entry['status']=='missing':
            mark['missing']=True
        else:
            g=source(entry)
            recipe=entry.get('recipe',{})
            op=recipe.get('operation')
            variant=False
            n='tpm_mark_'+key
            if op=='scale_width':
                bb=fp._bounds(gs,g);sx=recipe['factor']
                gs.add(n,g,(sx,0,0,1,middle(bb)*(1-sx),0))
                g=n
            elif op=='move_dot':
                bb=fp._bounds(gs,g)
                # Center at the native y of a comparable upper or lower mark.
                native_key='a' if recipe['side']=='above' else 'dbl'
                ref=fp._bounds(gs,source(cells['mark:'+native_key]))
                dy=(ref[1]+ref[3]-bb[1]-bb[3])/2
                gs.add(n,g,(1,0,0,1,0,dy))
                g=n
            elif op=='place_in_bowl':
                parent=marks[recipe['from_item'].removeprefix('mark:')]
                g=parent['glyph']
                lambe=by_cp[int(recipe['carrier'][2:],16)]
                delta=gv.place_in(gs,g,parent['anchor'][0],lambe['glyph'],lambe['bot'][0])
                if delta is None:
                    raise ValueError(f'No lambe bowl in {path}')
                gs.add(n,g,(1,0,0,1,*delta))
                g=n
                variant=True
            bb=fp._bounds(gs,g)
            ax=parent['anchor'][0] if op=='place_in_bowl' else middle(bb)
            mark.update(glyph=g,bbox=bb,anchor=(ax,0),length=bb[2]-bb[0],variant=variant)
        result['M'].append(mark)
        marks[key]=mark

    for combo,cps in inv.COMBOS:
        recipe=cells['combo:'+combo]['recipe']
        car=by_cp[int(recipe['carrier'][2:],16)]
        mark=marks[recipe['mark'].removeprefix('mark:')]
        n='tpm_combo_'+mark['key']
        # Allow 0.15 mm contour growth on either side plus a 0.10 mm gap.
        rise=max(0,car['bbox'][3]+.40/nominal_mm_per_unit-mark['bbox'][1])
        gs.add(n,mark['glyph'],(1,0,0,1,0,rise))
        result['combo'][mark['key']]=dict(glyph=n,bbox=fp._bounds(gs,n),anchor=mark['anchor'])

    for cp,name in inv.NUMERALS+inv.PUNCT:
        entry=cells[codepoint(cp)]
        t=dict(cp=cp,name=name)
        if entry['status']=='missing':
            t['missing']=True
        else:
            g=source(entry)
            t.update(glyph=g,adv=gs[g].width,bbox=fp._bounds(gs,g),top=None)
        result['NP'].append(t)
    return result


def fit(path,mapping):
    raw=raw_from_map(path,mapping)
    grid=sorted([i/1000 for i in range(800,1101,5)],key=lambda x:(abs(1-x),-x))
    candidate=None
    for local in (False,True):
        for scale in grid:
            codes=fp.codes_at(raw,scale,shrink_letters=local)
            if not codes['issues']:
                return raw,codes
            if candidate is None or len(codes['issues'])<len(candidate['issues']):
                candidate=codes
    return raw,candidate
