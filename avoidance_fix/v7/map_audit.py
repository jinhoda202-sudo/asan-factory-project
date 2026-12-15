"""Offline map geometry/topology audit; runtime nearest road hint, not a route planner."""
import collections
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def load_map(path):
    root=ET.parse(path).getroot()
    tags=lambda e:{x.get('k'):x.get('v') for x in e.findall('tag')}
    nodes={e.get('id'):(float(tags(e)['local_x']),float(tags(e)['local_y'])) for e in root.findall('node')}
    ways={e.get('id'):e for e in root.findall('way')}
    refs=lambda k:[e.get('ref') for e in ways[k].findall('nd')]
    roads={}
    for e in root.findall('relation'):
        if tags(e).get('subtype')!='road':continue
        m={x.get('role'):x.get('ref') for x in e.findall('member') if x.get('type')=='way'}
        l,r=refs(m['left']),refs(m['right'])
        roads[e.get('id')]={'left':l,'right':r,'poly':[nodes[i] for i in l+r[::-1]],'left_way':m['left'],'right_way':m['right'],'hats':[]}
    for k,w in ways.items():
        tag=tags(w)
        if tag.get('type')=='hatched_road_markings' and tag.get('asan_road_id') in roads:
            roads[tag['asan_road_id']]['hats'].append((k,[nodes[i] for i in refs(k)]))
    return roads, nodes, ways


def inside(p, poly):
    x,y=p; hit=False
    for a,b in zip(poly,poly[1:]+poly[:1]):
        if (a[1]>y)!=(b[1]>y) and x<(b[0]-a[0])*(y-a[1])/(b[1]-a[1])+a[0]:hit=not hit
    return hit


def segment_distance(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]; d=dx*dx+dy*dy
    t=max(0,min(1,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/d)) if d else 0
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def nearest_road(roads,x,y):
    p=(x,y); candidates=[]
    for k,r in roads.items():
        poly=r['poly']; gap=0.0 if inside(p,poly) else min(segment_distance(p,a,b) for a,b in zip(poly,poly[1:]+poly[:1]))
        candidates.append((gap,k,len(r['hats'])))
    return min(candidates)


def report(path):
    from shapely.geometry import Polygon,LineString
    roads,nodes,ways=load_map(path)
    starts=collections.defaultdict(list); sides=collections.defaultdict(list)
    for k,r in roads.items():
        starts[(r['left'][0],r['right'][0])].append(k)
        sides[r['left_way']].append((k,'L')); sides[r['right_way']].append((k,'R'))
    print('OSM geometry audit (not Lanelet2 routing validation or CARLA physical clearance test)')
    print('id\tlength_m\tmean_width_m\tvalid_polygon\tsuccessors_shared_endpoint\tshared_side_neighbors\thatched_ids\thatched_area_m2')
    for k,r in roads.items():
        l,rr=r['left'],r['right']; p=Polygon(r['poly']); length=(LineString([nodes[i] for i in l]).length+LineString([nodes[i] for i in rr]).length)/2
        successors=starts.get((l[-1],rr[-1]),[])
        neighbors=[i for w in (r['left_way'],r['right_way']) for i,side in sides[w] if i!=k]
        hats=r['hats']; area=sum(Polygon(poly).area for _,poly in hats)
        print(f'{k}\t{length:.3f}\t{p.area/length:.3f}\t{p.is_valid}\t{",".join(successors)}\t{",".join(neighbors)}\t{",".join(i for i,_ in hats)}\t{area:.4f}')

if __name__=='__main__':report(Path(__file__).with_name('asan_corner_6577_integrated.osm'))
