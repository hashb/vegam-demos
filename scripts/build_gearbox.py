"""Build a sectioned reduction drive and two matched gasket routes in mm."""
import json
from collections import defaultdict
from math import cos, sin, pi
from pathlib import Path

import numpy as np
import trimesh as tm
from trimesh.ray.ray_pyembree import RayMeshIntersector
from bd_warehouse.bearing import SingleRowCylindricalRollerBearing
from bd_warehouse.fastener import SocketHeadCapScrew
from bd_warehouse.gear import SpurGear
from build123d import Cylinder
from shapely import Point, LineString, Polygon, union_all

OUT = Path(__file__).resolve().parents[1] / 'assets/workpieces'
pieces = defaultdict(list)
# Linear colour, metalness, roughness
finishes = {
    'Casting': ([91,97,106], .63, .49),
    'Flange': ([197,204,210], .77, .30),
    'Web': ([104,111,119], .77, .34),
    'Ground': ([147,155,165], .87, .23),
    'Hardened': ([51,58,67], .78, .32),
    'Oil': ([13,18,25], .42, .40),
    'Plug': ([207,34,2], .15, .41),
}


def stock(part):
    v, f = part.tessellate(.11, .37)
    return tm.Trimesh([tuple(p) for p in v], f)


def plate(finish, profile, lo, hi):
    m = tm.creation.extrude_polygon(profile, hi-lo, engine='earcut')
    pieces[finish].append(m.apply_translation([0,0,lo]))


def turned(finish, x, profile, y=0, sections=80):
    m = tm.creation.revolve([*profile,profile[0]], sections=sections)
    if m.volume < 0:
        m.invert()
    pieces[finish].append(m.apply_translation([x,y,0]))


def ring(finish, x, r, bore, lo, hi, bevel=.7):
    b = bevel
    turned(finish,x,[(bore,lo),(r-b,lo),(r,lo+b),(r,hi-b),
                     (r-b,hi),(bore+b,hi),(bore,hi-b)])


def circle(x,y,r,n=20):
    return Point(x,y).buffer(r,quad_segs=n)


def radial(x,r,n):
    for a in np.arange(n)*2*pi/n:
        yield x+r*cos(a), r*sin(a)


def casting():
    # A common tangent between the two end radii defines the tapered case.
    cavity = circle(-126,0,121,48).union(circle(195,0,64,36)).convex_hull
    bolt_line = cavity.buffer(18).exterior
    bolts = [bolt_line.interpolate((i+.3)/16, normalized=True) for i in range(16)]
    bores = union_all([p.buffer(4.6,quad_segs=8) for p in bolts])
    pads = union_all([p.buffer(11,quad_segs=10) for p in bolts])
    outer = cavity.buffer(16).union(pads).buffer(9).buffer(-9).simplify(.08)
    # Thin bright machined face over a darker cast ledge. Keep the sealing
    # surface as a separate primitive for the independent mesh contact test.
    plate('Flange',outer-cavity-bores,-2,0)
    plate('Casting',outer.buffer(-.6).simplify(.12)-cavity-bores,-13,-2)
    plate('Casting',cavity.buffer(7).simplify(.12)-cavity,-94,-13)
    plate('Casting',cavity.buffer(8).simplify(.12),-105,-94)
    plate('Oil',cavity,-94,-93.9)
    for p in bolts:
        x,y = p.coords[0]
        plate('Casting',circle(x,y,10.4,10)-bores,-45,-13)
        plate('Oil',circle(x,y,4.6,8),-18,-17)
        turned('Ground',x,[(4.6,-1),(5.6,0),(4.6,0)],y,32)
        # Gussets from the bosses to the base of the shell.
        foot = cavity.exterior.interpolate(cavity.exterior.project(p))
        plate('Casting',LineString([foot,p]).buffer(3),-94,-13)
    # Strengthening bands, mounting feet and drain plug on the front wall.
    for z in [-78,-43]:
        plate('Casting',(cavity.buffer(10)-cavity.buffer(6)).simplify(.15),z,z+4)
    for sign in [-1,1]:
        points = [(-113,sign*146),(60,sign*127),(160,sign*109)]
        feet = union_all([circle(x,y,17) for x,y in points]).convex_hull
        holes = union_all([circle(x,y,6) for x,y in points])
        plate('Casting',feet-holes-cavity,-105,-89)
        for x,y in points:
            plate('Casting',LineString([(x,y),(x,sign*71)]).buffer(4)-holes,-89,-18)
    for finish,r,start,end,n in [('Casting',23,0,20,40),('Oil',18,20,23,40),
                                 ('Plug',18,23,34,12),('Plug',15,34,38,32)]:
        plug = tm.creation.cylinder(r,end-start,sections=n)
        plug.apply_transform(tm.transformations.rotation_matrix(pi/2,[1,0,0]))
        pieces[finish].append(plug.apply_translation([111,-78-(start+end)/2,-52]))

    routes = {}
    for name,inset in [('perimeter',8),('inner',5)]:
        line = np.array(cavity.buffer(inset).simplify(.06).exterior.coords[:-1])
        # Begin on the rear straight so the initial approach leaves the gears visible.
        start = np.argmin(np.linalg.norm(line-[150,82],axis=1))
        line = np.roll(line,-start,axis=0)
        routes[name] = (np.vstack([line,line[0]])/1000).round(6).tolist()
    return routes


def gear(x, teeth, z, thickness, bore, phase=False):
    # Pitch radius is 1.5 * tooth count. Adjacent even-tooth wheels
    # alternate tooth and gap on their common line of centres.
    g = SpurGear(module=3,tooth_count=teeth,pressure_angle=20,thickness=thickness)
    rim = g.root_radius-5
    teeth_mesh = stock(g-Cylinder(rim,thickness+2))
    if phase:
        teeth_mesh.apply_transform(tm.transformations.rotation_matrix(pi/teeth,[0,0,1]))
    pieces['Ground'].append(teeth_mesh.apply_translation([x,0,z-thickness/2]))
    if teeth==72:
        holes = union_all([circle(a,b,14,12) for a,b in radial(x,76,6)])
        plate('Web',circle(x,0,95,40)-circle(x,0,bore)-holes,z-thickness+4,z-2)
        ring('Ground',x,rim,95,z-thickness,z,.6)
        for a,b in radial(x,76,6):
            turned('Ground',a,[(14,z-3),(15,z-2),(14,z-2)],b,48)
    else:
        ring('Web',x,rim,bore,z-thickness,z-.6)


def drive():
    gear(-126,72,-8,23,38)
    gear(24,28,-8,23,16,True)
    gear(24,38,-36,23,16)
    gear(108,18,-36,23,15,True)
    gear(108,36,-65,21,15)
    gear(195,22,-65,21,12.5,True)
    # Differential carrier, with access windows between four cast pillars.
    x = -126
    ring('Hardened',x,59,36,-10,-4)
    ring('Hardened',x,38,15,-63,-10)
    ring('Web',x,56,20,-4,5,1.3)
    ring('Ground',x,39,18,5,9)
    ring('Oil',x,23,17,9,36)
    for i in range(4):
        angles = np.linspace(i*pi/2-.42,i*pi/2+.42,12)
        sector = [(x+r*cos(a),r*sin(a)) for r,arc in [(40,angles),(28,angles[::-1])] for a in arc]
        plate('Casting',Polygon(sector),9,36)
    turned('Web',x,[(17,36),(40,36),(39,40),(33,43),(31,47),(17,47)])
    ring('Ground',x,30,16,47,51)
    ring('Hardened',x,24,16,51,54)
    screw = stock(SocketHeadCapScrew('M10-1.5',25))
    for a,b in radial(x,48,8):
        pieces['Hardened'].append(screw.copy().apply_translation([a,b,5]))
    # Shaft splines and centre drill.
    ring('Ground',x,15,4,-93.9,82)
    for a,b in radial(x,15,24):
        spline = LineString([(x+(a-x)*.96,b*.96),(x+(a-x)*1.06,b*1.06)]).buffer(1.1,quad_segs=2)
        plate('Hardened',spline,55,81)
    ring('Ground',24,16,3,-93.9,18)
    ring('Hardened',24,30,16,-8,-2)
    ring('Ground',24,35,16,-2,13,1.6)
    ring('Web',24,27,16,13,15)
    ring('Hardened',108,20,15,-36,-12)
    ring('Ground',108,15,4,-93.9,7,1)
    ring('Ground',108,12.5,4,7,96,1)
    for z in [51,75]:
        ring('Hardened',108,13,12.4,z,z+2,.25)
    roller = stock(SingleRowCylindricalRollerBearing('M25-52-15'))
    for x,z in [(108,7),(195,-5)]:
        ring('Hardened',x,36,19,z-19,z)
        ring('Ground',x,36,26,z,z+15,1.2)
        pieces['Ground'].append(roller.copy().apply_translation([x,0,z]))
    ring('Hardened',195,12.5,7,-93.9,10)
    ring('Casting',195,38,19,-65,-24)


def shade(scene):
    # Sample the visible hemisphere at every corner, including occlusion
    # between separate components. The jig underneath blocks light from below.
    jig = tm.creation.box([.7,.45,.02]).apply_translation([0,0,-.115])
    assembly = tm.util.concatenate([*scene.geometry.values(),jig])
    rays = RayMeshIntersector(assembly)
    v = assembly.vertices
    n = np.vstack([m.vertex_normals for m in scene.geometry.values()] + [jig.vertex_normals])
    start = v + n*.0002
    light = np.zeros(len(v))
    for i in range(96):
        z = (i+.5)/48-1
        r, a = (1-z*z)**.5, 2.399963*i
        direction = np.array([r*cos(a),r*sin(a),z])
        weight = n @ direction
        mask = weight > 0
        visible = ~rays.intersects_any(start[mask],np.tile(direction,(mask.sum(),1)))
        light[mask] += visible*weight[mask]
    ao = np.clip(light/24,0,1)
    first = 0
    for mesh in scene.geometry.values():
        end = first + len(mesh.vertices)
        color = np.ones((end-first,4))
        exposure = ao[first:end]
        # Long, thin triangles span the milled top of the web between
        # counterbores. A shared face value prevents radial shadow streaks.
        if mesh.visual.material.name == 'Web':
            face = np.isclose(mesh.vertices[:,2],-.010) & (mesh.vertex_normals[:,2] > .99)
            exposure[face] = .82
        color[:,:3] = .085+.915*exposure[:,None]**1.25
        mesh.visual.vertex_attributes['color'] = np.round(color*255).astype(np.uint8)
        first = end


def export():
    routes = casting()
    drive()
    scene = tm.Scene()
    for name, solids in pieces.items():
        color,metal,rough = finishes[name]
        mesh = tm.util.concatenate(solids)
        mesh.update_faces(mesh.nondegenerate_faces())
        mesh = tm.graph.smooth_shade(mesh, angle=.50, facet_minarea=None)
        mesh.visual = tm.visual.TextureVisuals(material=tm.visual.material.PBRMaterial(
            name=name, baseColorFactor=[*color,255],metallicFactor=metal,roughnessFactor=rough))
        mesh.apply_scale(.001)
        scene.add_geometry(mesh,geom_name=name,node_name=name)
    print('Assembly dimensions in mm',scene.extents*1000)
    shade(scene)
    scene.export(OUT/'gearbox.glb',include_normals=True)
    (OUT/'flange.js').write_text('// Generated by scripts/build_gearbox.py in metres.\nexport default '+
                                  json.dumps(routes,separators=(',',':'))+';\n')


if __name__=='__main__':
    export()
