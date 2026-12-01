# Run inside FreeCAD (Python console or macro) with smmt_base_connector_ivm open.
# Regenerates meshes/*.stl and smtm_base_connector.xml next to this file.
# Units: CAD is mm -> MJCF is metres (mesh scale 0.001, positions * 0.001).
import os, FreeCAD as App, MeshPart

OUT = os.path.dirname(os.path.abspath(__file__)) if '__file__' in globals() else \
      '/home/lys/robotis_ws/src/ai_worker/ffw_collision_checker/3rd_party/robotis_ffw/smtm_connector'
MESH_DIR = os.path.join(OUT, 'meshes')
os.makedirs(MESH_DIR, exist_ok=True)
# the open document that holds this model (name changes with Save As / recovery copies)
doc = next(d for d in App.listDocuments().values()
           if d.getObject('Body006') and d.getObjectsByLabel('Collision_latch'))

# ---- densities kg/m^3 (ASSUMED - replace with real material or scale to weighed mass) ----
RHO_PLASTIC = 1240.0   # PLA-like print
RHO_BRASS   = 8500.0
RHO_COPPER  = 8900.0
RHO_STEEL   = 7850.0

# body -> list of (mesh name, FreeCAD object name, density)
VISUAL = {
    'base': [('base',          'Body006',             RHO_PLASTIC),
             ('base_hardware', 'Fusion',              RHO_STEEL)],   # M4 bolts, CB3, plungers SBPC008/009
    'connector': [('horn',     'Part__Feature568',    RHO_PLASTIC),
                  ('brace',    'New_Brace_chamfered', RHO_PLASTIC),
                  ('pins_silver', 'Array',            RHO_BRASS),
                  ('pins_copper', 'Array001',         RHO_COPPER),
                  ('pins_coord',  'Array002',         RHO_COPPER)],
    'latch': [('latch',        'Body',                RHO_PLASTIC)],
}
COLLISION = {
    'base': ['Collision_base', 'Collision_fillets'],
    'connector': ['Collision_connector'],
    'latch': ['Collision_latch'],
}
# body frame origins (mm). latch frame = hinge axis on the base pivot holes (R1.5, X axis).
ORIGIN = {'base': (0, 0, 0), 'connector': (0, 0, 0), 'latch': (0, 9.65, -12.95)}
# ---- latch hinge ----
import math
LATCH_OPEN_DEG  = -31.29   # max open: latch top-back edge hits base underside (FreeCAD sweep)
LATCH_CLOSE_DEG = 4.08     # closing stop against base if no connector present
CLAMP_TORQUE    = 0.01     # N*m spring torque at closed (0 deg) - placeholder, soft
SPRING_REF_DEG  = 60.0     # spring neutral angle (preload): k = CLAMP_TORQUE / SPRING_REF
DAMP_RATIO      = 2.0      # x critical damping about the hinge (light latch snaps shut in ~5 ms; 2 = no bounce)
LATCH_SOLREF    = 0.001    # s, stiff latch contacts/limit so the fast latch can't tunnel (needs timestep <= SOLREF/2)
TIMESTEP        = 0.0005
# rgba overrides (else FreeCAD ShapeColor)
SILVER = '0.72 0.74 0.78 1'
COLORS = {'latch': '0.30 0.30 0.32 1', 'base': '0.05 0.05 0.05 1', 'brace': '0.70 0.70 0.70 1', 'horn': '0.88 0.88 0.87 1',
          'base_hardware': SILVER, 'pins_silver': SILVER}
# material finish: metals shiny + reflective, plastics matte-ish
METAL   = 'specular="1" shininess="1" reflectance="0" emission="0.12"'
PLASTIC = 'specular="0.25" shininess="0.3" reflectance="0"'
FINISH = {'base_hardware': METAL, 'pins_silver': METAL, 'pins_copper': METAL, 'pins_coord': METAL}
LIN_DEFL, ANG_DEFL = 0.01, 0.25   # mm, rad tessellation tolerance

def f(v): return '%.6g' % v
def vec(v, s=1e-3): return ' '.join(f(c * s) for c in v)

def rgba(obj):
    try:
        c = obj.ViewObject.ShapeColor
        return '%.3f %.3f %.3f 1' % c[:3]
    except Exception:
        return '0.7 0.7 0.7 1'

def inertia(parts):
    """parts: [(shape, rho)] -> mass kg, com m, fullinertia about com (kg m^2)."""
    M = 0.0; C = App.Vector()
    sol = []
    for shp, rho in parts:
        for s in shp.Solids:
            m = s.Volume * 1e-9 * rho
            sol.append((s, rho, m)); M += m; C += s.CenterOfMass * m
    C = C * (1.0 / M)
    I = [[0.0] * 3 for _ in range(3)]
    for s, rho, m in sol:
        J = s.MatrixOfInertia          # about solid COM, unit density, mm^5
        d = s.CenterOfMass - C
        dv = (d.x, d.y, d.z)
        for i in range(3):
            for j in range(3):
                Jij = J.A[i * 4 + j] * rho * 1e-15
                par = m * ((d.Length ** 2 if i == j else 0.0) - dv[i] * dv[j]) * 1e-6
                I[i][j] += Jij + par
    return M, C, I

def quat(r):  # FreeCAD Rotation -> MuJoCo w x y z
    q = r.Q; return '%s %s %s %s' % (f(q[3]), f(q[0]), f(q[1]), f(q[2]))

def collision_geoms(groups, org):
    out = []
    for g in groups:
        for o in doc.getObjectsByLabel(g)[0].Group:
            if o.TypeId == 'Part::Box':
                pl = o.Placement
                c = pl.multVec(App.Vector(o.Length.Value / 2, o.Width.Value / 2, o.Height.Value / 2)) - org
                hs = vec((o.Length.Value / 2, o.Width.Value / 2, o.Height.Value / 2))
                rot = '' if pl.Rotation.Angle < 1e-9 else ' quat="%s"' % quat(pl.Rotation)
                out.append('<geom class="collision" name="%s" type="box" pos="%s" size="%s"%s/>' % (
                    o.Label, vec(c), hs, rot))
            elif hasattr(o, 'Radius') and hasattr(o, 'FromPt'):
                out.append('<geom class="collision" name="%s" type="capsule" size="%s" fromto="%s %s"/>' % (
                    o.Label, f(o.Radius.Value * 1e-3), vec(o.FromPt - org), vec(o.ToPt - org)))
    return out

assets, bodies, report = [], {}, []
for body, items in VISUAL.items():
    vis, parts = [], []
    org = App.Vector(*ORIGIN[body])
    for mname, oname, rho in items:
        o = doc.getObject(oname)
        shp = o.Shape.copy(); shp.translate(-org)   # mesh + inertia in body-local frame
        mesh = MeshPart.meshFromShape(Shape=shp, LinearDeflection=LIN_DEFL,
                                      AngularDeflection=ANG_DEFL, Relative=False)
        mesh.write(os.path.join(MESH_DIR, mname + '.stl'))
        assets.append('<mesh name="%s" file="%s.stl" scale="0.001 0.001 0.001"/>' % (mname, mname))
        assets.append('<material name="mat_%s" rgba="%s" %s/>' % (mname, COLORS.get(mname) or rgba(o), FINISH.get(mname, PLASTIC)))
        vis.append('<geom class="visual" name="vis_%s" mesh="%s" material="mat_%s"/>' % (mname, mname, mname))
        parts.append((shp, rho))
        report.append('%s: %d tris, vol %.1f mm3' % (mname, mesh.CountFacets, shp.Volume))
    M, C, I = inertia(parts)
    inert = '<inertial pos="%s" mass="%s" fullinertia="%s"/>' % (
        vec(C), f(M), ' '.join(f(x) for x in (I[0][0], I[1][1], I[2][2], I[0][1], I[0][2], I[1][2])))
    col = collision_geoms(COLLISION[body], org)
    if body == 'latch': col = [g.replace('class="collision"', 'class="collision_latch"') for g in col]
    bodies[body] = (inert, vis, col)
    report.append('%s mass %.2f g, com %s mm (body frame)' % (body, M * 1e3, C))
    if body == 'latch':   # inertia about hinge (X axis through origin)
        I_hinge = (I[0][0] + M * (C.y ** 2 + C.z ** 2) * 1e-6)

# hinge spring/damper
k = CLAMP_TORQUE / math.radians(SPRING_REF_DEG)
damp = DAMP_RATIO * 2 * math.sqrt(k * I_hinge)
report.append('latch hinge: I=%.3g kg m2, k=%.4g N m/rad, damping=%.3g, wn=%.0f rad/s' % (I_hinge, k, damp, math.sqrt(k / I_hinge)))
a_open = math.radians(LATCH_OPEN_DEG)
LATCH_JOINT = ('<joint name="latch_hinge" type="hinge" axis="1 0 0" ref="%s" range="%s %s" stiffness="%s" springref="%s" damping="%s" solreflimit="%s 1"/>'
               % (f(a_open), f(a_open), f(math.radians(LATCH_CLOSE_DEG)), f(k), f(math.radians(SPRING_REF_DEG)), f(damp), f(LATCH_SOLREF)))
LATCH_QUAT = '%s %s 0 0' % (f(math.cos(a_open / 2)), f(math.sin(a_open / 2)))   # model pose = open (qpos0 = ref)

def body_xml(name, extra='', attrs='', children='', lvl=2):
    inert, vis, col = bodies[name]
    sp = '  ' * lvl; ind = '\n' + sp + '  '
    return (sp + '<body name="%s" pos="%s"%s>%s' % (name, vec(ORIGIN[name]), attrs, ind) + (extra + ind if extra else '') + inert + ind +
            '<!-- visual: no contact, render group 2 -->' + ind + ind.join(vis) + ind +
            '<!-- collision primitives: render group 3 -->' + ind + ind.join(col) +
            ('\n' + children if children else '') + '\n' + sp + '</body>')

xml = '''<mujoco model="smtm_base_connector">
  <!-- Generated by export_mjcf.py from %s. Units: metres, kg. -->
  <compiler angle="radian" meshdir="meshes"/>
  <option timestep="%s"/>
  <visual><global offwidth="1280" offheight="960"/><headlight ambient="0.25 0.25 0.25" diffuse="0.45 0.45 0.45" specular="0.6 0.6 0.6"/></visual>

  <default>
    <default class="visual">
      <geom type="mesh" contype="0" conaffinity="0" group="2" mass="0"/>
    </default>
    <default class="collision">
      <geom contype="1" conaffinity="1" group="3" mass="0" rgba="0.2 0.6 1.0 0.4"
            friction="0.6 0.005 0.0001" solref="0.004 1" solimp="0.95 0.99 0.0005"/>
      <default class="collision_latch">
        <geom priority="1" solref="%s 1"/>  <!-- latch contacts use this (priority wins over the other geom) -->
      </default>
    </default>
  </default>

  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="0.75 0.8 0.88" rgb2="0.35 0.38 0.45" width="256" height="256"/>
    %s
  </asset>

  <worldbody>
    <light pos="0 -0.3 0.3" dir="0 1 -1" directional="true" diffuse="0.5 0.5 0.5" specular="1 1 1"/>
    <!-- base is welded to the world (no joint); move pos to place it -->
    <!-- latch hinges on the base pivot holes; starts fully open, torsion spring closes it onto the connector -->
%s
    <!-- connector starts in its mated CAD pose; free joint -->
%s
  </worldbody>

  <contact>
    <exclude body1="base" body2="latch"/>  <!-- hinge pin; stops are the joint range -->
  </contact>
</mujoco>
''' % (os.path.basename(doc.FileName), f(TIMESTEP), f(LATCH_SOLREF), '\n    '.join(assets),
       body_xml('base', children=body_xml('latch', LATCH_JOINT, ' quat="%s"' % LATCH_QUAT, lvl=3)),
       body_xml('connector', '<freejoint name="connector_free"/>'))

with open(os.path.join(OUT, 'smtm_base_connector.xml'), 'w') as fh:
    fh.write(xml)
print('\n'.join(report))
print('wrote', os.path.join(OUT, 'smtm_base_connector.xml'))
