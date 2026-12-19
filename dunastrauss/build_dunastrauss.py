"""Generate the Dunastrauss craft (Duna rover + skycrane) from installed part definitions.

Based on build_munfalke.py from github.com/toczler/ksp-munfalke: same parser,
part templates and launcher; new unmanned Duna lander on top. Saved part states
are reused from the stock craft bundled with the game.

    python dunabussard/build_dunabussard.py --ksp "<KSP folder>"
"""
from __future__ import annotations

import copy
import json
import math
import os
import re
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
# Default Steam location on Windows; override with --ksp or the KSP_DIR variable.
KSP = Path(os.environ.get("KSP_DIR", r"C:\Program Files (x86)\Steam\steamapps\common\Kerbal Space Program"))


@dataclass
class Node:
    name: str
    values: list = field(default_factory=list)
    children: list = field(default_factory=list)

    def get(self, key, default=None):
        return next((v for k, v in self.values if k == key), default)

    def set(self, key, value):
        self.values = [(k, v) for k, v in self.values if k != key]
        self.values.append((key, str(value)))

    def nodes(self, name):
        return [n for n in self.children if n.name == name]

    def render(self, depth=0):
        indent = '\t' * depth
        lines = [] if self.name == 'ROOT' else [indent + self.name, indent + '{']
        d = depth if self.name == 'ROOT' else depth + 1
        lines += ['\t' * d + k + ' = ' + v for k, v in self.values]
        for child in self.children:
            lines.extend(child.render(d))
        if self.name != 'ROOT':
            lines.append(indent + '}')
        return lines


# Payload above the fairing base, measured in KSP with kRPC bounding boxes on the
# pad (07.12.2026): (part, lowest h, highest h, largest radius), metres.
PAYLOAD_ENVELOPE=[
    ('RoveMax M1 wheels',.32,1.51,1.67),
    ('DTS-M1 dish',.62,1.58,.83),
    ('RoveMate + batteries',.89,1.46,.93),
    ('crane FL-T200',1.43,2.83,.88),
    ('24-77 crane engines',1.92,2.57,1.06),
    ('crane battery',2.32,2.74,.8),
    ('RC-001S',2.79,3.01,.95),
    ('Mk16 parachute',3.04,3.41,.45),
]
FAIRING_MARGIN=.1
# The profile's h=0 lies 0.17 m above the fairing part's position (measured
# 07.12.2026: profile top 3.70 -> shell top 3.87). The first fix ignored it and
# the wheels still poked through the floor of the bulge.
FAIRING_H_OFFSET=.17
FAIRING_PROFILE=[(0,.625),(.04,1.8),(1.5,1.8),(1.7,1.3),(2.55,1.25),
                 (2.95,1.1),(3.35,.6),(3.55,.3)]


def fairing_radius(profile,h):
    """Linear between the cross sections; 0 above the top."""
    for (h0,r0),(h1,r1) in zip(profile,profile[1:]):
        if h0<=h<=h1:
            return r0+(r1-r0)*(h-h0)/(h1-h0) if h1>h0 else max(r0,r1)
    return 0.0


def fairing_gaps(profile,envelope=PAYLOAD_ENVELOPE,margin=FAIRING_MARGIN,offset=FAIRING_H_OFFSET):
    """Parts that touch or leave the fairing (checked every 5 cm). Envelope
    heights are above the fairing part, profile heights above its h=0."""
    gaps=[]
    for name,low,high,radius in envelope:
        steps=max(1,int((high-low)/.05))
        for k in range(steps+1):
            h=low+(high-low)*k/steps
            if fairing_radius(profile,h-offset)<radius+margin:
                gaps.append((name,round(h,2),round(fairing_radius(profile,h-offset),2),radius))
                break
    return gaps

def parse(text):
    root = Node('ROOT')
    stack = [root]
    pending = None
    for line in text.splitlines():
        line = line.split('//', 1)[0].strip()
        for token in re.split(r'([{}])', line):
            token = token.strip()
            if not token:
                continue
            if token == '{':
                if pending is None:
                    raise ValueError('Unnamed node')
                n = Node(pending)
                stack[-1].children.append(n)
                stack.append(n)
                pending = None
            elif token == '}':
                stack.pop()
            elif '=' in token:
                k, v = token.split('=', 1)
                stack[-1].values.append((k.strip(), v.strip()))
            else:
                pending = token
    if len(stack) != 1:
        raise ValueError('Unbalanced braces')
    return root


def vector(text):
    return tuple(float(v.strip()) for v in text.split(',')[:3])


def fmt(v):
    return ','.join(f'{x:.9g}' for x in v)


def qmul(a, b):
    x,y,z,w = a
    X,Y,Z,W = b
    return (w*X+x*W+y*Z-z*Y, w*Y-x*Z+y*W+z*X,
            w*Z+x*Y-y*X+z*W, w*W-x*X-y*Y-z*Z)


def rotate(q, v):
    return qmul(qmul(q, (*v, 0)), (-q[0],-q[1],-q[2],q[3]))[:3]


def main(ksp_dir=None):
    ksp = Path(ksp_dir) if ksp_dir else KSP
    configs = {}
    for folder in ['Squad']:
        for path in (ksp / 'GameData' / folder).rglob('*.cfg'):
            try:
                tree = parse(path.read_text(encoding='utf-8-sig', errors='replace'))
            except (ValueError, IndexError):
                continue
            for node in tree.nodes('PART'):
                if node.get('name'):
                    configs[node.get('name').replace('_', '.')] = node

    templates = {}
    # Only bundled stock craft supply saved part states; no downloaded designs.
    for filename in ['Kerbal X.craft', 'ToTheMun.craft', 'AeroEquus.craft',
                     'GDLV3.craft', 'ComSat Lx.craft', 'Science Jr.craft']:
        for n in parse((ksp/'Ships/VAB'/filename).read_text(encoding='utf-8-sig', errors='replace')).nodes('PART'):
            key = n.get('part').rsplit('_', 1)[0]
            templates.setdefault(key, n)

    parts = []
    info = []
    identity = (0, 0, 0, 1)

    def add(key, pos, stage=-1, group='rover', quat=identity):
        cfg = configs[key]
        template = templates.get(key)
        n = Node('PART')
        if template:
            n.children = copy.deepcopy(template.children)
            n.children = [c for c in n.children if c.name in ('MODULE','RESOURCE','EVENTS','ACTIONS','PARTDATA')]
            cfgmods = {m.get('name') for m in cfg.nodes('MODULE')}
            n.children = [c for c in n.children if c.name != 'MODULE' or c.get('name') in cfgmods]
        else:
            n.children = [Node('EVENTS'), Node('ACTIONS')]
            for module in cfg.nodes('MODULE'):
                n.children.append(Node('MODULE', [('name', module.get('name')), ('isEnabled','True')]))
            n.children += copy.deepcopy(cfg.nodes('RESOURCE'))
        # Older bundled craft omit newer modules such as the Terrier variants.
        saved_modules = {m.get('name') for m in n.nodes('MODULE')}
        for module in cfg.nodes('MODULE'):
            if module.get('name') not in saved_modules:
                n.children.append(Node('MODULE', [('name', module.get('name')), ('isEnabled','True')]))
        ident = 2612060000 + len(parts)
        attrs = dict(part=f'{key}_{ident}', partName='Part', persistentId=ident,
                     pos=fmt(pos), attPos='0,0,0', attPos0=fmt(pos), rot=fmt(quat),
                     attRot=fmt(quat), attRot0=fmt(quat), mir='1,1,1', symMethod='Radial',
                     autostrutMode='Grandparent', rigidAttachment='False', istg=stage,
                     resPri=0, dstg=max(stage,0), sidx=-1, sqor=-1, sepI=-1,
                     attm=0, sameVesselCollision='False', modCost=0, modMass=0, modSize='0,0,0')
        for k,v in attrs.items(): n.set(k,v)
        # Reset saved action bindings, IDs, fuel depletion, and active state.
        def reset(node):
            for k,v in list(node.values):
                if k == 'actionGroup': node.set(k, 'None')
                if k == 'flagURL': node.set(k, 'Squad/Flags/default')
                if k == 'persistentId': node.set(k, '0')
            for child in node.children: reset(child)
        for child in n.children: reset(child)
        for module in n.nodes('MODULE'):
            name = module.get('name')
            if name in ('ModuleEngines','ModuleEnginesFX'):
                for k,v in dict(EngineIgnited='False', engineShutdown='False',
                                stagingEnabled='True', thrustPercentage=100).items(): module.set(k,v)
            if name == 'ModuleAnchoredDecoupler':
                module.set('isDecoupled', 'False')
                module.set('stagingEnabled', 'True')
                module.set('ejectionForcePercent', 100)
            if name == 'ModuleDecouple':
                module.set('isDecoupled','False')
                module.set('stagingEnabled', 'False' if key == 'HeatShield1' else 'True')
            if name == 'ModuleCommand':
                module.set('hibernateOnWarp', 'True')   # saves power during long warps
            if name == 'ModuleParachute':
                module.set('deploymentState','STOWED')
                module.set('stagingEnabled','True')
                module.set('deployAltitude',1000)
                module.set('minAirPressureToOpen',0.01)
            if name == 'ModulePartVariants':
                variant_cfg = next(m for m in cfg.nodes('MODULE') if m.get('name') == name)
                variants = variant_cfg.nodes('VARIANT')
                variant = variant_cfg.get('baseVariant', variants[0].get('name') if variants else '')
                if key == 'engineLargeSkipper.v2': variant = 'Shroud'
                module.set('selectedVariant', variant)
            if name == 'ModuleWheelDeployment':
                module.set('position',0)
                module.set('stateString','Retracted')
                module.set('deployTarget',0)
                for action in module.nodes('ACTIONS'):
                    for a in action.children:
                        if a.name in ('ActionToggle','ToggleAction'):
                            a.set('actionGroup','Gear')
        resource_cfg = {r.get('name'):r for r in cfg.nodes('RESOURCE')}
        for resource in n.nodes('RESOURCE'):
            if resource.get('name') in resource_cfg:
                rc = resource_cfg[resource.get('name')]
                resource.set('amount',rc.get('amount'))
                resource.set('maxAmount',rc.get('maxAmount'))
        parts.append(n)
        info.append(dict(key=key, cfg=cfg, pos=pos, quat=quat, group=group, parent=None))
        return len(parts)-1

    def nodepos(i, name):
        cfg = info[i]['cfg']
        raw = cfg.get('node_stack_'+name)
        for module in cfg.nodes('MODULE'):
            if module.get('name') == 'ModulePartVariants':
                for variant in module.nodes('VARIANT'):
                    if variant.get('name') == module.get('baseVariant'):
                        for nodes in variant.nodes('NODES'):
                            raw = nodes.get('node_stack_'+name, raw)
        if raw is None: raise ValueError(f'Missing {name} on {info[i]["key"]}')
        scale = float(cfg.get('rescaleFactor',1))
        return tuple(x*scale for x in vector(raw))

    def connect(parent, child, pnode=None, cnode=None):
        p,c = parts[parent],parts[child]
        p.values.append(('link',c.get('part')))
        info[child]['parent']=parent
        delta=tuple(a-b for a,b in zip(info[child]['pos'],info[parent]['pos']))
        c.set('attPos',fmt(delta))
        c.set('attPos0',fmt(delta))
        if pnode:
            p.values.append(('attN',pnode+','+c.get('part')))
            c.values.append(('attN',cnode+','+p.get('part')))
        else:
            c.set('attm',1)
            c.values.append(('srfN','srfAttach,'+p.get('part')))

    def stack(parent,key,stage=-1,group='rover',up=False, pnode=None):
        pnode = pnode or ('top' if up else 'bottom')
        cnode = 'bottom' if up else 'top'
        cfg = configs[key]
        if cfg.get('node_stack_'+cnode) is None:
            cnode = next(k.removeprefix('node_stack_') for k,v in cfg.values
                         if k.startswith('node_stack_'+cnode))
        childlocal = vector(cfg.get('node_stack_'+cnode))
        scale = float(cfg.get('rescaleFactor',1))
        childlocal=tuple(v*scale for v in childlocal)
        p = info[parent]['pos']
        attachment = nodepos(parent,pnode)
        pos = tuple(a+b-c for a,b,c in zip(p,attachment,childlocal))
        i=add(key,pos,stage,group)
        connect(parent,i,pnode,cnode)
        return i

    def radial(parent,key,offset,quat=identity,stage=-1,group='rover'):
        p=info[parent]['pos']
        i=add(key,tuple(a+b for a,b in zip(p,offset)),stage,group,quat)
        connect(parent,i)
        return i

    # Dunastrauss: Duna rover lowered by a skycrane, on the Dunabussard launcher and
    # transfer stage. From the top:
    #   crane  (stage 1 engines, stage 0 chute): Mk16, RC-001S probe, FL-T200, 4x 24-77
    #          tilted 25 deg outwards, battery; a strut cube keeps it clear of the rover
    #   TD-06  rover release: NOT staged, the autopilot fires it through kRPC after
    #          touchdown (so the tested Dunabussard stage sequence stays the same)
    #   rover  RoveMate body lying flat (its long axis = forward, so the wheels drive),
    #          4 RoveMax M1, solar panels, batteries, sensors, DTS-M1 on the rear face
    #   transfer stage below: Decoupler (stage 1), service bay as a spacer for the wheels,
    #          fairing (stage 3), FL-T800 + Terrier (stage 2)
    def yaw(deg):
        a=math.radians(deg)
        return (0,math.sin(a/2),0,math.cos(a/2))

    def pitch_x(deg):
        a=math.radians(deg)
        return (math.sin(a/2),0,0,math.cos(a/2))

    def around(r,deg,y):
        a=math.radians(deg)
        return (r*math.sin(a),y,r*math.cos(a))

    def place(parent,pnode,key,cnode,quat,stage=-1,group='rover'):
        """Stack a (possibly rotated) child under a node of a rotated parent."""
        pq=info[parent]['quat']
        anchor=tuple(a+b for a,b in zip(info[parent]['pos'],rotate(pq,nodepos(parent,pnode))))
        cfg=configs[key]
        local=tuple(v*float(cfg.get('rescaleFactor',1)) for v in vector(cfg.get('node_stack_'+cnode)))
        pos=tuple(a-b for a,b in zip(anchor,rotate(quat,local)))
        i=add(key,pos,stage,group,quat)
        connect(parent,i,pnode,cnode)
        return i

    crane_probe=add('probeStackSmall',(0,28,0),group='crane')
    stack(crane_probe,'parachuteSingle',0,'crane',up=True)
    crane=stack(crane_probe,'fuelTankSmall',group='crane')
    tilt=pitch_x(-25)
    for angle in (0,90,180,270):
        q=qmul(yaw(angle),tilt)
        attach=around(.625,angle,0.0)
        offset=tuple(a+b for a,b in zip(attach,rotate(q,(0,0,.1690665))))
        radial(crane,'smallRadialEngine',offset,q,1,'crane')
    radial(crane,'batteryPack',around(.626,45,.25),yaw(45),group='crane')
    spacer=stack(crane,'strutCube',group='crane')
    release=stack(spacer,'Decoupler.0',group='rover')
    flat=pitch_x(90)              # RoveMate: local +y (its length) -> +z, front face up
    assert all(abs(a-b)<1e-9 for a,b in zip(rotate(flat,(0,1,0)),(0,0,1)))
    rover=place(release,'bottom','roverBody.v2','front',flat)
    # Wheels: orientation as in the game's own rover craft (left side unrotated,
    # right side turned 180 deg); the wheel origin sits 0.309 m outside and
    # 0.322 m below its attachment point (node_attach of the M1).
    for side in (-1,1):
        for z in (-.5,.5):
            q=identity if side<0 else yaw(180)
            radial(rover,'roverWheel1',(side*(.510226+.3093255),-.322,z),q)
    for x,z in ((-.3,.45),(.3,.45),(-.3,-.45),(.3,-.45)):
        radial(rover,'solarPanels5',(x,.22407,z),pitch_x(-90))
    for x in (-.3,.3):
        radial(rover,'batteryPack',(x,-.08,.746285),identity)     # front face
        radial(rover,'batteryPack',(x,.08,.746285),identity)
    radial(rover,'sensorThermometer',(.15,.1,.746285),identity)
    radial(rover,'sensorBarometer',(-.15,.1,.746285),identity)
    # DTS-M1 on the rear face: direct link to Kerbin (~50 Gm), retracted until landed.
    radial(rover,'mediumDishAntenna',(0,0,-.746285-.025),pitch_x(-90))
    t_sep=place(rover,'back','Decoupler.1','top',identity,1,'transfer')
    bay=stack(t_sep,'ServiceBay.125.v2',group='transfer')
    fairing=stack(bay,'fairingSize1',3,'transfer')
    transfer=stack(fairing,'fuelTank.long',group='transfer')
    # 07.12.2026 (flight 1, Kerbin orbit): the rover's OX-STAT lie flat under the
    # crane and get no light in cruise (crane above, rover below). Cruise power
    # comes from four OX-STAT around the transfer tank instead (electric charge
    # flows across decouplers): with the nose perpendicular to the Sun at least
    # two face it at any roll. Dropped with the transfer stage in Duna orbit.
    for angle in (0,90,180,270):
        radial(transfer,'solarPanels5',around(.635,angle,0.0),yaw(angle),group='transfer')
    t_engine=stack(transfer,'liquidEngine3.v2',2,'transfer')
    core_sep=stack(t_engine,'Decoupler.1',2,'core')
    adapter=stack(core_sep,'largeAdapter',group='core')
    core1=stack(adapter,'Rockomax32.BW',group='core')
    core2=stack(core1,'Rockomax32.BW',group='core')
    core_engine=stack(core2,'engineLargeSkipper.v2',5,'core')
    module=next(m for m in parts[release].nodes('MODULE') if m.get('name')=='ModuleDecouple')
    module.set('stagingEnabled','False')

    # Fairing shape (h above the base, radius), from the payload measured in the game
    # (PAYLOAD_ENVELOPE, 07.12.2026). The first profile assumed ~1.2 m for the
    # wheels; on the pad they stuck out of the fairing (radius 1.67 m).
    profile=FAIRING_PROFILE
    assert not fairing_gaps(profile), fairing_gaps(profile)
    module=next(m for m in parts[fairing].nodes('MODULE') if m.get('name')=='ModuleProceduralFairing')
    module.children=[c for c in module.children if c.name!='XSECTION']
    for h,r in profile:
        module.children.append(Node('XSECTION',[('h',f'{h:.3g}'),('r',f'{r:g}')]))
    module.set('nArcs',2)
    module.set('fsm','st_idle')

    # Launcher identical to Munfalke 1 (so its tested ascent logic applies).
    for sign in (-1,1):
        dec=radial(core2,'radialDecoupler',(sign*1.25,1.0,0),
                   identity if sign<0 else (0,1,0,0),4,'booster')
        booster=radial(dec,'solidBooster1-1',(sign*.84,.7,0),
                       (0,sign*math.sqrt(.5),0,math.sqrt(.5)),5,'booster')
        stack(booster,'noseCone',group='booster',up=True)
        for side in (-1, 1):
            a = sign * side * math.pi / 4
            q = qmul((0, math.sin(a/2), 0, math.cos(a/2)), (0, 0, -sign*math.sqrt(.5), math.sqrt(.5)))
            if side < 0:
                q = qmul(q, (0, 1, 0, 0))
            radial(booster, 'sepMotor1', (sign*.44, 0, side*.44), q, 4, 'booster')
    # Two launch clamps between the boosters: ground power while the rocket waits
    # on the pad for the transfer window (the solar panels are inside the fairing,
    # the battery alone would be empty after a few days of time warp). Released at liftoff.
    for angle in (0,180):
        q=yaw(angle+180)
        clamp=radial(core2,'launchClamp1',around(1.25+.352,angle,0),q,5,'clamp')
        module=next(m for m in parts[clamp].nodes('MODULE') if m.get('name')=='LaunchClamp')
        module.set('towerRot',fmt((-q[0],-q[1],-q[2],q[3])))   # keeps the tower vertical
    for angle in (45,135,225,315):
        a=math.radians(angle)
        radial(core2,'R8winglet',(-1.65*math.cos(a),-1.1,1.65*math.sin(a)),yaw(angle),group='core')

    bottom=min(info[core_engine]['pos'][1]-1.362,
               *(x['pos'][1]-3.914617 for x in info if x['key']=='solidBooster1-1'))
    shift=1.5-bottom
    for i,n in enumerate(parts):
        p=info[i]['pos']; p=(p[0],p[1]+shift,p[2]); info[i]['pos']=p; n.set('pos',fmt(p))
    parts[crane_probe].set('attPos0',parts[crane_probe].get('pos'))

    identifiers={p.get('part') for p in parts}
    assert len(identifiers)==len(parts)
    assert sum(x['parent'] is not None for x in info)==len(parts)-1
    for i,p in enumerate(parts):
        cfgmods={m.get('name') for m in info[i]['cfg'].nodes('MODULE')}
        for m in p.nodes('MODULE'):
            assert m.get('name') in cfgmods, (info[i]['key'],m.get('name'))
        for k,v in p.values:
            if k=='link': assert v in identifiers
            if k in ('attN','srfN'): assert v.split(',')[1] in identifiers
        if info[i]['parent'] is not None:
            assert info[i]['parent']<i
    stage_names={5:'Skipper + 2 Thumper: launch',4:'Separate boosters + ignite 4 Sepratrons',
                 3:'Jettison payload fairing (above the atmosphere)',
                 2:'Separate core + ignite transfer Terrier',
                 1:'Separate transfer stage + ignite 4 skycrane 24-77s',0:'Parachute (rover release is not staged)'}
    active_stages={int(p.get('istg')) for p in parts if int(p.get('istg'))>=0}
    assert active_stages==set(stage_names), active_stages

    densities={'LiquidFuel':.005,'Oxidizer':.005,'SolidFuel':.0075,
               'MonoPropellant':.004,'Ablator':.001,'ElectricCharge':0}
    masses={g:{'wet':0.,'dry':0.,'propellant':0.} for g in ('crane','rover','transfer','core','booster')}
    for p,x in zip(parts,info):
        if x['group']=='clamp':
            continue      # stays on the ground
        mass=float(x['cfg'].get('mass',0))
        resources={r.get('name'):float(r.get('amount',0)) for r in p.nodes('RESOURCE')}
        wet=mass+sum(v*densities.get(k,0) for k,v in resources.items())
        prop=sum(resources.get(k,0)*densities[k] for k in ('LiquidFuel','Oxidizer','SolidFuel'))
        g=masses[x['group']];g['wet']+=wet;g['dry']+=wet-prop;g['propellant']+=prop
    crane=masses['crane']; rov=masses['rover']; trans=masses['transfer']; core=masses['core']; boost=masses['booster']
    landwet=crane['wet']+rov['wet']; transwet=landwet+trans['wet']; corewet=transwet+core['wet']; wet=corewet+boost['wet']
    dv=lambda isp,w,p:isp*9.80665*math.log(w/(w-p))
    coreflow=650/(320*9.80665); boostflow=600/(210*9.80665)
    ascent_solid = boost['propellant'] - 4*8*.0075
    boosttime=ascent_solid/boostflow
    usedcore=coreflow*boosttime
    boostdv=1250/(coreflow+boostflow)*math.log(wet/(wet-ascent_solid-usedcore))
    coredv=dv(320,corewet-usedcore,core['propellant']-usedcore)
    # Duna: g = 2.94 m/s². Parachute count: rule of thumb ~1 Mk16-equivalent per tonne on Duna,
    # the engine does the final braking (budgeted 300 m/s in the planner).
    report={'craft':'Dunastrauss','part_count':len(parts),'crew':0,'mass_t':round(wet,3),
            'sea_level_launch_twr':round((650*280/320+600*175/210)/(wet*9.80665),2),
            'skycrane_duna_twr':round(4*16/(landwet*2.94),2),
            'rover_mass_t':round(rov['wet'],3),
            'parachutes':1,
            'fairing':{'profile_h_r_m':profile,'payload_measured_in_game':'2026-12-07'},
            'ideal_vacuum_delta_v_m_s':{'parallel_booster_burn':round(boostdv),
                'remaining_core':round(coredv),
                'transfer':round(dv(345,transwet,trans['propellant'])),
                'skycrane':round(dv(290,landwet,crane['propellant']))},
            'needed_m_s':{'ejection':1055,'corrections':100,'capture_low_orbit':652,'landing':300,
                          'source':'Dunabussard planner, first window; landing from Dunabussard flights 2-3 (~170-300 m/s)'},
            'masses_t':masses,'stages':stage_names,
            'validation':'Static checks by this script only; not yet loaded or flown in the game.'}
    d=report['ideal_vacuum_delta_v_m_s']; need=report['needed_m_s']
    assert report['sea_level_launch_twr']>1.3
    assert d['transfer'] > 1.15*(need['ejection']+need['corrections']+need['capture_low_orbit']), d
    assert d['skycrane'] > 2*need['landing'], d
    assert report['skycrane_duna_twr']>3
    craft=Node('ROOT', [('ship','Dunastrauss'),('version','1.12.5'),
        ('description','Duna rover lowered by a skycrane, on the Munfalke 1 launcher with the Dunabussard transfer stage, flown by kRPC (github.com/toczler/ksp-dunastrauss). Stages: 5 launch (2 launch clamps for ground power), 4 boosters, 3 fairing, 2 core off + transfer Terrier, 1 transfer off + 4 skycrane 24-77, 0 parachute. The TD-06 rover release is fired by the autopilot, not by staging.'),
        ('type','VAB'),('size',fmt((6, max(x['pos'][1] for x in info)+1,4))),
        ('steamPublishedFileId','0'),('persistentId','2612060999'),('rot','0,0,0,1'),
        ('missionFlag','Squad/Flags/default'),('vesselType','Probe')],parts)
    output='\n'.join(craft.render())+'\n'
    assert len(parse(output).nodes('PART'))==len(parts)
    out=ROOT/'craft';out.mkdir(exist_ok=True)
    (out/'Dunastrauss.craft').write_text(output,encoding='utf-8')
    (out/'Dunastrauss-checks.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))


if __name__=='__main__':
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ksp', help='KSP installation directory')
    args = parser.parse_args()
    main(args.ksp)
