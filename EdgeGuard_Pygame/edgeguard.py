"""EdgeGuard — simulateur 2D. Les dimensions, distances et scores sont simulés."""
import argparse
import math
import sqlite3
from dataclasses import dataclass
from pathlib import Path

W, H = 900, 650
PX_M = 100.0
RADIUS = 25.0
RANGE = 150.0
VISION_RANGE = 225.0
VISION_FOV = math.radians(90)
STOP_DIST = 18.0
TURN_DIST = 52.0
WATCHDOG = .300
SPEED = 48.0
TURN_SPEED = 1.65
DT = 1 / 60
COLORS = {"FIRE": "#ff505c", "SMOKE": "#c1a6ec", "LIQUID_LEAK": "#33bddd",
          "OBSTACLE": "#e4b457", "WASTE": "#7bd38b", "UNKNOWN": "#b5a7dc"}
SEVERITY = {"FIRE":"CRITIQUE", "SMOKE":"CRITIQUE", "LIQUID_LEAK":"ELEVEE",
            "OBSTACLE":"MODEREE", "WASTE":"INFO", "UNKNOWN":"A VERIFIER"}
SCORES = {"FIRE":.94, "SMOKE":.87, "LIQUID_LEAK":.91,
          "OBSTACLE":.98, "WASTE":.84, "UNKNOWN":.45}

@dataclass
class Obj:
    id: int
    kind: str
    x: float
    y: float
    w: float
    h: float
    label: str = ""
    @property
    def rect(self):
        return (self.x, self.y, self.x+self.w, self.y+self.h)
    @property
    def center(self):
        return self.x+self.w/2, self.y+self.h/2
    @property
    def solid(self):
        return self.kind in ("MACHINE", "OBSTACLE", "LIQUID_LEAK", "FIRE")

def angle_diff(a, b):
    return (a-b+math.pi)%(2*math.pi)-math.pi

def ray_box(x, y, dx, dy, rect):
    """Distance du rayon à un rectangle, ou inf si aucune intersection."""
    lo, hi = 0.0, math.inf
    for p, d, a, b in ((x,dx,rect[0],rect[2]), (y,dy,rect[1],rect[3])):
        if abs(d)<1e-10:
            if not a<=p<=b:
                return math.inf
        else:
            t1,t2=sorted(((a-p)/d,(b-p)/d))
            lo,hi=max(lo,t1),min(hi,t2)
            if hi<lo:
                return math.inf
    return lo

def circle_box(x,y,r,rect):
    a,b,c,d=rect
    return (x-max(a,min(x,c)))**2+(y-max(b,min(y,d)))**2<r*r

class Simulation:
    def __init__(self, db_path=":memory:"):
        self.db=sqlite3.connect(db_path)
        self.db.execute("""CREATE TABLE IF NOT EXISTS incidents(
            id INTEGER PRIMARY KEY, robot TEXT, mission TEXT, seconds REAL,
            anomaly TEXT, confidence REAL, severity TEXT, zone TEXT,
            delivered_demo INTEGER DEFAULT 0)""")
        self.reset()

    def reset(self):
        import uuid
        self.mission=uuid.uuid4().hex[:8]
        self.x,self.y,self.a=90.,100.,0.
        self.t=0.
        self.mode="AUTO"
        self.command="STOP"
        self.reason="Initialisation"
        self.link=True
        self.network=True
        self.sensor_fault=False
        self.estop=False
        self.critical=False
        self.critical_id=None
        self.last_command=0.
        self.turn=0
        self.turn_remaining=0.
        self.distance=0.
        self.contacts=0
        self.events=[]
        self.detected=set()
        self.trail=[(self.x,self.y)]
        self.last_trail=(self.x,self.y)
        self.v_left=self.v_right=0.
        self.objects=[
            Obj(1,"MACHINE",150,180,155,110,"MACHINE A"),
            Obj(2,"MACHINE",390,180,160,110,"MACHINE B"),
            Obj(3,"MACHINE",650,175,160,115,"MACHINE C"),
            Obj(4,"MACHINE",155,420,145,110,"STOCK A"),
            Obj(5,"MACHINE",395,420,155,110,"STOCK B"),
            Obj(6,"MACHINE",650,420,155,110,"STOCK C"),
            Obj(7,"OBSTACLE",350,77,44,46,"Carton"),
            Obj(8,"LIQUID_LEAK",580,325,70,48,"Fuite"),
            Obj(9,"WASTE",725,88,32,28,"Dechet"),
        ]
        self.next_id=10
        self.sensors=self.scan()
        self.visible=[]
        self.prediction="NORMAL"
        self.confidence=0.96

    def blocked(self,x,y):
        return not (RADIUS<=x<=W-RADIUS and RADIUS<=y<=H-RADIUS) or any(
            o.solid and circle_box(x,y,RADIUS,o.rect) for o in self.objects)

    def ray(self, angle, max_dist=RANGE, offset=RADIUS, ignore=None):
        dx,dy=math.cos(angle),math.sin(angle)
        sx,sy=self.x+dx*offset,self.y+dy*offset
        distances=[max_dist]
        if dx>1e-10: distances.append((W-sx)/dx)
        if dx<-1e-10: distances.append(-sx/dx)
        if dy>1e-10: distances.append((H-sy)/dy)
        if dy<-1e-10: distances.append(-sy/dy)
        distances += [ray_box(sx,sy,dx,dy,o.rect) for o in self.objects
                      if o.solid and o.id!=ignore]
        return max(0., min(distances))

    def scan(self):
        return [self.ray(self.a+d) for d in (-math.pi/4,0,math.pi/4)]

    def vision(self):
        found=[]
        for o in self.objects:
            if o.kind not in SEVERITY: continue
            cx,cy=o.center
            d=math.hypot(cx-self.x,cy-self.y)
            b=math.atan2(cy-self.y,cx-self.x)
            if d>VISION_RANGE or abs(angle_diff(b,self.a))>VISION_FOV/2: continue
            # Le centre de l'objet doit etre visible, sans obstacle opaque devant.
            target=ray_box(self.x,self.y,math.cos(b),math.sin(b),o.rect)
            if self.ray(b, VISION_RANGE, 0, o.id)+1e-6<target: continue
            found.append((o,d))
        return sorted(found,key=lambda item: (["FIRE","SMOKE","LIQUID_LEAK","OBSTACLE","WASTE","UNKNOWN"].index(item[0].kind),item[1]))

    def record(self,o):
        if o.id in self.detected: return
        self.detected.add(o.id)
        zone=f"{'Nord' if o.y<H/2 else 'Sud'} / {'Ouest' if o.x<W/2 else 'Est'}"
        event=(round(self.t,2),o.kind,SCORES[o.kind],SEVERITY[o.kind],zone)
        self.events.append(event)
        self.db.execute("INSERT INTO incidents(robot, mission, seconds, anomaly, confidence, severity, zone, delivered_demo) VALUES(?,?,?,?,?,?,?,?)",
                        ("EG-01",self.mission,*event,int(self.network)))
        self.db.commit()

    def pending(self):
        return self.db.execute("SELECT count(*) FROM incidents WHERE delivered_demo=0").fetchone()[0]

    def set_network(self,on):
        self.network=on
        if on:
            # Transport fictif: aucun broker MQTT n'est contacte.
            self.db.execute("UPDATE incidents SET delivered_demo=1 WHERE delivered_demo=0")
            self.db.commit()

    def add(self,kind,x,y):
        if kind not in SEVERITY: return False
        w,h=(62,44) if kind=="LIQUID_LEAK" else (40,40)
        x,y=max(0,min(W-w,x-w/2)),max(0,min(H-h,y-h/2))
        o=Obj(self.next_id,kind,x,y,w,h,kind)
        if circle_box(self.x,self.y,RADIUS+8,o.rect): return False
        if any(not (o.rect[2]<=p.x or o.x>=p.rect[2] or o.rect[3]<=p.y or o.y>=p.rect[3])
               for p in self.objects if p.solid): return False
        self.objects.append(o); self.next_id+=1
        return True

    def acknowledge(self):
        # L'operateur ne peut pas rearmer tant que l'anomalie critique est presente.
        if any(o.id==self.critical_id for o in self.objects):
            return False
        self.critical=False
        self.critical_id=None
        return True

    def clearance(self,angle,limit=150):
        """Verification locale du passage pour toute la largeur du chassis."""
        dx,dy=math.cos(angle),math.sin(angle)
        for d in range(4,limit+1,4):
            if self.blocked(self.x+d*dx,self.y+d*dy):
                return d-4
        return limit

    def choose(self,dt,manual):
        l,f,r=self.sensors
        if self.mode=="MANUEL":
            return manual or "STOP", "Pilotage manuel"
        if self.turn_remaining>0:
            self.turn_remaining=max(0.,self.turn_remaining-TURN_SPEED*dt)
            return ("RIGHT" if self.turn>0 else "LEFT"),"Contournement"
        if f<TURN_DIST or self.clearance(self.a,56)<48:
            # Balayage local: clearance geometrique ideale, pas un modele IA.
            candidates=[]
            for deg in (30,-30,45,-45,60,-60,90,-90):
                d=math.radians(deg)
                free=self.clearance(self.a+d)
                if free>=40 and self.ray(self.a+d)>=STOP_DIST:
                    candidates.append((free-abs(deg)*.3,d))
            if not candidates:
                return "STOP","Aucun passage sur"
            _,d=max(candidates,key=lambda p:p[0])
            self.turn=1 if d>0 else -1
            self.turn_remaining=abs(d)
            return "STOP","Obstacle proche : arret"
        if self.prediction=="UNKNOWN":
            return "SLOW","Vision incertaine"
        return "FORWARD","Patrouille autonome"

    def step(self,dt=DT,manual=None):
        self.t+=dt
        self.sensors=self.scan()
        self.visible=[] if self.sensor_fault else self.vision()
        for o,d in self.visible:
            self.record(o)
            if o.kind in ("FIRE","SMOKE"):
                self.critical=True; self.critical_id=o.id
        self.prediction=self.visible[0][0].kind if self.visible else "NORMAL"
        self.confidence=SCORES.get(self.prediction,.96)
        if self.link: self.last_command=self.t
        if self.estop: cmd,reason="STOP","ARRET D'URGENCE"
        elif self.sensor_fault: cmd,reason="STOP","Capteurs indisponibles"
        elif self.t-self.last_command>=WATCHDOG-1e-9: cmd,reason="STOP","Watchdog serie 300 ms"
        elif self.critical: cmd,reason="STOP","Alerte critique verrouillee"
        elif not self.link:
            cmd,reason=self.command,"Attente watchdog"
        else: cmd,reason=self.choose(dt,manual)
        if cmd in ("FORWARD","SLOW") and self.sensors[1]<=STOP_DIST:
            cmd,reason="STOP","Protection ultrason ESP32"
        # Pas de capteur arriere: protection geometrique du simulateur seulement.
        speed={"FORWARD":SPEED,"SLOW":SPEED*.38,"BACKWARD":-SPEED*.55}.get(cmd,0)
        omega={"LEFT":-TURN_SPEED,"RIGHT":TURN_SPEED}.get(cmd,0)
        newx=self.x+speed*dt*math.cos(self.a)
        newy=self.y+speed*dt*math.sin(self.a)
        if speed and self.blocked(newx,newy):
            self.contacts+=1
            cmd,reason="STOP","Contact potentiel bloque"
            speed=0.; newx,newy=self.x,self.y
        self.distance+=math.hypot(newx-self.x,newy-self.y)/PX_M
        self.x,self.y=newx,newy
        self.a=(self.a+omega*dt)%(2*math.pi)
        self.command,self.reason=cmd,reason
        self.sensors=self.scan()
        self.v_left=speed+omega*18
        self.v_right=speed-omega*18
        if math.hypot(self.x-self.last_trail[0],self.y-self.last_trail[1])>4:
            self.trail.append((self.x,self.y))
            self.last_trail=(self.x,self.y)
            self.trail=self.trail[-1800:]

def run_tests():
    def test(name,fn):
        fn(); print("PASS",name)
    def ray_test():
        assert ray_box(0,5,1,0,(20,0,30,10))==20
        assert math.isinf(ray_box(0,15,1,0,(20,0,30,10)))
    def watchdog():
        s=Simulation(); s.step(); assert s.command=="FORWARD"
        s.link=False
        for _ in range(18): s.step()
        assert s.command=="STOP" and "Watchdog" in s.reason
    def safety():
        s=Simulation(); s.mode="MANUEL"
        s.objects=[Obj(20,"OBSTACLE",s.x+RADIUS+5,s.y-20,30,40)]
        s.step(manual="FORWARD")
        assert s.command=="STOP" and s.contacts==0
        s.estop=True; s.step(manual="LEFT"); assert s.command=="STOP"
        s.estop=False; s.sensor_fault=True; s.step(manual="RIGHT"); assert s.command=="STOP"
    def no_passage():
        s=Simulation()
        s.objects=[Obj(20,"OBSTACLE",s.x+RADIUS+4,s.y-70,20,140),
                   Obj(21,"OBSTACLE",s.x-70,s.y-RADIUS-24,140,20),
                   Obj(22,"OBSTACLE",s.x-70,s.y+RADIUS+4,140,20)]
        s.step(); assert s.command=="STOP" and "Aucun passage" in s.reason
    def critical():
        s=Simulation(); s.objects=[]; s.network=False
        assert s.add("FIRE",s.x+110,s.y)
        s.step(); assert s.command=="STOP" and s.critical and s.pending()==1
        assert not s.acknowledge()
        s.step(); assert len(s.events)==1
        s.set_network(True); assert s.pending()==0
        s.objects=[]; assert s.acknowledge(); s.step(); assert s.command=="FORWARD"
    def occlusion():
        s=Simulation(); s.objects=[Obj(1,"MACHINE",130,70,30,60),Obj(2,"FIRE",180,80,30,30)]
        assert not s.vision()
    def patrol():
        s=Simulation()
        for _ in range(60*180): s.step()
        assert s.contacts==0, s.contacts
        assert s.distance>15, s.distance
        assert any(e[1]=="OBSTACLE" for e in s.events)
        print(f"  180 s simulees; {s.distance:.2f} m; {s.contacts} contacts; {len(s.events)} incidents")
    for name,fn in [("rayons",ray_test),("watchdog 300 ms",watchdog),("securite",safety),
                    ("passage bloque",no_passage),("alerte et file hors ligne",critical),
                    ("occlusion camera",occlusion),("patrouille 180 s",patrol)]:
        test(name,fn)
    print("7 tests reussis")

def main():
    import pygame as pg
    pg.init()
    pg.display.set_caption("EdgeGuard | Industrial Robot Simulator")
    screen=pg.display.set_mode((1240,760))
    clock=pg.time.Clock()
    font=pg.font.SysFont("segoeui,dejavusans",16)
    small=pg.font.SysFont("segoeui,dejavusans",13)
    title=pg.font.SysFont("segoeui,dejavusans",24,bold=True)
    large=pg.font.SysFont("segoeui,dejavusans",29,bold=True)
    db=Path(__file__).parent/"edgeguard_incidents.sqlite"
    s=Simulation(db)
    map_surface=pg.Surface((W,H))
    overlay=pg.Surface((W,H),pg.SRCALPHA)
    offset=(14,62)
    paused=False
    selection="OBSTACLE"
    show_rays=True
    def txt(surface,value,x,y,color="#d9e6ef",f=font):
        surface.blit(f.render(str(value),True,pg.Color(color)),(int(x),int(y)))
    def box(surface,r,fill,line=None,radius=7):
        pg.draw.rect(surface,pg.Color(fill),r,border_radius=radius)
        if line: pg.draw.rect(surface,pg.Color(line),r,1,border_radius=radius)
    def draw_obj(o):
        r=pg.Rect(o.x,o.y,o.w,o.h)
        c=COLORS.get(o.kind,"#516678")
        if o.kind=="MACHINE":
            box(map_surface,r,"#263c4b","#547084")
            for k in range(3):
                box(map_surface,(o.x+12+k*(o.w-24)/3,o.y+12,(o.w-34)/3,o.h-38),"#344f60","#466477",3)
            txt(map_surface,o.label,o.x+11,o.y+o.h-24,"#a5c3d2",small)
        elif o.kind=="LIQUID_LEAK":
            pg.draw.ellipse(map_surface,"#17617c",r)
            pg.draw.ellipse(map_surface,c,r,2)
        elif o.kind=="FIRE":
            pg.draw.polygon(map_surface,c,[(o.x,o.y+o.h),(o.x+o.w*.2,o.y+12),(o.x+o.w*.45,o.y+20),(o.x+o.w*.6,o.y),(o.x+o.w,o.y+o.h)])
        elif o.kind=="SMOKE":
            for i in range(3): pg.draw.circle(map_surface,c,(int(o.x+10+i*10),int(o.y+10+(i%2)*12)),12)
        else:
            box(map_surface,r,c,radius=4)
            pg.draw.line(map_surface,"#26313b",r.topleft,r.bottomright,2)
        if o.kind!="MACHINE":
            txt(map_surface,o.kind,o.x,o.y-18,c,small)
    running=True
    frames=0
    while running:
        elapsed=min(clock.tick(60)/1000,.05)
        for e in pg.event.get():
            if e.type==pg.QUIT: running=False
            if e.type==pg.KEYDOWN:
                if e.key==pg.K_ESCAPE: running=False
                elif e.key==pg.K_SPACE: paused=not paused
                elif e.key==pg.K_m: s.mode="MANUEL" if s.mode=="AUTO" else "AUTO"; s.turn_remaining=0
                elif e.key==pg.K_e: s.estop=not s.estop
                elif e.key==pg.K_l: s.link=not s.link
                elif e.key==pg.K_n: s.set_network(not s.network)
                elif e.key==pg.K_k: s.sensor_fault=not s.sensor_fault
                elif e.key==pg.K_r: s.reset(); paused=False
                elif e.key==pg.K_a: s.acknowledge()
                elif e.key==pg.K_v: show_rays=not show_rays
                elif e.key in (pg.K_1,pg.K_2,pg.K_3,pg.K_4,pg.K_5,pg.K_6):
                    selection=["OBSTACLE","LIQUID_LEAK","FIRE","SMOKE","WASTE","UNKNOWN"][e.key-pg.K_1]
            if e.type==pg.MOUSEBUTTONDOWN:
                x,y=e.pos[0]-offset[0],e.pos[1]-offset[1]
                if 0<=x<W and 0<=y<H:
                    if e.button==1: s.add(selection,x,y)
                    elif e.button==3:
                        s.objects=[o for o in s.objects if o.kind=="MACHINE" or not pg.Rect(o.x,o.y,o.w,o.h).collidepoint(x,y)]
        keys=pg.key.get_pressed()
        manual=next((cmd for key,cmd in [(pg.K_UP,"FORWARD"),(pg.K_DOWN,"BACKWARD"),(pg.K_LEFT,"LEFT"),(pg.K_RIGHT,"RIGHT")] if keys[key]),"STOP")
        if not paused:
            # Sous-pas bornes pour eviter de traverser les obstacles.
            count=max(1,math.ceil(elapsed/DT))
            for _ in range(count): s.step(elapsed/count,manual)
        screen.fill("#101b25")
        txt(screen,"EDGEGUARD",15,15,"#e9f6ff",title)
        txt(screen,"SIMULATION INDUSTRIELLE  /  EG-01",190,22,"#82a4b6",small)
        txt(screen,"Pygame  |  MODELE 2D - IA SIMULEE",900,22,"#7d99aa",small)
        map_surface.fill("#1b2b35")
        for x in range(0,W,25): pg.draw.line(map_surface,"#223742",(x,0),(x,H))
        for y in range(0,H,25): pg.draw.line(map_surface,"#223742",(0,y),(W,y))
        for y in [100,350,590]:
            for x in range(25,W,34): pg.draw.line(map_surface,"#596347",(x,y),(x+15,y),1)
        pg.draw.rect(map_surface,"#63808d",(0,0,W,H),3)
        if len(s.trail)>1: pg.draw.lines(map_surface,"#338f91",False,s.trail,2)
        overlay.fill((0,0,0,0))
        if show_rays and not s.sensor_fault:
            # Cone de vision occlus par les obstacles, des rayons de camera.
            pts=[(s.x,s.y)]
            for i in range(61):
                a=s.a-VISION_FOV/2+VISION_FOV*i/60
                dist=s.ray(a,VISION_RANGE,0)
                pts.append((s.x+dist*math.cos(a),s.y+dist*math.sin(a)))
            pg.draw.polygon(overlay,(55,174,221,35),pts)
            for d,dist in zip((-math.pi/4,0,math.pi/4),s.sensors):
                a=s.a+d
                start=(s.x+RADIUS*math.cos(a),s.y+RADIUS*math.sin(a))
                end=(start[0]+dist*math.cos(a),start[1]+dist*math.sin(a))
                c=(255,90,91,215) if dist<STOP_DIST else (98,237,190,200)
                pg.draw.line(overlay,c,start,end,2)
                pg.draw.circle(overlay,c,(int(end[0]),int(end[1])),4)
        map_surface.blit(overlay,(0,0))
        for o in s.objects: draw_obj(o)
        # Chassis inspire des photos: cadre noir, plateau bois, batteries, ESP32, OLED.
        robot=pg.Surface((60,60),pg.SRCALPHA)
        for yy in (10,40):
            box(robot,(10,yy,37,10),"#0a1218","#51606b",3)
        box(robot,(9,12,40,36),"#11171d","#85939c",3)
        box(robot,(13,16,32,28),"#b39a71",radius=2)
        for yy in (19,25,31,37): box(robot,(15,yy,12,5),"#a5d94c",radius=2)
        box(robot,(29,20,12,10),"#25424c",radius=2)
        box(robot,(30,33,10,8),"#aa3a3b",radius=1)
        box(robot,(45,25,7,10),"#263c49",radius=2)
        pg.draw.circle(robot,"#78d5ff",(50,30),3)
        for yy in (19,41): pg.draw.circle(robot,"#bcd2dc",(48,yy),3)
        pg.draw.circle(robot,"#ff505c" if s.critical or s.estop else "#71e5a5",(34,16),3)
        rotated=pg.transform.rotate(robot,-math.degrees(s.a))
        map_surface.blit(rotated,rotated.get_rect(center=(s.x,s.y)))
        screen.blit(map_surface,offset)
        x=930
        box(screen,(922,62,304,650),"#182a37","#344a59",9)
        active=paused or s.command=="STOP"
        txt(screen,"MISSION",x+8,77,"#8eabba",small)
        txt(screen,"PAUSE" if paused else s.command,x+8,96,"#ffbd67" if active else "#73e2b1",large)
        txt(screen,s.reason,x+8,132,"#d4e3ee",small)
        txt(screen,f"{s.mode}   |   {s.t:06.1f} s",x+8,153)
        for i,(label,on) in enumerate([("Serie ESP32",s.link),("MQTT fictif",s.network),("Capteurs",not s.sensor_fault)]):
            pg.draw.circle(screen,"#74dbab" if on else "#ff5d67",(x+14,187+i*22),4)
            txt(screen,label+" : "+("OK" if on else "OFF"),x+25,177+i*22,"#cddde7",small)
        pg.draw.line(screen,"#344a59",(x+8,250),(1212,250))
        txt(screen,"DISTANCES HC-SR04 (cm)",x+8,260,"#8eabba",small)
        for i,(label,d) in enumerate(zip(("GAUCHE","AVANT","DROITE"),s.sensors)):
            yy=285+i*35
            txt(screen,label,x+8,yy,"#dbe7ed",small)
            txt(screen,"--" if s.sensor_fault else f"{d:.0f}",1190,yy,"#ffffff",small)
            box(screen,(x+86,yy+3,155,9),"#273e4d",radius=3)
            if not s.sensor_fault and d>0:
                box(screen,(x+86,yy+3,max(1,int(d/RANGE*155)),9),"#ff6871" if d<STOP_DIST else "#64dab5",radius=3)
        txt(screen,"VISION VIRTUELLE (score fictif)",x+8,395,"#8eabba",small)
        txt(screen,"INDISPONIBLE" if s.sensor_fault else f"{s.prediction}  {s.confidence:.0%}",x+8,414,COLORS.get(s.prediction,"#8de4b4"),font)
        txt(screen,f"Trajet {s.distance:.1f} m  |  Contacts {s.contacts}",x+8,444)
        txt(screen,f"Incidents {len(s.events)}  |  En attente {s.pending()}",x+8,468,"#a8c4d3",small)
        pg.draw.line(screen,"#344a59",(x+8,493),(1212,493))
        txt(screen,"JOURNAL DES ANOMALIES",x+8,505,"#8eabba",small)
        for i,event in enumerate(reversed(s.events[-4:])):
            t,k,score,sev,zone=event
            txt(screen,f"{t:05.1f}s  {k}",x+8,530+i*28,COLORS[k],small)
            txt(screen,sev,1130,530+i*28,"#d5e2eb",small)
        txt(screen,"Insertion : "+selection,x+8,666,COLORS[selection],small)
        txt(screen,"1 carton  2 fuite  3 feu  4 fumee  5 dechet  6 inconnu   |   Clic gauche : ajouter  /  droit : supprimer",15,718,"#c1d3df",small)
        txt(screen,"M manuel + fleches  |  ESPACE pause  |  E urgence  |  L serie  |  N reseau  |  K capteurs  |  A rearmer  |  V rayons  |  R reset",15,739,"#8eabba",small)
        pg.display.flip()
        frames+=1
        if args.screenshot and frames>=3:
            pg.image.save(screen,args.screenshot); running=False
    s.db.close(); pg.quit()

if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--test",action="store_true",help="Tests sans Pygame")
    parser.add_argument("--screenshot",help="Capture PNG et fermeture")
    args=parser.parse_args()
    if args.test: run_tests()
    else: main()
