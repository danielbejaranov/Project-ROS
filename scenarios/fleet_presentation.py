"""Measured fleet presentation helpers. These never provide driving commands."""
from collections import deque
import itertools
import math
from scenarios.dynamic_metrics import OvertakeDetector


class FadingTrail:
    """Bounded simulation-time trail, split into uniform-alpha line segments."""
    def __init__(self, seconds=12., buckets=24):
        if not math.isfinite(seconds) or seconds <= 0 or buckets < 2:
            raise ValueError('Invalid trail lifetime/bucket count')
        self.seconds, self.buckets = seconds, buckets
        self.samples = deque()

    def add(self, stamp, x, y):
        if self.samples and stamp <= self.samples[-1][0]:
            return
        self.samples.append((stamp, x, y))
        self.prune(stamp)

    def prune(self, now):
        while self.samples and self.samples[0][0] <= now-self.seconds:
            self.samples.popleft()

    def segments(self, now):
        self.prune(now)
        result = [[] for _ in range(self.buckets)]
        previous = None
        for sample in self.samples:
            if previous is not None:
                age = max(0., now-(previous[0]+sample[0])/2)
                bucket = min(self.buckets-1, int(age/self.seconds*self.buckets))
                result[bucket].append((previous[1:], sample[1:]))
            previous = sample
        return result

    def alpha(self, bucket):
        return .95*(1.-(bucket+.5)/self.buckets)


class FleetOvertakes:
    """Pair only equal-stamp odometry; reject gaps, crossings and fleeting leads.

    The same observer runs live and again on the closed bag. A confirmed event
    requires behind<-1m, then ahead>1m for 0.5 simulated seconds, nearby and in
    the same direction. This is an observation, never an overtaking command.
    """
    def __init__(self, names):
        self.names = list(names)
        self.detectors = {(a,b):OvertakeDetector() for a,b in itertools.permutations(names,2)}
        self.pending, self.last, self.latest = {}, {}, {}
        self.events = []
        self.changes = []

    def add(self, name, ns, pose, vx):
        self.changes = []
        group = self.pending.setdefault(ns,{})
        group[name] = (tuple(pose),float(vx))
        new = []
        for other in self.names:
            if other == name or other not in group:
                continue
            for a,b in ((name,other),(other,name)):
                key=(a,b);previous=self.last.get(key)
                if previous is not None and ns <= previous:
                    continue
                detector=self.detectors[key]
                if previous is not None and ns-previous > 150_000_000:
                    detector.before=detector.pending=None
                self.last[key]=ns
                ego,ev=group[a];opp,ov=group[b]
                dx,dy=ego[0]-opp[0],ego[1]-opp[1]
                along=dx*math.cos(opp[2])+dy*math.sin(opp[2])
                lateral=-dx*math.sin(opp[2])+dy*math.cos(opp[2])
                close=math.hypot(dx,dy)<10 and math.cos(ego[2]-opp[2])>.75 and abs(lateral)<3.5
                if not close:
                    detector.before=detector.pending=None
                count=len(detector.events)
                detector.update(ns/1e9,ego,opp)
                phase=('CONFIRMANDO' if detector.pending else
                       'DETRAS' if close and along < -1 else
                       'EN_PARALELO' if close and abs(along)<=1 else
                       'DELANTE' if close else 'SIN_INTERACCION')
                detail={'stamp':ns/1e9,'phase':phase,'along':along,
                                  'lateral':lateral,'distance':math.hypot(dx,dy),'relative_vx':ev-ov}
                if self.latest.get(key,{}).get('phase')!=phase:
                    self.changes.append((a,b,detail))
                self.latest[key]=detail
                if len(detector.events)>count:
                    event={'overtaker':a,'overtaken':b,**detector.events[-1]}
                    self.events.append(event);new.append(event)
        # Each pair can be processed without waiting for the other two cars.
        # Bound missing/out-of-order DDS samples by timestamp, not arrival count.
        if self.pending:
            cutoff=max(self.pending)-1_000_000_000
            for old in list(self.pending):
                if old<cutoff:self.pending.pop(old)
        return new

    def counts(self, name):
        return {'made':sum(e['overtaker']==name for e in self.events),
                'received':sum(e['overtaken']==name for e in self.events)}

    def interactions(self, name, now):
        return [(b,s) for (a,b),s in self.latest.items()
                if a==name and now-s['stamp']<=.15 and s['phase']!='SIN_INTERACCION']
