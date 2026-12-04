"""Presentation must age in simulation time and passes need real paired evidence."""
import unittest
from scenarios.fleet_presentation import FadingTrail, FleetOvertakes


class FleetPresentationTests(unittest.TestCase):
    def test_trail_fades_and_expires_during_a_pause_in_motion(self):
        trail=FadingTrail(seconds=4,buckets=8)
        trail.add(0.,0.,0.);trail.add(.1,1.,0.)
        early=trail.segments(.1);late=trail.segments(3.)
        first=next(i for i,segments in enumerate(early) if segments)
        last=next(i for i,segments in enumerate(late) if segments)
        self.assertLess(trail.alpha(last),trail.alpha(first))
        self.assertEqual(sum(map(len,trail.segments(4.2))),0)
        self.assertEqual(len(trail.samples),0)

    def test_trail_memory_is_bounded_and_duplicate_time_ignored(self):
        trail=FadingTrail(seconds=2)
        for i in range(1000):trail.add(i/10,i,0)
        self.assertLessEqual(len(trail.samples),21)
        before=list(trail.samples);trail.add(90,10000,10000)
        self.assertEqual(list(trail.samples),before)

    def feed(self, observer, seconds, a, b, skew=0):
        ns=round(seconds*1e9)
        observer.add('car1',ns,a,4.)
        return observer.add('car2',ns+skew,b,3.)

    def test_pass_requires_a_sustained_synchronised_transition(self):
        observer=FleetOvertakes(['car1','car2','car3','car4'])
        for i in range(20):
            t=i/10;x=-2 if i<3 else 2
            self.feed(observer,t,(x,1.,0.),(0.,0.,0.))
        self.assertEqual(len(observer.events),1)
        self.assertEqual(observer.counts('car1'),{'made':1,'received':0})
        self.assertEqual(observer.counts('car2'),{'made':0,'received':1})
        self.assertEqual(observer.counts('car3'),{'made':0,'received':0})

    def test_crossings_unsynchronised_or_interrupted_evidence_are_not_passes(self):
        for skew,heading,gap in ((1,0.,False),(0,3.14,False),(0,0.,True)):
            observer=FleetOvertakes(['car1','car2','car3','car4'])
            self.feed(observer,0.,(-2.,1.,heading),(0.,0.,0.),skew)
            for i in range(1,12):
                t=i/10+(1 if gap else 0)
                self.feed(observer,t,(2.,1.,heading),(0.,0.,0.),skew)
            self.assertEqual(observer.events,[])

    def test_brief_lead_does_not_become_a_confirmed_pass(self):
        observer=FleetOvertakes(['car1','car2','car3','car4'])
        for i,x in enumerate((-2.,2.,2.,2.,0.,0.,0.,0.,0.)):
            self.feed(observer,i/10,(x,1.,0.),(0.,0.,0.))
        self.assertEqual(observer.events,[])

    def test_leaving_the_nearby_branch_breaks_the_observation(self):
        observer=FleetOvertakes(['car1','car2','car3','car4'])
        self.feed(observer,0.,(-2.,1.,0.),(0.,0.,0.))
        self.feed(observer,.1,(20.,20.,0.),(0.,0.,0.))
        for i in range(2,15):self.feed(observer,i/10,(2.,1.,0.),(0.,0.,0.))
        self.assertEqual(observer.events,[])


if __name__=='__main__':unittest.main()
