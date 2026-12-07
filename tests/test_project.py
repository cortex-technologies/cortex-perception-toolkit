import tempfile
import unittest
from pathlib import Path
from cortex_perception.project import Project, save_project, load_project
from cortex_perception.timeline import BagInfo, Timeline

class ProjectTests(unittest.TestCase):
    def test_two_projects_reference_same_source_independently(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d);bag=folder/'shared.mcap';bag.touch()
            a=Project('A',[str(bag)],image_topic='/one');b=Project('B',[str(bag)],image_topic='/two')
            save_project(folder/'a.cortex.json',a);save_project(folder/'b.cortex.json',b)
            self.assertEqual(load_project(folder/'a.cortex.json').bags,load_project(folder/'b.cortex.json').bags)
            self.assertEqual(load_project(folder/'a.cortex.json').image_topic,'/one')
            self.assertEqual(load_project(folder/'b.cortex.json').image_topic,'/two')
            self.assertEqual(bag.stat().st_size,0)
    def test_timeline_gaps_and_overlaps(self):
        a=BagInfo('/a',100,200,{});b=BagInfo('/b',150,250,{});c=BagInfo('/c',300,400,{})
        t=Timeline([c,b,a]);self.assertEqual([x.path for x in t.bags],['/a','/b','/c'])
        self.assertEqual([x.path for x in t.overlapping(175)],['/a','/b'])
        self.assertEqual(t.overlapping(275),[])
        self.assertEqual(t.gaps,[(250,300)])
