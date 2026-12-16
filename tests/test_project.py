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

class SequenceTests(unittest.TestCase):
    def test_user_order_controls_virtual_playback_and_original_times(self):
        from cortex_perception.timeline import SequenceTimeline
        a=BagInfo('/a',1000,1100,{}); b=BagInfo('/b',5000,5200,{})
        timeline=SequenceTimeline([b,a])
        self.assertEqual(timeline.end_ns,300)
        self.assertEqual(timeline.resolve(50),(b,5050))
        self.assertEqual(timeline.resolve(250),(a,1050))
        self.assertEqual(timeline.position_of('/a',1050),250)
    def test_project_reorder_is_independent_and_persistent(self):
        from cortex_perception.project import move_bag
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'p.cortex.json';project=Project('P',['/a','/b','/c']);move_bag(project,2,0);save_project(p,project)
            self.assertEqual(load_project(p).bags,['/c','/a','/b'])

class LegacyProjectTests(unittest.TestCase):
    def test_old_projects_keep_record_time_marker_for_safe_migration(self):
        import json
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'old.cortex.json'
            path.write_text(json.dumps({'name':'old','bags':['/a'],'image_topic':'','cloud_topic':'','cursor_ns':123,'version':1}))
            self.assertEqual(load_project(path).timeline_mode,'record_time')
