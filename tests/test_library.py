import io
import math
from pathlib import Path
import tempfile
import unittest
import zipfile
from control import Rejected
from geometry import ZoneRules,zone_input
from library import Library,write_pcd
from map_utils import align_grid,pcd_xyz


def grid():return dict(meta=dict(width=40,height=40,resolution=.1,origin=dict(x=0,y=0,yaw=0),frame='map'),cells=[0]*1600)
def zone(kind='keepout',vertices=None):return zone_input(dict(name='区域',type=kind,vertices=vertices or [[1,1],[2,1],[2,2],[1,2]],max_speed=.1,max_angular=.2))


class ZoneTests(unittest.TestCase):
    def test_recorded_turn_starts_need_more_than_standing_footprint(self):
        r=ZoneRules([zone(vertices=[[-.381713,.929933],[1.135335,.929933],[1.135335,2.638014],[-.381713,2.638014]])])
        for x,y,expected in ((.658194,.447975,.481958),(.681094,.516625,.413308)):
            p=dict(x=x,y=y,yaw=-.2)
            self.assertTrue(r.allowed((x,y)))
            status=r.rotation_space(p)
            self.assertAlmostEqual(status['clearance'],expected,places=5)
            self.assertAlmostEqual(status['required'],.45)
            if expected<.45:
                with self.assertRaisesRegex(Rejected,'原地转向空间不足'):r.require_rotation_space(p)
            else:r.require_rotation_space(p)
        r.require_rotation_space(dict(x=.314,y=.309))

    def test_turn_reserve_checked_continuously_before_hard_boundary(self):
        r=ZoneRules([zone()])
        r.require_rotation_space(dict(x=1.5,y=.54))
        p=dict(x=1.5,y=.56)
        self.assertTrue(r.allowed((p['x'],p['y'])))
        with self.assertRaises(Rejected):r.require_rotation_space(p)

    def test_rotation_work_area_union_and_disabled_zones(self):
        small=zone('work');big=zone('work',[[0,0],[4,0],[4,4],[0,4]])
        r=ZoneRules([small,big]);r.require_rotation_space(dict(x=1.05,y=1.5))
        with self.assertRaises(Rejected):ZoneRules([small]).require_rotation_space(dict(x=1.05,y=1.5))
        disabled=zone();disabled['enabled']=False
        r=ZoneRules([disabled,zone('speed')]);status=r.rotation_space(dict(x=1.5,y=1.5))
        self.assertTrue(status['allowed']);self.assertIsNone(status['clearance'])

    def test_turn_inside_keepout_reports_signed_clearance(self):
        s=ZoneRules([zone()]).rotation_space(dict(x=1.5,y=1.5))
        self.assertEqual(s['clearance'],-.5);self.assertFalse(s['allowed'])

    def test_footprint_padding(self):
        r=ZoneRules([zone()]);self.assertFalse(r.allowed((1.5,1.5)));self.assertFalse(r.allowed((.8,1.5)));self.assertTrue(r.allowed((0,0)))
    def test_crossing_path_rejected_even_with_valid_endpoints(self):
        self.assertFalse(ZoneRules([zone()]).path_allowed([(0,1.5),(3,1.5)]))
    def test_swept_velocity_stops_before_zone(self):
        with self.assertRaises(Rejected):ZoneRules([zone()]).velocity(dict(x=.6,y=1.5,yaw=0),(.25,0,0))
    def test_speed_limit_uses_norm_and_lookahead(self):
        vx,vy,w=ZoneRules([zone('speed')]).velocity(dict(x=.6,y=1.5,yaw=0),(.25,.15,.4))
        self.assertLessEqual(math.hypot(vx,vy),.100001);self.assertEqual(w,.2)
    def test_work_area_restricts_outside(self):
        r=ZoneRules([zone('work')]);self.assertTrue(r.allowed((1.5,1.5)));self.assertFalse(r.allowed((3,3)));self.assertFalse(r.allowed((1.1,1.5)))
    def test_constraints_baked_into_planning_grid(self):
        cells=ZoneRules([zone()]).raster(grid()['meta'],grid()['cells']);self.assertEqual(cells[15*40+15],100);self.assertEqual(cells[0],0)
    def test_native_planning_mask_does_not_double_count_robot_radius(self):
        g=grid();r=ZoneRules([zone()]);raw=r.raster(g['meta'],g['cells'],padding=0)
        self.assertEqual(raw[15*40+15],100)
        self.assertEqual(raw[7*40+15],0)
        self.assertFalse(r.allowed((1.5,.75)))
        self.assertTrue(r.allowed((1.5,.55)))
    def test_native_work_boundary_is_raw_but_gateway_keeps_full_body_inside(self):
        g=grid();r=ZoneRules([zone('work')]);raw=r.raster(g['meta'],g['cells'],padding=0)
        self.assertEqual(raw[10*40+15],0)
        self.assertEqual(raw[9*40+15],100)
        self.assertFalse(r.allowed((1.5,1.05)))
    def test_invalid_speed_or_polygon_rejected(self):
        with self.assertRaises(Rejected):zone_input(dict(name='bad',type='speed',vertices=[[0,0],[1,0],[0,1]],max_speed=99))
        with self.assertRaises(Rejected):zone_input(dict(name='bad',vertices=[[0,0],[2,2],[0,2],[2,0]]))
    def test_rotated_grid_reprojection(self):
        g=grid();out=align_grid(g,2,3,math.pi/2)
        self.assertAlmostEqual(out['meta']['origin']['x'],-2);self.assertAlmostEqual(out['meta']['origin']['y'],3)
        self.assertEqual(out['meta']['origin']['yaw'],0);self.assertEqual(out['cells'].count(0),1600)


class LibraryTests(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.root=Path(self.temp.name);self.source=self.root/'source.pcd'
        write_pcd(self.source,[(x/10,y/10,z) for x in range(1,25) for y in range(1,25) for z in (0,.5)])
        self.lib=Library(self.root/'lib');self.m=self.lib.create('测试',self.source,grid());self.id=self.m['id']
    def tearDown(self):self.temp.cleanup()
    def test_library_survives_restart(self):
        self.lib.active(self.id,1);other=Library(self.root/'lib');self.assertEqual(other.state['active'],dict(id=self.id,version=1));self.assertEqual(len(other.list()),1)
    def test_annotation_edit_and_optimistic_conflict(self):
        self.lib.annotate(self.id,'points',dict(name='充电点',type='charging',x=1,y=1,yaw=.2),1)
        item=self.lib.read(self.id);self.assertEqual(item['version'],2);self.assertEqual(item['annotations']['points'][0]['type'],'charging')
        with self.assertRaises(Rejected):self.lib.annotate(self.id,'points',dict(name='旧版',x=0,y=0,yaw=0),1)
    def test_cloud_edit_is_versioned_and_preserves_original(self):
        original=self.source.read_bytes();count=len(pcd_xyz(self.source))
        args=dict(vertices=[[.5,.5],[1.5,.5],[1.5,1.5],[.5,1.5]],min_z=-.1,max_z=.1,mode='erase',version=1)
        preview=self.lib.preview_edit(self.id,args);self.assertGreater(preview['removed'],0)
        self.lib.edit(self.id,args);self.assertEqual(self.source.read_bytes(),original);self.assertEqual(len(pcd_xyz(self.lib.path(self.id)/'map.pcd')),preview['after'])
        self.assertEqual(len(pcd_xyz(self.lib.path(self.id,1)/'map.pcd')),count)
        self.lib.restore(self.id,1);self.assertEqual(len(pcd_xyz(self.lib.path(self.id)/'map.pcd')),count)
    def test_export_import_round_trip(self):
        archive=self.lib.export(self.id);result=self.lib.import_zip(archive);self.assertNotEqual(result['id'],self.id);self.assertTrue(result['has_grid'])
        self.assertEqual(self.lib.read(result['id'])['grid']['cells'],grid()['cells'])
    def test_zip_traversal_rejected(self):
        blob=io.BytesIO()
        with zipfile.ZipFile(blob,'w') as z:z.writestr('../escape.txt','bad')
        with self.assertRaises(Rejected):self.lib.import_zip(blob.getvalue())
        self.assertFalse((self.root/'escape.txt').exists())
    def test_active_map_cannot_be_trashed(self):
        self.lib.active(self.id,1)
        with self.assertRaises(Rejected):self.lib.trash(self.id)
    def test_trash_is_recoverable(self):
        self.lib.trash(self.id);self.assertEqual(len(self.lib.list()),0);self.assertTrue(self.lib.path(self.id,1).exists())
    def test_map_id_path_escape_rejected(self):
        with self.assertRaises(Rejected):self.lib.path('../source.pcd')


if __name__=='__main__':unittest.main()
