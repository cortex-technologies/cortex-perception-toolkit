import unittest
import cv2
import numpy as np
from cortex_perception.lidar_camera import PLANE_SIZE_LIMIT, camera_board_pose, oversized_plane, pattern_center_x, pattern_size, rectify_image, rectify_points, solve_reviews
from cortex_perception.lidar_camera_core import board_edges, fit_plane, refine_with_edges
from cortex_perception.camera_calibration import Board

class LidarCameraTests(unittest.TestCase):
    def test_invalid_observations_cannot_calibrate(self):
        with self.assertRaises(ValueError): solve_reviews([])
    def test_plane_solver_recovers_known_translation(self):
        normals=np.eye(3); translation=np.array([.3,-.2,.5])
        rows=[]
        for n in normals:
            c=n*2
            rows.append({'decision':'keep','camera_normal':n.tolist(),'camera_center':(c+translation).tolist(),'plane':{'normal':n.tolist(),'center':c.tolist()}})
        result=solve_reviews(rows)
        np.testing.assert_allclose(result['rotation'],np.eye(3),atol=1e-10)
        np.testing.assert_allclose(result['translation_m'],translation,atol=1e-10)
        self.assertEqual(result['method'],'planes');self.assertEqual(result['edge_pair_count'],0)
        self.assertTrue(all(row['side_error_m'] is None for row in result['residuals']))
    def test_pose_rejects_missing_board(self):
        with self.assertRaisesRegex(ValueError, 'not detected'):
            camera_board_pose(np.zeros((100,100,3),dtype=np.uint8),Board('checkerboard',9,6,.04,.015),np.eye(3),np.zeros(5))

class PlaneFitExtentTests(unittest.TestCase):
    def test_rotated_corner_cut_keeps_the_min_area_rectangle_size(self):
        width,height=.594,.42;xs,ys=np.meshgrid(np.linspace(-width/2,width/2,33),np.linspace(-height/2,height/2,23));grid=np.column_stack([xs.ravel(),ys.ravel(),np.zeros(xs.size)])
        rotation=cv2.Rodrigues(np.array([.4,-.25,.6]))[0];points=grid@rotation.T+np.array([.3,-.2,1.4]);board=Board('checkerboard',9,6,.04,.015)
        cut=(grid[:,0]>width/2-.14)&(grid[:,1]>height/2-.10)
        full=fit_plane(points,.01);trimmed=fit_plane(points[~cut],.01)
        self.assertEqual(full['extent_m'].dtype,np.float64);self.assertEqual(full['extent_m'].shape,(2,))
        np.testing.assert_allclose(full['extent_m'],[width,height],atol=.005);np.testing.assert_allclose(trimmed['extent_m'],[width,height],atol=.005)
        self.assertFalse(oversized_plane(full['extent_m'],board));self.assertFalse(oversized_plane(trimmed['extent_m'],board))
        np.testing.assert_allclose(trimmed['center'],points[~cut].mean(axis=0),atol=1e-9);self.assertTrue(trimmed['inliers'].all());self.assertLess(trimmed['rms_m'],1e-6)
        self.assertAlmostEqual(abs(trimmed['normal']@rotation[:,2]),1,places=6)

class PlaneSizeTests(unittest.TestCase):
    def test_defaults_for_both_targets_and_dict_input(self):
        for board in (Board('checkerboard',9,6,.04,.015),Board('charuco',10,7,.04,.015)):
            np.testing.assert_allclose(pattern_size(board),(.4,.28));np.testing.assert_allclose(pattern_size(board.to_dict()),(.4,.28))
    def test_checkerboard_counts_inner_corners_and_charuco_counts_squares(self):
        np.testing.assert_allclose(pattern_size(Board('checkerboard',7,4,.05,.02)),(.4,.25))
        np.testing.assert_allclose(pattern_size(Board('charuco',7,4,.05,.02)),(.35,.2))
    def test_limit_allows_an_a2_sheet_and_rejects_a_plane_beyond_it(self):
        board=Board('checkerboard',9,6,.04,.015)
        for extent in ((.594,.42),(.42,.594),(.49,.38),(.4,.28)):self.assertFalse(oversized_plane(extent,board))
        for extent in ((1.60,.74),(.71,.28),(.6,.55),(1.6,.28)):self.assertTrue(oversized_plane(extent,board))
        self.assertEqual(PLANE_SIZE_LIMIT,1.75)
    def test_extent_accepts_lists_arrays_and_returns_a_plain_bool(self):
        board=Board('checkerboard',9,6,.04,.015).to_dict()
        self.assertFalse(oversized_plane([.594,.42],board));self.assertTrue(oversized_plane(np.array([1.6,.74]),board));self.assertIsInstance(oversized_plane(np.array([1.6,.74]),board),bool)

class RectifyTests(unittest.TestCase):
    def test_points_match_the_zero_distortion_projection(self):
        K=np.array([[320.,0,160],[0,320,120],[0,0,1.]],np.float32);D=np.array([-.15,.05,.001,-.002,0.],np.float32)
        obj=np.array([[0,0,1],[.2,.1,2],[-.15,.08,1.5]],np.float32)
        raw,_=cv2.projectPoints(obj,np.zeros(3),np.zeros(3),K,D);straight,_=cv2.projectPoints(obj,np.zeros(3),np.zeros(3),K,np.zeros(5))
        np.testing.assert_allclose(rectify_points(raw.reshape(-1,2),K,D),straight.reshape(-1,2),atol=.01)
    def test_empty_points_keep_their_shape(self):
        out=rectify_points(np.zeros((0,2),np.float32),np.eye(3),np.zeros(5));self.assertEqual(out.shape,(0,2));self.assertEqual(out.dtype,np.float32)
    def test_image_undistorts_with_the_same_size_and_type(self):
        image=np.zeros((24,32,3),np.uint8);K=np.array([[40.,0,16],[0,40,12],[0,0,1.]])
        out=rectify_image(image,K,np.zeros(5));self.assertEqual(out.shape,image.shape);self.assertEqual(out.dtype,image.dtype);np.testing.assert_array_equal(out,image)


class SheetEdgeTests(unittest.TestCase):
    def test_pattern_centre_for_both_targets_and_dicts(self):
        for board,expected in ((Board('checkerboard',9,6,.04,.015),.16),(Board('charuco',10,7,.04,.015),.20)):
            self.assertAlmostEqual(pattern_center_x(board),expected)
            self.assertAlmostEqual(pattern_center_x(board.to_dict()),expected)

    def test_chords_grow_past_a_tight_selection_and_reject_an_extended_hand(self):
        width=.594;rows=(-.15,-.05,.05,.15);xs=np.linspace(-width/2,width/2,60)
        points=[];rings=[];hand=np.linspace(-width/2,.45,75)
        for ring,(y,samples) in enumerate(zip(rows+( -.25,),(xs,xs,xs,xs,hand))):
            points.extend([[x,y,0] for x in samples]);rings.extend([ring]*len(samples))
        points=np.asarray(points,float);rings=np.asarray(rings);inliers=np.abs(points[:,0])<=.11
        result=board_edges(points,rings,inliers,[0,0,1],[0,0,0],width)
        self.assertEqual(result['midpoints'].shape,(4,3));np.testing.assert_allclose(result['midpoints'][:,0],0,atol=1e-9)
        np.testing.assert_allclose(sorted(result['midpoints'][:,1]),rows,atol=1e-9);np.testing.assert_allclose(result['midpoints'][:,2],0,atol=1e-9)
        lengths=np.linalg.norm(result['right']-result['left'],axis=1);np.testing.assert_allclose(lengths,width,atol=1e-9)
        ends=np.sort(np.column_stack([result['left'][:,0],result['right'][:,0]]),axis=1)
        np.testing.assert_allclose(ends[:,0],-width/2,atol=1e-9);np.testing.assert_allclose(ends[:,1],width/2,atol=1e-9)

    def test_chords_handle_azimuth_wrap(self):
        width=.594;x=-1.;ys=np.linspace(-width/2,width/2,60)
        points=np.column_stack([np.full_like(ys,x),ys,np.zeros_like(ys)]);rings=np.zeros(len(ys),int);inliers=np.abs(ys)<=.1
        result=board_edges(points,rings,inliers,[0,0,1],[-1,0,0],width)
        self.assertEqual(result['midpoints'].shape,(1,3));np.testing.assert_allclose(result['midpoints'][0],[-1,0,0],atol=1e-9)
        np.testing.assert_allclose(np.linalg.norm(result['right'][0]-result['left'][0]),width,atol=1e-9)

    def test_excluded_hand_endpoint_drops_the_ring_and_middle_exclusions_do_not(self):
        width=.594;rows=(-.15,-.05,.05,.15);xs=np.linspace(-width/2,width/2,60);points=[];rings=[]
        for ring,y in enumerate(rows):
            for x in xs:points.append([x,y,0.]);rings.append(ring)
            if ring in (1,2):
                for x in (width/2+.01,width/2+.017):points.append([x,y,0.]);rings.append(ring)
        points=np.asarray(points,float);rings=np.asarray(rings);inliers=np.abs(points[:,0])<=.11
        baseline=board_edges(points,rings,inliers,[0,0,1],[0,0,0],width);same=board_edges(points,rings,inliers,[0,0,1],[0,0,0],width,excluded=None)
        for key in baseline:np.testing.assert_array_equal(baseline[key],same[key])
        self.assertEqual(baseline['midpoints'].shape,(4,3));self.assertTrue(np.any(np.abs(baseline['midpoints'][:,0])>.005))
        hand=np.isin(rings,(1,2))&(points[:,0]>width/2)
        result=board_edges(points,rings,inliers,[0,0,1],[0,0,0],width,excluded=hand)
        self.assertEqual(result['midpoints'].shape,(2,3));np.testing.assert_allclose(result['midpoints'][:,0],0,atol=1e-9);np.testing.assert_allclose(sorted(result['midpoints'][:,1]),[rows[0],rows[3]],atol=1e-9)
        middle=np.abs(points[:,0])<.05;kept=board_edges(points,rings,inliers,[0,0,1],[0,0,0],width,excluded=middle)
        for k in baseline:np.testing.assert_array_equal(baseline[k],kept[k])
    def test_excluded_mask_must_align_with_xyz(self):
        width=.594;xs=np.linspace(-width/2,width/2,60);points=np.column_stack([xs,np.zeros_like(xs),np.zeros_like(xs)]);rings=np.zeros(len(xs),int);inliers=np.ones(len(xs),bool)
        with self.assertRaises(ValueError):board_edges(points,rings,inliers,[0,0,1],[0,0,0],width,excluded=np.zeros(len(xs)-1,bool))

    def test_refine_rejects_nonfinite_input(self):
        board=Board('checkerboard',9,6,.04,.015).to_dict()
        rows=[{'camera_rvec':[0,0,0],'camera_tvec':[0,0,1],'board':board,'plane_points_m':[[0,0,0]],'edges':{'midpoints':[[.16,0,0]]}}]
        with self.assertRaises(ValueError):refine_with_edges(np.full((3,3),np.nan),np.zeros(3),rows)
        with self.assertRaises(ValueError):refine_with_edges(np.eye(3),np.array([0,np.nan,0]),rows)
        rows[0]['plane_points_m']=[[0,np.nan,0]]
        with self.assertRaises(ValueError):refine_with_edges(np.eye(3),np.zeros(3),rows)

    def test_edge_refinement_recovers_sideways_position_better_than_planes(self):
        board=Board('checkerboard',9,6,.04,.015);width=.594
        cx=pattern_center_x(board);cy=(board.rows-1)*board.square_m/2;translation=np.array([.3,-.2,.5])
        poses=[((0,0,0),(.02,.01,1.45)),((3,0,18),(-.05,.02,1.40)),((-3,0,-18),(.06,-.03,1.50)),((0,3,-10),(.01,.05,1.42)),((0,-3,10),(-.04,-.04,1.48)),((2,2,18),(.04,.04,1.38)),((-2,2,-18),(-.06,.03,1.52)),((2,-2,14),(.05,-.05,1.46)),((-2,-2,-14),(-.02,.06,1.44))]
        for euler,center in poses:self.assertLessEqual(np.linalg.norm(np.radians(euler)),np.radians(20))
        rng=np.random.default_rng(7);rows=[]
        for index,(euler,center) in enumerate(poses):
            rb=cv2.Rodrigues(np.radians(euler))[0];rvec=cv2.Rodrigues(rb)[0].ravel();tb=np.asarray(center,float)
            xs,ys=np.meshgrid(np.linspace(-.18,.18,12),np.linspace(-.12,.12,9))
            board_pts=np.column_stack([cx+xs.ravel(),cy+ys.ravel(),np.zeros(xs.size)])
            camera_pts=(rb@board_pts.T).T+tb;lidar_pts=(camera_pts-translation)
            lidar_pts=lidar_pts+lidar_pts/np.linalg.norm(lidar_pts,axis=1,keepdims=True)*rng.normal(0,.01,(len(lidar_pts),1))
            plane_center=lidar_pts.mean(axis=0);_,_,vt=np.linalg.svd(lidar_pts-plane_center,full_matrices=False);plane_normal=vt[-1]
            if plane_normal@(rb[:,2])<0:plane_normal=-plane_normal
            if plane_normal@plane_center<0:plane_normal=-plane_normal
            camera_normal=rb[:,2];camera_center=rb@np.array([cx,cy,0])+tb
            if camera_normal@camera_center<0:camera_normal=-camera_normal
            sampled=lidar_pts[np.linspace(0,len(lidar_pts)-1,80).round().astype(int)]
            mids=[];left=[];right=[]
            for y in cy+np.array([-.095,-.038,.032,.085]):
                for x,store in ((cx,mids),(cx-width/2,left),(cx+width/2,right)):
                    p=rb@np.array([x,y,0])+tb-translation
                    p=p+p/np.linalg.norm(p)*rng.normal(0,.01);store.append(p)
            rows.append({'id':f'p{index}','decision':'keep','camera_normal':camera_normal.tolist(),'camera_center':camera_center.tolist(),'plane':{'normal':plane_normal.tolist(),'center':plane_center.tolist()},'camera_rvec':rvec.tolist(),'camera_tvec':tb.tolist(),'board':board.to_dict(),'plane_points_m':sampled.tolist(),'edges':{'left':np.array(left).tolist(),'right':np.array(right).tolist(),'midpoints':np.array(mids).tolist()},'sheet_width_m':width})
        edged=solve_reviews(rows)
        old=[{key:value for key,value in row.items() if key not in ('camera_rvec','camera_tvec','plane_points_m','edges','sheet_width_m')} for row in rows]
        planes=solve_reviews(old)
        self.assertEqual(edged['status'],'experimental_unvalidated');self.assertEqual(edged['method'],'planes_and_edges');self.assertEqual(edged['edge_pair_count'],len(rows))
        self.assertEqual(planes['method'],'planes');self.assertTrue(all(row['side_error_m'] is not None for row in edged['residuals']))
        edge_error=np.linalg.norm((np.asarray(edged['translation_m'])-translation)[:2])*1000
        plane_error=np.linalg.norm((np.asarray(planes['translation_m'])-translation)[:2])*1000
        self.assertLess(edge_error,10);self.assertLess(edge_error,plane_error*.5)

class WrongPlaneTests(unittest.TestCase):
    def rows(self):
        import cv2
        R=cv2.Rodrigues(np.array([1.5,.1,-.1]))[0];t=np.array([-.1,-.08,-.05]);rows=[]
        for ax,ay in ((0,0),(.35,0),(-.35,0),(0,.35),(0,-.35),(.25,.25),(-.25,.25),(.2,-.3)):
            n=cv2.Rodrigues(np.array([ax,ay,0.]))[0][:,2];c=np.array([.05*ax,.1*ay,1.]);nl=R.T@n
            rows.append({'id':len(rows),'decision':'keep','camera_normal':n.tolist(),'camera_center':c.tolist(),'plane':{'normal':nl.tolist(),'center':(R.T@(c-t)).tolist()}})
        return rows,R,t
    def test_one_wall_plane_does_not_drag_the_solution_and_is_flagged(self):
        from cortex_perception.lidar_camera import disagrees
        rows,R,t=self.rows();row=rows[3]['plane'];row['center']=(np.array(row['center'])*2.6).tolist()
        result=solve_reviews(rows);np.testing.assert_allclose(result['translation_m'],t,atol=.015);np.testing.assert_allclose(result['rotation'],R,atol=1e-3)
        self.assertEqual([x['id'] for x in result['residuals'] if disagrees(x)],[3])
    def test_clean_rows_are_not_flagged(self):
        from cortex_perception.lidar_camera import disagrees
        rows,R,t=self.rows();result=solve_reviews(rows);np.testing.assert_allclose(result['translation_m'],t,atol=1e-9);self.assertFalse(any(map(disagrees,result['residuals'])))
    def test_distance_check(self):
        from cortex_perception.lidar_camera import board_distances
        self.assertTrue(board_distances([0,0,1.17],[1.34,-2.73,1.47])[2]);self.assertFalse(board_distances([-.1,0,.9],[.09,-.97,.1])[2])
