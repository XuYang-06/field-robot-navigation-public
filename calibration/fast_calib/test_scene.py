import copy
import importlib.util
from pathlib import Path
import sqlite3
import tempfile
import unittest
import yaml

ROOT=Path(__file__).resolve().parents[2]
spec=importlib.util.spec_from_file_location('scene',ROOT/'scripts/fast_calib_scene.py')
scene=importlib.util.module_from_spec(spec);spec.loader.exec_module(scene)


class CalibrationInputTest(unittest.TestCase):
    def setUp(self):
        self.camera=yaml.safe_load((scene.CONFIG/'camera.yaml').read_text())
        self.camera.update(image_width=800,image_height=600)
        self.camera['camera_matrix']['data']=[700.,0.,400.,0.,710.,300.,0.,0.,1.]
        self.camera['distortion_coefficients']['data']=[.1,-.05,.001,-.002,0.]
        self.camera['projection_matrix']['data'][0]=705.
        self.board=yaml.safe_load((scene.CONFIG/'board.yaml').read_text())

    def test_raw_intrinsics_not_rectified_projection(self):
        p=scene.intrinsics(self.camera)
        self.assertEqual(p['fx'],700.)
        self.assertNotEqual(p['fx'],self.camera['projection_matrix']['data'][0])
        self.assertEqual(p['p2'],-.002)
        survey=yaml.safe_load((ROOT/'src/navigation/wheeled_survey/config/task1_survey.yaml').read_text())
        self.assertIsNone(survey['camera']['intrinsic_matrix'])

    def test_actual_target_uses_half_marker_spacing_and_hole_radius(self):
        p=scene.target_parameters(self.board)
        self.assertEqual(p['delta_width_qr_center']*2,1.1)
        self.assertEqual(p['delta_height_qr_center']*2,.7)
        self.assertEqual(p['circle_radius']*2,.24)
        self.board['delta_width_circles']=None
        with self.assertRaises(ValueError):scene.target_parameters(self.board)

    def test_unhandled_distortion_and_wrong_resolution_rejected(self):
        bad=copy.deepcopy(self.camera);bad['distortion_coefficients']['data'][-1]=.1
        with self.assertRaises(ValueError):scene.intrinsics(bad)
        import cv2,numpy as np
        with tempfile.TemporaryDirectory() as directory:
            image=Path(directory)/'wrong.png';cv2.imwrite(str(image),np.zeros((480,640,3),np.uint8))
            with self.assertRaises(ValueError):scene.check_image(image,self.camera)

    def test_bag_requires_finalized_pointcloud_frames(self):
        with tempfile.TemporaryDirectory() as directory:
            folder=Path(directory)
            with self.assertRaises(ValueError):scene.bag_count(folder)
            (folder/'metadata.yaml').write_text('test fixture')
            with sqlite3.connect(str(folder/'test.db3')) as conn:
                conn.execute('CREATE TABLE topics(id INTEGER,name TEXT,type TEXT)')
                conn.execute('CREATE TABLE messages(topic_id INTEGER)')
                conn.execute('INSERT INTO topics VALUES(1,?,?)',(scene.TOPIC,'sensor_msgs/msg/PointCloud2'))
                conn.executemany('INSERT INTO messages VALUES(?)',[(1,),(1,)])
            self.assertEqual(scene.bag_count(folder),2)
            with sqlite3.connect(str(folder/'test.db3')) as conn:
                conn.execute("UPDATE topics SET type='livox_ros_driver2/msg/CustomMsg'")
            with self.assertRaises(ValueError):scene.bag_count(folder)


if __name__=='__main__':unittest.main()
