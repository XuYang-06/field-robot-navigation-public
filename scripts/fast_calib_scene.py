#!/usr/bin/env python3
"""Capture a stationary raw-LiDAR scene or run the isolated FAST-Calib tool."""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import signal
import sqlite3
import subprocess
import time

import yaml

ROOT=Path(__file__).resolve().parents[1]
CONFIG=Path(os.environ.get('FAST_CALIB_CONFIG',ROOT/'calibration/fast_calib'))
TOPIC='/livox/lidar'
DEVICE=os.environ.get('FAST_CALIB_CAMERA_DEVICE','/dev/v4l/by-id/usb-Intel_R__RealSense_TM__Depth_Camera_435_Intel_R__RealSense_TM__Depth_Camera_435-video-index0')


def intrinsics(camera):
    k=camera['camera_matrix']['data']; d=camera['distortion_coefficients']['data']
    width,height=camera['image_width'],camera['image_height']
    if (camera['distortion_model']!='plumb_bob' or len(k)!=9 or len(d)!=5 or
            not all(isinstance(v,(int,float)) and not isinstance(v,bool) and math.isfinite(v) for v in [*k,*d,width,height]) or
            width<=0 or height<=0 or int(width)!=width or int(height)!=height or
            k[0]<=0 or k[4]<=0 or not 0<k[2]<width or not 0<k[5]<height or
            [k[1],k[3],k[6],k[7],k[8]]!=[0.,0.,0.,0.,1.]):
        raise ValueError('invalid raw camera calibration')
    if d[4]!=0:
        raise ValueError('this FAST-Calib version requires k3=0; do not silently discard it')
    return dict(zip(('fx','fy','cx','cy','k1','k2','p1','p2'),
                    [k[0],k[4],k[2],k[5],*d[:4]]))


def target_parameters(board):
    keys=('marker_size','circle_radius','delta_width_qr_center','delta_height_qr_center',
          'delta_width_circles','delta_height_circles')
    if any(not isinstance(board.get(k),(int,float)) or isinstance(board[k],bool) or
           not math.isfinite(board[k]) or board[k]<=0 for k in keys):
        raise ValueError('fill every actual board dimension in board.yaml, in metres')
    if 2*board['circle_radius']>=min(board['delta_width_circles'],board['delta_height_circles']):
        raise ValueError('circle holes overlap; check diameter versus radius')
    return {key:float(board[key]) for key in keys}


def bag_count(folder):
    count=0
    for database in folder.glob('*.db3'):
        with sqlite3.connect(database.as_uri()+'?mode=ro',uri=True) as conn:
            rows=conn.execute('SELECT id,type FROM topics WHERE name=?',(TOPIC,)).fetchall()
            for topic_id,kind in rows:
                if kind!='sensor_msgs/msg/PointCloud2':
                    raise ValueError('FAST-Calib requires raw PointCloud2, not Livox CustomMsg')
                count+=conn.execute('SELECT COUNT(*) FROM messages WHERE topic_id=?',(topic_id,)).fetchone()[0]
    if not (folder/'metadata.yaml').is_file() or count<2:
        raise ValueError('incomplete bag or fewer than two LiDAR frames')
    return count


def check_image(path,camera):
    import cv2
    image=cv2.imread(str(path))
    if image is None or image.shape[:2]!=(camera['image_height'],camera['image_width']):
        raise ValueError('image must match calibration resolution exactly; no resizing or cropping')
    return image


def capture(args,camera):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2
    rclpy.init(); node=rclpy.create_node('fast_calib_capture_probe'); scans=[]
    node.create_subscription(PointCloud2,TOPIC,scans.append,qos_profile_sensor_data)
    try:
        deadline=time.monotonic()+8
        while not scans and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
        if not scans or scans[-1].width*scans[-1].height==0:
            raise ValueError('no raw PointCloud2 on /livox/lidar; start the LiDAR in xfer_format=0')
        if scans[-1].header.frame_id.lstrip('/')!='livox_frame':
            raise ValueError('expected raw livox_frame, not registered/map/adapter coordinates')
    finally:
        node.destroy_node();rclpy.shutdown()
    scene=Path(args.output).expanduser().resolve()/datetime.now().strftime('scene_%Y%m%d_%H%M%S_%f')
    scene.mkdir(parents=True,exist_ok=False)
    (scene/'camera.yaml').write_text(yaml.safe_dump(camera,sort_keys=False))
    qos={TOPIC:{'history':'keep_last','depth':10,'reliability':'best_effort','durability':'volatile'}}
    (scene/'record_qos.yaml').write_text(yaml.safe_dump(qos))
    with (scene/'record.log').open('w') as log:
        process=subprocess.Popen(['ros2','bag','record','-o',str(scene/'bag'),
            '--qos-profile-overrides-path',str(scene/'record_qos.yaml'),TOPIC],
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            time.sleep(2)
            if process.poll() is not None:
                raise RuntimeError('bag recorder exited; see '+str(scene/'record.log'))
            subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-nostdin',
                '-f','v4l2','-input_format','yuyv422','-video_size',
                '{}x{}'.format(camera['image_width'],camera['image_height']),
                '-framerate',str(args.fps),'-i',args.device,'-frames:v','1',str(scene/'image.png')],
                check=True,timeout=15)
            check_image(scene/'image.png',camera)
            time.sleep(args.seconds)
        finally:
            if process.poll() is None:
                import os
                os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL);process.wait()
    count=bag_count(scene/'bag')
    (scene/'capture.json').write_text(json.dumps({'camera_device':args.device,
        'image_size':[camera['image_width'],camera['image_height']],
        'lidar_topic':TOPIC,'lidar_frame':'livox_frame','lidar_frames':count,
        'image_rectified':False,'stationary_acquisition_required':True},indent=2))
    print('Saved {} raw LiDAR frames and image: {}'.format(count,scene))


def run(args):
    scene=Path(args.scene).expanduser().resolve()
    camera=yaml.safe_load((scene/'camera.yaml').read_text())
    board=yaml.safe_load((CONFIG/'board.yaml').read_text())
    params={**intrinsics(camera),**target_parameters(board)}
    check_image(scene/'image.png',camera);bag_count(scene/'bag')
    if not all(math.isfinite(v) for v in args.roi) or any(args.roi[i]>=args.roi[i+1] for i in (0,2,4)):
        raise ValueError('ROI requires finite xmin<xmax, ymin<ymax, zmin<zmax in raw LiDAR coordinates')
    params.update(dict(zip(('x_min','x_max','y_min','y_max','z_min','z_max'),args.roi)))
    output=scene/datetime.now().strftime('result_%Y%m%d_%H%M%S_%f')
    output.mkdir(exist_ok=False)
    params.update(lidar_topic=TOPIC,bag_path=str(scene/'bag'),image_path=str(scene/'image.png'),output_path=str(output))
    filename=output/'params.yaml'
    filename.write_text(yaml.safe_dump({'fast_calib':{'ros__parameters':params}},sort_keys=False))
    print('Result directory:',output,flush=True)
    subprocess.run(['ros2','run','fast_calib','fast_calib','--ros-args','-r','__node:=fast_calib',
                    '--params-file',str(filename)],check=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='command',required=True)
    cap=sub.add_parser('capture',help='keep robot and board stationary throughout')
    cap.add_argument('--device',default=DEVICE)
    cap.add_argument('--fps',type=float,default=float(os.environ.get('FAST_CALIB_CAMERA_FPS','8')))
    cap.add_argument('--output',default='~/fast_calib_ws/data')
    cap.add_argument('--seconds',type=float,default=8.)
    solver=sub.add_parser('run')
    solver.add_argument('scene')
    solver.add_argument('--roi',type=float,nargs=6,required=True,metavar=('XMIN','XMAX','YMIN','YMAX','ZMIN','ZMAX'))
    args=parser.parse_args()
    if args.command=='capture':
        if not math.isfinite(args.fps) or args.fps<=0:
            parser.error('--fps must be finite and positive')
        if not math.isfinite(args.seconds) or not 2<=args.seconds<=30:
            parser.error('--seconds must be between 2 and 30')
        camera=yaml.safe_load((CONFIG/'camera.yaml').read_text());intrinsics(camera)
        capture(args,camera)
    else:run(args)


if __name__=='__main__':
    main()
