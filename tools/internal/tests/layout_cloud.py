"""Synthetic source and four measured ROIs for the real PCL and TF pipeline."""
import math
import numpy as np
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from vision_msgs.msg import Detection2DArray, Detection2D


class LayoutCloud:
    def __init__(self, node, x, z, sparse=False, publish_tf=True):
        self.node = node
        self.tf = StaticTransformBroadcaster(node)
        t = TransformStamped(child_frame_id='fixture_optical')
        t.header.frame_id = 'base_link'
        t.header.stamp = node.get_clock().now().to_msg()
        t.transform.translation.x = x-.6
        t.transform.translation.z = z
        q = t.transform.rotation
        q.x, q.y, q.z, q.w = -.5, .5, -.5, .5
        self.transform = t
        if publish_tf:
            self.tf.sendTransform(t)
        self.camera = node.create_publisher(CameraInfo, '/camera/camera/color/camera_info', 1)
        self.model = node.create_publisher(PointCloud2, '/vision/model_cloud', 1)
        self.points = node.create_publisher(PointCloud2, '/camera/camera/depth/color/points', 1)
        self.boxes = node.create_publisher(Detection2DArray, '/vision/yolo/detections', 1)
        # Slender stepped cylinder, PLY +Z outward, energy_link +Z inward.
        if sparse:
            a, h = np.meshgrid(np.arange(20)*math.pi/10, np.linspace(-.035, .035, 21))
            r = np.where(h > .018, .016, .011)
            cloud = np.stack((r*np.cos(a), r*np.sin(a), h), axis=-1).reshape(-1, 3)
        else:
            # Sample both end caps and the side at the same spatial pitch.
            rings = []
            for h in np.linspace(-.035, .035, 25):
                radius = .016 if h > .018 else .011
                for r in (np.linspace(.002, radius, 6) if abs(h) > .0349 else [radius]):
                    a = np.linspace(0., 2*math.pi, round(2*math.pi*r/.003), endpoint=False)
                    rings.append(np.stack((r*np.cos(a), r*np.sin(a), h*np.ones_like(a)), axis=-1))
            cloud = np.vstack(rings)
        self.source = create_cloud_xyz32(Header(frame_id='model'), cloud.astype('f'))
        obs = []
        self.centers = []
        for slot in [1, 0, 5, 2]:
            b = slot*math.pi/3
            out = np.array([math.sin(b), -math.cos(b), 0.])
            center = .11*out + [0, 0, .6]
            basis = np.stack(([0,0,1], np.cross(out,[0,0,1]),out))
            obs.append(cloud@basis+center)
            self.centers.append(center[:2]*500/.6+[320,240])
        self.cloud = create_cloud_xyz32(Header(frame_id='fixture_optical'), np.vstack(obs).astype('f'))

    def feed(self, token, layout=True, target_index=0):
        header = Header(stamp=self.node.get_clock().now().to_msg(), frame_id='fixture_optical')
        self.model.publish(self.source)
        self.camera.publish(CameraInfo(header=header, width=640, height=480,
            k=[500.,0.,320.,0.,500.,240.,0.,0.,1.]))
        boxes = Detection2DArray(header=header)
        if not token:
            self.centers.reverse()
        for u,v in self.centers:
            d = Detection2D(header=header, id=(f'layout:5:{token}' if layout else f'locked:{target_index}:{token}') if token else '')
            d.bbox.center.position.x, d.bbox.center.position.y = float(u), float(v)
            d.bbox.size_x = d.bbox.size_y = 73.
            boxes.detections.append(d)
        self.boxes.publish(boxes)
        self.cloud.header = header
        self.points.publish(self.cloud)
