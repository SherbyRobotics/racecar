#!/usr/bin/env python3

"""Detect colored circular blobs in camera images and localize them with LiDAR."""

# Band-Aid to be able to use `ros2 launch` with system OpenCV/NumPy packages.
import sys
if '/usr/local/lib/python3.12/dist-packages' in sys.path:
    sys.path.remove('/usr/local/lib/python3.12/dist-packages')

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PointStamped, TransformStamped
import message_filters
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSHistoryPolicy, QoSProfile, QoSReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
import tf2_ros
from tf2_ros import Buffer, TransformListener
import tf_transformations

from racecar_behaviors.libbehaviors import multiply_transforms


class BlobDetector(Node):
    """Find colored blobs in HSV space and match them to projected LiDAR points.
    
    Also broadcasts a TF frame (`object_frame_id`) relative to the camera frame.
    """

    def __init__(self):
        super().__init__('blob_detector')
        self.bridge = CvBridge()

        self.map_frame_id = self.declare_parameter('map_frame_id', 'map').value
        self.object_frame_id = self.declare_parameter(
            'object_frame_id', 'object'
        ).value
        self.color_hue = self.declare_parameter('color_hue', 110).value
        self.color_range = self.declare_parameter('color_range', 20).value
        self.color_saturation = self.declare_parameter('color_saturation', 175).value
        self.color_value = self.declare_parameter('color_value', 100).value
        self.border = self.declare_parameter('border', 1).value
        self.pointcloud_timeout = self.declare_parameter(
            'pointcloud_timeout', 0.5
        ).value
        if self.pointcloud_timeout <= 0.0:
            raise ValueError('pointcloud_timeout must be greater than zero')

        self._update_hsv_bounds()
        self.add_on_set_parameters_callback(self._on_parameter_change)

        self._cached_k = None
        self._info_k = None
        self._info_d = None
        self._rot_obj = tf_transformations.quaternion_from_euler(
            0, np.pi / 2, -np.pi / 2
        )
        self.latest_cloud = None
        self.warned_cloud_transform = False

        self.detector = self._build_blob_detector()

        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.image_pub = self.create_publisher(Image, 'image_detections', sensor_qos)
        self.position_pub = self.create_publisher(
            PointStamped, 'blob_position', sensor_qos
        )
        self.image_sub = message_filters.Subscriber(
            self, Image, 'image', qos_profile=sensor_qos
        )
        self.info_sub = message_filters.Subscriber(
            self, CameraInfo, 'camera_info', qos_profile=sensor_qos
        )
        self.cloud_sub = self.create_subscription(
            PointCloud2, 'cloud', self._cloud_callback, sensor_qos
        )

        self.ts = message_filters.ApproximateTimeSynchronizer(
            [self.image_sub, self.info_sub],
            queue_size=1,
            slop=0.05,
        )
        self.ts.registerCallback(self._image_callback)

    @staticmethod
    def _build_blob_detector():
        params = cv2.SimpleBlobDetector_Params()
        # The HSV mask is binary (0/255), so a single threshold pass suffices.
        params.thresholdStep = 1
        params.minThreshold = 1
        params.maxThreshold = 2
        params.minRepeatability = 1
        params.minDistBetweenBlobs = 10

        params.filterByColor = False
        params.blobColor = 255

        params.filterByArea = True
        params.minArea = 750
        params.maxArea = 100000

        params.filterByCircularity = True
        params.minCircularity = 0.5

        params.filterByConvexity = True
        params.minConvexity = 0.3

        params.filterByInertia = False
        params.minInertiaRatio = 0.001
        return cv2.SimpleBlobDetector_create(params)

    def _update_hsv_bounds(self) -> None:
        self.lower_hsv = np.array(
            [
                max(0, self.color_hue - self.color_range),
                self.color_saturation,
                self.color_value,
            ],
            dtype=np.uint8,
        )
        self.upper_hsv = np.array(
            [min(179, self.color_hue + self.color_range), 255, 255],
            dtype=np.uint8,
        )

    def _on_parameter_change(self, params) -> SetParametersResult:
        for param in params:
            if hasattr(self, param.name):
                setattr(self, param.name, param.value)
        self._update_hsv_bounds()
        return SetParametersResult(successful=True)

    def _update_camera_info_cache(self, info: CameraInfo) -> None:
        if self._cached_k is None or not np.array_equal(self._cached_k, info.k):
            self._cached_k = tuple(info.k)
            self._info_k = np.array(info.k, dtype=np.float32).reshape((3, 3))
            self._info_d = np.array(info.d, dtype=np.float32)

    def _cloud_callback(self, msg: PointCloud2) -> None:
        self.latest_cloud = msg

    def _decode_image(self, image: Image):
        try:
            if image.encoding in ('yuv422_yuy2', 'yuyv'):
                raw_yuyv = self.bridge.imgmsg_to_cv2(image, 'passthrough')
                return cv2.cvtColor(raw_yuyv, cv2.COLOR_YUV2BGR_YUY2)
            return self.bridge.imgmsg_to_cv2(image, 'bgr8')
        except CvBridgeError as error:
            self.get_logger().info(str(error))
            return None


    def _project_cloud_to_camera(
        self, cloud: PointCloud2, image: Image, info: CameraInfo
    ):
        points = pc2.read_points_numpy(
            cloud,
            field_names=['x', 'y', 'z'],
            skip_nans=True,
        )
        if points.size == 0:
            return None, None

        clock_type = self.get_clock().clock_type
        try:
            transform = self.tf_buffer.lookup_transform_full(
                info.header.frame_id,
                Time.from_msg(image.header.stamp, clock_type=clock_type),
                cloud.header.frame_id,
                Time.from_msg(cloud.header.stamp, clock_type=clock_type),
                self.map_frame_id,
                timeout=Duration(),
            )
        except tf2_ros.ExtrapolationException:
            # Camera and LiDAR are rigidly mounted; fall back to the static TF
            # when odometry TF does not yet cover the exact sensor stamp.
            transform = self.tf_buffer.lookup_transform(
                info.header.frame_id,
                cloud.header.frame_id,
                Time(),
                timeout=Duration(),
            )

        rotation = tf_transformations.quaternion_matrix([
            transform.transform.rotation.x,
            transform.transform.rotation.y,
            transform.transform.rotation.z,
            transform.transform.rotation.w,
        ])[:3, :3]
        translation = np.array([
            transform.transform.translation.x,
            transform.transform.translation.y,
            transform.transform.translation.z,
        ], dtype=np.float32)
        points_camera = points @ rotation.T + translation

        points_camera = points_camera[points_camera[:, 2] > 0.0]
        if points_camera.size == 0:
            return None, None

        pixels, _ = cv2.projectPoints(
            points_camera.reshape((-1, 1, 3)),
            np.zeros(3, dtype=np.float32),
            np.zeros(3, dtype=np.float32),
            self._info_k,
            self._info_d,
        )
        pixels = pixels.reshape((-1, 2))
        in_image = (
            np.isfinite(pixels).all(axis=1)
            & (pixels[:, 0] >= 0.0)
            & (pixels[:, 0] < image.width)
            & (pixels[:, 1] >= 0.0)
            & (pixels[:, 1] < image.height)
        )
        return points_camera[in_image], pixels[in_image]

    def _find_closest_object_in_camera(
        self, keypoints, image: Image, info: CameraInfo
    ):
        if not keypoints or info.k[0] <= 0:
            return None

        cloud = self.latest_cloud
        if cloud is None:
            return None

        image_ns = image.header.stamp.sec * 1_000_000_000 + image.header.stamp.nanosec
        cloud_ns = cloud.header.stamp.sec * 1_000_000_000 + cloud.header.stamp.nanosec
        if abs(image_ns - cloud_ns) > self.pointcloud_timeout * 1e9:
            return None

        self._update_camera_info_cache(info)
        try:
            cloud_points, cloud_pixels = self._project_cloud_to_camera(
                cloud, image, info
            )
        except tf2_ros.TransformException as error:
            if not self.warned_cloud_transform:
                self.get_logger().warning(
                    f'Cannot project lidar points into camera frame: {error}'
                )
                self.warned_cloud_transform = True
            return None

        self.warned_cloud_transform = False
        if cloud_points is None or cloud_pixels is None:
            return None

        valid_keypoints = [
            kp
            for kp in keypoints
            if self.border <= kp.pt[0] < (image.width - self.border)
        ]

        closest = None
        for keypoint in valid_keypoints:
            match_radius = float(keypoint.size) / 2.0 + 4.0
            delta = cloud_pixels - np.array(keypoint.pt, dtype=np.float32)
            matches = np.flatnonzero(
                np.sum(delta * delta, axis=1) <= match_radius * match_radius
            )
            if matches.size == 0:
                continue

            nearest_idx = matches[np.argmin(cloud_points[matches, 2])]
            candidate = cloud_points[nearest_idx]
            if closest is None or candidate[2] < closest[2]:
                closest = candidate

        return closest.tolist() if closest is not None else None

    def _publish_detection(self, closest_object, image: Image) -> None:
        if closest_object is None or closest_object[2] <= 0.0:
            empty_msg = PointStamped()
            empty_msg.header.stamp = image.header.stamp
            self.position_pub.publish(empty_msg)
            return

        trans_obj = tuple(float(v) for v in closest_object)
        transform = TransformStamped()
        transform.child_frame_id = self.object_frame_id
        transform.header = image.header
        transform.transform.rotation.x = self._rot_obj[0]
        transform.transform.rotation.y = self._rot_obj[1]
        transform.transform.rotation.z = self._rot_obj[2]
        transform.transform.rotation.w = self._rot_obj[3]
        transform.transform.translation.x = trans_obj[0]
        transform.transform.translation.y = trans_obj[1]
        transform.transform.translation.z = trans_obj[2]
        self.tf_broadcaster.sendTransform(transform)

        try:
            latest = self.tf_buffer.get_latest_common_time(
                self.map_frame_id, image.header.frame_id
            )
            t = self.tf_buffer.lookup_transform(
                self.map_frame_id,
                image.header.frame_id,
                latest,
                timeout=Duration(),
            )
        except tf2_ros.TransformException as error:
            self.get_logger().info(str(error))
            return

        trans_map = [
            t.transform.translation.x,
            t.transform.translation.y,
            t.transform.translation.z,
        ]
        rot_map = [
            t.transform.rotation.x,
            t.transform.rotation.y,
            t.transform.rotation.z,
            t.transform.rotation.w,
        ]
        trans_world, _ = multiply_transforms(
            trans_map, rot_map, trans_obj, self._rot_obj
        )

        position_msg = PointStamped()
        position_msg.header.frame_id = self.map_frame_id
        position_msg.header.stamp = latest.to_msg()
        position_msg.point.x = float(trans_world[0])
        position_msg.point.y = float(trans_world[1])
        position_msg.point.z = float(trans_world[2])
        self.position_pub.publish(position_msg)

    def _publish_debug_image(self, cv_image, mask, keypoints) -> None:
        if keypoints:
            cv_image = cv2.drawKeypoints(
                cv_image,
                keypoints,
                np.array([]),
                (0, 0, 255),
                cv2.DRAW_MATCHES_FLAGS_DRAW_RICH_KEYPOINTS,
            )
        masked = cv2.bitwise_and(cv_image, cv_image, mask=mask)
        try:
            self.image_pub.publish(self.bridge.cv2_to_imgmsg(masked, 'bgr8'))
        except CvBridgeError as error:
            self.get_logger().info(str(error))

    def _image_callback(self, image: Image, info: CameraInfo) -> None:
        cv_image = self._decode_image(image)
        if cv_image is None:
            return

        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.lower_hsv, self.upper_hsv)
        keypoints = self.detector.detect(mask)

        closest_object = self._find_closest_object_in_camera(keypoints, image, info)
        self._publish_detection(closest_object, image)

        if self.image_pub.get_subscription_count() > 0:
            self._publish_debug_image(cv_image, mask, keypoints)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BlobDetector()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
