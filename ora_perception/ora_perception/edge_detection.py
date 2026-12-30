#!/usr/bin/env python3

# ROS imports
import rclpy
from rclpy.node import Node
import message_filters
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from rcl_interfaces.msg import ParameterDescriptor, IntegerRange
from cv_bridge import CvBridge

# CV imports
import cv2
import numpy as np

# Topic names
EDGE_POINTS_TOPIC = '/filtered/lines'
FREE_SPACE_TOPIC = '/filtered/free_space'
MASKED_IMG_TOPIC = '/masked_image'

# Parameters
BLUR_KERNEL_SIZE = 5
LINE_LOWER_BOUND = 200
LINE_UPPER_BOUND = 255
HORIZON_LINE = 0.278

MIN_DEPTH = 0
MAX_DEPTH = 10

class EdgeDetectionNode(Node):
  def __init__(self):
    super().__init__('edge_detection_node')

    self.bridge = CvBridge()
    self.camera_model = None
    self.roi_mask = None

    # Radius 2 preserves the existing 5x5 protection kernel. Read-only because
    # the kernel is configured at startup; restart the node to change it.
    free_space_dilation_radius = self.declare_parameter(
      'free_space_dilation_radius', 2,
      ParameterDescriptor(
        description='Pixel margin around detected lines excluded from clearing.',
        read_only=True,
        integer_range=[IntegerRange(from_value=0, to_value=100, step=1)]
      )
    ).value
    dilation_kernel_size = 2 * free_space_dilation_radius + 1

    # Create morphological kernels
    self.opening_kernel = np.ones((3, 3), np.uint8)
    self.closing_kernel = np.ones((5, 5), np.uint8)
    self.dilation_kernel = np.ones((dilation_kernel_size, dilation_kernel_size), np.uint8)

    # Set the topic name based on use_sim_time
    self.use_sim_time = self.get_parameter('use_sim_time').value

    if self.use_sim_time == True: # Simulated camera
        raw_image_topic = '/depth_camera/image_raw'
        depth_image_topic = '/depth_camera/depth_image_raw'
        camera_info_topic = '/depth_camera/camera_info'
    else: # Real Camera - ZED2i (left channel)
        raw_image_topic = '/zed/zed_node/rgb/color/rect/image'
        depth_image_topic = '/zed/zed_node/depth/depth_registered'
        camera_info_topic = '/zed/zed_node/depth/camera_info'

    # Topic subscriptions
    self.image_sub = message_filters.Subscriber(self, Image, raw_image_topic)
    self.depth_sub = message_filters.Subscriber(self, Image, depth_image_topic)
    self.info_sub = self.create_subscription(CameraInfo, camera_info_topic, self.info_callback, 10)

    # Topic publishers
    self.masked_img_pub = self.create_publisher(Image, MASKED_IMG_TOPIC, 10)

    # Line for marking, free for clearing
    # Free will be a bitwise not of the Line image
    self.line_publisher = self.create_publisher(PointCloud2, EDGE_POINTS_TOPIC, 10)
    self.free_space_publisher = self.create_publisher(PointCloud2, FREE_SPACE_TOPIC, 10)

    # Messages from image_sub and depth_sub must be synced for accuracy.
    self.time_sync = message_filters.ApproximateTimeSynchronizer((self.image_sub, self.depth_sub), 10, slop=0.1)
    self.time_sync.registerCallback(self.image_callback)

    self.get_logger().info('Edge detection node started.')

  def info_callback(self, msg):
    # Extract camera information from the CameraInfo message
    # K matrix: [fx 0 cx; 0 fy cy; 0 0 1]
    # fy,fx are focal lengths
    # cx, cy are the optical center (middle of image)
    self.camera_model = {
        'fx': msg.k[0],
        'fy': msg.k[4],
        'cx': msg.k[2],
        'cy': msg.k[5]
    }

  def mask_generation(self, image):
    # Create masking frame
    if self.roi_mask is None:
      self.roi_mask = np.zeros(image.shape[:2], dtype=np.uint8)
      h, w = image.shape[:2]

      # Horizon Line Mask
      cv2.rectangle(self.roi_mask, (0, int(HORIZON_LINE * h)), (w, h), 255, -1)

      # Robot Frame Mask
      # [Bottom left, Top left, Top right, Bottom right]
      if (self.use_sim_time == True):
        # Simulated camera
        robot_mask_points = np.array([[0.256, 1], [0.367, 0.556], [0.634, 0.556], [0.746, 1]])
      else:
        # Real camera
        robot_mask_points = np.array([[0.230, 1], [0.322, 0.675], [0.748, 0.675], [0.867, 1]])

      pixel_points = robot_mask_points.copy()
      pixel_points[:, 0] *= (w - 1)
      pixel_points[:, 1] *= (h - 1)
      pixel_points = pixel_points.astype(np.int32)

      pixel_points = pixel_points.reshape((4, 1, 2))
      cv2.fillPoly(self.roi_mask, [pixel_points], 0)

  """Exclude detected lines and a pixel margin from the clearing region."""
  def make_free_space_mask(self, lines_mask, valid_mask):
    protected_lines = cv2.dilate(
      lines_mask, self.dilation_kernel, iterations=1
    )

    return cv2.bitwise_and(cv2.bitwise_not(protected_lines), valid_mask)

  def image_to_depth(self, thresholded_image, image_depth, stride: int = 1):
    # Downsample the image
    strided_img = thresholded_image[::stride, ::stride]

    # Find every pixel (u,v) within the threshold and get it's depth(z)
    v_strided, u_strided = np.where(strided_img > 0)
    v_indices = v_strided * stride
    u_indices = u_strided * stride

    depths = image_depth[v_indices, u_indices]

    # Filter out invalid depth (0 or NaN)
    # Increases performance by only rendering points that are part of a 'line'
    # Adjust (depths > NUM) to change the minimum depth (stop robot from appearing as a line)
    valid_mask = (depths > MIN_DEPTH) & (depths < MAX_DEPTH) & np.isfinite(depths)
    z = depths[valid_mask]
    u = u_indices[valid_mask]
    v = v_indices[valid_mask]

    if len(z) == 0: # No points to display
      return np.empty((0, 3), dtype=np.float32)

    # Pinhole Camera Math: X = (u - cx) * Z / fx
    # Used to convert the 2D pixel coordinates back to 3D coordinates
    fx, fy = self.camera_model['fx'], self.camera_model['fy']
    cx, cy = self.camera_model['cx'], self.camera_model['cy']

    x = (u - cx) * z / fx
    y = (v - cy) * z / fy

    # Create a stack of points for pointcloud2 to display
    points = np.column_stack((x, y, z)).astype(np.float32)

    return points

  def detect_edges(self, cv_raw, cv_depth):
    # Image Processing (Grayscale + Blur)
    grey_scale = cv2.cvtColor(cv_raw, cv2.COLOR_BGR2GRAY)
    blur = cv2.GaussianBlur(grey_scale, (BLUR_KERNEL_SIZE, BLUR_KERNEL_SIZE), 0)

    # Thresholding to find 'White' edges
    _, lines_threshold = cv2.threshold(blur, LINE_LOWER_BOUND, LINE_UPPER_BOUND, cv2.THRESH_BINARY)

    # Create a mask to convert into depth
    lines_mask = cv2.bitwise_and(lines_threshold, self.roi_mask)

    # Morphological operations to clean mask
    # Opening followed by closing should reduce noise and re-fill lines
    clean_lines = cv2.morphologyEx(
      lines_mask,
      cv2.MORPH_OPEN,
      self.opening_kernel,
      iterations=1
    )
    clean_lines = cv2.morphologyEx(
      clean_lines,
      cv2.MORPH_CLOSE,
      self.closing_kernel,
      iterations=1
    )

    # Dilate the clean lines to create a layer between the lines and free space
    free_mask = self.make_free_space_mask(clean_lines, self.roi_mask)

    # Reapply mask to ensure no points outside of roi
    clean_lines = cv2.bitwise_and(clean_lines, self.roi_mask)
    free_mask = cv2.bitwise_and(free_mask, self.roi_mask)

    line_points = self.image_to_depth(clean_lines, cv_depth, stride=1)
    free_space_points = self.image_to_depth(free_mask, cv_depth, stride=10)

    return line_points, free_space_points

  def publish_debug_img(self, cv_raw, raw_header):
    # Pubished the masked *color* image
    color_mask_cv = cv2.bitwise_and(cv_raw, cv_raw, mask=self.roi_mask)
    color_mask_ros = Image()
    color_mask_ros = self.bridge.cv2_to_imgmsg(color_mask_cv, 'bgr8')
    color_mask_ros.header = raw_header
    self.masked_img_pub.publish(color_mask_ros)

  def publish_pc(self, depth_header, line_points, free_space_points):
    # Create and Publish PointCloud2
    lines_pc_msg = pc2.create_cloud_xyz32(depth_header, line_points)
    free_pc_msg = pc2.create_cloud_xyz32(depth_header, free_space_points)

    lines_pc_msg.header.stamp = depth_header.stamp
    lines_pc_msg.header.frame_id = depth_header.frame_id
    free_pc_msg.header.stamp = depth_header.stamp
    free_pc_msg.header.frame_id = depth_header.frame_id

    self.line_publisher.publish(lines_pc_msg)
    self.free_space_publisher.publish(free_pc_msg)

  def image_callback(self, image_raw: Image, image_depth: Image):
    if self.camera_model is None:
      self.get_logger().warn('Waiting for CameraInfo...')
      return

    # Convert ROS 2 images to OpenCV
    cv_raw = self.bridge.imgmsg_to_cv2(image_raw, 'bgr8')
    cv_depth = self.bridge.imgmsg_to_cv2(image_depth, '32FC1')

    self.mask_generation(cv_raw)
    self.publish_debug_img(cv_raw, image_raw.header)
    line_points, free_space_points = self.detect_edges(cv_raw, cv_depth)
    self.publish_pc(image_depth.header, line_points, free_space_points)

def main(args=None):
    rclpy.init(args=args)
    node = EdgeDetectionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
