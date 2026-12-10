import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

# (id, position in the camera frame in metres, confidence, label)
CANDIDATES = [
    ('good', (-0.05, -0.15, 0.9), 0.92, 'part'),
    ('low_confidence', (-0.10, 0.10, 0.9), 0.30, 'part'),
    ('out_of_reach', (0.70, 0.00, 0.9), 0.95, 'part'),
    ('invalid', (0.00, -0.20, 0.9), 0.90, 'invalid'),
]


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_publisher_node')
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = 'base_link', 'camera_link'
        # camera 1 m above the table, 0.5 m in front of the base, looking down
        tf.transform.translation.x = 0.5
        tf.transform.translation.z = 1.0
        tf.transform.rotation.x, tf.transform.rotation.w = 1.0, 0.0
        self.broadcaster = StaticTransformBroadcaster(self)
        self.broadcaster.sendTransform(tf)
        self.pub = self.create_publisher(Detection3DArray, 'detections', 10)
        self.create_timer(1.0, self.publish)

    def publish(self):
        msg = Detection3DArray()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        for name, (x, y, z), score, label in CANDIDATES:
            det = Detection3D(header=msg.header, id=name)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = label, score
            p = hyp.pose.pose
            p.position.x, p.position.y, p.position.z = x, y, z
            det.results.append(hyp)
            msg.detections.append(det)
        self.pub.publish(msg)


def main():
    rclpy.init()
    try:
        rclpy.spin(VisionNode())
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():  # errors during shutdown are expected
            raise


if __name__ == '__main__':
    main()
