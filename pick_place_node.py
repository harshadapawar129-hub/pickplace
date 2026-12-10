import json, math, os, sys, threading, time
import paho.mqtt.client as mqtt
import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from vision_msgs.msg import Detection3DArray
from kinematics import ik

JOINTS = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
          'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']
HOME = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]
PLACE = (0.4, -0.3, 0.1)
LIFT, ATTEMPTS, MIN_SCORE = 0.1, 3, 0.6
SCENARIO = os.getenv('SCENARIO', 'ok')  # test hook: ok, miss, miss_once, drop


class Lost(Exception):
    """The gripper is not holding the part."""


def above(p):
    return (p[0], p[1], p[2] + LIFT)


def line(a, b, n=8):
    """Waypoints along a straight line, so approach and lift stay vertical."""
    return [ik(*[s + (e - s) * i / n for s, e in zip(a, b)]) for i in range(1, n + 1)]


class PickPlace(Node):
    def __init__(self):
        super().__init__('pick_place_node')
        self.grip, self.found = {}, None
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.create_subscription(Detection3DArray, 'detections', self.on_detections, 10)
        self.arm = ActionClient(self, FollowJointTrajectory,
                                '/joint_trajectory_controller/follow_joint_trajectory')
        self.mq = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self.mq.on_connect = lambda c, *a: c.subscribe('gripper/status', 1)
        self.mq.on_message = lambda c, u, m: setattr(self, 'grip', json.loads(m.payload))
        self.mq.connect_async('localhost', 1883)
        self.mq.loop_start()

    def on_detections(self, msg):
        self.found = msg

    def wait_until(self, condition, timeout, what):
        end = time.monotonic() + timeout
        while rclpy.ok():
            if condition():
                return
            if time.monotonic() > end:
                raise RuntimeError(f'timeout waiting for {what}')
            time.sleep(0.02)
        sys.exit(0)  # Ctrl+C

    def set_state(self, state):
        self.get_logger().info(f'STATE {state}')
        self.mq.publish('pick_place/state', state, qos=1, retain=True)

    def command(self, name, *expected):
        self.mq.publish('gripper/cmd', json.dumps({name: True}), qos=1)
        self.wait_until(lambda: any(self.grip.get(k) for k in expected), 5, name)

    def move(self, waypoints, seconds, carrying=False):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = JOINTS
        for i, q in enumerate(waypoints, 1):
            t = Duration(seconds=seconds * i / len(waypoints)).to_msg()
            goal.trajectory.points.append(JointTrajectoryPoint(positions=q, time_from_start=t))
        for _ in range(20):  # the controller may still be starting
            sent = self.arm.send_goal_async(goal)
            self.wait_until(sent.done, 10, 'goal response')
            handle = sent.result()
            if handle.accepted:
                break
            time.sleep(1)
        else:
            raise RuntimeError('arm goal rejected')
        result = handle.get_result_async()
        self.wait_until(lambda: result.done() or (carrying and not self.grip.get('PartGripped')),
                        seconds + 10, 'arm motion')
        if not result.done():
            cancel = handle.cancel_goal_async()
            self.wait_until(cancel.done, 5, 'cancel')
            raise Lost('part dropped while moving')
        if result.result().status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError('arm motion failed')

    def detect(self):
        self.found = None
        self.wait_until(lambda: self.found is not None
                        and self.tf_buf.can_transform('base_link', 'camera_link', Time()),
                        20, 'detections and TF')
        msg = self.found
        tf = self.tf_buf.lookup_transform('base_link', msg.header.frame_id, Time())
        age = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9
        valid = []
        for det in sorted(msg.detections, key=lambda d: -d.results[0].hypothesis.score):
            hyp = det.results[0]
            p = do_transform_pose(hyp.pose.pose, tf).position
            reason = None
            if hyp.hypothesis.class_id != 'part':
                reason = 'invalid'
            elif hyp.hypothesis.score < MIN_SCORE:
                reason = 'low confidence'
            elif age > 2.0:
                reason = 'stale'
            elif not (0.2 <= math.hypot(p.x, p.y) <= 0.75 and -0.02 <= p.z <= 0.4):
                reason = 'out of reach'
            if reason:
                self.get_logger().info(f'rejected {det.id}: {reason}')
            else:
                valid.append((det.id, (p.x, p.y, p.z)))
        if not valid:
            raise RuntimeError('no valid detection')
        self.get_logger().info('selected {} at {:.2f} {:.2f} {:.2f}'.format(valid[0][0], *valid[0][1]))
        return valid[0][1]

    def sim(self, event):
        self.mq.publish('gripper/sim', json.dumps(event), qos=1)

    def cycle(self, attempt):
        part = self.detect()
        self.set_state('PRE_GRASP')
        self.move([ik(*above(part))], 3)
        self.set_state('GRASP')
        self.move(line(above(part), part), 2)
        self.set_state('CLOSE')
        miss = SCENARIO == 'miss' or (SCENARIO == 'miss_once' and attempt == 1)
        self.sim('miss' if miss else 'ok')
        self.command('CmdClose', 'PartGripped', 'GripperClosed')
        self.set_state('VERIFY')
        if not self.grip.get('PartGripped'):
            raise Lost('missed grasp')
        self.set_state('LIFT')
        self.move(line(part, above(part)), 2, carrying=True)
        self.set_state('PLACE')
        if SCENARIO == 'drop' and attempt == 1:
            threading.Timer(1.0, self.sim, ['drop']).start()
        self.move([ik(*above(PLACE))], 3, carrying=True)
        self.move(line(above(PLACE), PLACE), 2, carrying=True)
        self.set_state('OPEN')
        self.command('CmdOpen', 'GripperOpen')
        self.set_state('RETREAT')
        self.move(line(PLACE, above(PLACE)), 2)

    def run(self):
        self.wait_until(lambda: self.grip, 30, 'gripper status')
        self.wait_until(self.arm.server_is_ready, 60, 'arm controller')
        self.command('CmdOpen', 'GripperOpen')
        self.set_state('HOME')
        self.move([HOME], 4)
        for attempt in range(1, ATTEMPTS + 1):
            try:
                self.cycle(attempt)
                self.move([HOME], 3)
                self.set_state('DONE')
                return 0
            except Lost as e:
                self.get_logger().warning(f'attempt {attempt}: {e}; reopening')
                self.command('CmdOpen', 'GripperOpen')
                self.set_state('HOME')
                self.move([HOME], 3)
        self.set_state('FAILED')
        return 1


def spin(node):
    try:
        rclpy.spin(node)
    except Exception:
        if rclpy.ok():  # errors during shutdown are expected
            raise


def main():
    rclpy.init()
    node = PickPlace()
    spinner = threading.Thread(target=spin, args=(node,), daemon=True)
    spinner.start()
    try:
        return node.run()
    except RuntimeError as e:
        node.get_logger().error(str(e))
        node.set_state('FAULT')
        return 1
    except KeyboardInterrupt:
        return 0
    finally:
        rclpy.try_shutdown()
        spinner.join(timeout=2)


if __name__ == '__main__':
    sys.exit(main())
