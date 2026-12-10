import json, queue, time
import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from gripper import Gripper


class GripperNode(Node):
    def __init__(self):
        super().__init__('gripper_iodd_node')
        self.g = Gripper('/app/TwoGrip-TG200-IODD1.1.xml')
        self.inbox, self.last = queue.Queue(), None
        self.mq = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self.mq.on_connect = self.on_connect
        self.mq.on_message = lambda c, u, m: self.inbox.put(m)  # handled on the ROS thread
        self.mq.connect_async('localhost', 1883)
        self.mq.loop_start()
        self.create_timer(0.05, self.tick)

    def on_connect(self, client, *args):
        client.subscribe([('gripper/cmd', 1), ('gripper/param/+/set', 1), ('gripper/sim', 1)])
        self.last = None  # republish state

    def process_msg(self, msg):
        if msg.retain:
            raise ValueError('stale retained message ignored')
        data = json.loads(msg.payload)
        if msg.topic == 'gripper/cmd':
            self.g.command(data, time.monotonic())
        elif msg.topic == 'gripper/sim':
            if data == 'drop':
                self.g.drop()
            elif data in ('miss', 'ok'):
                self.g.part_present = data == 'ok'
        else:
            self.g.write(msg.topic.split('/')[2], data)

    def tick(self):
        while not self.inbox.empty():
            msg = self.inbox.get()
            try:
                self.process_msg(msg)
            except ValueError as e:
                self.get_logger().warning(str(e))
                self.mq.publish('gripper/error', str(e), qos=1)
        self.g.update(time.monotonic())
        state = (dict(self.g.status, raw=self.g.byte()),
                 {n: p['value'] for n, p in self.g.params.items()})
        if state != self.last and self.mq.is_connected():
            self.last = state
            self.mq.publish('gripper/status', json.dumps(state[0]), qos=1, retain=True)
            for name, value in state[1].items():
                self.mq.publish(f'gripper/param/{name}', value, qos=1, retain=True)


def main():
    rclpy.init()
    node = GripperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():  # errors during shutdown are expected
            raise
    finally:
        node.mq.disconnect()
        node.mq.loop_stop()


if __name__ == '__main__':
    main()
