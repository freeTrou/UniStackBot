#!/usr/bin/env python3
"""joint_states 补零合并器 (D3 M1 可视化辅助)。

parts 装配模式只导出所选部位的 15 个逻辑关节状态, URDF 运动学树却有 27 个活动
关节 (头/夹爪/轮端未装配) —— Humble RSP 只为收到数据的关节发 TF, RViz 对其余
子树报 "No transform" (RobotModel error / TF warn)。

本节点: 订阅 /joint_states (真值透传) + /robot_description (URDF 关节全集),
对未收到数据的活动关节补 0.0, 发布 /joint_states_full; RSP source_list 指向
合并流即可全树 TF。纯可视化辅助——不触碰控制链与硬件状态。
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import String


class GapFiller(Node):
    def __init__(self):
        super().__init__('joint_states_gap_filler')
        self.declare_parameter('out_topic', '/joint_states')   # RSP 订死本话题 (Humble 无 source_list)
        # instrumented_joints = 装配派生真值关节表 (launch 注入)。不订阅 /joint_states——
        # 订了会把本节点自己补零的关节名也记成"已有来源" (消息回环自收, 实测 state#3
        # latest=27 后 missing 清空永久静默), 装配清单是单一事实源且无回环。
        self.declare_parameter('instrumented_joints', [''])
        out = self.get_parameter('out_topic').value
        self.instrumented = set(self.get_parameter('instrumented_joints').value)
        self.instrumented.discard('')
        self.all_joints = None       # URDF 活动关节全集 (按 URDF 声明序)
        self.pub = self.create_publisher(JointState, out, 10)
        qos_latched = QoSProfile(depth=1,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/robot_description',
                                 self.cb_desc, qos_latched)
        self.create_timer(0.02, self.publish_full)

    def cb_desc(self, msg):
        if self.all_joints is not None:
            return
        import xml.etree.ElementTree as ET
        try:
            root = ET.fromstring(msg.data)
        except ET.ParseError:
            self.get_logger().error('robot_description 解析失败')
            return
        self.all_joints = [j.get('name') for j in root.findall('joint')
                           if j.get('type') in ('revolute', 'continuous', 'prismatic')]
        self.get_logger().info(f'URDF 活动关节全集 {len(self.all_joints)}')

    def publish_full(self):
        if self.all_joints is None:
            return
        missing = [n for n in self.all_joints if n not in self.instrumented]
        if not missing:
            self.get_logger().info('全量装配机型: 无缺失关节, 退出补零')
            raise SystemExit   # 全部有真值来源, 本节点无事可做
        if not hasattr(self, '_once'):
            self._once = True
            self.get_logger().info(f'补零 {len(missing)} 关节: {missing}')
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = missing
        z = [0.0] * len(missing)   # 未装配部位: 静默补零 (可视化语义, 不冒充实测)
        m.position, m.velocity, m.effort = z, list(z), list(z)
        self.pub.publish(m)


def main():
    rclpy.init()
    node = GapFiller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
