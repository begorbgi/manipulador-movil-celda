"""Une las articulaciones de las ruedas y del brazo en /joint_states (solo para TF/RViz).

  /tlaloc/joint_states  (ruedas, wheel_monitor)   --+
                                                    +--> /joint_states --> robot_state_publisher
  /cobot/joint_states   (brazo, brazo_nxp)        --+

No publica nada en /tlaloc/joint_states: mecanum_odometry sigue leyendo solo las ruedas.
robot_state_publisher acepta mensajes parciales, asi que cada mensaje se reenvia tal cual.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class UnionJointStates(Node):
    def __init__(self):
        super().__init__('union_joint_states')
        self.pub = self.create_publisher(JointState, '/joint_states', 20)
        self.create_subscription(JointState, '/tlaloc/joint_states', self.pub.publish, 20)
        self.create_subscription(JointState, '/cobot/joint_states', self.pub.publish, 20)
        self.get_logger().info('Uniendo /tlaloc/joint_states + /cobot/joint_states -> /joint_states')


def main():
    rclpy.init()
    nodo = UnionJointStates()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
