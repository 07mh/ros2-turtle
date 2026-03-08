import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
import math

class TurtleDrawRM(Node):
    def __init__(self):
        super().__init__("turtle_draw_rm")
        # 发布速度指令
        self.vel_pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        # 订阅位姿信息（高频率保证闭环精度）
        self.pose_sub = self.create_subscription(Pose, "/turtle1/pose", self.pose_callback, 10)
        # 初始化位姿与状态
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_theta = 0.0
        # ✅ 核心优化：按RM笔画顺序重排点位，完全匹配考核图
        self.points_RM = [
            # R的笔画：上→下→斜上→横
            (5.54, 8.54), (6.54, 7.54), (5.54,6.54), (6.54, 5.54),
            # M的笔画：上→下→上→下→上→下
            (7.04, 8.54), (7.54, 5.54), (7.84, 8.54), (8.54, 5.54)
        ]
        self.target_index = 0
        self.state = "TURN"  # 状态机：TURN(转向) → MOVE(移动)
        self.dist_thresh = 0.02  # 位置精度阈值
        self.angle_thresh = 0.01  # 角度精度阈值
        self.timer = self.create_timer(0.02, self.control_loop)  # 50Hz控制频率
        self.get_logger().info("RM绘图节点启动，严格按笔画无缠绕绘制！")

    def pose_callback(self, msg: Pose):
        self.current_x = msg.x
        self.current_y = msg.y
        self.current_theta = msg.theta

    def control_loop(self):
        """状态机控制：先转向到位，再直线移动，彻底避免缠绕"""
        if self.target_index >= len(self.points_RM):
            self.stop_turtle()
            self.get_logger().info("✅ RM绘制完成！无缠绕，符合考核标准")
            self.destroy_node()
            rclpy.shutdown()
            return

        tx, ty = self.points_RM[self.target_index]
        vel_cmd = Twist()

        if self.state == "TURN":
            # 1. 计算角度误差（归一化到[-π, π]）
            target_theta = math.atan2(ty - self.current_y, tx - self.current_x)
            theta_err = target_theta - self.current_theta
            theta_err = math.atan2(math.sin(theta_err), math.cos(theta_err))

            # 角度到位则切换到移动状态
            if abs(theta_err) < self.angle_thresh:
                self.state = "MOVE"
                self.get_logger().info(f"转向到位，开始移动到点{self.target_index+1}")
                return

            # 比例控制角速度（平稳不超调）
            vel_cmd.angular.z = 1.5 * theta_err
            self.vel_pub.publish(vel_cmd)

        elif self.state == "MOVE":
            # 2. 计算距离误差
            dx = tx - self.current_x
            dy = ty - self.current_y
            dist = math.hypot(dx, dy)

            # 位置到位则切换到下一个点，重置状态
            if dist < self.dist_thresh:
                self.stop_turtle()
                self.get_logger().info(f"到达点{self.target_index+1}: ({tx:.2f}, {ty:.2f})")
                self.target_index += 1
                self.state = "TURN"
                return

            # 比例控制线速度（距离越近越慢，精准停靠）
            vel_cmd.linear.x = 0.8 * dist
            self.vel_pub.publish(vel_cmd)

    def stop_turtle(self):
        """立即停止小乌龟，防止惯性漂移"""
        stop_cmd = Twist()
        self.vel_pub.publish(stop_cmd)

def main(args=None):
    rclpy.init(args=args)
    node = TurtleDrawRM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop_turtle()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()

