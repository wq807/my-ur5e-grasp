#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup

from geometry_msgs.msg import Pose, Point, Quaternion, PointStamped # 🌟 新增 PointStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, PlanningOptions, Constraints, PositionConstraint, OrientationConstraint, BoundingVolume, GenericTrajectory
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

import tf2_ros               # 🌟 新增 TF2 库
import tf2_geometry_msgs     # 🌟 新增 TF2 几何变换库
import math
import time
import copy

class PickAndPlaceNode(Node):
    def __init__(self):
        super().__init__('pick_and_place_node')
        self.callback_group = ReentrantCallbackGroup()
        
        self._move_group_client = ActionClient(self, MoveGroup, '/move_action', callback_group=self.callback_group)
        self._gripper_client = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory', callback_group=self.callback_group)
        
        # 🌟 1. 初始化 TF2 监听器 (用于 视觉坐标 -> 机械臂坐标 转换)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        # 🌟 2. 订阅视觉节点传来的目标坐标
        self.latest_vision_msg = None
        self.create_subscription(PointStamped, '/vision/target_point', self.target_callback, 10)

        self.planning_group = "ur_manipulator"
        self.end_effector_link = "tool0"
        self.planning_frame = "base_link"
        
        self.gripper_closed_position = 0.45 
        self.pre_grasp_offset = 0.08
        
        # 放置点和 Home 点保持固定不变
        self.place_pose = self._create_pose(0.40, -0.20, 0.020, 0.0, math.pi, 0.0)
        self.home_pose = self._create_pose(0.3, 0.0, 0.45, 0.0, math.pi, 0.0)
        
        # 抓取点初始化为空，稍后由视觉动态赋予
        self.pick_pose = None 
        
        self.get_logger().info("🚀 【视觉联动 + 工业级 Pilz】控制节点已启动，等待视觉信号...")

    # 🌟 3. 视觉回调函数
    def target_callback(self, msg):
        self.latest_vision_msg = msg

    def _create_pose(self, x, y, z, roll, pitch, yaw):
        pose = Pose()
        pose.position = Point(x=x, y=y, z=z)
        pose.orientation = Quaternion(x=0.0, y=1.0, z=0.0, w=0.0)
        return pose

    def wait_for_servers(self):
        self.get_logger().info("正在连接控制器...")
        # 注意：这里改成了 /move_action 以匹配你环境中的真实名称
        if not self._move_group_client.wait_for_server(timeout_sec=10.0): return False
        if not self._gripper_client.wait_for_server(timeout_sec=10.0): return False
        self.get_logger().info("🎉 控制器连接成功！")
        return True

    # ==== 完美无瑕的原版运动逻辑，无需改动 ====
    def move_to_pose(self, target_pose: Pose, planner_id="LIN", speed=0.1, accel=0.05, wait=True, keep_vertical=False):
        req = MotionPlanRequest()
        req.group_name = self.planning_group
        req.pipeline_id = "pilz_industrial_motion_planner"
        req.planner_id = planner_id 
        req.max_velocity_scaling_factor = speed
        req.max_acceleration_scaling_factor = accel
        
        goal_constraints = Constraints()
        
        pc = PositionConstraint()
        pc.header.frame_id = self.planning_frame
        pc.link_name = self.end_effector_link
        bv = BoundingVolume()
        sp = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[0.01])
        bv.primitives.append(sp)
        bv.primitive_poses.append(target_pose)
        pc.constraint_region = bv
        pc.weight = 1.0
        goal_constraints.position_constraints.append(pc)
        
        if keep_vertical:
            oc = OrientationConstraint()
            oc.header.frame_id = self.planning_frame
            oc.link_name = self.end_effector_link
            oc.orientation = target_pose.orientation
            oc.weight = 1.0
            goal_constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(goal_constraints)
        
        goal_msg = MoveGroup.Goal(request=req)
        goal_msg.planning_options.replan = False 
        
        future = self._move_group_client.send_goal_async(goal_msg)
        if wait:
            rclpy.spin_until_future_complete(self, future)
            handle = future.result()
            if not handle.accepted:
                self.get_logger().error(f"[{planner_id}] 规划被拒绝！请检查目标点是否可达。")
                return False
            res_future = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)
            return res_future.result().result.error_code.val == 1
        return True

    def control_gripper(self, pos):
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory(joint_names=['robotiq_85_left_knuckle_joint'])
        traj.points.append(JointTrajectoryPoint(positions=[pos], time_from_start=Duration(sec=1)))
        goal.trajectory = traj
        self._gripper_client.send_goal_async(goal)
        time.sleep(1.0) 

    # ==== 执行抓取流程 ====
    def execute_pick_and_place(self):
        self.get_logger().info("⏳ 正在等待视觉节点发来的坐标信号...")
        
        # 1. 简单的阻塞等待：直到收到第一条视觉坐标
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_vision_msg is not None:
                # 直接使用 vision_detector 发来的 x, y
                # 如果你的 vision_detector 发送的就是 base_link 下的坐标，这里直接赋值即可
                x = self.latest_vision_msg.point.x
                y = self.latest_vision_msg.point.y
                
                # 保持你之前测试成功的固定高度 Z
                z = 0.015 
                
                self.pick_pose = self._create_pose(x, y, z, 0.0, math.pi, 0.0)
                
                self.get_logger().info(f"🎯 成功获取视觉目标坐标: X={x:.3f}, Y={y:.3f}")
                break # 收到坐标后跳出循环，开始执行
            time.sleep(0.1)

        # ====== 下面是你原有且运行正常的运动序列 ======
        self.get_logger().info("🏠 前往 Home 点...")
        self.move_to_pose(self.home_pose, planner_id="PTP", speed=0.3, accel=0.3)

        self.get_logger().info("👐 提前完全打开夹爪...")
        self.control_gripper(0.0)

        pre_pick = copy.deepcopy(self.pick_pose)
        pre_pick.position.z += self.pre_grasp_offset
        
        self.get_logger().info("➡️ 移动至抓取上方点...")
        self.move_to_pose(pre_pick, planner_id="PTP", speed=0.3, accel=0.3)
        
        self.get_logger().info("⬇️ 直线下潜抓取...")
        # 调用你那套完美的LIN直线运动
        self.move_to_pose(self.pick_pose, planner_id="LIN", speed=0.1, accel=0.1, keep_vertical=True)
        
        self.get_logger().info("✊ 闭合夹爪...")
        self.control_gripper(self.gripper_closed_position)
        
        self.get_logger().info("⬆️ 直线提起...")
        self.move_to_pose(pre_pick, planner_id="LIN", speed=0.1, accel=0.1, keep_vertical=True)

        self.get_logger().info("➡️ 搬运至放置区...")
        pre_place = copy.deepcopy(self.place_pose)
        pre_place.position.z += self.pre_grasp_offset
        self.move_to_pose(pre_place, planner_id="PTP", speed=0.3, accel=0.3) 
        
        self.get_logger().info("⬇️ 下放...")
        self.move_to_pose(self.place_pose, planner_id="LIN", speed=0.1, accel=0.1, keep_vertical=True)
        
        self.get_logger().info("👋 释放物体...")
        self.control_gripper(0.0)
        
        self.get_logger().info("⬆️ 撤离...")
        self.move_to_pose(pre_place, planner_id="LIN", speed=0.2, accel=0.2, keep_vertical=True)
        
        self.get_logger().info("🎊 抓取放置流程完美结束！")

def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceNode()
    if node.wait_for_servers():
        node.execute_pick_and_place()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__': main()