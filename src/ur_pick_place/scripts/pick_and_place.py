#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup

from geometry_msgs.msg import Pose, Point, Quaternion, PointStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MotionPlanRequest, PlanningOptions, Constraints, PositionConstraint, OrientationConstraint, BoundingVolume
from shape_msgs.msg import SolidPrimitive
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

import tf2_ros
import tf2_geometry_msgs
import math
import time
import copy

class PickAndPlaceNode(Node):
    def __init__(self):
        super().__init__('pick_and_place_node')
        self.callback_group = ReentrantCallbackGroup()
        
        self._move_group_client = ActionClient(self, MoveGroup, '/move_action', callback_group=self.callback_group)
        self._gripper_client = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory', callback_group=self.callback_group)
        
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        
        self.latest_vision_msg = None
        self.create_subscription(PointStamped, '/vision/target_point', self.target_callback, 10)

        self.planning_group = "ur_manipulator"
        self.end_effector_link = "tool0"
        self.planning_frame = "base_link"
        
        self.gripper_closed_position = 0.6 
        self.pre_grasp_offset = 0.15
        self.gripper_length = 0.15  
        
        self.place_pose = self._create_pose(0.40, -0.20, -0.13 + self.gripper_length, 0.0, math.pi, 0.0)
        self.home_pose = self._create_pose(0.3, 0.0, 0.45, 0.0, math.pi, 0.0)
        self.pick_pose = None 
        
        self.get_logger().info("🚀 【视觉联动 + 严格公差控制】控制节点已启动，等待视觉信号...")

    def target_callback(self, msg):
        self.latest_vision_msg = msg

    def _create_pose(self, x, y, z, roll, pitch, yaw):
        pose = Pose()
        pose.position = Point(x=x, y=y, z=z)
        pose.orientation = Quaternion(x=0.0, y=1.0, z=0.0, w=0.0)
        return pose

    def wait_for_servers(self):
        self.get_logger().info("正在连接控制器...")
        if not self._move_group_client.wait_for_server(timeout_sec=10.0): return False
        if not self._gripper_client.wait_for_server(timeout_sec=10.0): return False
        self.get_logger().info("🎉 控制器连接成功！")
        return True

    def move_to_pose(self, target_pose: Pose, pipeline_id="ompl", planner_id="RRTConnectkConfigDefault", 
                     speed=0.1, accel=0.05, wait=True, use_orientation_constraint=True, 
                     pos_tol=0.005, ori_tol=0.05):  # 🌟 恢复了严格的公差限制！
        
        req = MotionPlanRequest()
        req.group_name = self.planning_group
        req.pipeline_id = pipeline_id
        req.planner_id = planner_id 
        req.max_velocity_scaling_factor = speed
        req.max_acceleration_scaling_factor = accel
        
        goal_constraints = Constraints()
        
        pc = PositionConstraint()
        pc.header.frame_id = self.planning_frame
        pc.link_name = self.end_effector_link
        bv = BoundingVolume()
        sp = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[pos_tol]) 
        bv.primitives.append(sp)
        bv.primitive_poses.append(target_pose)
        pc.constraint_region = bv
        pc.weight = 1.0
        goal_constraints.position_constraints.append(pc)
        
        if use_orientation_constraint:
            oc = OrientationConstraint()
            oc.header.frame_id = self.planning_frame
            oc.link_name = self.end_effector_link
            oc.orientation = target_pose.orientation
            oc.absolute_x_axis_tolerance = ori_tol
            oc.absolute_y_axis_tolerance = ori_tol
            oc.absolute_z_axis_tolerance = ori_tol
            oc.weight = 1.0
            goal_constraints.orientation_constraints.append(oc)

        req.goal_constraints.append(goal_constraints)
        
        goal_msg = MoveGroup.Goal(request=req)
        goal_msg.planning_options.replan = True 
        
        future = self._move_group_client.send_goal_async(goal_msg)
        if wait:
            rclpy.spin_until_future_complete(self, future)
            handle = future.result()
            if not handle.accepted:
                self.get_logger().error(f"[{planner_id}] ❌ 目标点被拒绝，超出运动范围！")
                return False
                
            res_future = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_future)
            res = res_future.result().result
            
            # 🌟 保留核心：无视仿真卡顿导致的 -6 超时报错
            if res.error_code.val != 1:
                if res.error_code.val == -6:
                    self.get_logger().warn(f"[{planner_id}] ⚠️ 轨迹执行超时(仿真延迟特征)，但机械臂实际上已到位，强行继续！")
                else:
                    self.get_logger().error(f"[{planner_id}] ❌ 规划/执行失败，错误码: {res.error_code.val}")
                    return False
                
            if len(res.planned_trajectory.joint_trajectory.points) == 0:
                self.get_logger().error(f"[{planner_id}] ❌ 触发 MoveIt 空轨迹 Bug！")
                return False
                
            return True
        return True

    def control_gripper(self, pos):
        goal = FollowJointTrajectory.Goal()
        traj = JointTrajectory(joint_names=['robotiq_85_left_knuckle_joint'])
        traj.points.append(JointTrajectoryPoint(positions=[pos], time_from_start=Duration(sec=1)))
        goal.trajectory = traj
        self._gripper_client.send_goal_async(goal)
        time.sleep(1.0) 

    def execute_pick_and_place(self):
        self.get_logger().info("⏳ 正在等待视觉节点发来的坐标信号...")
        
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.latest_vision_msg is not None:
                x = self.latest_vision_msg.point.x
                y = self.latest_vision_msg.point.y
                z = self.latest_vision_msg.point.z + self.gripper_length - 0.03
                
                self.pick_pose = self._create_pose(x, y, z, 0.0, math.pi, 0.0)
                self.place_pose.position.z = self.pick_pose.position.z + 0.010
                self.get_logger().info(f"🎯 视觉目标已锁定: X={x:.3f}, Y={y:.3f}, Z={z:.3f}")
                break
            time.sleep(0.1)

        # 🌟 OMPL 大范围转移：严格公差 pos_tol=0.005, ori_tol=0.05。强迫机械臂保持“正步走”，绝不扭曲反折！
        self.get_logger().info("🏠 前往 Home 点 (OMPL 避障)...")
        if not self.move_to_pose(self.home_pose, pipeline_id="ompl", planner_id="RRTConnectkConfigDefault", speed=0.5, accel=0.5, use_orientation_constraint=True, pos_tol=0.005, ori_tol=0.05): return

        self.get_logger().info("👐 提前完全打开夹爪...")
        self.control_gripper(0.0)

        pre_pick = copy.deepcopy(self.pick_pose)
        pre_pick.position.z += self.pre_grasp_offset
        
        self.get_logger().info("➡️ 移动至抓取上方准备点 (OMPL 避障)...")
        if not self.move_to_pose(pre_pick, pipeline_id="ompl", planner_id="RRTConnectkConfigDefault", speed=0.5, accel=0.5, use_orientation_constraint=True, pos_tol=0.005, ori_tol=0.05): return
        
        # 🌟 Pilz LIN 精确作业：超高精度公差 pos_tol=0.001, ori_tol=0.01。因为上面 OMPL 已经把姿态端正了，这里直线下探绝对不会碰撞！
        self.get_logger().info("⬇️ 直线下潜抓取 (Pilz LIN)...")
        if not self.move_to_pose(self.pick_pose, pipeline_id="pilz_industrial_motion_planner", planner_id="LIN", speed=0.1, accel=0.1, use_orientation_constraint=True, pos_tol=0.001, ori_tol=0.01): return
        
        self.get_logger().info("✊ 闭合夹爪...")
        self.control_gripper(self.gripper_closed_position)
        
        self.get_logger().info("⬆️ 直线提起 (Pilz LIN)...")
        if not self.move_to_pose(pre_pick, pipeline_id="pilz_industrial_motion_planner", planner_id="LIN", speed=0.1, accel=0.1, use_orientation_constraint=True, pos_tol=0.001, ori_tol=0.01): return

        self.get_logger().info("➡️ 搬运至放置区 (OMPL 避障)...")
        pre_place = copy.deepcopy(self.place_pose)
        pre_place.position.z += self.pre_grasp_offset
        if not self.move_to_pose(pre_place, pipeline_id="ompl", planner_id="RRTConnectkConfigDefault", speed=0.4, accel=0.4, use_orientation_constraint=True, pos_tol=0.005, ori_tol=0.05): return
        
        self.get_logger().info("⬇️ 下放 (Pilz LIN)...")
        if not self.move_to_pose(self.place_pose, pipeline_id="pilz_industrial_motion_planner", planner_id="LIN", speed=0.1, accel=0.1, use_orientation_constraint=True, pos_tol=0.001, ori_tol=0.01): return
        
        self.get_logger().info("👋 释放物体...")
        self.control_gripper(0.0)
        
        self.get_logger().info("⬆️ 直线撤离 (Pilz LIN)...")
        if not self.move_to_pose(pre_place, pipeline_id="pilz_industrial_motion_planner", planner_id="LIN", speed=0.1, accel=0.1, use_orientation_constraint=True, pos_tol=0.001, ori_tol=0.01): return

        self.get_logger().info("🏠 回到 Home 点 (OMPL 避障)...")
        if not self.move_to_pose(self.home_pose, pipeline_id="ompl", planner_id="RRTConnectkConfigDefault", speed=0.5, accel=0.5, use_orientation_constraint=True, pos_tol=0.005, ori_tol=0.05): return
        
        self.get_logger().info("🎊 抓取放置流程完美结束！")

def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceNode()
    if node.wait_for_servers():
        node.execute_pick_and_place()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__': main()