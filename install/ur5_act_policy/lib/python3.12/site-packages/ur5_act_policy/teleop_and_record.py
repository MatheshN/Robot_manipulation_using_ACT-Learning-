import os
import sys
import tty
import termios
import select
import numpy as np
import cv2

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState, Image
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import GripperCommand
from builtin_interfaces.msg import Duration
from cv_bridge import CvBridge


ARM_JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
GRIPPER_JOINT = "robotiq_85_left_knuckle_joint"

# Ready pose looking down over the table
HOME_POSE = [0.0, -1.57, 1.57, -1.57, -1.57, 0.0]


class TeleopRecorder(Node):
    def __init__(self):
        super().__init__("teleop_and_record")
        self.bridge = CvBridge()

        self.save_dir = os.path.expanduser("~/act_ws/src/ur5_act_policy/dataset")
        os.makedirs(self.save_dir, exist_ok=True)
        self.episode_idx = len([f for f in os.listdir(self.save_dir) if f.endswith(".npz")])

        # State buffers
        self.current_qpos = None
        self.latest_image = None
        self.target_arm = list(HOME_POSE)
        self.target_gripper = 0.0  # 0.0 = open, 0.8 = closed

        # Episode recording buffers
        self.recording = False
        self.ep_qpos = []
        self.ep_images = []
        self.ep_actions = []

        # Subscribers & Publishers
        self.create_subscription(JointState, "/joint_states", self.joint_cb, 10)
        self.create_subscription(Image, "/overhead_camera/image", self.image_cb, 10)
        self.arm_pub = self.create_publisher(
            JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10
        )
        self.gripper_client = ActionClient(
            self, GripperCommand, "/gripper_controller/gripper_cmd"
        )

        # 20 Hz control & recording loop
        self.timer = self.create_timer(0.05, self.control_loop)
        self.print_instructions()

    def print_instructions(self):
        print("\n" + "=" * 55)
        print("  UR5 + Robotiq Keyboard Teleop & ACT Recorder (20 Hz)")
        print("=" * 55)
        print("  Joints (+ / -):  1/q (Pan)  2/w (Lift)  3/e (Elbow)")
        print("                   4/r (W1)   5/t (W2)    6/y (W3)")
        print("  Gripper:         g (Toggle Open/Close)")
        print("  Home Pose:       h (Move arm to ready pose)")
        print("  Recording:       SPACE (Start / Save Episode)")
        print("                   x     (Discard current episode)")
        print("  Quit:            Ctrl+C")
        print("=" * 55)
        print(f"Next episode index: {self.episode_idx} | Save dir: {self.save_dir}\n")

    def joint_cb(self, msg: JointState):
        name_to_pos = dict(zip(msg.name, msg.position))
        if all(j in name_to_pos for j in ARM_JOINTS) and GRIPPER_JOINT in name_to_pos:
            arm_q = [name_to_pos[j] for j in ARM_JOINTS]
            grip_q = [name_to_pos[GRIPPER_JOINT]]
            self.current_qpos = np.array(arm_q + grip_q, dtype=np.float32)

    def image_cb(self, msg: Image):
        cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        # Resize to 128x128 for fast laptop training
        self.latest_image = cv2.resize(cv_img, (128, 128), interpolation=cv2.INTER_AREA)

    def send_arm_cmd(self, duration_sec=0.08):
        traj = JointTrajectory()
        traj.joint_names = ARM_JOINTS
        pt = JointTrajectoryPoint()
        pt.positions = [float(x) for x in self.target_arm]
        pt.time_from_start = Duration(
            sec=int(duration_sec), nanosec=int((duration_sec % 1.0) * 1e9)
        )
        traj.points.append(pt)
        self.arm_pub.publish(traj)

    def send_gripper_cmd(self):
        if not self.gripper_client.server_is_ready():
            return
        goal = GripperCommand.Goal()
        goal.command.position = float(self.target_gripper)
        goal.command.max_effort = 50.0
        self.gripper_client.send_goal_async(goal)

    def get_key(self):
        if select.select([sys.stdin], [], [], 0.0)[0]:
            return sys.stdin.read(1)
        return None

    def control_loop(self):
        if self.current_qpos is None or self.latest_image is None:
            return

        key = self.get_key()
        step = 0.05  # radians per keypress

        if key is not None:
            key_map = {
                "1": (0, +step), "q": (0, -step),
                "2": (1, +step), "w": (1, -step),
                "3": (2, +step), "e": (2, -step),
                "4": (3, +step), "r": (3, -step),
                "5": (4, +step), "t": (4, -step),
                "6": (5, +step), "y": (5, -step),
            }
            if key in key_map:
                idx, delta = key_map[key]
                self.target_arm[idx] += delta
            elif key == "g":
                self.target_gripper = 0.8 if self.target_gripper < 0.4 else 0.0
                self.send_gripper_cmd()
                print(f"[Gripper] -> {'CLOSED (0.8)' if self.target_gripper > 0.4 else 'OPEN (0.0)'}")
            elif key == "h":
                self.target_arm = list(HOME_POSE)
                self.target_gripper = 0.0
                self.send_arm_cmd(duration_sec=1.5)
                self.send_gripper_cmd()
                print("[Arm] Moving to HOME_POSE...")
                return
            elif key == " ":
                if not self.recording:
                    self.recording = True
                    self.ep_qpos, self.ep_images, self.ep_actions = [], [], []
                    print(f"\n>>> [REC START] Recording episode_{self.episode_idx}...")
                else:
                    self.recording = False
                    self.save_episode()
            elif key == "x" and self.recording:
                self.recording = False
                self.ep_qpos, self.ep_images, self.ep_actions = [], [], []
                print("\n>>> [DISCARDED] Current episode cleared.")
            elif key == "\x03":  # Ctrl+C
                raise KeyboardInterrupt

        # Publish target arm command continuously
        self.send_arm_cmd(duration_sec=0.08)

        # Record synchronized (qpos, image, action) at 20 Hz
        if self.recording:
            action_vec = np.array(self.target_arm + [self.target_gripper], dtype=np.float32)
            self.ep_qpos.append(self.current_qpos.copy())
            self.ep_images.append(self.latest_image.copy())
            self.ep_actions.append(action_vec)
            if len(self.ep_actions) % 20 == 0:
                print(f"    Recorded {len(self.ep_actions)} steps ({len(self.ep_actions)/20.0:.1f}s)...")

    def save_episode(self):
        if len(self.ep_actions) < 10:
            print(">>> Episode too short (<10 steps), discarded.")
            return
        out_path = os.path.join(self.save_dir, f"episode_{self.episode_idx}.npz")
        np.savez_compressed(
            out_path,
            qpos=np.array(self.ep_qpos, dtype=np.float32),       # (T, 7)
            images=np.array(self.ep_images, dtype=np.uint8),     # (T, 128, 128, 3)
            actions=np.array(self.ep_actions, dtype=np.float32), # (T, 7)
        )
        print(f">>> [SAVED] {out_path} | Total steps: {len(self.ep_actions)}")
        self.episode_idx += 1


def main():
    old_settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = TeleopRecorder()
    try:
        tty.setcbreak(sys.stdin.fileno())
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()