import math
import rclpy
from youbot_control.color_reader.camera_acquisition import (
    CameraAcquisition
)
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray, Float64
from sensor_msgs.msg import JointState


class YoubotDriver:

    def init(self, webots_node, properties):

        self.robot = webots_node.robot
        self.timestep = int(self.robot.getBasicTimeStep())
        
        # Camera configuration
        self.camera = self.robot.getDevice("color_camera")
        self.camera_capture_saved = self.camera is None
        self.camera_acquisition = None

        # Only robot1 has a camera.
        if self.camera is not None:
            self.camera.enable(self.timestep)
            self.camera_acquisition = CameraAcquisition(self.camera)
            print("[Camera] Initialized successfully", flush=True)

        # =====================================
        # TEMPORARY SUPERVISOR DIAGNOSTICS
        # =====================================

        print("\n===== SUPERVISOR TEST =====", flush=True)
        print("Robot class:", type(self.robot), flush=True)

        for method in ['getSupervisor', 'getSelf', 'getFromDef']:
            print(
                method,
                callable(getattr(self.robot, method, None)),
                flush=True
            )

        try:
            print(
                "Supervisor enabled:",
                self.robot.getSupervisor(),
                flush=True
            )

            if callable(getattr(self.robot, 'getSelf', None)):
                robot_node = self.robot.getSelf()

                print("Robot node:", robot_node, flush=True)

                if robot_node is not None:
                    print(
                        "Robot position:",
                        robot_node.getPosition(),
                        flush=True
                    )

                    print(
                        "Robot orientation:",
                        robot_node.getOrientation(),
                        flush=True
                    )

                    print(
                        "getFromProtoDef available:",
                        callable(getattr(
                            robot_node,
                            'getFromProtoDef',
                            None
                        )),
                        flush=True
                    )

        except Exception as error:
            print("Supervisor error:", error, flush=True)

        print("===========================\n", flush=True)

        # ARM NODE DIAGNOSTICS

        print("\n===== ARM NODE TEST =====", flush=True)

        try:
            base_node = self.robot.getSelf()
            arm_node = base_node.getFromProtoDef("ARM")

            print("ARM node:", arm_node, flush=True)

            if arm_node is not None:

                print(
                    "ARM type:",
                    arm_node.getTypeName(),
                    flush=True
                )

                print(
                    "ARM position:",
                    arm_node.getPosition(),
                    flush=True
                )

                print(
                    "ARM relative pose:",
                    arm_node.getPose(base_node),
                    flush=True
                )

                for method in [
                    "getField",
                    "getBaseNodeField",
                    "getProto"
                ]:
                    print(
                        method,
                        callable(getattr(
                            arm_node, method, None
                        )),
                        flush=True
                    )

                children = arm_node.getField("children")

                if children is not None:

                    count = children.getCount()

                    print(
                        "ARM children count:",
                        count,
                        flush=True
                    )

                    for i in range(count):
                        child = children.getMFNode(i)

                        if child is not None:
                            print(
                                "Child", i,
                                child.getTypeName(),
                                flush=True
                            )

                else:
                    print("ARM children unavailable", flush=True)

        except Exception as error:
            print("ARM access error:", error, flush=True)

        print("=========================\n", flush=True)

        # ARM CHAIN DIAGNOSTICS

        print("\n===== ARM CHAIN TEST =====", flush=True)

        try:
            base = self.robot.getSelf()
            current = base.getFromProtoDef("ARM")

            if current is None:
                raise RuntimeError("ARM node not found")

            for joint_index in range(1, 6):

                children = current.getField("children")

                if children is None:
                    raise RuntimeError("Children unavailable")

                hinge = None

                for i in range(children.getCount()):

                    child = children.getMFNode(i)

                    if child is not None:
                        if child.getTypeName() == "HingeJoint":
                            hinge = child
                            break

                if hinge is None:
                    raise RuntimeError(
                        f"Joint {joint_index} not found"
                    )

                endpoint = hinge.getField("endPoint")

                if endpoint is None:
                    raise RuntimeError("endPoint unavailable")

                current = endpoint.getSFNode()

                if current is None:
                    raise RuntimeError("Empty endPoint")

                pose = current.getPose(base)

                position = [
                    pose[3],
                    pose[7],
                    pose[11]
                ]

                print(
                    f"Joint {joint_index} position:",
                    position,
                    flush=True
                )

            print("All five arm joints accessed.", flush=True)

            children = current.getField("children")

            fingers = {}

            for i in range(children.getCount()):

                child = children.getMFNode(i)

                if child is None:
                    continue

                if child.getTypeName() != "SliderJoint":
                    continue

                endpoint = child.getField("endPoint")

                if endpoint is None:
                    continue

                finger = endpoint.getSFNode()

                if finger is None:
                    continue

                name_field = finger.getField("name")

                if name_field is None:
                    continue

                name = name_field.getSFString()

                pose = finger.getPose(base)

                position = [
                    pose[3],
                    pose[7],
                    pose[11]
                ]

                fingers[name] = position

                print(
                    name,
                    "position:",
                    position,
                    flush=True
                )

            left = fingers.get("finger::left")
            right = fingers.get("finger::right")

            if left is not None and right is not None:

                midpoint = [
                    (left[i] + right[i]) / 2
                    for i in range(3)
                ]

                print(
                    "Finger midpoint:",
                    midpoint,
                    flush=True
                )

            else:
                print("Both fingers not found", flush=True)

        except Exception as error:
            print("Arm chain error:", error, flush=True)

        print("==========================\n", flush=True)




        # =====================================
        # 1. MOBILE BASE CONFIGURATION
        # =====================================

        self.r = 0.05
        self.L = 0.386
        self.max_speed = 14.81

        self.wheels = [
            self.robot.getDevice(f'wheel{i}')
            for i in range(1, 5)
        ]

        for wheel in self.wheels:
            wheel.setPosition(float('inf'))
            wheel.setVelocity(0.0)

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0

        self.last_command = self.robot.getTime()

        # =====================================
        # 2. ARM CONFIGURATION
        # =====================================

        self.arm_names = [
            'arm1',
            'arm2',
            'arm3',
            'arm4',
            'arm5'
        ]

        self.arm_limits = [
            (-2.9496, 2.9496),
            (-1.13446, 1.5708),
            (-2.63545, 2.54818),
            (-1.78024, 1.78024),
            (-2.92343, 2.92343)
        ]

        self.arm_motors = [
            self.robot.getDevice(name)
            for name in self.arm_names
        ]

        self.arm_sensors = [
            self.robot.getDevice(name + 'sensor')
            for name in self.arm_names
        ]

        for motor in self.arm_motors:
            motor.setVelocity(0.3)

        for sensor in self.arm_sensors:
            sensor.enable(self.timestep)

        self.arm_targets = None

        self.last_joint_publish = self.robot.getTime()
        self.joint_publish_period = 0.1
        # =====================================
        # GRIPPER CONFIGURATION
        # =====================================
        self.gripper_names =[
            'finger::left',
            'finger::right'
        ]
        self.gripper_motors = [
            self.robot.getDevice(name)
            for name in self.gripper_names
        ]
        self.gripper_sensors =[
            self.robot.getDevice(name+'sensor')
            for name in self.gripper_names
        ]
        self.gripper_min = 0.0
        self.gripper_max = 0.05
        
        for motor in self.gripper_motors:
            motor.setVelocity(
                min(0.02, motor.getMaxVelocity())
            )
        for sensor in self.gripper_sensors:
            sensor.enable(self.timestep)
        # Limit available force while preserving position control.
        self.gripper_force_limit = 5.0
        # Robot 2 squeezes harder so the cube cannot turn in its fingers.
        if self.robot.getName() == 'robot2':
            self.gripper_force_limit = min(
                10.0, *(m.getMaxForce() for m in self.gripper_motors)
            )

        for motor in self.gripper_motors:

            motor.setAvailableForce(
                min(
                    self.gripper_force_limit,
                    motor.getMaxForce()
                )
            )

        # Verify available force for both gripper motors.
        force_limit_ok = True

        for name, motor in zip(
            self.gripper_names,
            self.gripper_motors,
            strict=True
        ):

            actual_limit = float(
                motor.getAvailableForce()
            )

            motor_limit_ok = math.isclose(
                actual_limit,
                self.gripper_force_limit,
                rel_tol=0.0,
                abs_tol=1e-6
            )

            status = "PASS" if motor_limit_ok else "FAIL"

            print(
                f"[Gripper Force Limit] {name}: "
                f"requested={self.gripper_force_limit:.6f} N, "
                f"available={actual_limit:.6f} N "
                f"[{status}]",
                flush=True
            )

            force_limit_ok = (
                force_limit_ok and motor_limit_ok
            )

        if not force_limit_ok:
            raise RuntimeError(
                "Gripper motor force limit verification failed"
            )

        print(
            "[Gripper Force Limit] Both motors verified",
            flush=True
        )

        self.gripper_target = None
        # =====================================
        # 3. ROS 2 CONFIGURATION
        # =====================================

        if not rclpy.ok():
            rclpy.init(args=None)

        name = self.robot.getName()

        self.node = rclpy.create_node(
            'youbot_motion_controller',
            namespace=f'/{name}'
        )
        ns = self.ns = f'/{name}'

        self.subscription = self.node.create_subscription(
            Twist,
            f'{ns}/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.arm_subscription = self.node.create_subscription(
            Float64MultiArray,
            f'{ns}/arm_cmd',
            self.arm_callback,
            10
        )

        self.joint_publisher = self.node.create_publisher(
            JointState,
            f'{ns}/joint_states',
            10
        )
        self.gripper_subscription = (
            self.node.create_subscription(
                Float64,
                f'{ns}/gripper_cmd',
                self.gripper_callback,
                10
            )
        )
        
        self.init_fk_validation()
        self.init_tcp_validation()
        self.init_gripper_force_feedback()

        # Base pose feedback for simulation navigation.
        self.base_pose_node = (
            self.robot.getSelf()
            if self.robot.getSupervisor()
            else None
        )

        self.base_pose_publisher = self.node.create_publisher(
            Float64MultiArray,
            f'{ns}/base_pose',
            10
        )

        self.last_base_pose_publish = -1.0
        self.base_pose_period = 0.1

        self.gripper_publisher = (
           self.node.create_publisher(
                JointState,
                f'{ns}/gripper_states',
                10
            )
        )

        self.node.get_logger().info(
            'YouBot mobile base and arm controller ready'
        )

    # =========================================
    # 4. MOBILE BASE CALLBACK
    # =========================================

    def cmd_vel_callback(self, msg):

        self.vx = msg.linear.x
        self.vy = msg.linear.y
        self.wz = msg.angular.z

        self.last_command = self.robot.getTime()

    # =========================================
    # 5. ARM COMMAND CALLBACK
    # =========================================

    def arm_callback(self, msg):

        if len(msg.data) != 5:

            self.node.get_logger().warning(
                'Arm command must contain exactly 5 angles'
            )

            return

        for i, angle in enumerate(msg.data):

            lower, upper = self.arm_limits[i]

            if not math.isfinite(angle) or not (
                lower <= angle <= upper
            ):

                self.node.get_logger().warning(
                    f'Invalid target for {self.arm_names[i]}: '
                    f'{angle}'
                )

                return

        self.arm_targets = list(msg.data)

        self.node.get_logger().info(
            f'Arm targets: {self.arm_targets}'
        )
    def gripper_callback(self,msg):
        opening = msg.data
        if not math.isfinite(opening) or not (
            self.gripper_min <= opening
            <=  self.gripper_max
        ):
            self.node.get_logger().warning(
                f'Invalid gripper opening: {opening}'
            )
            return 
        self.gripper_target = opening
        self.node.get_logger().info(
            f'Gripper target: {opening:.6f}m'
        )
    # =========================================
    # 6. MOBILE BASE UPDATE
    # =========================================

    def update_mobile_base(self):

        if self.robot.getTime() - self.last_command > 0.5:

            self.vx = 0.0
            self.vy = 0.0
            self.wz = 0.0

        vx = self.vx
        vy = self.vy
        wz = self.wz

        speeds = [
            (vx + vy + self.L * wz) / self.r,
            (vx - vy - self.L * wz) / self.r,
            (vx - vy + self.L * wz) / self.r,
            (vx + vy - self.L * wz) / self.r
        ]

        peak = max(abs(s) for s in speeds)

        if peak > self.max_speed:

            scale = self.max_speed / peak
            speeds = [s * scale for s in speeds]

        for wheel, speed in zip(self.wheels, speeds):

            wheel.setVelocity(speed)

    # =========================================
    # 7. ARM UPDATE
    # =========================================

    def update_arm(self):

        if self.arm_targets is None:
            return

        for motor, target in zip(
            self.arm_motors,
            self.arm_targets
        ):

            motor.setPosition(target)

    # =========================================
    # 8. JOINT FEEDBACK
    # =========================================

    def publish_joint_states(self):

        current_time = self.robot.getTime()

        if (
            current_time - self.last_joint_publish
            < self.joint_publish_period
        ):
            return

        positions = [
            sensor.getValue()
            for sensor in self.arm_sensors
        ]

        if not all(math.isfinite(p) for p in positions):
            return

        msg = JointState()

        msg.header.stamp = (
            self.node.get_clock().now().to_msg()
        )

        msg.name = self.arm_names
        msg.position = positions

        self.joint_publisher.publish(msg)

        self.last_joint_publish = current_time
    def update_gripper(self):
        if self.gripper_target is None:
            return
        finger_target = self.gripper_target / 2.0
        for motor in self.gripper_motors:
            motor.setPosition(finger_target)
    def publish_gripper_states(self):
        positions= [
            sensor.getValue()
            for sensor in self.gripper_sensors
        ]
        if not all(math.isfinite(p) for p in positions):
            return 
        msg = JointState()
        msg.header.stamp = (
            self.node.get_clock().now().to_msg()
        )
        msg.name = self.gripper_names
        msg.position = positions
        self.gripper_publisher.publish(msg)

    # =========================================
    # 9. MAIN SIMULATION LOOP
    # =========================================


    # =========================================
    # DYNAMIC FK VALIDATION
    # =========================================

    def init_fk_validation(self):

        self.fk_ready = False
        self.fk_period = 0.1
        self.last_fk_publish = self.robot.getTime()

        if not self.robot.getSupervisor():
            self.node.get_logger().warning(
                "FK validation disabled: Supervisor is FALSE"
            )
            return

        try:
            self.fk_base = self.robot.getSelf()

            current = self.fk_base.getFromProtoDef("ARM")

            if current is None:
                raise RuntimeError("ARM node not found")

            for joint_index in range(1, 6):

                children = current.getField("children")
                hinge = None

                for i in range(children.getCount()):

                    child = children.getMFNode(i)

                    if child is not None:
                        if child.getTypeName() == "HingeJoint":
                            hinge = child
                            break

                if hinge is None:
                    raise RuntimeError(
                        f"Joint {joint_index} not found"
                    )

                current = (
                    hinge.getField("endPoint").getSFNode()
                )

                if current is None:
                    raise RuntimeError("Empty endPoint")

            self.fk_arm5 = current

            children = current.getField("children")
            fingers = {}

            for i in range(children.getCount()):

                child = children.getMFNode(i)

                if child is None:
                    continue

                if child.getTypeName() != "SliderJoint":
                    continue

                finger = (
                    child.getField("endPoint").getSFNode()
                )

                if finger is None:
                    continue

                name = finger.getField("name").getSFString()

                fingers[name] = finger

            self.fk_left = fingers["finger::left"]
            self.fk_right = fingers["finger::right"]

            self.fk_publisher = self.node.create_publisher(
                Float64MultiArray,
                f'{self.ns}/fk_ground_truth',
                10
            )

            self.fk_ready = True

            self.node.get_logger().info(
                "Dynamic FK validation ready"
            )

        except Exception as error:

            self.node.get_logger().error(
                f"FK initialization failed: {error}"
            )

    def init_tcp_validation(self):

        self.tcp_ready = False
        self.tcp_period = 0.1
        self.last_tcp_publish = self.robot.getTime()

        self.tcp_pad_center = (
            0.0,
            -0.031,
            0.015
        )

        if not self.fk_ready:
            self.node.get_logger().warning(
                "TCP validation disabled: FK is not ready"
            )
            return

        try:
            self.tcp_publisher = self.node.create_publisher(
                Float64MultiArray,
                f'{self.ns}/tcp_ground_truth',
                10
            )

            self.tcp_ready = True

            self.node.get_logger().info(
                "TCP validation ready"
            )

        except Exception as error:

            self.node.get_logger().error(
                f"TCP initialization failed: {error}"
            )


    @staticmethod
    def transform_local_point(pose, point):

        x, y, z = point

        return [
            pose[0] * x
            + pose[1] * y
            + pose[2] * z
            + pose[3],

            pose[4] * x
            + pose[5] * y
            + pose[6] * z
            + pose[7],

            pose[8] * x
            + pose[9] * y
            + pose[10] * z
            + pose[11]
        ]


    def publish_fk_ground_truth(self):

        if not self.fk_ready:
            return

        current_time = self.robot.getTime()

        if current_time - self.last_fk_publish < self.fk_period:
            return

        self.last_fk_publish = current_time

        try:
            q = [
                sensor.getValue()
                for sensor in self.arm_sensors
            ]

            left = self.fk_left.getPose(self.fk_base)
            right = self.fk_right.getPose(self.fk_base)

            position = [
                (left[i] + right[i]) / 2.0
                for i in [3, 7, 11]
            ]

            pose = self.fk_arm5.getPose(self.fk_base)

            rotation = [
                pose[i]
                for i in [0, 1, 2, 4, 5, 6, 8, 9, 10]
            ]

            data = (
                [current_time]
                + q
                + position
                + rotation
            )

            if not all(math.isfinite(v) for v in data):
                return

            msg = Float64MultiArray()
            msg.data = [float(v) for v in data]

            self.fk_publisher.publish(msg)

        except Exception as error:

            self.fk_ready = False

            self.node.get_logger().error(
                f"FK publishing disabled: {error}"
            )


    def publish_tcp_ground_truth(self):

        if not self.tcp_ready:
            return

        current_time = self.robot.getTime()

        if current_time - self.last_tcp_publish < self.tcp_period:
            return

        self.last_tcp_publish = current_time

        try:
            q = [
                sensor.getValue()
                for sensor in self.arm_sensors
            ]

            left_pose = self.fk_left.getPose(
                self.fk_base
            )

            right_pose = self.fk_right.getPose(
                self.fk_base
            )

            left_center = self.transform_local_point(
                left_pose,
                self.tcp_pad_center
            )

            right_center = self.transform_local_point(
                right_pose,
                self.tcp_pad_center
            )

            position = [
                (left_center[i] + right_center[i]) / 2.0
                for i in range(3)
            ]

            pose = self.fk_arm5.getPose(
                self.fk_base
            )

            rotation = [
                pose[i]
                for i in [0, 1, 2, 4, 5, 6, 8, 9, 10]
            ]

            data = (
                [current_time]
                + q
                + position
                + rotation
            )

            if not all(math.isfinite(v) for v in data):
                return

            msg = Float64MultiArray()
            msg.data = [float(v) for v in data]

            self.tcp_publisher.publish(msg)

        except Exception as error:

            self.tcp_ready = False

            self.node.get_logger().error(
                f"TCP publishing disabled: {error}"
            )



    def init_gripper_force_feedback(self):

        self.gripper_force_ready = False

        self.gripper_force_period = 0.1

        self.last_gripper_force_publish = (
            self.robot.getTime()
        )

        try:

            for motor in self.gripper_motors:

                motor.enableForceFeedback(
                    self.timestep
                )

            self.gripper_force_publisher = (
                self.node.create_publisher(
                    JointState,
                    f'{self.ns}/gripper_forces',
                    10
                )
            )

            self.gripper_force_ready = True

            self.node.get_logger().info(
                "Gripper force feedback ready"
            )

        except Exception as error:

            self.node.get_logger().error(
                f"Force feedback initialization failed: {error}"
            )

    def read_gripper_forces(self):

        forces = [
            float(motor.getForceFeedback())
            for motor in self.gripper_motors
        ]

        if not all(math.isfinite(f) for f in forces):
            return None

        return forces

    def publish_gripper_forces(self):

        if not self.gripper_force_ready:
            return

        current_time = self.robot.getTime()

        if (
            current_time - self.last_gripper_force_publish
            < self.gripper_force_period
        ):
            return

        self.last_gripper_force_publish = current_time

        try:

            forces = self.read_gripper_forces()

            if forces is None:
                return

            positions = [
                float(sensor.getValue())
                for sensor in self.gripper_sensors
            ]

            if not all(
                math.isfinite(p) for p in positions
            ):
                return

            msg = JointState()

            msg.header.stamp = (
                self.node.get_clock().now().to_msg()
            )

            msg.name = list(self.gripper_names)

            msg.position = positions

            msg.effort = forces

            self.gripper_force_publisher.publish(msg)

        except Exception as error:

            self.gripper_force_ready = False

            self.node.get_logger().error(
                f"Force feedback publishing disabled: {error}"
            )


    def publish_base_pose(self):

        if self.base_pose_node is None:
            return

        now = self.robot.getTime()

        if now - self.last_base_pose_publish < self.base_pose_period:
            return

        position = self.base_pose_node.getPosition()

        orientation = self.base_pose_node.getOrientation()

        yaw = math.atan2(
            orientation[3],
            orientation[0]
        )

        values = [
            float(now),
            float(position[0]),
            float(position[1]),
            float(yaw)
        ]

        if not all(math.isfinite(v) for v in values):
            return

        msg = Float64MultiArray()
        msg.data = values

        self.base_pose_publisher.publish(msg)

        self.last_base_pose_publish = now

    def step(self):
        # Capture one camera image
        if not self.camera_capture_saved:

            image = self.camera_acquisition.capture_image()

            if image is not None:

                image_path = "/tmp/color_camera_test.png"

                saved = self.camera_acquisition.save_image(
                    image,
                    image_path
                )

                if saved:

                    self.camera_capture_saved = True

                    print(
                        "[Camera] OpenCV image saved successfully",
                        flush=True
                    )

                else:

                    print(
                        "[Camera] Failed to save image",
                        flush=True
                    )

            else:

                print(
                    "[Camera] Image unavailable",
                    flush=True
                )

        rclpy.spin_once(
            self.node,
            timeout_sec=0
        )

        self.update_mobile_base()
        self.update_arm()
        self.update_gripper()

        self.publish_joint_states()
        self.publish_gripper_states()
        self.publish_fk_ground_truth()
        self.publish_tcp_ground_truth()
        self.publish_gripper_forces()
        self.publish_base_pose()