#!/usr/bin/env python3
from enum import Enum
import itertools
import math

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import Pose, PoseArray, PoseStamped, Quaternion
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from std_msgs.msg import Empty
from tf2_ros import Buffer, TransformException, TransformListener


class MissionState(Enum):
    EXPLORATION = 1              # 1. Felfedezés
    RESOLVE_UNKNOWN_PILLARS = 2  # 2. Ismeretlen színű oszlopok azonosítása
    PATH_PLANNING = 3            # 3. Pályatervezés
    PATH_EXECUTION = 4           # 4. Pályateljesítés
    FINISHED = 5                 # 5. Program vége


def yaw_from_quaternion(q: Quaternion) -> float:
    """Kvaternióból kiszámítja a Z tengely körüli elfordulást (yaw, radiánban)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Quaternion:
    """Yaw szögből (radián) kvaterniót képez."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def euclidean_dist(p1: Pose, p2: Pose) -> float:
    """Két Pose közötti 2D euklideszi távolság."""
    return math.hypot(p1.position.x - p2.position.x, p1.position.y - p2.position.y)


class MissionController(Node):
    def __init__(self):
        super().__init__('Mission_controller')

        # Állapotgép és ellenőrző változók
        self.state = MissionState.EXPLORATION
        self.exploration_done = False
        self.all_pillars_identified = False  # Ellenőrző változó: True, ha az unknown lista kiürült

        # Oszlopok és kapuk tárolása
        self.unknown_pillars = []
        self.unknown_received = False
        self.known_pillars = {'red': [], 'green': [], 'gray': []}
        self.latest_gates_msg = None

        # Navigációs állapotváltozók
        self.planned_waypoints = []
        self.current_gate_index = 0
        self.goal_sent = False
        self.inspect_in_progress = False
        self.current_inspect_goal_handle = None
        self.current_target_pillar = None

        # Geometriai paraméterek
        self.gate_traversal_offset = 0.5
        self.pillar_inspect_distance = 0.90  # Biztonságos távolság a kamera számára (< 2.2 m)

        # TF2 a robot aktuális térképi pozíciójának lekéréséhez
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # QoS a /gates és /pillars/* topicokhoz (TRANSIENT_LOCAL)
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        # Subscriberek
        self.exploration_sub = self.create_subscription(
            Empty,
            '/exploration_complete',
            self.exploration_callback,
            latched_qos
        )
        self.gates_sub = self.create_subscription(
            PoseArray,
            '/gates',
            self.gates_callback,
            latched_qos
        )
        self.unknown_pillars_sub = self.create_subscription(
            PoseArray,
            '/pillars/unknown',
            self.unknown_pillars_callback,
            latched_qos
        )
        self.red_pillars_sub = self.create_subscription(
            PoseArray,
            '/pillars/red',
            lambda msg: self.known_pillars_callback('red', msg),
            latched_qos
        )
        self.green_pillars_sub = self.create_subscription(
            PoseArray,
            '/pillars/green',
            lambda msg: self.known_pillars_callback('green', msg),
            latched_qos
        )
        self.gray_pillars_sub = self.create_subscription(
            PoseArray,
            '/pillars/gray',
            lambda msg: self.known_pillars_callback('gray', msg),
            latched_qos
        )

        # Nav2 akciókliensek
        self.nav_to_pose_client = ActionClient(
            self,
            NavigateToPose,
            'navigate_to_pose'
        )
        self.nav_through_poses_client = ActionClient(
            self,
            NavigateThroughPoses,
            'navigate_through_poses'
        )

        # Állapotgép kiértékelése 2 Hz-cel (0.5 mp)
        self.timer = self.create_timer(0.5, self.state_machine_loop)
        self.get_logger().info('Mission_controller elindult -> Allapot: FELFEDEZES')

    def exploration_callback(self, msg: Empty):
        if not self.exploration_done:
            self.exploration_done = True
            self.get_logger().info('Jelzes erkezett: a terkep felfedezese befejezodott!')

    def known_pillars_callback(self, color: str, msg: PoseArray):
        if msg.header.frame_id and msg.header.frame_id != 'map':
            return
        self.known_pillars[color] = list(msg.poses)

    def unknown_pillars_callback(self, msg: PoseArray):
        if msg.header.frame_id and msg.header.frame_id != 'map':
            return

        self.unknown_received = True
        self.unknown_pillars = list(msg.poses)

        # Ellenőrző változó frissítése: True, ha minden oszlop megkapta a színét
        if len(self.unknown_pillars) == 0:
            if not self.all_pillars_identified:
                self.all_pillars_identified = True
                self.get_logger().info('Minden oszlop szine azonositva (unknown lista ures)!')
        else:
            self.all_pillars_identified = False

        # Ha épp egy konkrét ismeretlen oszlophoz megyünk, és az közben eltűnt az unknown listáról
        # (megkapta a színét), megszakítjuk a megközelítést, hogy rögtön a következőre menjünk
        if (self.state == MissionState.RESOLVE_UNKNOWN_PILLARS
                and self.inspect_in_progress
                and self.current_target_pillar is not None):
            still_unknown = any(
                euclidean_dist(p, self.current_target_pillar) < 0.25
                for p in self.unknown_pillars
            )
            if not still_unknown and self.current_inspect_goal_handle is not None:
                self.get_logger().info('Celba vett oszlop szine felismerve, navigacio megszakitasa!')
                self.current_inspect_goal_handle.cancel_goal_async()
                self.inspect_in_progress = False
                self.current_target_pillar = None

    def gates_callback(self, msg: PoseArray):
        if msg.header.frame_id and msg.header.frame_id != 'map':
            return

        # Felfedezés és oszlopazonosítás közben folyamatosan frissítjük a legújabb kapulistát
        if self.state in (MissionState.EXPLORATION, MissionState.RESOLVE_UNKNOWN_PILLARS, MissionState.PATH_PLANNING):
            self.latest_gates_msg = msg

    def get_robot_pose(self):
        """Lekéri a robot aktuális pozícióját a 'map' koordinátarendszerben."""
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
            pose = Pose()
            pose.position.x = tf.transform.translation.x
            pose.position.y = tf.transform.translation.y
            pose.position.z = tf.transform.translation.z
            pose.orientation = tf.transform.rotation
            return pose
        except TransformException:
            return None

    def _compute_inspection_goal(self, robot_pose: Pose, pillar_pose: Pose) -> PoseStamped:
        """
        Kiszámít egy megfigyelési pózt a 'pillar_pose' előtt 'pillar_inspect_distance'
        távolságra, a robot kamerájával pontosan az oszlop felé fordítva.
        """
        dx = pillar_pose.position.x - robot_pose.position.x
        dy = pillar_pose.position.y - robot_pose.position.y
        angle_to_pillar = math.atan2(dy, dx)
        dist = math.hypot(dx, dy)

        goal_ps = PoseStamped()
        goal_ps.header.frame_id = 'map'
        goal_ps.header.stamp = self.get_clock().now().to_msg()

        if dist > self.pillar_inspect_distance:
            goal_ps.pose.position.x = pillar_pose.position.x - self.pillar_inspect_distance * math.cos(angle_to_pillar)
            goal_ps.pose.position.y = pillar_pose.position.y - self.pillar_inspect_distance * math.sin(angle_to_pillar)
        else:
            # Már közel van, csak helyben az oszlop felé fordul
            goal_ps.pose.position.x = robot_pose.position.x
            goal_ps.pose.position.y = robot_pose.position.y

        goal_ps.pose.orientation = quaternion_from_yaw(angle_to_pillar)
        return goal_ps

    def send_inspect_pillar_goal(self, pillar_pose: Pose):
        if not self.nav_to_pose_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('A NavigateToPose akcioszerver meg nem elerheto...')
            return

        robot_pose = self.get_robot_pose()
        if robot_pose is None:
            self.get_logger().warn('Nem sikerult lekerdezni a robot map poziciojat (TF)!')
            return

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = self._compute_inspection_goal(robot_pose, pillar_pose)

        self.current_target_pillar = pillar_pose
        self.inspect_in_progress = True

        self.get_logger().info(
            f'Ismeretlen oszlop megkozelitese: ({pillar_pose.position.x:.2f}, {pillar_pose.position.y:.2f})'
        )
        send_future = self.nav_to_pose_client.send_goal_async(goal_msg)
        send_future.add_done_callback(self.inspect_goal_response_callback)

    def inspect_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn('Az oszlop-megkozelitesi cel elutasitva.')
            self.inspect_in_progress = False
            self.current_target_pillar = None
            return

        self.current_inspect_goal_handle = goal_handle
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.inspect_result_callback)

    def inspect_result_callback(self, future):
        self.inspect_in_progress = False
        self.current_inspect_goal_handle = None
        self.current_target_pillar = None

    def _build_directed_gate_poses(self, gate_pose: Pose, reverse_direction: bool) -> tuple:
        """
        Létrehoz egy (belépési, középső, kilépési) Pose hármast a kapu orientációja alapján,
        figyelembe véve az áthaladási irányt (előre vagy ellenkező irányból).
        """
        base_yaw = yaw_from_quaternion(gate_pose.orientation)
        travel_yaw = base_yaw + math.pi if reverse_direction else base_yaw
        q_travel = quaternion_from_yaw(travel_yaw)

        dx = self.gate_traversal_offset * math.cos(travel_yaw)
        dy = self.gate_traversal_offset * math.sin(travel_yaw)

        entry_pose = Pose()
        entry_pose.position.x = gate_pose.position.x - dx
        entry_pose.position.y = gate_pose.position.y - dy
        entry_pose.position.z = gate_pose.position.z
        entry_pose.orientation = q_travel

        center_pose = Pose()
        center_pose.position.x = gate_pose.position.x
        center_pose.position.y = gate_pose.position.y
        center_pose.position.z = gate_pose.position.z
        center_pose.orientation = q_travel

        exit_pose = Pose()
        exit_pose.position.x = gate_pose.position.x + dx
        exit_pose.position.y = gate_pose.position.y + dy
        exit_pose.position.z = gate_pose.position.z
        exit_pose.orientation = q_travel

        return entry_pose, center_pose, exit_pose

    def plan_path(self) -> list:
        """
        A gate_finder PoseArray struktúrája alapján:
        - poses[0]: START kapu (red) -> fix első
        - poses[1:-1]: köztes kapuk (gray) -> legrövidebb bejárási sorrend + irányoptimalizálás
        - poses[-1]: CÉL kapu (green) -> fix utolsó
        """
        if self.latest_gates_msg is None or len(self.latest_gates_msg.poses) < 2:
            count = 0 if self.latest_gates_msg is None else len(self.latest_gates_msg.poses)
            self.get_logger().error(
                f'HIBA: Ervenytelen kapulista a /gates topic-on (kapuk szama: {count}, minimum 2 szukseges)!'
            )
            return []

        all_poses = list(self.latest_gates_msg.poses)
        start_pose = all_poses[0]
        gray_gates = all_poses[1:-1]
        end_pose = all_poses[-1]

        best_total_dist = float('inf')
        best_sequence = []

        for perm in itertools.permutations(gray_gates):
            ordered_gates = (
                [(start_pose, 'START (red)')]
                + [(g, f'gray_{i + 1}') for i, g in enumerate(perm)]
                + [(end_pose, 'CEL (green)')]
            )

            for directions in itertools.product([False, True], repeat=len(ordered_gates)):
                directed_triples = [
                    self._build_directed_gate_poses(pose, rev_dir)
                    for (pose, _), rev_dir in zip(ordered_gates, directions)
                ]

                total_dist = sum(
                    euclidean_dist(directed_triples[i][2], directed_triples[i + 1][0])
                    for i in range(len(directed_triples) - 1)
                )

                if total_dist < best_total_dist:
                    best_total_dist = total_dist
                    best_sequence = list(zip(ordered_gates, directions, directed_triples))

        gate_segments = []
        now = self.get_clock().now().to_msg()

        self.get_logger().info(
            f'Optimalis utvonal megtalalva (becsult tavolsag: {best_total_dist:.2f} m):'
        )

        for (raw_pose, label), rev_dir, (entry_p, center_p, exit_p) in best_sequence:
            dir_str = 'forditott (-)' if rev_dir else 'eredeti (+)'
            self.get_logger().info(
                f'  -> Kapu [{label}] | irany: {dir_str} | '
                f'kozeppont: ({raw_pose.position.x:.2f}, {raw_pose.position.y:.2f})'
            )

            segment = []
            for sub_pose in (entry_p, center_p, exit_p):
                ps = PoseStamped()
                ps.header.frame_id = 'map'
                ps.header.stamp = now
                ps.pose = sub_pose
                segment.append(ps)
            gate_segments.append((label, segment))

        return gate_segments

    def send_navigation_goal(self, label: str, waypoints: list):
        if not self.nav_through_poses_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('A NavigateThroughPoses akcioszerver nem elerheto!')
            return

        now = self.get_clock().now().to_msg()
        for ps in waypoints:
            ps.header.stamp = now

        goal_msg = NavigateThroughPoses.Goal()
        goal_msg.poses = waypoints

        self.get_logger().info(
            f'Kapu kuldese a NAV2-nek ({self.current_gate_index + 1}/{len(self.planned_waypoints)}): '
            f'[{label}] ({len(waypoints)} utpont)...'
        )
        send_goal_future = self.nav_through_poses_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)
        self.goal_sent = True

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('A NAV2 elutasitotta a kapu-utvonaltervet!')
            self.state = MissionState.FINISHED
            return

        self.get_logger().info('NAV2 elfogadta a kapu celpontjait, vegrehajtas folyamatban...')
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        label, _ = self.planned_waypoints[self.current_gate_index]
        self.current_gate_index += 1
        self.get_logger().info(
            f'Kapu teljesitve ({self.current_gate_index}/{len(self.planned_waypoints)}): [{label}]'
        )
        self.goal_sent = False
        if self.current_gate_index >= len(self.planned_waypoints):
            self.get_logger().info('Minden kapun sikeresen athaladt a robot!')
            self.state = MissionState.FINISHED

    def state_machine_loop(self):
        # 1. ÁLLAPOT: FELFEDEZÉS
        if self.state == MissionState.EXPLORATION:
            if self.exploration_done:
                if self.unknown_received and len(self.unknown_pillars) == 0:
                    self.all_pillars_identified = True
                    self.get_logger().info('Allapotvaltas: FELFEDEZES -> PALYATERVEZES (nincs ismeretlen oszlop)')
                    self.state = MissionState.PATH_PLANNING
                else:
                    self.get_logger().info(
                        f'Allapotvaltas: FELFEDEZES -> ISMERETLEN OSZLOPOK AZONOSITASA '
                        f'({len(self.unknown_pillars)} db ismeretlen)'
                    )
                    self.state = MissionState.RESOLVE_UNKNOWN_PILLARS

        # 2. KÖZTES ÁLLAPOT: ISMERETLEN OSZLOPOK AZONOSÍTÁSA
        elif self.state == MissionState.RESOLVE_UNKNOWN_PILLARS:
            # Ha az ellenőrző változó True (az unknown lista üressé vált), lépünk a tervezésre
            if self.all_pillars_identified:
                self.get_logger().info('Allapotvaltas: ISMERETLEN OSZLOPOK AZONOSITVA -> PALYATERVEZES')
                self.state = MissionState.PATH_PLANNING
                return

            # Ha épp nem navigálunk egy oszlophoz, kiválasztjuk a legközelebbit
            if not self.inspect_in_progress and self.unknown_pillars:
                robot_pose = self.get_robot_pose()
                if robot_pose is not None:
                    nearest_pillar = min(
                        self.unknown_pillars,
                        key=lambda p: euclidean_dist(robot_pose, p)
                    )
                    self.send_inspect_pillar_goal(nearest_pillar)

        # 3. ÁLLAPOT: PÁLYATERVEZÉS
        elif self.state == MissionState.PATH_PLANNING:
            self.planned_waypoints = self.plan_path()
            self.current_gate_index = 0
            if not self.planned_waypoints:
                self.get_logger().error('Palyatervezes sikertelen, kuldetes leallitasa.')
                self.state = MissionState.FINISHED
                return

            self.get_logger().info('Allapotvaltas: PALYATERVEZES -> PALYATELJESITES')
            self.state = MissionState.PATH_EXECUTION

        # 4. ÁLLAPOT: PÁLYATELJESÍTÉS
        elif self.state == MissionState.PATH_EXECUTION:
            if not self.goal_sent and self.current_gate_index < len(self.planned_waypoints):
                label, segment = self.planned_waypoints[self.current_gate_index]
                self.send_navigation_goal(label, segment)

        # 5. ÁLLAPOT: PROGRAM VÉGE
        elif self.state == MissionState.FINISHED:
            self.get_logger().info('Allapot: PROGRAM VEGE. Kuldetes lezarva.')
            self.timer.cancel()


def main(args=None):
    rclpy.init(args=args)
    node = MissionController()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()