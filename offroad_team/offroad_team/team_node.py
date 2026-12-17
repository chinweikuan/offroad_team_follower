"""ROS node around the team script (ADR 0012).

Steps the episode every 0.1 s of simulated time, from /clock: when the simulation runs
ahead, several steps are taken at once, so the team's time always equals the simulated
time since the start. With wait_for_start, the start is the episode monitor's, on
/episode/status: the simulation runs over 20 times faster than real time, so the other
nodes take minutes of simulated time to be ready, and the people stand still until they
are (ADR 0013). Without it, the start is the node's first clock message.

Reads the robot's position from TF (odom -> base_footprint), for picking the people of
an event; without it, events of members wait. Publishes:

    /team/ground_truth  offroad_msgs/PersonArray, every step: positions on the ground,
                        in odom, and what each person is doing
    /team/event         offroad_msgs/TeamEvent, latched, whenever the event changes
    /team/markers       visualization_msgs/MarkerArray, for RViz and Foxglove

With gazebo true, the node spawns a cylinder without collision for each person at the
start and moves it every step with Gazebo's set_pose service, through ros_gz_bridge.
The terrain camera sees the cylinders, as a real robot's sensors see people. A step's
moves are skipped while the previous ones are still pending.

In lockstep (ADR 0024) the coordinator's ticks replace /clock: on 'people', at every
0.1 s, the node publishes the people where they are; on 'move_people', half a step
earlier, it takes the team's next step and moves the cylinders there, and reports once
Gazebo has answered every move, so the camera's next frame shows the people where the
next 'people' tick says they are. It is ready once the cylinders are spawned.
"""

import math

import rclpy
from geometry_msgs.msg import Pose
from nav_msgs.msg import Odometry
from offroad_lockstep.participant import Participant, lockstep
from offroad_msgs.msg import EpisodeStatus, Person, PersonArray, TeamEvent
from offroad_worlds.dem import DEFAULT, DemTerrain
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose, SpawnEntity
from rosgraph_msgs.msg import Clock
from std_msgs.msg import ColorRGBA
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from offroad_team.episode import make_episode
from offroad_team.team import DT, LEADER_ID
from offroad_team.trail import Trail

RADIUS = 0.25  # m, as the detector's people (ADR 0009)
HEIGHT = 1.7  # m
LEADER_COLOR = (1.0, 0.5, 0.0)
MEMBER_COLOR = (0.1, 0.4, 0.9)

CYLINDER_SDF = """<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{name}">
    <static>true</static>
    <link name="body">
      <visual name="visual">
        <geometry><cylinder><radius>{radius}</radius><length>{height}</length></cylinder></geometry>
        <material>
          <ambient>{r} {g} {b} 1</ambient>
          <diffuse>{r} {g} {b} 1</diffuse>
        </material>
      </visual>
    </link>
  </model>
</sdf>"""


class TeamNode(Node):
    def __init__(self):
        super().__init__('team')
        self.scenario = self.declare_parameter('scenario', 'S1').value
        self.seed = self.declare_parameter('seed', 100_000).value
        terrain_name = self.declare_parameter('terrain', DEFAULT).value
        self.world = self.declare_parameter('world', 'terrain').value
        self.world_frame = self.declare_parameter('world_frame', 'odom').value
        self.robot_frame = self.declare_parameter('robot_frame', 'base_footprint').value
        self.gazebo = self.declare_parameter('gazebo', True).value
        self.wait_for_start = self.declare_parameter('wait_for_start', False).value

        # Team scripts need a trail line, which only DEM terrains have.
        self.terrain = DemTerrain(terrain_name)
        trail = Trail(self.terrain.trail)
        self.episode = make_episode(trail, self.scenario, self.seed)
        self.start = None  # simulated time when the team's time is 0
        self.spawn_requested = False
        self.last_publish = -math.inf  # simulated time, while standing before the start
        self.last_event = None

        self.tf_buffer = Buffer()
        # In lockstep the robot comes from the odometry (on_odom) instead.
        self.tf_listener = None if lockstep(self) else TransformListener(self.tf_buffer, self)
        self.people_pub = self.create_publisher(PersonArray, '/team/ground_truth', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.event_pub = self.create_publisher(TeamEvent, '/team/event', latched)
        self.marker_pub = self.create_publisher(MarkerArray, '/team/markers', 10)
        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        if self.wait_for_start:
            self.create_subscription(EpisodeStatus, '/episode/status', self.on_status, latched)

        self.spawned = 0
        self.pending = 0
        if self.gazebo:
            self.spawn_client = self.create_client(SpawnEntity, f'/world/{self.world}/create')
            self.pose_client = self.create_client(SetEntityPose, f'/world/{self.world}/set_pose')
        self.lockstep = Participant(self, ready=not self.gazebo) if lockstep(self) else None
        self.reporting = False  # a move tick waits for Gazebo's answers
        if self.lockstep:
            # The robot from the odometry of the step, which the ticks wait for, not from
            # the latest transform to arrive: that was now and then the step before's
            # (2026-12-17). Both come from Gazebo's odometry publisher.
            self.odom_xy = None
            self.create_subscription(Odometry, '/odom', self.on_odom, 10)
            self.lockstep.needs_odometry()
            self.lockstep.on('people', self.on_people_tick)
            self.lockstep.on('move_people', self.on_move_tick)
            self.lockstep.output(self.people_pub, self.event_pub)
            self.lockstep.start()
        start = self.episode.robot_start
        self.get_logger().info(
            f'{self.scenario}, seed {self.seed}, terrain {terrain_name}; robot start '
            f'x={start.x:.2f} y={start.y:.2f} yaw={start.yaw:.3f}; gazebo {self.gazebo}')

    def on_status(self, msg: EpisodeStatus):
        if self.start is None and msg.status != EpisodeStatus.STATUS_WAITING:
            self.start = msg.start_time
            self.get_logger().info(f'episode started at {self.start:.1f} s')

    def on_clock(self, msg: Clock):
        now = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.gazebo and not self.spawn_requested:
            self.spawn_requested = True
            self.spawn()
        if self.start is None and not self.wait_for_start:
            self.start = now
        if self.lockstep:
            return
        if self.start is None or now < self.start:
            # Standing at the start: publish the positions every step's worth of time.
            if now >= self.last_publish + DT - 1e-6:
                self.last_publish = now
                self.publish(msg.clock)
                if self.gazebo:
                    self.move()
            return
        team = self.episode.team
        due = math.floor((now - self.start) / DT + 1e-6)
        if team.steps >= due:
            return
        robot = self.robot_xy()
        while team.steps < due:
            self.episode.step(robot)
        self.publish(msg.clock)
        if self.gazebo:
            self.move()

    # Lockstep.

    def tick_time(self) -> float:
        return Time.from_msg(self.lockstep.stamp).nanoseconds * 1e-9

    def on_people_tick(self):
        self.publish(self.lockstep.stamp)

    def on_move_tick(self):
        """The team's step for the next 'people' tick, half a step away; False while
        Gazebo has moves to answer."""
        target = self.tick_time() + 0.05
        if self.start is None or target < self.start - 1e-6:
            return True
        team = self.episode.team
        due = math.floor((target - self.start) / DT + 1e-6)
        if team.steps >= due:
            return True
        robot = self.robot_xy()
        while team.steps < due:
            self.episode.step(robot)
        if self.gazebo:
            self.move()
        self.reporting = self.pending > 0
        return not self.reporting

    def on_odom(self, msg: Odometry):
        self.odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.lockstep.saw_odometry(msg.header.stamp)

    def robot_xy(self):
        try:
            if self.lockstep:
                return self.odom_xy
            t = self.tf_buffer.lookup_transform(
                self.world_frame, self.robot_frame, Time()).transform.translation
        except TransformException as error:
            self.get_logger().warn(f'no robot pose: {error}', throttle_duration_sec=5.0)
            return None
        return (t.x, t.y)

    # Publishing.

    def ground(self):
        """(id, x, y, z on the ground, state) of everyone."""
        team = self.episode.team
        xy = team.positions()
        z = self.terrain.height(xy[:, 0], xy[:, 1])
        return [(p.id, float(x), float(y), float(h), int(p.state))
                for p, (x, y), h in zip(team.people, xy, z)]

    def publish(self, stamp):
        people = self.ground()
        msg = PersonArray()
        msg.header.stamp = stamp
        msg.header.frame_id = self.world_frame
        for pid, x, y, z, state in people:
            person = Person(id=pid, state=state)
            person.position.x, person.position.y, person.position.z = x, y, z
            msg.people.append(person)
        self.people_pub.publish(msg)
        self.marker_pub.publish(self.markers(people, stamp))

        scenario = self.episode.scenario
        event = (int(scenario.status), scenario.start_time, tuple(scenario.person_ids))
        if event != self.last_event:
            self.last_event = event
            out = TeamEvent(scenario=self.scenario, seed=self.seed, status=event[0],
                            start_time=float(event[1]), person_ids=list(event[2]))
            out.header.stamp = stamp
            out.header.frame_id = self.world_frame
            self.event_pub.publish(out)

    def markers(self, people, stamp) -> MarkerArray:
        out = MarkerArray()
        for pid, x, y, z, _ in people:
            marker = Marker(ns='team', id=pid, type=Marker.CYLINDER, action=Marker.ADD)
            marker.header.stamp = stamp
            marker.header.frame_id = self.world_frame
            marker.pose = self.center(x, y, z)
            marker.scale.x = marker.scale.y = 2 * RADIUS
            marker.scale.z = HEIGHT
            r, g, b = LEADER_COLOR if pid == LEADER_ID else MEMBER_COLOR
            marker.color = ColorRGBA(r=r, g=g, b=b, a=0.9)
            out.markers.append(marker)
        return out

    @staticmethod
    def center(x, y, z) -> Pose:
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = x, y, z + HEIGHT / 2
        pose.orientation.w = 1.0
        return pose

    # Gazebo.

    def spawn(self):
        if not self.spawn_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error(f'no /world/{self.world}/create service; no cylinders')
            self.gazebo = False
            return
        for pid, x, y, z, _ in self.ground():
            r, g, b = LEADER_COLOR if pid == LEADER_ID else MEMBER_COLOR
            request = SpawnEntity.Request()
            request.entity_factory.name = f'person_{pid}'
            request.entity_factory.sdf = CYLINDER_SDF.format(
                name=f'person_{pid}', radius=RADIUS, height=HEIGHT, r=r, g=g, b=b)
            request.entity_factory.pose = self.center(x, y, z)
            self.spawn_client.call_async(request).add_done_callback(self.on_spawned)

    def on_spawned(self, future):
        if future.result() is not None and future.result().success:
            self.spawned += 1
            if self.lockstep and self.spawned == len(self.episode.team.people):
                self.lockstep.set_ready()
        else:
            self.get_logger().error('a cylinder failed to spawn')

    def move(self):
        if self.spawned < len(self.episode.team.people) or self.pending:
            return
        for pid, x, y, z, _ in self.ground():
            request = SetEntityPose.Request()
            request.entity.name = f'person_{pid}'
            request.entity.type = Entity.MODEL
            request.pose = self.center(x, y, z)
            self.pending += 1
            self.pose_client.call_async(request).add_done_callback(self.on_moved)

    def on_moved(self, future):
        self.pending -= 1
        if self.reporting and self.pending == 0:
            self.reporting = False
            self.lockstep.report(self.lockstep.stamp)
        if future.result() is None or not future.result().success:
            self.get_logger().warn('a cylinder did not move', throttle_duration_sec=5.0)


def main():
    rclpy.init()
    node = TeamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
