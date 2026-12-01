"""Run the original Marsdog policy against a Gazebo Fortress simulation."""
import argparse
from contextlib import ExitStack, contextmanager
import csv
import json
import math
import os
from pathlib import Path
import shutil
import signal
import socket
import struct
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

import numpy as np

from marsdog_model import DEFAULT_SDK, estimator_geometry, load_sdk
from marsdog_urdf import DEFAULT_URDF

REPO = Path(__file__).resolve().parents[1]
HOUSE_ASSETS = REPO / "assets/turtlebot3_house"
HOUSE_MODELS = HOUSE_ASSETS / "models"
# Mount the forward-facing camera ahead of the top of the CAD shell.
CAMERA_OFFSET = (0.15, 0.0, 0.26)
CAMERA_TOPICS = (
    ("/camera/image", "Image"),
    ("/camera/depth_image", "Image"),
    ("/camera/camera_info", "CameraInfo"),
)
STATE_FRAME = struct.Struct("=60d")
TARGET_FRAME = struct.Struct("=14d")


def element(parent, tag, value=None, **attrs):
    node = ET.SubElement(parent, tag, attrs)
    if value is not None:
        node.text = str(value)
    return node


def pose(origin):
    if origin is None:
        return "0 0 0 0 0 0"
    return origin.get("xyz", "0 0 0") + " " + origin.get("rpy", "0 0 0")


def surface(collision, coefficient):
    ode = element(element(element(collision, "surface"), "friction"), "ode")
    element(ode, "mu", coefficient)
    element(ode, "mu2", coefficient)


def apply_texture(material, filename):
    for channel in ("ambient", "diffuse"):
        color = material.find(channel)
        if color is None:
            color = element(material, channel)
        color.text = "1 1 1 1"
    metal = element(element(material, "pbr"), "metal")
    element(metal, "albedo_map", HOUSE_ASSETS / "textures" / filename)
    element(metal, "metalness", 0)
    element(metal, "roughness", 0.9)


def add_house(world):
    model = ET.parse(HOUSE_MODELS / "turtlebot3_house/model.sdf").getroot().find("model")
    for house_pose in model.findall(".//pose[@frame='']"):
        del house_pose.attrib["frame"]
    wall_textures = {
        "Gazebo/Bricks": ("clay_brick.jpg", "sand_brick.jpg"),
        "Gazebo/Wood": ("linen_wallpaper.jpg", "sage_wallpaper.jpg"),
    }
    for index, wall in enumerate(model.findall("link")):
        for material in wall.findall("visual/material"):
            choices = wall_textures.get(material.findtext("script/name"))
            if choices:
                material.remove(material.find("script"))
                apply_texture(material, choices[index % len(choices)])

    # Fortress OGRE2 uses SDF colors and mesh materials instead of Classic scripts.
    colors = {
        "Gazebo/Bricks": "0.62 0.39 0.31 1",
        "Gazebo/Grey": "0.65 0.65 0.65 1",
        "Gazebo/Wood": "0.61 0.44 0.27 1",
    }
    for material in model.findall(".//material"):
        script = material.find("script")
        if script is None:
            continue
        material.remove(script)
        name = script.findtext("name")
        color = colors.get(name)
        if color:
            for channel in ("ambient", "diffuse"):
                existing = material.find(channel)
                if existing is not None:
                    material.remove(existing)
                element(material, channel, color)
        elif name == "Mailbox/Diffuse":
            metal = element(element(material, "pbr"), "metal")
            texture = HOUSE_MODELS / "mailbox/materials/textures/Mailbox_Diffuse.png"
            element(metal, "albedo_map", str(texture))
    for uri in model.findall(".//mesh/uri"):
        path = HOUSE_MODELS / uri.text.removeprefix("model://")
        if not path.is_file():
            raise RuntimeError(f"Missing TurtleBot3 House mesh: {path}")
        uri.text = path.as_uri()
    world.append(model)


def add_d435i_camera(base):
    width, height = 640, 480
    # Use the D435i VGA color focal length with Fortress's centered RGB-D projection.
    focal_length_px = 612.4053
    sensor = element(base, "sensor", name="d435i", type="rgbd_camera")
    xyz = " ".join(map(str, CAMERA_OFFSET))
    element(sensor, "pose", f"{xyz} 0 0 0")
    element(sensor, "ignition_frame_id", "camera_optical_frame")
    element(sensor, "topic", "/camera")
    element(sensor, "always_on", "true")
    element(sensor, "update_rate", 15)
    camera = element(sensor, "camera")
    element(camera, "optical_frame_id", "camera_optical_frame")
    element(camera, "horizontal_fov", 2 * math.atan(width / (2 * focal_length_px)))
    image = element(camera, "image")
    element(image, "width", width)
    element(image, "height", height)
    element(image, "format", "R8G8B8")
    clip = element(camera, "clip")
    element(clip, "near", 0.1)
    element(clip, "far", 8)
    depth_clip = element(element(camera, "depth_camera"), "clip")
    element(depth_clip, "near", 0.175)
    element(depth_clip, "far", 3)


def make_world(args, motor_parameters, socket_path, policy_period, sample_period):
    """Translate the measured URDF link and joint frames to SDF."""
    robot = ET.parse(args.urdf).getroot()
    joints_by_child = {joint.find("child").get("link"): joint for joint in robot.findall("joint")}
    named_colors = {material.get("name"): material.find("color") for material in robot.findall("material")}
    root = ET.Element("sdf", version="1.8")
    world = element(root, "world", name=f"marsdog_{args.world}")
    element(world, "gravity", "0 0 -9.81")
    physics = element(world, "physics", name="dart", type="ignored")
    element(physics, "max_step_size", args.physics_step)
    real_time = args.viewer or args.scenario == "cmd_vel" or args.world == "house"
    element(physics, "real_time_factor", "1" if real_time else "0")
    for system, filename in (("Physics", "physics"), ("SceneBroadcaster", "scene-broadcaster")):
        element(world, "plugin", name="ignition::gazebo::systems::" + system,
                filename=f"ignition-gazebo-{filename}-system")
    light = element(world, "light", name="sun", type="directional")
    element(light, "direction", "-0.4 0.2 -1")
    element(light, "diffuse", "0.8 0.8 0.8 1")
    scene = element(world, "scene")
    element(scene, "ambient", "0.4 0.4 0.4 1")

    floor = element(world, "model", name="floor")
    element(floor, "static", "true")
    plane = element(floor, "link", name="floor")
    collision = element(plane, "collision", name="ground")
    visual = element(plane, "visual", name="ground")
    for shape in (collision, visual):
        geometry = element(element(shape, "geometry"), "plane")
        element(geometry, "normal", "0 0 1")
        element(geometry, "size", "30 30")
    surface(collision, 1.0)

    if args.world == "house":
        apply_texture(element(visual, "material"), "oak_floor.jpg")
        add_house(world)
        if not args.gait_only:
            sensors = element(world, "plugin", name="ignition::gazebo::systems::Sensors",
                              filename="ignition-gazebo-sensors-system")
            element(sensors, "render_engine", "ogre2")

    model = element(world, "model", name="marsdog", canonical_link="base_link")
    spawn_xy = "-3.8 3.6" if args.world == "house" else "0 0"
    element(model, "pose", f"{spawn_xy} 0.278 0 0 0")
    element(model, "self_collide", "false")
    for source in robot.findall("link"):
        name = source.get("name")
        link = element(model, "link", name=name)
        if name in joints_by_child:
            joint = joints_by_child[name]
            element(link, "pose", pose(joint.find("origin")), relative_to=joint.find("parent").get("link"))
        body = source.find("inertial")
        inertial = element(link, "inertial")
        element(inertial, "pose", pose(body.find("origin")))
        element(inertial, "mass", body.find("mass").get("value"))
        inertia = element(inertial, "inertia")
        for key, value in body.find("inertia").attrib.items():
            element(inertia, key, value)
        for kind in ("visual", "collision"):
            for index, source_shape in enumerate(source.findall(kind)):
                shape = element(link, kind, name=source_shape.get("name") or f"{kind}_{index}")
                element(shape, "pose", pose(source_shape.find("origin")))
                source_geometry = next(iter(source_shape.find("geometry")))
                geometry = element(element(shape, "geometry"), source_geometry.tag)
                if source_geometry.tag == "mesh":
                    filename = (args.urdf.parent / source_geometry.get("filename")).resolve()
                    element(geometry, "uri", filename.as_uri())
                    element(geometry, "scale", source_geometry.get("scale", "1 1 1"))
                else:
                    for key, value in source_geometry.attrib.items():
                        element(geometry, key, value)
                if kind == "collision":
                    surface(shape, args.friction)
                elif (source_material := source_shape.find("material")) is not None:
                    color = source_material.find("color")
                    if color is None:
                        color = named_colors.get(source_material.get("name"))
                    if color is not None and (rgba := color.get("rgba")):
                        material = element(shape, "material")
                        element(material, "ambient", rgba)
                        element(material, "diffuse", rgba)
        if name == "base_link" and args.world == "house" and not args.gait_only:
            add_d435i_camera(link)

    for source in robot.findall("joint"):
        joint = element(model, "joint", name=source.get("name"), type=source.get("type"))
        element(joint, "parent", source.find("parent").get("link"))
        element(joint, "child", source.find("child").get("link"))
        if source.get("type") == "revolute":
            axis = element(joint, "axis")
            element(axis, "xyz", source.find("axis").get("xyz"))
            limit = element(axis, "limit")
            for key, value in source.find("limit").attrib.items():
                element(limit, key, value)
            dynamics = element(axis, "dynamics")
            for key, value in source.find("dynamics").attrib.items():
                element(dynamics, key, value)

    plugin = element(model, "plugin", name="marsdog::GazeboController", filename=str(args.plugin))
    element(plugin, "policy_socket", socket_path)
    element(plugin, "policy_period_s", policy_period)
    element(plugin, "sample_period_s", sample_period)
    for name, initial, kp, kd, limit in motor_parameters:
        motor = element(plugin, "motor")
        for key, value in zip(("name", "initial", "kp", "kd", "effort"), (name, initial, kp, kd, limit)):
            element(motor, key, value)
    ET.indent(root)
    ET.ElementTree(root).write(args.output / "world.sdf", encoding="utf-8", xml_declaration=True)


def stop_process(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def accept_policy(listener, server):
    listener.settimeout(0.3)
    deadline = time.monotonic() + 30
    while server.poll() is None and time.monotonic() < deadline:
        try:
            connection, _ = listener.accept()
            connection.settimeout(10)
            return connection
        except socket.timeout:
            continue
    raise RuntimeError("Gazebo did not start the policy connection. Inspect gazebo.log.")


@contextmanager
def ros_node():
    import rclpy
    rclpy.init(args=[])
    node = rclpy.create_node("marsdog_gazebo_bridge")
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def ros_command_source(node, command_ranges):
    import rclpy
    from geometry_msgs.msg import Twist

    command = np.zeros(3)
    received_at = -math.inf

    def receive(message):
        nonlocal received_at
        vx, wz = message.linear.x, message.angular.z
        if not (math.isfinite(vx) and math.isfinite(wz)):
            return
        command[0] = min(max(vx, command_ranges["vx"][0]), command_ranges["vx"][1])
        command[2] = min(max(wz, command_ranges["yaw"][0]), command_ranges["yaw"][1])
        received_at = time.monotonic()

    node.create_subscription(Twist, "/cmd_vel", receive, 1)

    def read():
        rclpy.spin_once(node, timeout_sec=0)
        return command if time.monotonic() - received_at <= 0.5 else np.zeros(3)

    return read


def start_odometry(stack, node, args, names, geometry, sample_period):
    import yaml
    from gazebo_capo_odometry import GazeboOdometry

    config = yaml.safe_load((REPO / "config/marsdog_sim.yaml").read_text())
    config["fusion_estimator_node"]["ros__parameters"].update(geometry)
    params = args.output / "config.yaml"
    params.write_text(yaml.safe_dump(config, sort_keys=False))
    log = stack.enter_context((args.output / "capo.log").open("w"))
    env = {**os.environ, "CAPO_PARAMS_FILE": str(params), "ROS_LOG_DIR": str(args.output / "ros_logs")}
    process = subprocess.Popen(["ros2", "run", "fusion_estimator", "fusion_estimator_node"],
                               env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    stack.callback(stop_process, process)
    camera_offset = CAMERA_OFFSET if args.world == "house" else None
    bridge = GazeboOdometry(node, names, process, args.output, args.warmup, sample_period, stack,
                            camera_offset=camera_offset)
    bridge.wait_until_ready()
    return bridge


def start_camera_bridge(stack, node, output, env):
    import rclpy

    log = stack.enter_context((output / "camera_bridge.log").open("w"))
    bridges = [f"{topic}@sensor_msgs/msg/{kind}[ignition.msgs.{kind}"
               for topic, kind in CAMERA_TOPICS]
    process = subprocess.Popen(["ros2", "run", "ros_gz_bridge", "parameter_bridge",
                                *bridges],
                               env={**env, "ROS_LOG_DIR": str(output / "ros_logs")},
                               stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    stack.callback(stop_process, process)
    deadline = time.monotonic() + 10
    while process.poll() is None and time.monotonic() < deadline:
        if all(node.count_publishers(topic) for topic, _ in CAMERA_TOPICS):
            return process
        rclpy.spin_once(node, timeout_sec=0.05)
    raise RuntimeError("The ROS camera bridge did not start. Inspect camera_bridge.log.")


def run(args, actor, names, motor_parameters, policy_period, sample_period, command_ranges, geometry):
    command = np.array([args.vx if args.scenario == "straight" else 0.0, 0.0,
                        args.wz if args.scenario == "turn" else 0.0])
    samples = []
    stand_command = np.zeros(3)
    with ExitStack() as stack:
        node = stack.enter_context(ros_node()) if not args.gait_only or args.scenario == "cmd_vel" else None
        read_command = ros_command_source(node, command_ranges) if args.scenario == "cmd_vel" else None
        odometry = start_odometry(stack, node, args, names, geometry, sample_period) if not args.gait_only else None
        socket_dir = stack.enter_context(tempfile.TemporaryDirectory(prefix="capo-gazebo-"))
        socket_path = str(Path(socket_dir) / "policy.sock")
        listener = stack.enter_context(socket.socket(socket.AF_UNIX, socket.SOCK_STREAM))
        listener.bind(socket_path)
        listener.listen(1)
        make_world(args, motor_parameters, socket_path, policy_period, sample_period)
        log = stack.enter_context((args.output / "gazebo.log").open("w"))
        env = {**os.environ, "IGN_PARTITION": f"marsdog_{os.getpid()}"}
        iterations = math.ceil((args.warmup + args.duration + 2 * args.physics_step) / args.physics_step)
        server_command = ["ign", "gazebo", "-s", "-r", "-v", "3", "--iterations", str(iterations)]
        camera_bridge = None
        if args.world == "house" and odometry:
            camera_bridge = start_camera_bridge(stack, node, args.output, env)
            if not args.viewer:
                server_command.append("--headless-rendering")
        server = subprocess.Popen([*server_command, str(args.output / "world.sdf")],
                                  env=env, stdout=log, stderr=subprocess.STDOUT,
                                  start_new_session=True)
        stack.callback(stop_process, server)
        if args.viewer:
            viewer_log = stack.enter_context((args.output / "viewer.log").open("w"))
            viewer = subprocess.Popen(["ign", "gazebo", "-g", "-v", "3"], env=env, stdout=viewer_log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            stack.callback(stop_process, viewer)
        conn = stack.enter_context(accept_policy(listener, server))
        stream = stack.enter_context(conn.makefile("rb"))
        csv_file = stack.enter_context((args.output / "trajectory.csv").open("w", newline=""))
        writer = csv.writer(csv_file)
        writer.writerow(["sim_time_s", "x_m", "y_m", "z_m", "yaw_rad", "base_up_z",
                         "command_vx_m_s", "command_wz_rad_s", *names,
                         *(name + "_target" for name in names)])
        while frame := stream.read(STATE_FRAME.size):
            if len(frame) != STATE_FRAME.size:
                raise RuntimeError("Incomplete Gazebo policy state")
            state = STATE_FRAME.unpack(frame)
            t, x, y, z, w, qx, qy, qz, gx, gy, gz = state[:11]
            gravity = np.array([2 * (w*qy - qx*qz), -2 * (w*qx + qy*qz),
                                2 * (qx*qx + qy*qy) - 1])
            if not all(map(math.isfinite, state)):
                raise RuntimeError(f"Non-finite Gazebo state at {t:.3f} s")
            if z < 0.14 or -gravity[2] < 0.4:
                raise RuntimeError(f"Marsdog fell at {t:.3f} s (base height {z:.3f} m, up_z {-gravity[2]:.3f})")
            if state[17]:
                positions, velocities = np.array(state[18:32]), np.array(state[32:46])
                yaw = math.atan2(2 * (w*qz + qx*qy), 1 - 2 * (qy*qy + qz*qz))
                live_command = read_command() if read_command else command
                requested = live_command if t >= args.warmup else stand_command
                targets = actor.step(positions, velocities, np.array([gx, gy, gz]), gravity, requested)
                if not np.isfinite(targets).all():
                    raise RuntimeError(f"Non-finite policy targets at {t:.3f} s")
                writer.writerow([t, x, y, z, yaw, -gravity[2], requested[0], requested[2], *positions, *targets])
                samples.append((t, x, y, z, yaw, -gravity[2]))
            conn.sendall(TARGET_FRAME.pack(*targets))
            # Let Gazebo advance while CAPO handles the state already sampled.
            if odometry:
                odometry.step(state)
        if server.wait(timeout=10) != 0:
            raise RuntimeError("Gazebo server exited with an error. Inspect gazebo.log.")
        if args.viewer and viewer.poll() not in (None, 0):
            raise RuntimeError("Gazebo viewer failed. Inspect viewer.log.")
        if camera_bridge and camera_bridge.poll() is not None:
            raise RuntimeError("The ROS camera bridge exited. Inspect camera_bridge.log.")
        odometry_results = odometry.results() if odometry else None

    if not samples or t < args.warmup + args.duration - sample_period - args.physics_step:
        raise RuntimeError("Gazebo stopped before the requested scenario completed")
    data = np.array(samples)
    movement = data[data[:, 0] >= args.warmup]
    headings = np.unwrap(movement[:, 4])
    dyaw = float(headings[-1] - headings[0])
    travelled = movement[-1, 1:3] - movement[0, 1:3]
    heading = movement[0, 4]
    forward = float(travelled @ [math.cos(heading), math.sin(heading)])
    lateral = float(travelled @ [-math.sin(heading), math.cos(heading)])
    return {"completed": True, "world": args.world, "scenario": args.scenario, "physics_step_s": args.physics_step,
            "policy_hz": 1 / policy_period, "policy_updates": len(samples), "elapsed_sim_s": t,
            "command_source": "/cmd_vel" if args.scenario == "cmd_vel" else args.scenario,
            "command_vx_m_s": None if args.scenario == "cmd_vel" else command[0],
            "command_wz_rad_s": None if args.scenario == "cmd_vel" else command[2],
            "forward_m": forward, "lateral_m": lateral, "yaw_deg": math.degrees(dyaw),
            "minimum_base_height_m": float(data[:, 3].min()), "minimum_base_up_z": float(data[:, 5].min()),
            "odometry": odometry_results}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plugin", type=Path, required=True)
    parser.add_argument("--sdk", type=Path, default=DEFAULT_SDK)
    parser.add_argument("--urdf", type=Path, default=DEFAULT_URDF)
    parser.add_argument("--world", choices=("flat", "house"), default="flat")
    parser.add_argument("--scenario", choices=("stand", "straight", "turn", "cmd_vel"), default="straight")
    parser.add_argument("--duration", type=float, default=8.0)
    parser.add_argument("--warmup", type=float, default=4.0)
    parser.add_argument("--vx", type=float, default=0.25)
    parser.add_argument("--wz", type=float, default=0.3)
    parser.add_argument("--physics-step", type=float, default=0.0005)
    parser.add_argument("--friction", type=float, default=0.6)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--gait-only", action="store_true", help="Run without CAPO and sensor publication")
    args = parser.parse_args()
    if not shutil.which("ign"):
        parser.error("Install Gazebo Fortress to provide the ign command")
    if not args.plugin.is_file():
        parser.error(f"Gazebo system plugin does not exist: {args.plugin}")
    if args.viewer and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        parser.error("--viewer requires a graphical session")
    if args.world == "house" and not args.gait_only:
        from ament_index_python.packages import PackageNotFoundError, get_package_prefix

        try:
            get_package_prefix("ros_gz_bridge")
        except PackageNotFoundError:
            parser.error("Install ros-humble-ros-gz-bridge to publish the house camera topics")
    numeric = (args.duration, args.warmup, args.vx, args.wz, args.physics_step, args.friction)
    if (not all(map(math.isfinite, numeric)) or args.duration < 0.1 or args.warmup < 0 or
            not 0.0001 <= args.physics_step <= 0.002 or args.friction <= 0 or
            not -0.3 <= args.vx <= 0.4 or not -0.6 <= args.wz <= 0.6):
        parser.error("Check duration, warmup, SDK command limits, physics step and friction")
    args.sdk, args.urdf, args.plugin = args.sdk.resolve(), args.urdf.resolve(), args.plugin.resolve()
    sdk, config, model, names, actuators, _, _ = load_sdk(args.sdk, args.urdf)
    if args.world == "house" and args.scenario == "cmd_vel":
        limits = json.loads((REPO / "config/marsdog_house_velocity.json").read_text())
        config["command_ranges"].update(limits)
    policy_period = config["policy_dt"]
    if (not math.isfinite(policy_period) or policy_period < args.physics_step or
            not math.isclose(round(policy_period / args.physics_step) * args.physics_step, policy_period)):
        parser.error("The physics step must divide the SDK policy interval")
    policy_steps = round(policy_period / args.physics_step)
    # Use the nearest policy subdivision to 500 Hz. CAPO's internal clock
    # uses integer milliseconds, so adjacent sensor frames need at least 1 ms.
    stride = min((i for i in range(1, policy_steps + 1) if policy_steps % i == 0 and
                  i * args.physics_step >= 0.001), key=lambda i: abs(i * args.physics_step - 0.002))
    sample_period = policy_period if args.gait_only else stride * args.physics_step
    geometry = None if args.gait_only else estimator_geometry(model, names)
    actor = sdk.Actor(config, args.sdk / "sim/policy/policy.onnx")
    initial = [*config["default_joint_pos"], 0.0, 0.0]
    parameters = zip(names, initial, model.actuator_gainprm[actuators, 0],
                     -model.actuator_biasprm[actuators, 2], model.actuator_forcerange[actuators, 1])
    if args.output is None:
        root = REPO / ".runtime" / "marsdog_gazebo"
        root.mkdir(parents=True, exist_ok=True)
        args.output = Path(tempfile.mkdtemp(prefix=args.scenario + "-", dir=root))
    else:
        args.output = args.output.resolve()
        args.output.mkdir(parents=True, exist_ok=False)
    print(f"Results: {args.output}", flush=True)
    try:
        summary = run(args, actor, names, parameters, policy_period, sample_period, config["command_ranges"], geometry)
        if args.scenario == "straight" and abs(args.vx) >= 0.15:
            summary["completed"] = math.copysign(1.0, args.vx) * summary["forward_m"] >= 0.15 * abs(args.vx) * args.duration
        if args.scenario == "turn" and abs(args.wz) >= 0.2:
            summary["completed"] = math.copysign(1.0, args.wz) * summary["yaw_deg"] >= math.degrees(0.15 * abs(args.wz) * args.duration)
        if not summary["completed"]:
            summary["failure"] = "Insufficient movement in the commanded direction"
    except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
        summary = {"completed": False, "world": args.world, "scenario": args.scenario, "failure": str(error)}
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2))
    return 0 if summary["completed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
