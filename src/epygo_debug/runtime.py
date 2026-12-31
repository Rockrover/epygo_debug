"""ROS session discovery, process paths, and isolated playback setup."""
import os
from datetime import datetime
from pathlib import Path
import sys
from urllib.parse import urlsplit
import uuid
import xmlrpc.client as rpc

import rospkg
import yaml

from .topics import CHANNELS, JOINTS, ODOM, STAND, CONTROL

ROOT = Path(rospkg.RosPack().get_path("epygo_debug"))
PREFIXES = [Path(p) for p in os.environ.get("CMAKE_PREFIX_PATH", "").split(":") if p]
CALLER = "/epygo_debug_ui"


def locate(package, executable):
    for prefix in PREFIXES:
        binary = prefix / "lib" / package / executable
        if binary.is_file():
            return str(binary)
    if package == "epygo_debug":
        return str(ROOT / "scripts" / executable)
    raise FileNotFoundError(f"未找到 {package}/{executable}")


def measurements():
    for parent in ROOT.parents:
        if parent.name == "legged_ws":
            return parent.parent / "measurements"
    return Path.home() / "measurements"


def latest_record(folder):
    # Do not accidentally load a file currently being recorded or an empty bag.
    paths = []
    for mask in ("*/*/data.bag", "*/*/stand.csv"):
        for p in folder.glob(mask):
            try:
                st = p.stat()
                if st.st_size and not p.with_name("data.bag.active").exists():
                    paths.append((st.st_mtime_ns, p))
            except OSError:
                continue
    for _, path in sorted(paths, reverse=True):
        if path.suffix == ".csv" or message_count(path):
            return path
    return None


def message_count(path):
    import rosbag
    try:
        with rosbag.Bag(str(path), skip_index=True) as bag:
            return bag.get_message_count()
    except (OSError, rosbag.ROSBagException):
        return 0


def create_folder(root):
    folder = root / datetime.now().strftime("%Y%m%d_Epygo_debug/%H%M%S_%f")
    folder.mkdir(parents=True)
    return folder


def private_master():
    # No roscore subprocess, hardware nodes, or inherited remappings in this session.
    from rosmaster.master import Master
    master = Master(port=0)
    master.start()
    try:
        if urlsplit(master.uri).hostname != "127.0.0.1":
            raise RuntimeError("无法创建独立的本机回放环境")
        api = rpc.ServerProxy(master.uri)
        for key, value in (("/run_id", str(uuid.uuid4())), ("/use_sim_time", True), ("/epygo_debug/replay", True)):
            if api.setParam(CALLER, key, value)[0] != 1:
                raise RuntimeError(f"设置 {key} 失败")
        print("URI " + master.uri, flush=True)
        sys.stdin.readline()  # also tear down when the UI closes the pipe
    finally:
        master.stop()


class ShortRequest(rpc.Transport):
    def make_connection(self, host):
        conn = super().make_connection(host)
        conn.timeout = .45
        return conn


def live_uris():
    """Respect the shell's master and find private local roslaunch sessions."""
    yield os.environ.get("ROS_MASTER_URI", "http://localhost:11311").rstrip("/")
    # Only inspect same-user roslaunch processes, and extract just their master URI.
    for pid in Path("/proc").glob("[0-9]*"):
        try:
            if pid.stat().st_uid != os.getuid():
                continue
            args = (pid / "cmdline").read_bytes().split(b"\0")
            if not any(arg.endswith(b"/roslaunch") for arg in args[:2]):
                continue
            for item in (pid / "environ").read_bytes().split(b"\0"):
                if item.startswith(b"ROS_MASTER_URI=http://127.0.0.1:"):
                    uri = item.split(b"=", 1)[1].decode("ascii").rstrip("/")
                    if urlsplit(uri).port:
                        yield uri
                    break
        except (ValueError, OSError):
            continue


def sessions():
    available = {}
    for uri in dict.fromkeys(live_uris()):
        try:
            api = rpc.ServerProxy(uri, transport=ShortRequest())
            code, _, pubs = api.getPublishedTopics(CALLER, "/")
            if code != 1 or api.hasParam(CALLER, "/epygo_debug/replay")[2]:
                continue
            streams = dict(pubs)
            if streams.get(JOINTS) == CHANNELS[JOINTS] or streams.get(STAND) == "legged_controllers/EpygoStandState":
                available[uri] = streams
        except (ValueError, OSError, rpc.Error):
            continue
    return available


def snapshot_model(uri, folder):
    api = rpc.ServerProxy(uri, transport=ShortRequest())
    info = {"started": datetime.now().astimezone().isoformat(), "topics": CHANNELS}
    rc, _, params = api.getParam(CALLER, "/controllers/epygo_stand_controller")
    if rc == 1 and isinstance(params, dict):
        info["controller"] = params
    (folder / "metadata.yaml").write_text(yaml.safe_dump(info, allow_unicode=True))
    for key in ("/legged_robot_description", "/robot_description"):
        result, _, xml = api.getParam(CALLER, key)
        if result == 1 and isinstance(xml, str) and xml:
            (folder / "robot.urdf").write_text(xml)
            return True
    return False


def plot_command(env, layout="epygo.xml"):
    # Prefer a standard installation. Also support locally extracted Noetic debs.
    for prefix in PREFIXES + [p / ".epygo_debug_deps/opt/ros/noetic" for p in PREFIXES]:
        lib = prefix / "lib"
        binary = lib / "plotjuggler/plotjuggler"
        plugin = lib / "plotjuggler_ros"
        if binary.is_file() and (plugin / "libDataStreamROS.so").is_file():
            if prefix not in PREFIXES:
                qt = prefix.parents[2] / "usr/lib/x86_64-linux-gnu"
                env["LD_LIBRARY_PATH"] = f"{lib}:{qt}:" + env.get("LD_LIBRARY_PATH", "")
                env["ROS_PACKAGE_PATH"] = str(prefix / "share") + ":" + env.get("ROS_PACKAGE_PATH", "")
            return [str(binary), "--nosplash", "--buffer_size", "120", "--plugin_folders", str(plugin),
                    "--disabled_plugins", "libRosTopicPublisher", "--layout", str(ROOT / "plotjuggler" / layout)]
    raise FileNotFoundError("缺少 PlotJuggler 和 ROS 插件，请安装 ros-noetic-plotjuggler-ros")
