#!/usr/bin/env python3
"""Isolated ROS1 vessel simulation and read-only WebSocket telemetry."""
import argparse
import ipaddress
import json
import os
from pathlib import Path
import secrets
import shutil
import signal
import subprocess
import sys
import tempfile
import time
import webbrowser

from bridge_dynamics import VesselDynamics
from bridge_state import BridgeState, HZ, fill_feedback
from command_control import CONTROL_TOPIC
from simulated_topics import start_master
from trial_plan import CORE_TOPICS, EVENT_TOPIC, METADATA_TOPIC
from trial_sequence import load_sequence_config

HERE = Path(__file__).resolve().parent
SIM_CONFIG = HERE / "sequence_params_sim.json"
ASSETS = ("index.html", "style.css", "plans.js", "model.js", "scene.js", "bridge.js", "app.js")


def check_runtime(args):
    """Probe imports with the Python selected by setup.bash, before launching anything."""
    # Importing rospy does not start a node. Keep init_node after start_master.
    from twisted.internet import reactor
    from autobahn.twisted.resource import WebSocketResource
    import rosgraph
    import rospy
    from elane_msgs.msg import ControlCmd, FusionPoseStamped, ThrusterFeedback
    from std_msgs.msg import String

    if args.monitor:
        return
    if not shutil.which("roscore"):
        raise ImportError("找不到 roscore")
    if not args.no_ui:
        import tkinter
        import roslib.message
        if not shutil.which("rosbag"):
            raise ImportError("找不到 rosbag")


def select_runtime(args):
    try:
        check_runtime(args)
    except (ImportError, OSError) as exc:
        reason = "本机 ROS1 动画环境不可用（%s）" % exc
        # Monitor must stay on its selected Master. Paths and bind addresses
        # belong to the requested host. The Docker child always passes --bind.
        if args.monitor:
            raise RuntimeError(reason + "。只读监视需要本机 ROS 环境，请检查 ROS1_SETUP。") from exc
        if args.bind is not None or args.output is not None:
            raise RuntimeError(reason + "。指定了本机地址或输出目录，请检查本机依赖。"
                               "如需容器仿真，使用 bridge.sh --docker 和容器内输出路径。") from exc
        if not shutil.which("docker"):
            raise RuntimeError(reason + "，也未找到 Docker。请加载 Noetic 和船舶消息工作空间。") from exc
        print(reason + "，切换到 Docker 隔离仿真。", file=sys.stderr, flush=True)
        command = [sys.executable, str(HERE / "bridge_docker.py"), "--port", str(args.port)]
        for option in ("no_ui", "no_browser", "fast"):
            if getattr(args, option):
                command.append("--" + option.replace("_", "-"))
        # Replace this process so Ctrl+C reaches the Docker launcher's cleanup.
        os.execv(sys.executable, command)


def serve(reactor, state, address, port):
    """One origin serves an allowlist of static assets and a send-only stream."""
    from autobahn.twisted.resource import WebSocketResource
    from autobahn.twisted.websocket import WebSocketServerFactory, WebSocketServerProtocol
    from twisted.web.resource import Resource
    from twisted.web.server import Site
    from twisted.web.static import Data

    peers = set()

    class Viewer(WebSocketServerProtocol):
        paused = False

        def onOpen(self):
            # Noetic's WebSocketResource takes over HTTPChannel's transport
            # without releasing its producer during the protocol upgrade.
            self.transport.unregisterProducer()
            self.transport.registerProducer(self, True)
            peers.add(self)

        def pauseProducing(self):
            # Do not queue old frames behind a slow tab.
            self.paused = True

        def resumeProducing(self):
            self.paused = False

        def stopProducing(self):
            peers.discard(self)

        def onClose(self, wasClean, code, reason):
            peers.discard(self)

        def onMessage(self, payload, isBinary):
            self.sendClose(4003, "Read-only telemetry")

    class Index(Data):
        def render_GET(self, request):
            if request.args.get(b"bridge") != [b"1"]:
                request.redirect(b"?bridge=1")
                return b""
            request.setHeader(b"cache-control", b"no-store")
            request.setHeader(b"referrer-policy", b"no-referrer")
            return super().render_GET(request)

    root, panel = Resource(), Resource()
    token = secrets.token_urlsafe(24)
    root.putChild(token.encode(), panel)
    for name in ASSETS:
        content = (HERE / "animation" / name).read_bytes()
        if name == "index.html":
            panel.putChild(b"", Index(content, "text/html; charset=utf-8"))
        else:
            mime = "text/css" if name.endswith(".css") else "application/javascript"
            panel.putChild(name.encode(), Data(content, mime + "; charset=utf-8"))
    listener = reactor.listenTCP(port, Site(root), interface=address)
    origin = "http://%s:%d" % (address, listener.getHost().port)
    factory = WebSocketServerFactory()
    factory.protocol = Viewer
    factory.setProtocolOptions(allowedOrigins=[origin], allowNullOrigin=False,
                               maxFramePayloadSize=1024, maxMessagePayloadSize=1024,
                               maxConnections=12, autoPingInterval=15, autoPingTimeout=5)
    panel.putChild(b"ws", WebSocketResource(factory))

    def broadcast():
        if not peers:
            return
        packet = json.dumps(state.snapshot(), ensure_ascii=False, allow_nan=False,
                            separators=(",", ":")).encode("utf-8")
        for peer in tuple(peers):
            if not peer.paused:
                try:
                    peer.sendMessage(packet)
                except Exception as exc:
                    peers.discard(peer)
                    peer.transport.abortConnection()
                    print("动画连接已断开：%s" % exc, file=sys.stderr, flush=True)

    return origin + "/" + token + "/?bridge=1", broadcast


def attach_ros(rospy, state):
    from elane_msgs.msg import ControlCmd, FusionPoseStamped, ThrusterFeedback
    from std_msgs.msg import String

    subscribers = [
        rospy.Subscriber(CONTROL_TOPIC, ControlCmd, state.on_command, queue_size=5),
        rospy.Subscriber(METADATA_TOPIC, String, state.on_metadata, queue_size=10),
        rospy.Subscriber(EVENT_TOPIC, String, state.on_event, queue_size=100),
    ]
    if state.mode == "monitor":
        subscribers.extend((
            rospy.Subscriber(CORE_TOPICS[0], FusionPoseStamped, state.on_pose, queue_size=5),
            rospy.Subscriber(CORE_TOPICS[1], ThrusterFeedback, state.on_feedback, queue_size=5),
        ))
        return subscribers, None

    # The browser has no role in the physics clock or the command path.
    pose_pub = rospy.Publisher(CORE_TOPICS[0], FusionPoseStamped, queue_size=10)
    fb_pub = rospy.Publisher(CORE_TOPICS[1], ThrusterFeedback, queue_size=10)
    vessel = VesselDynamics()
    previous = time.monotonic()
    sequence = 0

    def publish(_event):
        nonlocal previous, sequence
        now = time.monotonic()
        target = state.target(now)
        vessel.step(target, min(0.2, now - previous))
        previous = now
        pose, feedback = FusionPoseStamped(), ThrusterFeedback()
        fill_feedback(pose, feedback, rospy.Time.now(), sequence, vessel, target)
        pose_pub.publish(pose)
        fb_pub.publish(feedback)
        state.on_published(pose, feedback)
        sequence += 1

    return subscribers, rospy.Timer(rospy.Duration(1.0 / HZ), publish)


def wait_master(rosgraph, master):
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        if master and master.poll() is not None:
            raise RuntimeError("隔离 roscore 启动失败")
        if rosgraph.is_master_online():
            return
        time.sleep(0.1)
    raise RuntimeError("未能连接 ROS Master，请检查 ROS 环境")


def close_master(master):
    if master.poll() is not None:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(master.pid, sig)
            master.wait(timeout=8)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def bridge_config(directory, fast):
    if fast:
        return SIM_CONFIG
    values = json.loads(SIM_CONFIG.read_text(encoding="utf-8"))
    values.update(duration_scale=0.05, timeout_floor_s=5.0, sequence_version="ALL66_BRIDGE_V1")
    path = Path(directory) / "sequence_params_bridge.json"
    path.write_text(json.dumps(values, indent=2) + "\n", encoding="utf-8")
    return path


def ui_environment(directory):
    # Tk's existing 1540x940 layout uses point fonts in fixed pixel rows.
    # High-DPI X11 forwarding can otherwise place the sequence control offscreen.
    fonts = Path(directory) / "fontconfig"
    fonts.mkdir()
    (fonts / "fonts.conf").write_text(
        '<fontconfig><match target="pattern"><edit name="dpi" mode="assign">'
        '<double>96</double></edit></match></fontconfig>', encoding="utf-8")
    return dict(os.environ, XDG_CONFIG_HOME=str(directory))


def run(args, directory):
    from twisted.internet import reactor, task

    mode = "monitor" if args.monitor else "simulation"
    config_path = bridge_config(directory, args.fast)
    config = load_sequence_config(config_path)
    master = master_log = timer = ui = None
    failure = []
    try:
        if args.monitor:
            uri = os.environ.get("ROS_MASTER_URI", "http://localhost:11311")
        else:
            # Never publish simulated feedback to a master inherited from a shell.
            os.environ.pop("ROS_IP", None)
            master, master_log, uri = start_master()
        import rosgraph
        import rospy

        wait_master(rosgraph, master)
        rospy.init_node("sea_trial_animation_bridge", anonymous=True, disable_signals=True)
        state = BridgeState(mode, uri, config)
        subscribers, timer = attach_ros(rospy, state)
        url, broadcast = serve(reactor, state, args.bind, args.port)

        ui_ready = Path(directory) / "ui.ready"
        if not args.monitor and not args.no_ui:
            output = args.output or tempfile.mkdtemp(prefix="trial_bridge_runs_")
            Path(output).mkdir(parents=True, exist_ok=True)
            ui = subprocess.Popen([sys.executable, str(HERE / "bridge_ui.py"),
                                   str(Path(output).resolve()), str(config_path), str(ui_ready)],
                                  env=ui_environment(directory), start_new_session=True)
            print("模拟采集目录", output, flush=True)
        print("ROS1 只读监视" if args.monitor else "独立 ROS1 闭环仿真", flush=True)
        print("ROS_MASTER_URI=" + uri, flush=True)
        print("BRIDGE_CONFIG=" + str(config_path), flush=True)
        announced = False

        def tick():
            nonlocal announced
            if ui and ui.poll() is not None:
                if ui.returncode:
                    failure.append("采集台异常退出，返回码 %s" % ui.returncode)
                reactor.stop()
            elif rospy.is_shutdown() or (master and master.poll() is not None) or (
                    timer and not timer.is_alive()):
                failure.append("ROS 节点、隔离 Master 或仿真时钟已停止")
                reactor.stop()
            else:
                # A failed Tk display or ROS connection used to leave a browser
                # retrying a URL whose server had already shut down.
                if not announced and (ui is None or ui_ready.exists()):
                    announced = True
                    print("BRIDGE_URL=" + url, flush=True)
                    if not args.no_browser:
                        reactor.callInThread(webbrowser.open, url)
                broadcast()

        def failed(reason):
            failure.append(reason.getErrorMessage())
            reactor.stop()

        pulse = task.LoopingCall(tick)
        pulse.start(1.0 / HZ, now=False).addErrback(failed)
        reactor.run()
        if failure:
            raise RuntimeError(failure[0])
    finally:
        if ui and ui.poll() is None:
            ui.terminate()
            try:
                ui.wait(timeout=55)
            except subprocess.TimeoutExpired:
                print("等待采集台收尾超时，请检查模拟采集目录", file=sys.stderr)
                ui.kill()
                ui.wait()
        if timer:
            timer.shutdown()
        if "rospy" in locals() and rospy.core.is_initialized():
            rospy.signal_shutdown("bridge stopped")
        if master:
            close_master(master)
            master_log.close()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
        epilog="默认优先本机运行。缺少依赖时自动尝试 Docker 隔离仿真，"
               "--monitor、--bind、--output 保持本机运行。可用 bridge.sh --docker 强制使用容器。")
    parser.add_argument("--monitor", action="store_true",
                        help="仅订阅当前 ROS_MASTER_URI，不发布反馈，不启动采集台")
    parser.add_argument("--no-ui", action="store_true", help="不启动 Tk 采集台")
    parser.add_argument("--no-browser", action="store_true", help="仅打印动画地址，不自动打开浏览器")
    parser.add_argument("--bind", help="动画服务监听的本机 IPv4 地址，默认 127.0.0.1")
    parser.add_argument("--port", type=int, default=0, help="动画服务端口，默认随机分配")
    parser.add_argument("--output", help="隔离仿真录包根目录")
    parser.add_argument("--fast", action="store_true", help="沿用原模拟参数卡，加快动作演示")
    args = parser.parse_args(argv)
    try:
        address = ipaddress.IPv4Address(args.bind if args.bind is not None else "127.0.0.1")
        if address.is_unspecified or address.is_multicast:
            raise ValueError("请指定具体监听地址")
    except ValueError as exc:
        parser.error(str(exc))
    if not 0 <= args.port <= 65535:
        parser.error("端口必须在 0 到 65535 之间")
    if args.output and (args.monitor or args.no_ui):
        parser.error("--output 只用于随仿真启动的采集台")
    try:
        select_runtime(args)
        args.bind = str(address)
        with tempfile.TemporaryDirectory(prefix="bridge_config_") as directory:
            run(args, directory)
    except (RuntimeError, ImportError, OSError) as exc:
        print("桥接启动或运行失败：%s" % exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

