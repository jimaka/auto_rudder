"""Run the isolated demo in the existing Linux Noetic container."""
import argparse
from datetime import datetime
import io
import ipaddress
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import tarfile
import webbrowser

from ros1_bridge import ASSETS, HERE


CONTAINER = "ubuntu_2004_x86_64_latest_martin"
RUNS = "/home/elane/intelligent_shipping_ws/sea_trial_sim_runs"


def container_address(name):
    fields = "{{.State.Running}} {{range .NetworkSettings.Networks}}{{.IPAddress}} {{end}}"
    def inspect():
        return subprocess.check_output(["docker", "container", "inspect", "-f", fields, name],
                                       text=True).split()
    state = inspect()
    if state[0] != "true":
        subprocess.run(["docker", "start", name], check=True)
        state = inspect()
    for address in state[1:]:
        ip = ipaddress.ip_address(address)
        if ip.version == 4 and ip.is_private:
            return str(ip)
    raise RuntimeError("需要宿主机可访问的 Docker 私有 IPv4 地址，请检查容器网络")


def package():
    # Copy only runtime files. No logs, bags, pre-existing installation or Docker mounts.
    data = io.BytesIO()
    paths = [*HERE.glob("*.py"), *HERE.glob("sequence_params*.json"), HERE / "bridge.sh"]
    paths.extend(HERE / "animation" / name for name in ASSETS)
    with tarfile.open(fileobj=data, mode="w") as archive:
        for path in paths:
            archive.add(path, arcname=str(path.relative_to(HERE)), recursive=False)
    return data.getvalue()


def launch(args):
    address = container_address(args.container)
    directory = "/tmp/trial_animation_" + secrets.token_hex(12)
    docker = ["docker", "exec", args.container]
    flags = ["--bind", address, "--port", str(args.port), "--no-browser"]
    if args.no_ui:
        flags.append("--no-ui")
    else:
        output = args.output or RUNS + datetime.now().strftime("/%Y%m%d_%H%M%S")
        flags.extend(["--output", output])
    if args.fast:
        flags.append("--fast")
    subprocess.run(docker + ["mkdir", "-m", "700", directory], check=True)
    try:
        subprocess.run(["docker", "exec", "-i", args.container, "tar", "--no-same-owner",
                        "-C", directory, "-xf", "-"], input=package(), check=True)
        command = ['bash', '-c', 'echo $$ > bridge.pid && exec bash ./bridge.sh "$@"', 'bridge']
        with subprocess.Popen(["docker", "exec", "-w", directory, args.container] + command + flags,
                              stdout=subprocess.PIPE, text=True, start_new_session=True) as process:
            try:
                for line in process.stdout:
                    print(line, end="", flush=True)
                    if not args.no_browser and line.startswith("BRIDGE_URL=http://" + address + ":"):
                        webbrowser.open(line.split("=", 1)[1].strip())
                return process.wait()
            finally:
                # A signal sent to docker exec alone need not reach the process in the container.
                if process.poll() is None:
                    subprocess.run(docker + ["bash", "-c",
                        'cd "$1" && read -r p < bridge.pid && test "/proc/$p/cwd" -ef . && kill -TERM "$p"',
                        "stop", directory], check=False)
                    process.wait()
    finally:
        subprocess.run(docker + ["rm", "-rf", "--", directory], check=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--container", default=CONTAINER, help="已有 Noetic 容器名称")
    parser.add_argument("--port", type=int, default=0, help="动画端口，默认随机分配")
    parser.add_argument("--no-browser", action="store_true", help="仅打印地址")
    parser.add_argument("--no-ui", action="store_true", help="不启动 Tk 采集台")
    parser.add_argument("--output", help="容器内的模拟采集根目录，需用绝对路径")
    parser.add_argument("--fast", action="store_true", help="使用快速模拟参数卡")
    args = parser.parse_args()
    if args.output and (args.no_ui or not Path(args.output).is_absolute()):
        parser.error("--output 仅供 Tk 采集使用，请指定容器内绝对路径")
    if args.container.startswith("-") or not 0 <= args.port <= 65535:
        parser.error("容器名或端口无效")
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        return launch(args)
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print("容器仿真启动失败：%s" % exc, file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
