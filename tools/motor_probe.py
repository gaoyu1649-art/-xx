"""独立单电机辨认工具；只使用 Python 标准库和已有 OpenOCD/ARM 工具链。"""
import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parent
MAGIC, VERSION, KEY = 0x4D505231, 1, 0x91C7A53B
MAX_DUTY, MAX_MS = 30, 500
REASONS = ["上电待命", "点动到时", "停止", "心跳超时", "参数错误", "忙时收到新命令", "冷却未结束"]
WHEELS = {"LF": "左前", "LR": "左后", "RF": "右前", "RR": "右后"}
PINS = {
    "M1": {"pwm": "PB3 / TIM2_CH2", "dir": "PB15"},
    "M2": {"pwm": "PA15 / TIM2_CH1", "dir": "PB14"},
    "M3": {"pwm": "PB10 / TIM2_CH3", "dir": "PB13"},
    "M4": {"pwm": "PB11 / TIM2_CH4", "dir": "PB12"},
    "E1": "TIM1 PA8/PA9", "E2": "TIM5 PA0/PA1",
    "E3": "TIM3 PB4/PB5", "E4": "TIM8 PC6/PC7",
}


def tool(name):
    p = shutil.which(name)
    if p:
        return p
    if name == "openocd":
        p = Path(r"D:\stm32+\tools\xpack\xpack-openocd-0.12.0-7\bin\openocd.exe")
        if p.is_file():
            return str(p)
    raise RuntimeError(f"找不到 {name}，请检查已有工具链 PATH")


def signed(n):
    return n if n < 0x80000000 else n - 0x100000000


def diff(a, b):
    return [signed((x - y) & 0xFFFFFFFF) for x, y in zip(a, b)]


def dominant(values):
    order = sorted(range(4), key=lambda i: abs(values[i]), reverse=True)
    a, b = abs(values[order[0]]), abs(values[order[1]])
    if a < 4 or a < 4 * b:
        return None
    return order[0] + 1


def save_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def stamp():
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")


def tcl_path(path):
    s = Path(path).resolve().as_posix()
    if any(c in s for c in "{}\r\n"):
        raise ValueError("路径不能包含大括号或换行")
    return "{" + s + "}"


class OCD:
    def __init__(self, speed=400):
        self.proc = self.sock = self.log = None
        self.speed = speed

    def __enter__(self):
        ROOT.joinpath("logs").mkdir(exist_ok=True)
        self.log_path = ROOT / "logs" / ("openocd_" + stamp() + ".log")
        self.log = self.log_path.open("wb")
        with socket.socket() as reserve:
            reserve.bind(("127.0.0.1", 0))
            port = reserve.getsockname()[1]
        args = [tool("openocd"), "-f", "interface/stlink.cfg",
                "-c", "transport select swd", "-f", "target/stm32f1x.cfg",
                "-c", f"adapter speed {self.speed}", "-c", "bindto 127.0.0.1",
                "-c", f"tcl_port {port}", "-c", "gdb_port disabled",
                "-c", "telnet_port disabled",
                # 默认脚本会冻结IWDG，覆盖它；正常查看和点动均不halt。
                "-c", "$_TARGETNAME configure -event examine-end {}", "-c", "init"]
        try:
            self.proc = subprocess.Popen(args, stdout=self.log, stderr=subprocess.STDOUT,
                                         creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline:
                if self.proc.poll() is not None:
                    lines = self.log_path.read_text(encoding="utf-8", errors="replace").splitlines()
                    why = next((s for s in reversed(lines) if s.startswith("Error:")), "没有返回错误详情")
                    raise RuntimeError(f"OpenOCD 连接失败（{self.speed} kHz）。{why}\n日志：{self.log_path}")
                try:
                    self.sock = socket.create_connection(("127.0.0.1", port), 0.2)
                    self.sock.settimeout(2)
                    return self
                except OSError:
                    time.sleep(0.05)
            raise RuntimeError("ST-Link连接超时")
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def __exit__(self, *unused):
        if self.sock:
            self.sock.close()
        if self.proc and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(3)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        if self.log:
            self.log.close()

    def cmd(self, code, timeout=2):
        action = code.split()[0]
        self.sock.settimeout(timeout)
        script = 'set _rc [catch {' + code + '} _msg]; format "%d\\n%s" $_rc $_msg'
        self.sock.sendall(script.encode("utf-8") + b"\x1a")
        data = bytearray()
        while b"\x1a" not in data:
            part = self.sock.recv(65536)
            if not part:
                raise RuntimeError("ST-Link连接已断开")
            data.extend(part)
        response = data.split(b"\x1a", 1)[0].decode("utf-8", errors="replace")
        code, _, message = response.partition("\n")
        if code != "0":
            if not message.strip() and hasattr(self, "log_path"):
                lines = self.log_path.read_text(encoding="utf-8", errors="replace").splitlines()
                message = next((s for s in reversed(lines) if s.startswith("Error:")), "")
            raise RuntimeError(f"OpenOCD {action} 失败: " + (message.strip() or "目标板未返回错误详情"))
        return message.strip()

    def read(self, addr, count, width=32):
        out = self.cmd(f"read_memory 0x{addr:08x} {width} {count}")
        parts = out.split()
        if len(parts) != count or any(not re.fullmatch(r"(?:0[xX][0-9a-fA-F]+|[0-9]+)", p) for p in parts):
            raise RuntimeError("内存返回格式错误: " + out)
        return [int(p, 0) for p in parts]

    def write(self, addr, values):
        words = " ".join(f"0x{v & 0xFFFFFFFF:08x}" for v in values)
        self.cmd(f"write_memory 0x{addr:08x} 32 {{{words}}}")

    def identity(self):
        chip = self.read(0xE0042000, 1)[0] & 0xFFF
        kb = self.read(0x1FFFF7E0, 1, 16)[0]
        if chip != 0x414 or kb != 256:
            raise RuntimeError(f"芯片不符: ID=0x{chip:03x}, Flash={kb}KB；只支持本车F103RC 256KB，拒绝写入")
        uid = "".join(f"{v:08x}" for v in self.read(0x1FFFF7E8, 3))
        return {"chip": chip, "flash_kb": kb, "uid": uid}


class Firmware:
    def __init__(self, elf):
        self.elf = Path(elf).resolve()
        out = subprocess.check_output([tool("arm-none-eabi-nm"), "-S", "--defined-only", self.elf.name],
                                      cwd=self.elf.parent, text=True)
        self.sym = {}
        for line in out.splitlines():
            p = line.split()
            if len(p) == 4 and p[3] in ("probe_cmd", "probe_state"):
                addr, size = int(p[0], 16), int(p[1], 16)
                expected = 32 if p[3] == "probe_cmd" else 84
                if size != expected or addr % 4 or not 0x20000000 <= addr <= 0x2000C000 - size:
                    raise RuntimeError("ELF通信结构不匹配")
                self.sym[p[3]] = addr
        if len(self.sym) != 2:
            raise RuntimeError("这不是MotorProbe测试固件")
        with tempfile.TemporaryDirectory(prefix="motorprobe_") as td:
            b = Path(td) / "image.bin"
            subprocess.run([tool("arm-none-eabi-objcopy"), "-O", "binary", self.elf.name, str(b)],
                           cwd=self.elf.parent, check=True)
            self.image = b.read_bytes()
        if not 512 <= len(self.image) <= 256 * 1024:
            raise RuntimeError("固件大小错误")
        self.sha = hashlib.sha256(self.image).hexdigest()

    def verify(self, ocd):
        with tempfile.TemporaryDirectory(prefix="motorprobe_read_") as td:
            b = Path(td) / "board.bin"
            ocd.cmd(f"dump_image {tcl_path(b)} 0x08000000 {len(self.image)}", timeout=30)
            if b.read_bytes() != self.image:
                raise RuntimeError("板上不是这份MotorProbe固件，拒绝写调试变量；先用flash命令烧测试程序")


class Probe:
    def __init__(self, ocd, fw):
        self.ocd, self.fw = ocd, fw
        self.board = ocd.identity()
        fw.verify(ocd)
        self.cmd_addr = fw.sym["probe_cmd"]
        self.state_addr = fw.sym["probe_state"]
        self.heartbeat = int(time.monotonic() * 1000) & 0xFFFFFFFF or 1
        a = self.state()
        time.sleep(0.08)
        b = self.state()
        if a["tick"] == b["tick"]:
            raise RuntimeError("测试程序没有运行，拒绝点动；退出断点调试后再试")
        if ocd.read(0xE0042004, 1)[0] & 0x100:
            raise RuntimeError("IWDG被调试器冻结，拒绝点动")

    def state(self):
        for _ in range(30):
            a = self.ocd.read(self.state_addr, 21)
            lock = self.ocd.read(self.state_addr + 8, 1)[0]
            if a[2] & 1 or a[2] != lock:
                time.sleep(0.005)
                continue
            if a[:2] != [MAGIC, VERSION]:
                raise RuntimeError("测试程序尚未就绪或版本不一致")
            return dict(tick=a[3], ack=a[4], running=a[5], reason=a[6],
                        channel=a[7], duty=signed(a[8]), remaining=a[9],
                        enc=[signed(x) for x in a[10:14]], delta=[signed(x) for x in a[14:18]],
                        duration=a[18], hb_age=a[19], pulse_seq=a[20])
        raise RuntimeError("读取状态不稳定，请降低SWD干扰后重试")

    def beat(self):
        self.heartbeat = (self.heartbeat + 1) & 0xFFFFFFFF or 1
        self.ocd.write(self.cmd_addr + 20, [self.heartbeat])

    def stop(self):
        self.ocd.write(self.cmd_addr + 24, [1])
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            a = self.state()
            if not a["running"]:
                return a
            time.sleep(0.02)
        raise RuntimeError("未能确认停机，请切断电机电源")

    def pulse(self, channel, duty, ms):
        validate_pulse(channel, duty, ms)
        self.stop()
        time.sleep(0.55)
        before = self.state()
        seq = (before["ack"] + 1) & 0xFFFFFFFF or 1
        try:
            self.beat()
            self.ocd.write(self.cmd_addr + 24, [0])
            self.ocd.write(self.cmd_addr + 4, [1, channel, duty, ms])
            self.ocd.write(self.cmd_addr + 28, [seq ^ KEY])
            self.ocd.write(self.cmd_addr, [seq])
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                self.beat()
                a = self.state()
                if a["ack"] == seq and not a["running"]:
                    if a["pulse_seq"] != seq or a["reason"] != 1:
                        raise RuntimeError("点动未完整执行: " + reason(a))
                    break
                time.sleep(0.025)
            else:
                raise RuntimeError("点动确认超时，不会自动重发")
            self.stop()
            time.sleep(0.2)
            end = self.state()
            return {"kind": "pulse", "board": self.board, "firmware_sha256": self.fw.sha,
                    "channel": channel, "duty": duty, "ms": ms,
                    "encoder_delta": a["delta"], "with_coast_delta": diff(end["enc"], before["enc"]),
                    "suggested_encoder": dominant(a["delta"]), "state": a}
        finally:
            self.stop()

    def observe(self, seconds):
        self.stop()
        start = self.state()
        deadline = time.monotonic() + seconds
        print("电机输出已关闭，现在可以手转一个轮子。", flush=True)
        while time.monotonic() < deadline:
            time.sleep(0.1)
        end = self.state()
        delta = diff(end["enc"], start["enc"])
        return {"kind": "observe", "board": self.board, "firmware_sha256": self.fw.sha,
                "seconds": seconds, "encoder_delta": delta, "suggested_encoder": dominant(delta)}


def validate_pulse(channel, duty, ms):
    if channel not in range(1, 5) or not 1 <= abs(duty) <= MAX_DUTY or not 20 <= ms <= MAX_MS:
        raise ValueError("通道1～4；占空比非零且绝对值≤30；时长20～500ms")


def reason(state):
    i = state["reason"]
    return REASONS[i] if 0 <= i < len(REASONS) else f"未知状态{i}"


def record(result):
    path = ROOT / "logs" / (result["kind"] + "_" + stamp() + ".json")
    result["time"] = datetime.now().astimezone().isoformat()
    save_json(path, result)
    print(json.dumps(result, ensure_ascii=False, indent=2))
    print("记录: " + str(path))


def label(run, wheel, forward, encoder=None):
    r = json.loads(Path(run).read_text(encoding="utf-8"))
    if r["kind"] != "pulse" or r["state"]["reason"] != 1:
        raise ValueError("只能标注完整执行的点动记录")
    e = encoder or r["suggested_encoder"]
    if e not in range(1, 5):
        raise ValueError("编码器变化不明确，请先手转确认，再指定 --encoder 1～4")
    count = r["encoder_delta"][e - 1]
    if abs(count) < 4:
        raise ValueError("编码器变化太少，不能可靠判断正负方向")
    physical = 1 if forward == "yes" else -1
    item = {"wheel": wheel, "wheel_cn": WHEELS[wheel], "motor": r["channel"], "encoder": e,
            "motor_sign": physical * (1 if r["duty"] > 0 else -1),
            "encoder_sign": physical * (1 if count > 0 else -1), "source": str(Path(run).resolve())}
    path = ROOT / "logs" / ("mapping_" + r["board"]["uid"] + ".json")
    data = json.loads(path.read_text(encoding="utf-8")) if path.exists() else {"board": r["board"], "wheels": {}}
    for key, old in data["wheels"].items():
        if key == wheel:
            if any(old[k] != item[k] for k in ("motor", "encoder", "motor_sign", "encoder_sign")):
                raise ValueError("与该轮已有记录矛盾，先核对记录；本次不会覆盖")
        elif old["motor"] == item["motor"] or old["encoder"] == item["encoder"]:
            raise ValueError("该输出或编码器已经分配给另一个轮子，先查接线/观察结果")
    data["wheels"][wheel] = item
    save_json(path, data)
    print("已记录，未修改主工程: " + str(path))
    print(json.dumps(item, ensure_ascii=False, indent=2))


def du_flash(ocd, tmp):
    raw = bytearray()
    for off in range(0, 262144, 8192):
        for n in range(3):
            try:
                tmp.unlink(missing_ok=True)
                ocd.cmd(f"dump_image {tcl_path(tmp)} {0x08000000 + off:#x} 8192", timeout=12)
                part = tmp.read_bytes()
                if len(part) != 8192:
                    raise RuntimeError("读取长度错误")
                raw.extend(part)
                break
            except RuntimeError as e:
                if n == 2:
                    raise RuntimeError(f"备份在偏移 {off:#x} 失败，尚未开始烧写。{e}") from e
                time.sleep(0.1)
    return raw


def flash(ocd, fw, name="MotorProbe"):
    board = ocd.identity()
    ocd.cmd("reset halt", timeout=10)
    # 仅烧写期间冻结看门狗；电机动力电源必须断开。
    ocd.cmd("mmw 0xE0042004 0x100 0")
    path = ROOT / "backups" / (board["uid"] + "_" + stamp() + ".bin")
    path.parent.mkdir(exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="stlink_") as td:
        tmp = Path(td) / "original.bin"
        path.write_bytes(du_flash(ocd, tmp))
    raw = path.read_bytes()
    if len(raw) != 262144:
        raise RuntimeError("原固件备份长度不对，取消烧录")
    save_json(path.with_suffix(".json"), {"board": board, "sha256": hashlib.sha256(raw).hexdigest()})
    print("原固件完整备份: " + str(path), flush=True)
    with tempfile.TemporaryDirectory(prefix="stlink_") as td:
        tmp = Path(td) / "car.elf"
        shutil.copyfile(fw.elf, tmp)
        ocd.cmd(f"program {tcl_path(tmp)} verify", timeout=60)
    ocd.cmd("reset run", timeout=10)
    time.sleep(0.3)
    fw.verify(ocd)
    if name == "MotorProbe":
        print("MotorProbe已烧录并核对，通过status确认待命后才能恢复电机供电。")
    else:
        print(name + "已烧录并核对。")


def restore(ocd, path):
    path = Path(path).resolve()
    meta = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
    board = ocd.identity()
    if board != meta["board"]:
        raise RuntimeError("这份备份不是当前芯片的，拒绝恢复")
    raw = path.read_bytes()
    if len(raw) != 262144 or hashlib.sha256(raw).hexdigest() != meta["sha256"]:
        raise RuntimeError("备份文件损坏，拒绝恢复")
    ocd.cmd("reset halt", timeout=10)
    ocd.cmd("mmw 0xE0042004 0x100 0")
    ocd.cmd(f"program {tcl_path(path)} 0x08000000 verify", timeout=60)
    print("原固件已恢复、校验，芯片保持暂停。请全部断电再上电，清除测试程序启动的IWDG。")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--elf", default=str(ROOT / "build" / "MotorProbe.elf"))
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("pins", help="只列当前假定的硬件引脚，不连接小车")
    sub.add_parser("status", help="核对固件并读取状态，不发运动指令")
    sub.add_parser("stop", help="停止并确认所有输出关闭")
    p = sub.add_parser("pulse", help="只点动一个通道一次；四轮必须架空")
    p.add_argument("--channel", type=int, required=True, choices=range(1, 5))
    p.add_argument("--duty", type=int, default=15, help="原始电气方向/占空比，默认+15，范围-30..30")
    p.add_argument("--ms", type=int, default=250)
    p = sub.add_parser("observe", help="关电机输出，仅观察手转编码器")
    p.add_argument("--seconds", type=float, default=5)
    p = sub.add_parser("label", help="标注一次点动记录，不连接硬件、不改主工程")
    p.add_argument("--run", required=True)
    p.add_argument("--wheel", choices=WHEELS, required=True)
    p.add_argument("--forward", choices=("yes", "no"), required=True, help="该次转动是否会推动车体向既定车头方向前进")
    p.add_argument("--encoder", type=int, choices=range(1, 5))
    for name in ("flash", "restore"):
        p = sub.add_parser(name)
        p.add_argument("--motor-power-off", action="store_true", required=True,
                       help="确认已断开电机/舵机动力电源，仅给主控供电")
        if name == "restore":
            p.add_argument("--backup", required=True)
    a = parser.parse_args(argv)
    if a.action == "pins":
        print(json.dumps(PINS, ensure_ascii=False, indent=2)); return
    if a.action == "label":
        label(a.run, a.wheel, a.forward, a.encoder); return
    if a.action == "pulse":
        validate_pulse(a.channel, a.duty, a.ms)
    if a.action == "observe" and not 0.2 <= a.seconds <= 60:
        raise ValueError("观察时长范围0.2～60秒")
    fw = None if a.action == "restore" else Firmware(a.elf)
    with OCD() as ocd:
        if a.action == "flash":
            flash(ocd, fw); return
        if a.action == "restore":
            restore(ocd, a.backup); return
        p = Probe(ocd, fw)
        if a.action == "status":
            state = p.state()
            print(json.dumps({"board": p.board, "state": state, "reason": reason(state)}, ensure_ascii=False, indent=2))
        elif a.action == "stop":
            print(p.stop())
        elif a.action == "pulse":
            record(p.pulse(a.channel, a.duty, a.ms))
        elif a.action == "observe":
            record(p.observe(a.seconds))


if __name__ == "__main__":
    for stream in (sys.stdout, sys.stderr):
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8")
    try:
        main()
    except KeyboardInterrupt:
        print("已中止；若通信中断，固件将依靠心跳超时停止。")
        raise SystemExit(130)
    except Exception as exc:
        print("错误: " + str(exc))
        raise SystemExit(1)
