import json
import os
import re
import shutil
import socket
import struct
import subprocess
import tempfile
import time
from collections import deque
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox
from du import ck_xinxi

OPENOCD = shutil.which("openocd") or r"D:\stm32+\tools\xpack\xpack-openocd-0.12.0-7\bin\openocd.exe"
ML = Path(__file__).resolve().parent
PROJ = ML.parent if (ML.parent / "CMakeLists.txt").is_file() else ML / "CarrotCup"
ELF_PATH = str(PROJ / "build" / "Debug" / "CarrotCup.elf")
TCL_PORT = 6666

MODES = {
    0: ("CAR_AUTO (自动循迹)", "#2563eb"),
    1: ("CAR_STOP (急停)", "#dc2626"),
    2: ("CAR_DRIVE (手动底盘)", "#16a34a"),
    3: ("CAR_ARM (机械臂模式)", "#d97706"),
}

KEY_BITS = [
    ("K3\n驾驶 / 停车", 0),
    ("K4\n机械臂 / 停车", 1),
    ("K5\n限位采点", 2),
    ("K6\n急停", 3),
    ("K8\n循迹 / 停车", 4),
    ("K1\n舵机只读扫描", 5),
    ("K2\n循迹标定", 6),
]

SERVOS = [
    ("通道0 · 夹爪夹子 (ID 004 / 左摇杆左右 w)", 4),
    ("通道1 · 龙门架   (ID 003 / 左摇杆上下 x)", 3),
    ("通道2 · 夹爪升降 (ID 002 / 右摇杆上下 s)", 2),
]

# ---------------- 轮速检测 ----------------
# 新板 E1～E4 对应 TIM1 / TIM3 / TIM5 / TIM4。
# 这里直接读定时器计数器 CNT，用两次读数之差除以实测时间算 RPM。
# 好处：不依赖固件 10 ms 采样（dt 异常时固件会报 pid_gz=9），也不受单次量化噪声影响。
TIM_BASE = {
    1: 0x40012C00, 2: 0x40000000, 3: 0x40000400, 4: 0x40000800,
    5: 0x40000C00, 6: 0x40001000, 7: 0x40001400, 8: 0x40013400,
}
TIM_CNT = 0x24          # TIMx->CNT 偏移
ENC_TIM = (1, 3, 5, 4)
WHEEL_NAMES = ("左前 LF", "左后 LR", "右前 RF", "右后 RR")
ENC_CPR_DEFAULT = 1061.0  # MG310 旧电机：13 线 × 减速比 20.409 × 4 倍频


def s32(v):
    return v - 0x100000000 if v >= 0x80000000 else v


class WheelMeter:
    """按编码器硬件计数器的增量测量四轮转速。

    每圈计数（CPR）与固件的 1061 保持一致，换电机只需改 cpr。
    符号按 lun_pz 的 bf 校正，因此正 RPM = 车头前进方向，与固件 target_rpm 同向。
    """

    def __init__(self):
        self.pairs = []       # [(timer_base, bf)]，顺序：左前、左后、右前、右后
        self.cpr = ENC_CPR_DEFAULT
        self.last = None
        self.last_t = None
        self.valid = False
        self.reason = "未连接"

    def setup(self, client, syms):
        self.valid = False
        self.pairs = []
        self.last = None
        self.last_t = None
        need = ("lun_pz", "lun_rpm", "target_rpm")
        miss = [k for k in need if k not in syms]
        if miss:
            self.reason = f"当前固件缺少符号 {miss}，请构建 CarrotCup 的 Debug 配置。"
            return False
        try:
            raw = client.read_words(syms["lun_pz"], 16)
        except Exception as exc:
            self.reason = f"读取 lun_pz 失败：{exc}"
            return False
        pairs, seen = [], set()
        for i in range(4):
            sc, bm, df, bf = (s32(v) for v in raw[i * 4:i * 4 + 4])
            if not (1 <= sc <= 4) or not (1 <= bm <= 4) or bm in seen:
                self.reason = f"lun_pz 第 {i + 1} 行轮位表非法：{sc, bm, df, bf}"
                return False
            if df not in (1, -1) or bf not in (1, -1):
                self.reason = f"lun_pz 第 {i + 1} 行符号非法：{sc, bm, df, bf}"
                return False
            seen.add(bm)
            pairs.append((TIM_BASE[ENC_TIM[bm - 1]], bf))
        self.pairs = pairs
        self.valid = True
        self.reason = "正常"
        return True

    def sample(self, client):
        """返回 [(rpm, dt)] × 4；首次调用或间隔过短返回 None。"""
        if not self.valid:
            return None
        t = time.perf_counter()
        now = []
        for base, _ in self.pairs:
            now.append(client.read_words(base + TIM_CNT, 1)[0] & 0xFFFF)
        prev, t0 = self.last, self.last_t
        self.last, self.last_t = now, t
        if prev is None or t0 is None:
            return None
        dt = t - t0
        if dt < 0.03:
            return None
        out = []
        for i, (_, bf) in enumerate(self.pairs):
            d = (now[i] - prev[i]) & 0xFFFF
            if d >= 0x8000:
                d -= 0x10000
            out.append((d * bf * 60.0 / (self.cpr * dt), dt))
        return out


# ---------------- 电压（ADC1 寄存器直读） ----------------
# 当前固件跳过 MX_ADC1_Init()，ADC 完全空闲，
# 所以这里直接开 ADC1 时钟、按单次转换轮询各通道，不需要改固件、不需要重新烧录。
ADC1_BASE = 0x40012400
GPIOC_CRL = 0x40011000              # PC2 的 MODE/CNF 在 CRL 的 bit 8~11
RCC_APB2ENR = 0x40021018
ADC_SR, ADC_CR1, ADC_CR2 = 0x00, 0x04, 0x08
ADC_SMPR1, ADC_SMPR2 = 0x0C, 0x10
ADC_SQR1, ADC_SQR3 = 0x2C, 0x34
ADC_DR = 0x4C

ADON, CAL, RSTCAL = 1 << 0, 1 << 2, 1 << 3
EXTTRIG, SWSTART, TSVREFE = 1 << 20, 1 << 22, 1 << 23
EOC = 1 << 1
VREF_CAL_ADDR = 0x1FFFF7BA          # 出厂 3.3 V 下的 VREFINT 读数（半字）

# (ADC 通道, 名称, 引脚, 是否是电池采样)
VOLT_CHANNELS = [
    (12, "电池", "PC2/IN12", True),
    (10, "备用 A", "PC0/IN10", False),
    (11, "备用 B", "PC1/IN11", False),
    (13, "备用 C", "PC3/IN13", False),
    (14, "S5 灰度", "PC4/IN14", False),
    (15, "S4 灰度", "PC5/IN15", False),
]
VOLT_INTERNAL = [17, 16]            # VREFINT、内部温度


class VoltageMeter:
    """读 ADC1：外部分压引脚、内部基准、芯片温度。

    注意：只有接过分压的电平才有意义。PC4/PC5 是灰度数字口（开漏+上拉），
    PC0/PC1 在当前固件里没被初始化，读到的是悬空或上拉电平，不能当电源电压用。
    """

    def __init__(self):
        self.valid = False
        self.reason = "未连接"
        self.base_cr2 = 0
        self.raw = {}
        self.vdda = 3.3
        self.vref_cal = 0
        self.tick = 0
        self.order = [c[0] for c in VOLT_CHANNELS] + VOLT_INTERNAL

    def setup(self, client):
        self.valid = False
        self.raw.clear()
        try:
            apb2 = client.read_words(RCC_APB2ENR, 1)[0]
            if not apb2 & (1 << 9):
                client.write_word(RCC_APB2ENR, apb2 | (1 << 9))
                time.sleep(0.01)
            # PC2 复位默认为浮空输入。
            # 改成模拟输入，关掉施密特触发器，分压读数更干净。
            crl = client.read_words(GPIOC_CRL, 1)[0]
            client.write_word(GPIOC_CRL, crl & ~(0xF << 8))
            client.write_word(ADC1_BASE + ADC_CR1, 0)       # 关闭扫描/间断/注入
            client.write_word(ADC1_BASE + ADC_SMPR1, 0)
            smpr2 = 0
            for i in range(8):                              # 通道 10~17：55.5 周期
                smpr2 |= 5 << (3 * i)
            client.write_word(ADC1_BASE + ADC_SMPR2, smpr2)
            base = ADON | EXTTRIG | (7 << 17) | TSVREFE     # 软件触发、开内部基准
            client.write_word(ADC1_BASE + ADC_CR2, base)
            time.sleep(0.005)
            client.write_word(ADC1_BASE + ADC_CR2, base | RSTCAL)
            for _ in range(20):
                if not client.read_words(ADC1_BASE + ADC_CR2, 1)[0] & RSTCAL:
                    break
            client.write_word(ADC1_BASE + ADC_CR2, base | CAL)
            for _ in range(20):
                if not client.read_words(ADC1_BASE + ADC_CR2, 1)[0] & CAL:
                    break
            self.base_cr2 = base
            word = client.read_words(VREF_CAL_ADDR & ~3, 1)[0]
            cal = (word >> (8 * (VREF_CAL_ADDR % 4))) & 0xFFF
            # 出厂校准值正常在 1200~1800 之间；擦除或读错时不要拿它算 VDDA
            self.vref_cal = cal if 1200 <= cal <= 1800 else 0
            client.read_words(ADC1_BASE + ADC_DR, 1)        # 清掉可能残留的 EOC/DR
            self.valid = True
            self.reason = "正常"
            return True
        except Exception as exc:
            self.reason = f"ADC 初始化失败：{exc}"
            return False

    def read_channel(self, client, ch):
        client.write_word(ADC1_BASE + ADC_SQR3, ch)
        client.write_word(ADC1_BASE + ADC_CR2, self.base_cr2 | SWSTART)
        time.sleep(0.001)                                   # 55.5 周期约 6 µs，留足余量
        for _ in range(3):
            if client.read_words(ADC1_BASE + ADC_SR, 1)[0] & EOC:
                break
            time.sleep(0.001)
        raw = client.read_words(ADC1_BASE + ADC_DR, 1)[0]    # 读 DR 同时清 EOC
        return raw & 0xFFF

    def poll_step(self, client):
        """每次界面刷新只采一个通道，全表约 0.8 s 扫完一遍。"""
        ch = self.order[self.tick % len(self.order)]
        self.tick += 1
        raw = self.read_channel(client, ch)
        hist = self.raw.setdefault(ch, deque(maxlen=5))
        hist.append(raw)
        if ch == 17:
            avg = sum(hist) / len(hist)
            if self.vref_cal and avg > 200:
                self.vdda = 3.3 * self.vref_cal / avg
        return ch

    def value(self, ch):
        hist = self.raw.get(ch)
        if not hist:
            return None
        return sum(hist) / len(hist) * self.vdda / 4095.0

    def temperature(self):
        v = self.value(16)
        if v is None:
            return None
        t = (1.43 - v) / 0.0043 + 25.0
        return t if -40.0 < t < 150.0 else None


def load_symbols(elf_path):
    out = subprocess.check_output(["arm-none-eabi-nm", elf_path], text=True)
    syms = {}
    for line in out.splitlines():
        parts = line.strip().split()
        if len(parts) >= 3 and re.fullmatch(r"[0-9a-fA-F]+", parts[0]):
            syms[parts[2]] = int(parts[0], 16)
    required = ("radio_control", "radio_frames")
    required += ("dj_jg", "hy_jl") if "dj_jg" in syms else ("servo_pos", "servo_sent", "servo_errors")
    missing = [k for k in required if k not in syms]
    if missing:
        raise RuntimeError(f"ELF 缺少符号: {missing}")
    return syms


class OpenOCDClient:
    def __init__(self):
        self.proc = None
        self.sock = None

    def start(self):
        self.stop()
        cmd = [
            OPENOCD,
            "-f", "interface/stlink.cfg",
            "-c", "transport select swd",
            "-f", "target/stm32f1x.cfg",
            "-c", "adapter speed 400",
            "-c", f"tcl_port {TCL_PORT}",
            "-c", "gdb_port disabled",
            "-c", "telnet_port disabled",
            "-c", "init",
        ]
        self.proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        )
        deadline = time.time() + 5.0
        while time.time() < deadline:
            if self.proc.poll() is not None:
                out = self.proc.stdout.read().decode("utf-8", errors="ignore") if self.proc.stdout else ""
                raise RuntimeError("OpenOCD 启动失败，请确认 ST-Link 已插在小车主板上并已上电。\n" + out[-400:])
            try:
                s = socket.create_connection(("127.0.0.1", TCL_PORT), timeout=0.3)
                s.settimeout(1.0)
                self.sock = s
                return
            except OSError:
                time.sleep(0.1)
        self.stop()
        raise RuntimeError("连接 OpenOCD 超时，请确认 ST-Link 连接小车正常。")

    def cmd(self, text):
        if not self.sock:
            raise RuntimeError("未连接")
        self.sock.sendall((text + "\x1a").encode("utf-8"))
        buf = bytearray()
        while True:
            chunk = self.sock.recv(4096)
            if not chunk:
                raise RuntimeError("OpenOCD 连接断开")
            buf.extend(chunk)
            if 0x1A in chunk:
                break
        return buf.split(b"\x1a", 1)[0].decode("ascii", errors="ignore").strip()

    def read_words(self, addr, count, width=32):
        resp = self.cmd(f"read_memory 0x{addr:08x} {width} {count}")
        vals = [int(tok, 16) for tok in re.findall(r"0x[0-9a-fA-F]+", resp)]
        if len(vals) != count:
            raise RuntimeError(f"读取内存失败: {resp}")
        return vals

    def write_word(self, addr, value):
        self.cmd(f"write_memory 0x{addr:08x} 32 0x{value & 0xFFFFFFFF:08x}")

    def verify_firmware(self, elf):
        with tempfile.TemporaryDirectory() as tmp:
            local, board = Path(tmp) / "local.bin", Path(tmp) / "board.bin"
            subprocess.run(["arm-none-eabi-objcopy", "-O", "binary", elf, local], check=True)
            expected = local.read_bytes()
            self.sock.settimeout(20)
            try:
                self.cmd(f"dump_image {{{board.as_posix()}}} 0x08000000 {len(expected)}")
                if not board.exists() or board.read_bytes() != expected:
                    raise RuntimeError("小车固件与本地 Debug 不一致，请烧录对应版本后再连接。")
            except Exception:
                self.stop()
                raise
            finally:
                if self.sock:
                    self.sock.settimeout(1)

    def stop(self):
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
        if self.proc:
            try:
                self.proc.terminate()
                self.proc.wait(timeout=1.5)
            except Exception:
                try:
                    self.proc.kill()
                except Exception:
                    pass
            self.proc = None


class MonitorApp:
    def __init__(self, root):
        self.root = root
        self.root.title("萝卜杯 · 小车遥控与舵机限位标定工具 (ST-Link 接小车)")
        self.root.geometry("940x860")
        self.client = OpenOCDClient()
        self.syms = {}
        self.connected = False
        self.err_streak = 0

        self.wheel = WheelMeter()
        self.w_target = [0, 0, 0, 0]
        self.w_tprev = [0, 0, 0, 0]
        self.w_rpm = [0.0, 0.0, 0.0, 0.0]     # 最近一次原始测量
        self.w_hist = [deque(maxlen=5) for _ in range(4)]
        self.w_avg = [0.0, 0.0, 0.0, 0.0]     # 最近 5 次滑动均值（界面与判定用）
        self.w_stat = [self._new_stat() for _ in range(4)]
        self.w_fault = 0
        self.w_tick = 0

        self.volt = VoltageMeter()
        self.v_ratio = self._load_ratio()      # 电池分压比 (R上+R下)/R下
        self.v_tick = 0

        self.cur_pos = [1500, 1500, 1500]
        self.seen_min = [1500, 1500, 1500]
        self.seen_max = [1500, 1500, 1500]
        self.rec_neg = [None, None, None]
        self.rec_home = [1500, 1500, 1500]
        self.rec_pos = [None, None, None]

        self._build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self._on_close)

    def _build_ui(self):
        top = ttk.Frame(self.root, padding=10)
        top.pack(fill="x")
        self.btn_conn = ttk.Button(top, text="连接小车 ST-Link", command=self.toggle_connect)
        self.btn_conn.pack(side="left")
        self.lbl_status = ttk.Label(top, text="状态：未连接（请将 ST-Link 插在小车主板上，不是遥控器）", foreground="#dc2626")
        self.lbl_status.pack(side="left", padx=12)

        # Mode & Radio
        mode_frame = ttk.LabelFrame(self.root, text="当前模式与无线链路", padding=10)
        mode_frame.pack(fill="x", padx=10, pady=5)
        self.lbl_mode = tk.Label(mode_frame, text="未连接", font=("Microsoft YaHei UI", 16, "bold"), fg="#64748b")
        self.lbl_mode.pack(side="left", padx=8)
        self.lbl_radio = ttk.Label(mode_frame, text="无线: -- | 帧数: 0 | 舵机发包: 0 (错: 0)")
        self.lbl_radio.pack(side="right", padx=8)

        self.det_nb = ttk.Notebook(self.root)
        self.det_nb.pack(fill="x", padx=10, pady=5)
        wheel_tab = ttk.Frame(self.det_nb, padding=2)
        volt_tab = ttk.Frame(self.det_nb, padding=2)
        self.det_nb.add(wheel_tab, text="轮速（编码器实测）")
        self.det_nb.add(volt_tab, text="电压（ADC 实测）")
        self._build_wheel_ui(wheel_tab)
        self._build_volt_ui(volt_tab)

        # Keys
        key_frame = ttk.LabelFrame(self.root, text="遥控器实时按键（按下亮绿）", padding=10)
        key_frame.pack(fill="x", padx=10, pady=5)
        self.key_labels = {}
        for name, bit in KEY_BITS:
            lbl = tk.Label(
                key_frame, text=name, width=10, height=2,
                bg="#e2e8f0", fg="#334155", relief="ridge", font=("Microsoft YaHei UI", 9, "bold")
            )
            lbl.pack(side="left", padx=4, expand=True, fill="x")
            self.key_labels[bit] = lbl

        # Sticks
        stick_frame = ttk.LabelFrame(self.root, text="四轴摇杆：当前值 [采样最小值，最大值]", padding=10)
        stick_frame.pack(fill="x", padx=10, pady=5)
        self.stick_vars = {}
        self.axis_ranges = {}
        for key, title in [
            ("x", "左摇杆上下 (前后 / 龙门架)"),
            ("w", "左摇杆左右 (转向 / 夹爪)"),
            ("s", "右摇杆上下 (s / 夹爪升降)"),
            ("y", "右摇杆左右 (y / 底盘横移)"),
        ]:
            f = ttk.Frame(stick_frame)
            f.pack(side="left", expand=True, fill="x", padx=4)
            ttk.Label(f, text=title).pack()
            v = tk.StringVar(value="0")
            self.stick_vars[key] = v
            tk.Label(f, textvariable=v, font=("Consolas", 14, "bold"), fg="#0f172a").pack()

        # Servos
        servo_frame = ttk.LabelFrame(self.root, text="车端舵机指令（K4 切机械臂模式）", padding=10)
        servo_frame.pack(fill="both", expand=True, padx=10, pady=5)
        self.servo_frame = servo_frame
        self.new_ui = "dj_jg" in load_symbols(ELF_PATH)
        self.servo_ui = []
        for idx, (title, sid) in enumerate(SERVOS):
            row = ttk.Frame(servo_frame, padding=(0, 6))
            row.pack(fill="x")
            ttk.Label(row, text=title, width=38, font=("Microsoft YaHei UI", 10, "bold")).pack(side="left")
            pos_var = tk.StringVar(value="当前: 1500")
            tk.Label(row, textvariable=pos_var, width=12, font=("Consolas", 12, "bold"), fg="#0369a1").pack(side="left")
            mm_var = tk.StringVar(value="记录: [1500 ~ 1500]")
            ttk.Label(row, textvariable=mm_var, width=24 if idx == 1 else 40).pack(side="left")

            self.servo_ui.append((pos_var, mm_var))
            if self.new_ui or idx != 1:
                continue
            ttk.Button(row, text="记反向", width=7, command=lambda i=idx: self.mark(i, "neg")).pack(side="left", padx=2)
            ttk.Button(row, text="记中位", width=7, command=lambda i=idx: self.mark(i, "home")).pack(side="left", padx=2)
            ttk.Button(row, text="记正向", width=7, command=lambda i=idx: self.mark(i, "pos")).pack(side="left", padx=2)

        text_wrap = ttk.Frame(servo_frame)
        text_wrap.pack(fill="both", expand=True, pady=(8, 4))
        self.txt_code = tk.Text(text_wrap, height=6 if self.new_ui else 4,
                                font=("Consolas", 10), wrap="word" if self.new_ui else "none")
        sb = ttk.Scrollbar(text_wrap, orient="vertical", command=self.txt_code.yview)
        self.txt_code.configure(yscrollcommand=sb.set)
        self.txt_code.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")
        if self.new_ui:
            servo_frame.config(text="舵机回读与落地横移记录")
            self.txt_code.insert("1.0", "连接后读取舵机回包和落地横移记录。停车时可按 K1 扫描舵机。")
            self.txt_code.config(state="disabled")
            return

        btns = ttk.Frame(servo_frame)
        btns.pack(fill="x")
        ttk.Button(btns, text="清空 Min/Max 记录", command=self.reset_minmax).pack(side="left")
        ttk.Button(btns, text="复制 range[3] 代码", command=self.copy_code).pack(side="right")
        self._refresh_code()

    # ---------------- 轮速检测 ----------------
    @staticmethod
    def _new_stat():
        return {
            "samples": 0, "span": 0.0,
            "n": 0, "sum_raw": 0.0, "sum_tgt": 0.0,
            "lo": None, "hi": None, "max_dev": 0.0,
            "stall": 0.0, "rev": 0.0,
        }

    def _build_wheel_ui(self, parent):
        frame = ttk.LabelFrame(parent, text="轮速检测（编码器计数器实测，正值为车头前进方向）", padding=(10, 6))
        frame.pack(fill="both", expand=True)
        self.wheel_frame = frame

        head = ttk.Frame(frame)
        head.pack(fill="x")
        for text, width, anchor in (("轮位", 12, "w"), ("实测 RPM", 11, "e"),
                                    ("目标", 7, "e"), ("明细", 30, "w"), ("判定", 11, "w")):
            ttk.Label(head, text=text, width=width, anchor=anchor).pack(side="left")

        self.wheel_rows = []
        for name in WHEEL_NAMES:
            row = ttk.Frame(frame)
            row.pack(fill="x", pady=1)
            tk.Label(row, text=name, width=12, anchor="w",
                     font=("Microsoft YaHei UI", 10, "bold")).pack(side="left")
            rpm_var = tk.StringVar(value="—")
            rpm_lbl = tk.Label(row, textvariable=rpm_var, width=11, anchor="e",
                               font=("Consolas", 15, "bold"), fg="#64748b")
            rpm_lbl.pack(side="left")
            tgt_var = tk.StringVar(value="—")
            tk.Label(row, textvariable=tgt_var, width=7, anchor="e",
                     font=("Consolas", 10)).pack(side="left")
            det_var = tk.StringVar(value="未连接")
            ttk.Label(row, textvariable=det_var, width=30, anchor="w").pack(side="left")
            jd_var = tk.StringVar(value="—")
            jd_lbl = tk.Label(row, textvariable=jd_var, width=11, anchor="w",
                              font=("Microsoft YaHei UI", 9, "bold"), fg="#64748b")
            jd_lbl.pack(side="left")
            self.wheel_rows.append((rpm_var, tgt_var, det_var, jd_var, jd_lbl, rpm_lbl))

        btns = ttk.Frame(frame)
        btns.pack(fill="x", pady=(5, 0))
        ttk.Button(btns, text="清零统计", command=self.reset_wheel).pack(side="left")
        ttk.Button(btns, text="复制轮速报告", command=self.copy_wheel_report).pack(side="left", padx=6)
        self.lbl_wheel_note = ttk.Label(btns, text="提示：车轮架空，K3 进入驾驶后推杆即可测量", foreground="#64748b")
        self.lbl_wheel_note.pack(side="left", padx=10)

    def _volt_cfg_path(self):
        return Path(__file__).with_name("voltage_cfg.json")

    def _load_ratio(self):
        try:
            data = json.loads(self._volt_cfg_path().read_text(encoding="utf-8"))
            r = float(data.get("ratio", 0))
            return r if 1.0 <= r <= 50.0 else 0.0
        except Exception:
            return 0.0

    def _save_ratio(self):
        try:
            self._volt_cfg_path().write_text(
                json.dumps({"ratio": self.v_ratio}, ensure_ascii=False), encoding="utf-8")
        except Exception:
            pass

    def _apply_ratio(self):
        try:
            r = float(self.ent_ratio.get().strip())
        except ValueError:
            r = 0.0
        if r and not (1.0 <= r <= 50.0):
            messagebox.showwarning("分压比范围", "分压比应在 1.0 ~ 50.0 之间，例如 1/11 分压填 11。")
            return
        self.v_ratio = r if r else 0.0
        self._save_ratio()
        self._refresh_volt()

    def _build_volt_ui(self, parent):
        box = ttk.Frame(parent)
        box.pack(fill="both", expand=True)
        self.volt_rows = {}

        for block in range(2):
            c = block * 3
            ttk.Label(box, text="通道", width=13).grid(row=0, column=c, sticky="w")
            ttk.Label(box, text="引脚电压", width=9, anchor="e").grid(row=0, column=c + 1, sticky="e")
            ttk.Label(box, text="备注", width=18, anchor="w").grid(row=0, column=c + 2, sticky="w", padx=(4, 12))

        for i, (ch, name, pin, is_bat) in enumerate(VOLT_CHANNELS):
            r = 1 + i % 3
            c = (i // 3) * 3
            ttk.Label(box, text=f"{name} {pin}", width=13).grid(row=r, column=c, sticky="w")
            vv = tk.StringVar(value="—")
            vl = tk.Label(box, textvariable=vv, width=9, anchor="e",
                          font=("Consolas", 11, "bold"), fg="#0369a1")
            vl.grid(row=r, column=c + 1, sticky="e")
            xx = tk.StringVar(value="")
            ttk.Label(box, textvariable=xx, width=18, anchor="w").grid(
                row=r, column=c + 2, sticky="w", padx=(4, 12))
            self.volt_rows[ch] = (vv, xx, vl)

        self.lbl_volt_sum = ttk.Label(box, text="未连接", foreground="#64748b")
        self.lbl_volt_sum.grid(row=4, column=0, columnspan=6, sticky="w", pady=(4, 2))

        bar = ttk.Frame(box)
        bar.grid(row=5, column=0, columnspan=6, sticky="w")
        ttk.Label(bar, text="电池分压比 (R上+R下)/R下").pack(side="left")
        self.ent_ratio = ttk.Entry(bar, width=7)
        self.ent_ratio.pack(side="left", padx=6)
        self.ent_ratio.insert(0, f"{self.v_ratio:.1f}" if self.v_ratio else "")
        self.ent_ratio.bind("<Return>", lambda _e: self._apply_ratio())
        ttk.Button(bar, text="应用", width=6, command=self._apply_ratio).pack(side="left")

        ttk.Label(
            box,
            text="只有接了分压的引脚才有意义：PC2/IN12 是 .ioc 里唯一配成模拟输入的一路；"
                 "PC4/PC5 是灰度开漏数字口，PC0/PC1 在当前固件里未初始化，读到的是悬空或上拉电平。",
            foreground="#64748b", wraplength=820, justify="left").grid(
            row=6, column=0, columnspan=6, sticky="w", pady=(4, 0))

    def _refresh_volt(self):
        if not self.connected:
            for ch, (vv, xx, _vl) in self.volt_rows.items():
                vv.set("—")
                xx.set("未连接")
            self.lbl_volt_sum.config(text="未连接", foreground="#64748b")
            return
        if not self.volt.valid:
            for ch, (vv, xx, _vl) in self.volt_rows.items():
                vv.set("—")
                xx.set("不可用")
            self.lbl_volt_sum.config(text=self.volt.reason, foreground="#dc2626")
            return

        for ch, name, pin, is_bat in VOLT_CHANNELS:
            vv, xx, vl = self.volt_rows[ch]
            v = self.volt.value(ch)
            if v is None:
                vv.set("—")
                xx.set("采样中")
                continue
            vv.set(f"{v:.2f} V")
            if is_bat:
                if self.v_ratio:
                    bat = v * self.v_ratio
                    xx.set(f"≈ {bat:.2f} V 电池")
                    vl.config(fg="#16a34a" if bat >= 7.6 else "#ca8a04" if bat >= 7.2 else "#dc2626")
                else:
                    xx.set("填分压比后换算")
                    vl.config(fg="#0369a1")
            else:
                xx.set("灰度数字口" if ch in (14, 15) else "未接分压")
                vl.config(fg="#0369a1")

        t = self.volt.temperature()
        sum_text = f"VDDA {self.volt.vdda:.2f} V（VREFINT 出厂校准 {self.volt.vref_cal}）"
        if t is not None:
            sum_text += f"   芯片温度 {t:.0f} ℃"
        self.lbl_volt_sum.config(text=sum_text, foreground="#475569")

    def reset_wheel(self):
        self.w_stat = [self._new_stat() for _ in range(4)]
        self.w_rpm = [0.0, 0.0, 0.0, 0.0]
        self.w_avg = [0.0, 0.0, 0.0, 0.0]
        self.w_tprev = [0, 0, 0, 0]
        for hist in self.w_hist:
            hist.clear()
        self.wheel.last = None
        self.wheel.last_t = None
        self._refresh_wheel()

    def _wheel_accumulate(self, i, rpm, dt, tgt):
        # 目标方向变化（含从 0 起步）时丢掉旧窗口，避免起步阶段被 0 拉低
        prev = self.w_tprev[i]
        if (tgt > 0) - (tgt < 0) != (prev > 0) - (prev < 0):
            self.w_hist[i].clear()
        self.w_tprev[i] = tgt
        self.w_rpm[i] = rpm
        self.w_hist[i].append(rpm)
        self.w_avg[i] = sum(self.w_hist[i]) / len(self.w_hist[i])
        st = self.w_stat[i]
        st["samples"] += 1
        st["span"] += dt
        if abs(tgt) >= 20:
            st["n"] += 1
            st["sum_raw"] += rpm
            st["sum_tgt"] += tgt
            st["max_dev"] = max(st["max_dev"], abs(rpm - tgt) / abs(tgt))
            st["lo"] = rpm if st["lo"] is None else min(st["lo"], rpm)
            st["hi"] = rpm if st["hi"] is None else max(st["hi"], rpm)
            if abs(rpm) < 8:
                st["stall"] += dt
            if rpm * tgt < -25:
                st["rev"] += dt

    def _wheel_verdict(self, tgt, rpm, st):
        if abs(tgt) >= 20:
            if rpm * tgt < 0 and abs(rpm) >= 25:
                return "反向", "#dc2626"
            if abs(rpm) < 8 and st["stall"] >= 0.45:
                return "不转", "#dc2626"
            dev = (rpm - tgt) / abs(tgt)
            if abs(dev) > 0.35:
                return f"偏差{dev:+.0%}", "#d97706"
            if abs(dev) > 0.15:
                return f"偏差{dev:+.0%}", "#ca8a04"
            return "正常", "#16a34a"
        if abs(rpm) > 6:
            return "空转", "#64748b"
        return "待机", "#64748b"

    def _refresh_wheel(self):
        targets = self.w_target
        for i in range(4):
            rpm_var, tgt_var, det_var, jd_var, jd_lbl, rpm_lbl = self.wheel_rows[i]
            st = self.w_stat[i]
            rpm = self.w_avg[i] if st["samples"] else 0.0
            tgt = targets[i]
            rpm_var.set(f"{rpm:+.1f}" if abs(rpm) >= 0.05 else "0.0")
            tgt_var.set(f"{tgt:+d}" if tgt else "0")
            if st["n"]:
                mean = st["sum_raw"] / st["n"]
                det_var.set(f"均 {mean:+.1f}  峰 {st['lo']:+.0f}~{st['hi']:+.0f}")
            else:
                det_var.set(f"有效采样 0 / 共 {st['samples']}")
            text, color = self._wheel_verdict(tgt, rpm, st)
            jd_var.set(text)
            jd_lbl.config(fg=color)
            rpm_lbl.config(fg="#0f172a" if st["n"] else "#64748b")

        if not self.connected:
            self.lbl_wheel_note.config(
                text="提示：车轮架空，K3 进入驾驶后推杆即可测量", foreground="#64748b")
            return
        if not self.wheel.valid:
            self.lbl_wheel_note.config(text=self.wheel.reason, foreground="#dc2626")
            return

        total = self.w_stat[0]["samples"]
        span = self.w_stat[0]["span"]
        spread = self._wheel_spread()
        fault = ""
        if self.w_fault:
            if 1 <= self.w_fault <= 4:
                fault = f"   固件故障码 {self.w_fault}（{WHEEL_NAMES[self.w_fault - 1]} 不转）"
            elif 5 <= self.w_fault <= 8:
                fault = f"   固件故障码 {self.w_fault}（{WHEEL_NAMES[self.w_fault - 5]} 反馈反向）"
            else:
                fault = f"   固件故障码 {self.w_fault}（采样间隔异常）"
        self.lbl_wheel_note.config(
            text=f"采样 {total} 次 / {span:.1f} s   四轮极差 {spread}{fault}",
            foreground="#dc2626" if fault else "#475569")

    def _wheel_spread(self):
        """四轮同向同时受控时的速度极差，用于判断四轮是否等速。"""
        active = [i for i in range(4) if abs(self.w_target[i]) >= 20]
        if len(active) != 4:
            return "—"
        if len({1 if self.w_target[i] > 0 else -1 for i in active}) != 1:
            return "—"
        mags = [abs(self.w_avg[i]) for i in active]
        if min(mags) <= 20:
            return "—"
        base = sum(mags) / len(mags)
        return f"{(max(mags) - min(mags)) / base:.0%}"

    def copy_wheel_report(self):
        w = self.wheel
        lines = [
            f"轮速检测报告  {time.strftime('%Y-%m-%d %H:%M:%S')}",
            f"每圈计数 CPR = {w.cpr:.0f}（MG310 旧电机；换电机需同步修改）",
            "RPM 由工具读取 TIMx->CNT 增量除以实测时间得到，已按 lun_pz 的 bf 校正方向，正值为车头前进方向。",
            "",
        ]
        for i, name in enumerate(WHEEL_NAMES):
            st = self.w_stat[i]
            if not st["n"]:
                lines.append(f"{name}：无有效采样（共 {st['samples']} 次，目标未超过 20 RPM）")
                continue
            mean = st["sum_raw"] / st["n"]
            tgt = st["sum_tgt"] / st["n"]
            text, _ = self._wheel_verdict(tgt, mean, st)
            lines.append(
                f"{name}：均值 {mean:+.1f} RPM，目标 {tgt:+.1f}，范围 {st['lo']:+.1f}~{st['hi']:+.1f}，"
                f"最大偏差 {st['max_dev']:.0%}，{text}")
            lines.append(f"    有效样本 {st['n']} / 共 {st['samples']} 次，"
                         f"窗口 {st['span']:.1f} s，不转累计 {st['stall']:.1f} s，反向累计 {st['rev']:.1f} s")
        lines.append("")
        lines.append(f"四轮极差（同向同时受控）：{self._wheel_spread()}")
        lines.append(f"固件故障码 pid_gz = {self.w_fault}"
                     "（1~4 对应轮不转，5~8 对应轮反馈反向，9 采样间隔异常）")
        lines.append("判读：正常 = 偏差 ≤15%；偏差 = 15%~35%；超过 35%、不转或反向需查接线、电机正负与编码器正负。")
        code = "\n".join(lines)
        self.root.clipboard_clear()
        self.root.clipboard_append(code)
        messagebox.showinfo("已复制", "轮速检测报告已复制到剪贴板。")

    def mark(self, i, kind):
        v = self.cur_pos[i]
        if kind == "neg":
            self.rec_neg[i] = v
        elif kind == "home":
            self.rec_home[i] = v
        elif kind == "pos":
            self.rec_pos[i] = v
        self._refresh_code()

    def reset_minmax(self):
        self.axis_ranges.clear()
        for i in range(3):
            self.seen_min[i] = self.cur_pos[i]
            self.seen_max[i] = self.cur_pos[i]
            self.rec_neg[i] = None
            self.rec_pos[i] = None
        self._refresh_code()

    def _refresh_code(self):
        lines = ["static volatile ServoRange range[3] = {"]
        names = ["夹爪夹子 (w)", "龙门架 (x)", "夹爪升降 (s)"]
        for i, (_, sid) in enumerate(SERVOS):
            if i != 1:
                lines.append(f"    {{{sid}, 0, 1500, 0}},  /* {names[i]}，速度控制 */")
                continue
            neg = self.rec_neg[i] if self.rec_neg[i] is not None else self.seen_min[i]
            home = self.rec_home[i]
            pos = self.rec_pos[i] if self.rec_pos[i] is not None else self.seen_max[i]
            lines.append(f"    {{{sid}, {neg}, {home}, {pos}}},  /* {names[i]} */")
        lines.append("};")
        self.txt_code.delete("1.0", "end")
        self.txt_code.insert("1.0", "\n".join(lines))

    def copy_code(self):
        code = self.txt_code.get("1.0", "end").strip()
        self.root.clipboard_clear()
        self.root.clipboard_append(code)
        messagebox.showinfo("已复制", "已复制舵机标定参数。")

    def toggle_connect(self):
        if self.connected:
            self.connected = False
            self.client.stop()
            self.wheel.valid = False
            self.wheel.reason = "已断开连接"
            self.volt.valid = False
            self.volt.reason = "已断开连接"
            self._refresh_wheel()
            self._refresh_volt()
            self.btn_conn.config(text="连接小车 ST-Link")
            self.lbl_status.config(text="状态：已断开", foreground="#dc2626")
            return
        try:
            self.syms = load_symbols(ELF_PATH)
            self.client.start()
            self.client.verify_firmware(ELF_PATH)
            self.axis_ranges.clear()
            self.wheel.setup(self.client, self.syms)
            self.volt.setup(self.client)
            self.w_fault = 0
            self.reset_wheel()
            self.connected = True
            self.btn_conn.config(text="断开连接")
            self.lbl_status.config(text="状态：已连接小车 ST-Link", foreground="#16a34a")
            self.root.after(100, self.poll)
        except Exception as e:
            self.client.stop()
            messagebox.showerror("连接失败", str(e))

    def poll(self):
        if not self.connected:
            return
        try:
            w_ctrl = self.client.read_words(self.syms["radio_control"], 6)
            raw = b"".join(struct.pack("<I", w) for w in w_ctrl)
            mode = raw[0]
            x, y, w, s = struct.unpack_from("<hhhh", raw, 2)
            keys = raw[10]
            link_ok = raw[17]

            frames = self.client.read_words(self.syms["radio_frames"], 1)[0]

            m_text, m_color = MODES.get(mode, (f"未知({mode})", "#64748b"))
            self.lbl_mode.config(text=m_text, fg=m_color)
            self.lbl_radio.config(
                text=f"无线：{'已连接' if link_ok else '未连接'} | 帧数 {frames}"
            )

            for bit, lbl in self.key_labels.items():
                if keys & (1 << bit):
                    lbl.config(bg="#22c55e", fg="#ffffff")
                else:
                    lbl.config(bg="#e2e8f0", fg="#334155")

            for axis, value in zip("xyws", (x, y, w, s)):
                lo, hi = self.axis_ranges.get(axis, (value, value))
                lo, hi = min(lo, value), max(hi, value)
                self.axis_ranges[axis] = lo, hi
                self.stick_vars[axis].set(f"{value}  [{lo}, {hi}]")

            if self.wheel.valid:
                self.w_target = self.signed_words("target_rpm", 4)
                self.w_fault = self.signed_words("pid_gz", 1)[0] if "pid_gz" in self.syms else 0
                # 读 4 个硬件计数器要 4 次 SWD 往返；每两轮刷新采一次（约 200 ms），
                # 窗口更长、噪声更低，也不会拖慢界面刷新。
                self.w_tick += 1
                if self.w_tick % 2 == 0:
                    samples = self.wheel.sample(self.client)
                    if samples:
                        for i, (rpm, dt) in enumerate(samples):
                            self._wheel_accumulate(i, rpm, dt, self.w_target[i])
            self._refresh_wheel()

            if self.volt.valid:
                self.v_tick += 1
                if self.v_tick % 2 == 0:
                    try:
                        self.volt.poll_step(self.client)
                    except Exception as exc:
                        self.volt.valid = False
                        self.volt.reason = f"ADC 读取失败：{exc}"
            self._refresh_volt()

            self.poll_details()
            self.err_streak = 0
            self.lbl_status.config(text="状态：已连接小车 ST-Link (实时刷新中)", foreground="#16a34a")
        except Exception:
            self.err_streak += 1
            if self.err_streak <= 5:
                self.lbl_status.config(text=f"状态：SWD 读取失败，自动重试 ({self.err_streak}/5)", foreground="#d97706")
                self.root.after(250, self.poll)
                return
            try:
                self.client.start()
                self.client.verify_firmware(ELF_PATH)
                self.err_streak = 0
            except Exception as exc:
                self.lbl_status.config(text=str(exc), foreground="#dc2626")
                self.root.after(1000, self.poll)
                return
        self.root.after(100, self.poll)

    def poll_details(self):
        if self.new_ui:
            dj = self.signed_words("dj_jg", 24)
            for i, (pos, note) in enumerate(self.servo_ui):
                _, status, mode, start, target, actual, _, _ = dj[i*8:i*8+8]
                pos.set(f"位置 {actual if actual >= 0 else start if start >= 0 else '—'}")
                note.set(f"模式 {mode if mode >= 0 else '—'}    状态 {status}    目标 {target if target >= 0 else '—'}")
            data = self.signed_words("hy_jl", 22)
            qb = self.signed_words("hy_qb", 8) if "hy_qb" in self.syms else None
            gz_hy = self.signed_words("hy_gz", 2) if "hy_gz" in self.syms else None
            lines = ck_xinxi(self.syms, self.client.read_words, dj[::8])
            lines.append("轮序：左前、左后、右前、右后")
            for i, label in enumerate(("平移杆负向", "平移杆正向")):
                n, ms, y, *vals = data[i*11:i*11+11]
                lines.append(f"{label}  {ms} ms  摇杆 {y}  PWM峰值 {vals[:4]}  编码器 {vals[4:]}"
                             if n else f"{label}  等待一次横移后回中")
                if n and qb is not None:
                    lines.append(f"各轮起转 {qb[i*4:i*4+4]} ms（-1 表示未测到）")
                if n and gz_hy is not None and gz_hy[i]:
                    lines.append(f"本次因底盘保护中止，故障码 {gz_hy[i]}")
            if "yd_jl" in self.syms:
                yd = self.signed_words("yd_jl", 44)
                mb = self.signed_words("yd_mb", 24)
                for i, label in enumerate(("后退", "前进", "右转", "左转")):
                    n, ms, _, *v = yd[i*11:i*11+11]
                    if not n or not ms:
                        continue
                    rpm = [round(z*60000/(1061*ms)) for z in v[4:]]
                    k = (i+2)*4
                    lines.append(f"{label} {ms} ms  实际 {rpm} RPM  目标 {mb[k:k+4]}  PWM峰值 {v[:4]}")
            if "pid_gz" in self.syms:
                gz = self.signed_words("pid_gz", 1)[0]
                rpm = self.signed_words("lun_rpm", 4)
                target = self.signed_words("target_rpm", 4)
                lines.append(f"轮速 {rpm} RPM  目标 {target} RPM  最近故障 {gz}")
                a = self.syms["Gray"]
                raw = self.client.read_words(a & ~3, 1)[0]
                lines.append(f"灰度 S1～S5  {(raw >> (8*(a % 4))) & 31:05b}")
                if "gray_cal" in self.syms:
                    a = self.syms["gray_cal"]
                    raw = self.client.read_words(a & ~3, 1)[0]
                    cal = (raw >> (8*(a % 4))) & 255
                    names = ("白底按 K2", "中间探头压黑线再按 K2", "通过，可按 K8", "没量到居中黑线，放正后重按 K2")
                    lines.append("循迹标定：" + (names[cal] if cal < len(names) else "未知"))
            text = "\n".join(lines)
            if self.txt_code.get("1.0", "end-1c") != text:
                top = self.txt_code.yview()[0]
                self.txt_code.config(state="normal")
                self.txt_code.delete("1.0", "end")
                self.txt_code.insert("1.0", text)
                self.txt_code.yview_moveto(top)
                self.txt_code.config(state="disabled")
            return
        if "servo_pos" in self.syms:
            spos = self.signed_words("servo_pos", 3)
            jog = self.client.read_words(self.syms["servo_jog_info"], 9) if "servo_jog_info" in self.syms else None
            changed = False
            for i in range(3):
                p = spos[i]
                self.cur_pos[i] = p
                if p < self.seen_min[i]:
                    self.seen_min[i] = p
                    changed = True
                if p > self.seen_max[i]:
                    self.seen_max[i] = p
                    changed = True
                pos_var, mm_var = self.servo_ui[i]
                pos_var.set(f"指令: {p}")
                if i != 1 and jog is not None:
                    last, count, state = jog[3*i:3*i+3]
                    labels = ("未启用", "等摇杆回中", "待拨杆", "点动中", "正在停止")
                    status = labels[state] if state < len(labels) else "未知"
                    mm_var.set(f"{status}  最近: {last or '—'}  点动: {count} 次")
                else:
                    mm_var.set(f"记录: [{self.seen_min[i]} ~ {self.seen_max[i]}]")
            if changed:
                self._refresh_code()

    def signed_words(self, name, count):
        vals = self.client.read_words(self.syms[name], count)
        return [v if v < 0x80000000 else v - 0x100000000 for v in vals]

    def _on_close(self):
        self.connected = False
        self.client.stop()
        self.root.destroy()


if __name__ == "__main__":
    root = tk.Tk()
    MonitorApp(root)
    root.mainloop()
