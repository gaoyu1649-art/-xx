"""用 ST-Link 读取首测结果，保持主控运行。"""
import argparse
from contextlib import ExitStack
from pathlib import Path
import struct
import subprocess
import sys
import tempfile
import time

ML = Path(__file__).resolve().parent
from motor_probe import OCD, flash, signed, tcl_path, tool

ELF = ML.parent / "build" / "Debug" / "CarrotCup.elf"
DX = {"dj_jg": 96, "dj_wc": 1, "dj_jt": 1, "dp_ok": 1, "lun_zb": 16, "lun_js": 16}
DX_KX = {"hy_jl": 88, "lun_rpm": 16, "target_rpm": 16, "pid_gz": 4, "Gray": 1,
         "ck_tan": 60, "ck_tan_wc": 1, "ck_uart_cuo": 4, "hy_qb": 32,
         "ck_jl": 216, "ck_tj": 16, "ck_tan_jd": 4, "ck_tan_bm": 32,
         "Gray_Raw": 1, "gray_cal": 1, "hy_gz": 8, "pid_ting": 1,
         "yd_jl": 176, "yd_gz": 16, "yd_qb": 64, "yd_mb": 96}
ZT = ["待测", "地址无效或重复", "模式无回复或为非位置模式", "位置回包无效",
      "已读回，模式或限位尚未匹配", "越过限位或步长", "两次起点不一致", "试动中",
      "运动指令发送失败", "方向异常或未到位", "已中止", "本次动作与释力应答通过", "释力未获确认"]


def dizhi(elf):
    s = subprocess.check_output([tool("arm-none-eabi-nm"), "-S", "--defined-only", elf.name],
                                cwd=elf.parent, text=True)
    dz = {}
    for line in s.splitlines():
        p = line.split()
        if len(p) != 4 or (p[3] not in DX and p[3] not in DX_KX):
            continue
        a, n = int(p[0], 16), int(p[1], 16)
        if n != DX.get(p[3], DX_KX.get(p[3])) or not 0x20000000 <= a <= 0x2000C000 - n:
            raise ValueError("固件里的状态表不匹配")
        dz[p[3]] = a
    if not DX.keys() <= dz.keys():
        raise ValueError("固件缺少新车状态表")
    return dz


class GuJian:
    def __init__(self, elf):
        self.elf = elf

    def verify(self, lj):
        with tempfile.TemporaryDirectory() as ml:
            b = Path(ml) / "local.bin"
            subprocess.run([tool("arm-none-eabi-objcopy"), "-O", "binary", self.elf.name, str(b)],
                           cwd=self.elf.parent, check=True)
            ck = Path(ml) / "che.bin"
            lj.cmd(f"dump_image {tcl_path(ck)} 0x08000000 {b.stat().st_size}", timeout=30)
            if b.read_bytes() != ck.read_bytes():
                raise ValueError(f"板上固件与本机 {self.elf.name} 不一致，无法解读")


def ck_xinxi(dz, read, bhs):
    lines = []
    if "ck_tj" in dz:
        fa, sb, shou, you = read(dz["ck_tj"], 4)
        lines.append(f"舵机串口累计  发送成功 {fa}  失败 {sb}  收到 {shou} 字节  有效帧 {you}")
    if "ck_uart_cuo" in dz:
        lines.append(f"舵机串口硬件错误 {read(dz['ck_uart_cuo'], 1)[0]}")
    if "ck_jl" in dz:
        raw = struct.pack("<54I", *read(dz["ck_jl"], 54))
        jl = list(struct.iter_unpack("<3I24s", raw))
        for i, bh in enumerate(bhs):
            zd = []
            for ml, (cs, fs, n, z) in zip(("PMOD", "PRAD"), jl[2*i:2*i+2]):
                if cs:
                    hf = f"{n} 字节 {z[:min(n, 24)]!r}" if n else "零字节"
                    zd.append(f"{ml} {cs}次  发{'成功' if fs else '未完成'}  {hf}")
            if zd:
                lines.append(f"ID {bh:03}  " + "  |  ".join(zd))
    if "ck_tan_wc" in dz:
        wc = read(dz["ck_tan_wc"], 1, 8)[0]
        jd = read(dz["ck_tan_jd"], 1)[0] if "ck_tan_jd" in dz else 0
        if wc:
            if "ck_tan_bm" in dz:
                bm = read(dz["ck_tan_bm"], 32, 8)
                ids = [f"{i:03}" for i in range(255) if bm[i//8] & (1 << i%8)]
                lines.append("K1 扫描完成，检测到的 ID " + (", ".join(ids) if ids else "无"))
            if "ck_tan" in dz:
                tan = [signed(z) for z in read(dz["ck_tan"], 15)]
                lines.append("K1 地址 000～004（版本回复字节数、模式、位置）")
                lines.append("  ".join(f"{i:03} {tan[3*i:3*i+3]}" for i in range(5)))
        elif 1 <= jd <= 255:
            lines.append(f"K1 正在扫描 ID {jd - 1:03}/254")
    return lines


def du(lj, dz, gj):
    lj.identity()
    gj.verify(lj)
    ks = time.monotonic()
    while not lj.read(dz["dj_wc"], 1, 8)[0]:
        if time.monotonic() - ks >= 8:
            raise RuntimeError("8 秒内没有收到首测完成标志，检查主控是否在运行")
        time.sleep(0.1)
    jg = [signed(z) for z in lj.read(dz["dj_jg"], 24)]
    for i in range(0, 24, 8):
        bh, zt, ms, qs, mb, dh, fh, sl = jg[i:i + 8]
        zt_mc = ZT[zt] if 0 <= zt < len(ZT) else f"未知状态 {zt}"
        print(f"ID {bh:03}  {zt_mc}  模式 {ms}  起点 {qs}  目标 {mb}  去程实读 {dh}  回程实读 {fh}  释力应答 {sl}")
    print("底盘初始化", lj.read(dz["dp_ok"], 1, 8)[0], "运动封锁", lj.read(dz["dj_jt"], 1, 8)[0])
    print("M1~M4 原始输出(%)", [signed(z) for z in lj.read(dz["lun_zb"], 4)])
    print("左前/左后/右前/右后编码器增量", [signed(z) for z in lj.read(dz["lun_js"], 4)])
    if "pid_gz" in dz:
        print("轮速 RPM", [signed(z) for z in lj.read(dz["lun_rpm"], 4)])
        print("目标 RPM", [signed(z) for z in lj.read(dz["target_rpm"], 4)])
        print("最近底盘故障", lj.read(dz["pid_gz"], 1)[0])
        if "pid_ting" in dz:
            print("底盘保护当前生效", lj.read(dz["pid_ting"], 1, 8)[0])
        print("灰度 S1~S5", format(lj.read(dz["Gray"], 1, 8)[0], "05b"))
        if "gray_cal" in dz:
            print("灰度原始电平", format(lj.read(dz["Gray_Raw"], 1, 8)[0], "05b"),
                  "标定状态", lj.read(dz["gray_cal"], 1, 8)[0])
    for line in ck_xinxi(dz, lj.read, jg[::8]):
        print(line)
    mb = [signed(v) for v in lj.read(dz["yd_mb"], 24)] if "yd_mb" in dz else None
    for prefix, offset, names in (("hy", 0, ("横移杆负向", "横移杆正向")),
                                  ("yd", 2, ("后退", "前进", "右转", "左转"))):
        n_jl = len(names)
        if prefix + "_jl" not in dz:
            continue
        z = [signed(v) for v in lj.read(dz[prefix + "_jl"], n_jl * 11)]
        qb = [signed(v) for v in lj.read(dz[prefix + "_qb"], n_jl * 4)] if prefix + "_qb" in dz else None
        gz = lj.read(dz[prefix + "_gz"], n_jl) if prefix + "_gz" in dz else None
        for i, mc in enumerate(names):
            n, ms, yg, *jl = z[i*11:i*11+11]
            if n:
                print(f"{mc} {ms}ms 摇杆={yg} PWM峰值={jl[:4]} 编码器={jl[4:]}")
                if ms:
                    rpm = [round(v * 60000 / (1061 * ms)) for v in jl[4:]]
                    print(f"{mc} 实际平均RPM {rpm} 右侧均速减左侧 {(rpm[2]+rpm[3]-rpm[0]-rpm[1])/2:.1f}")
                if mb is not None:
                    k = (offset + i) * 4
                    print(f"{mc} 平均目标RPM {mb[k:k+4]}")
                if qb is not None:
                    print(f"{mc} 四轮起转毫秒 {qb[i*4:i*4+4]}")
                if gz is not None:
                    print(f"{mc} 结束时故障 {gz[i]}")
            else:
                print(f"{mc} 暂无记录")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--elf", type=Path, default=ELF, help="本次编译的 CarrotCup.elf")
    xz = parser.add_mutually_exclusive_group()
    xz.add_argument("--benji", action="store_true", help="仅检查本机固件状态表")
    xz.add_argument("--shao", action="store_true", help="断开动力电源后，备份并烧写新车固件")
    args = parser.parse_args()
    try:
        gj = GuJian(args.elf.resolve())
        dz = dizhi(gj.elf)
        if args.benji:
            print("本机新车状态表通过", gj.elf)
        else:
            with ExitStack() as stack:
                try:
                    lj = stack.enter_context(OCD())
                except RuntimeError as e:
                    if "unable to connect to the target" not in str(e):
                        raise
                    print("首次连接主控失败，降低 SWD 速度重试。", flush=True)
                    lj = stack.enter_context(OCD(speed=100))
                if args.shao:
                    flash(lj, gj, "CarrotCup")
                else:
                    du(lj, dz, gj)
    except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as e:
        sys.exit(str(e))
