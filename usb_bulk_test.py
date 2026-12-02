import usb.core
import usb.util
import time

# dev: usb.core.Device = usb.core.find(idVendor=0x0D28, idProduct=0x0204, serial_number="10000000000000000123456789ABCDEF")  # type: ignore[assignment]
dev: usb.core.Device = usb.core.find(idVendor=0x0D28, idProduct=0x0204)  # type: ignore[assignment]
if dev is None:
    raise ValueError("设备未找到")

dev.set_configuration()
cfg = dev.get_active_configuration()

# 查找第一个有端点的0xFF接口
intf: usb.core.Interface | None = None
for i in cfg:
    if i.bInterfaceClass == 0xFF and i.bNumEndpoints > 0:
        intf = i
        break

assert intf is not None, "未找到合适的USB接口"
usb.util.claim_interface(dev, intf.bInterfaceNumber)

ep_out = usb.util.find_descriptor(
    intf,
    custom_match=lambda e: e.bEndpointAddress & 0x80 == 0 and e.bmAttributes == 0x02
)
ep_in = usb.util.find_descriptor(
    intf,
    custom_match=lambda e: e.bEndpointAddress & 0x80 != 0 and e.bmAttributes == 0x02
)

print(ep_out)
print(ep_in)

def speed_test():
    bytelen = 1024 * 1024 * 10
    data = b'\xAA' * bytelen
    
    # 分块传输，每块 64KB
    chunk_size = 65536
    start = time.time()
    for i in range(0, len(data), chunk_size):
        ep_out.write(data[i:i+chunk_size])
    duration = time.time() - start
    
    speed_mbps = bytelen * 8 / duration / 1000000
    print(f"平均速度: {speed_mbps:.2f} Mbps")

def dap_command(cmd: int, payload=b""):
    packet = bytearray([cmd]) + bytearray(payload)
    packet.extend([0] * (64 - len(packet)))  # 填充到64字节
    ep_out.write(packet)
    resp = ep_in.read(64, timeout=1000)
    if resp[0] != cmd:
        raise RuntimeError(
            f"命令回显不符: 期望 0x{cmd:02X}, 实际 0x{resp[0]:02X}"
        )
    return resp

def dap_init(vref_mv: int = 3300):
    """初始化 DAP: 先设 VREF，再连接 JTAG 端口（配置引脚）。"""
    if not 1500 <= vref_mv <= 3300 or vref_mv % 100:
        raise ValueError("VREF 必须是 1500~3300 mV 且为 100 mV 整数倍")

    # Vendor29 (0x9D): 参数单位 100 mV，必须在 DAP_Connect 之前发，
    # 因为 PORT_JTAG_SETUP() 里才会把 VREF 真正写到电平转换芯片。
    resp = dap_command(0x9D, bytes([vref_mv // 100]))
    if resp[1] != 0x00:
        raise RuntimeError(f"设置 VREF 失败: status=0x{resp[1]:02X}")

    # DAP_Connect (0x02): 参数 2 = JTAG 端口
    resp = dap_command(0x02, bytes([0x02]))
    if resp[1] != 0x02:
        raise RuntimeError(f"连接 JTAG 端口失败: status=0x{resp[1]:02X}")

    print(f"DAP 初始化完成 (VREF={vref_mv} mV, port=JTAG)")

def dap_info(id):
    return dap_command(0x00, bytes([id]))

def cjtag_activate(mode: int):
    """Vendor31 (0x9F): mode 1 = short sequence, 2 = long sequence."""
    resp = dap_command(0x9F, bytes([mode]))
    if resp[1] != 0x00:
        raise RuntimeError(f"cJTAG 激活失败: status=0x{resp[1]:02X}")
    print(f"cJTAG 激活成功 (mode={mode})")
    return resp


def jtag_sequence(seqs):
    """
    发 ID_DAP_JTAG_Sequence (0x14)，在 cJTAG 模式下固件会自动把每个 TCK
    周期转成 OScan1 三拍波形(nTDI -> TMS -> TDO)。

    seqs: [(tck, tms, capture_tdo, tdi_bytes), ...]
      tck         : 1..64 个 TCK 周期
      tms         : 本段固定的 TMS 电平 (0/1)
      capture_tdo : 是否回读 TDO
      tdi_bytes   : TDI 数据(LSB first)，长度至少 ceil(tck/8)

    返回按序拼接的 TDO 字节(LSB first)。
    """
    JTAG_SEQUENCE_TCK = 0x3F
    JTAG_SEQUENCE_TMS = 0x40
    JTAG_SEQUENCE_TDO = 0x80

    payload = bytearray([len(seqs)])
    for tck, tms, tdo_en, tdi in seqs:
        info = (tck & JTAG_SEQUENCE_TCK)
        if tms:
            info |= JTAG_SEQUENCE_TMS
        if tdo_en:
            info |= JTAG_SEQUENCE_TDO
        payload.append(info)
        nbytes = (tck + 7) // 8
        payload.extend(bytes(tdi[:nbytes]))

    resp = dap_command(0x14, payload)
    if resp[1] != 0x00:
        raise RuntimeError(f"JTAG_Sequence 失败: status=0x{resp[1]:02X}")

    tdo_out = []
    idx = 2  # [0]=cmd echo, [1]=DAP_OK
    for tck, tms, tdo_en, tdi in seqs:
        if tdo_en:
            nbytes = (tck + 7) // 8
            tdo_out.extend(resp[idx:idx + nbytes])
            idx += nbytes
    return tdo_out


def read_ir(ir_len: int = 5) -> int:
    """
    读 IR 的 JTAG 波形(先强制 TLR 复位，再走 IR 扫描路径)。
    返回 LSB-first 拼好的 IR 值。TDI 全 0，仅采样 TDO。
    """
    seqs = [
        (5,       1, False, [0x00]),            # >=5*TMS=1 -> Test-Logic-Reset
        (1,       0, False, [0x00]),            # -> Run-Test/Idle
        (2,       1, False, [0x00]),            # -> Select-DR -> Select-IR
        (2,       0, False, [0x00]),            # -> Capture-IR -> Shift-IR
        (ir_len - 1, 0, True, [0x00] * 8),      # 移出 IR[0 .. ir_len-2]
        (1,       1, True,  [0x00]),            # 移出 IR[ir_len-1] 并 -> Exit1-IR
        (1,       1, False, [0x00]),            # -> Update-IR
        (1,       0, False, [0x00]),            # -> Run-Test/Idle
    ]
    tdo = jtag_sequence(seqs)
    # 第一个采样位是 IR 的 LSB；tdo[0] 承载前 ir_len-1 位，tdo[1] 的 bit0 是最高位
    value = 0
    for i, byte in enumerate(tdo):
        for bit in range(8):
            pos = i * 8 + bit
            if pos >= ir_len:
                break
            if byte & (1 << bit):
                value |= 1 << pos
    return value


def read_idcode(ir_value: int = 0x01, ir_len: int = 5) -> int:
    """
    读 JTAG IDCODE（OpenOCD -expected-id 比对的就是这个值）。

    流程：TAP 复位 -> Shift-IR 写入 IDCODE 指令 -> Update-IR
          -> Shift-DR 移出 32 位移位寄存器 -> Update-DR

    ir_value : IDCODE 指令值，ARM JTAG-DP / cJTAG TAP.7 均为 0x01
    ir_len   : IR 长度（位），ARM 核通常为 4 或 5，APM32F4 用 5

    返回 LSB-first 拼好的 32 位 IDCODE；bit0 必须为 1，否则说明链路没通。
    """
    if not 1 <= ir_len <= 64:
        raise ValueError("ir_len 必须在 1~64 之间")
    if ir_value >> ir_len:
        raise ValueError(f"ir_value 0x{ir_value:X} 超出 {ir_len} 位 IR 宽度")

    # TDI 按 LSB-first 排列
    ir_bytes = list(ir_value.to_bytes((ir_len + 7) // 8, "little"))
    last_bit = (ir_value >> (ir_len - 1)) & 1

    seqs = [
        # (5,          1, False, [0x00]),        # >=5 拍 TMS=1 -> Test-Logic-Reset
        # (1,          0, False, [0x00]),        # -> Run-Test/Idle
        # (2,          1, False, [0x00]),        # -> Select-DR -> Select-IR
        # (2,          0, False, [0x00]),        # -> Capture-IR -> Shift-IR
        # (ir_len - 1, 0, False, ir_bytes),      # 移入 IR[0 .. ir_len-2]
        # (1,          1, False, [last_bit]),    # 移入 IR[ir_len-1] 并 -> Exit1-IR
        # (1,          1, False, [0x00]),        # -> Update-IR（指令生效）
        # (1,          0, False, [0x00]),        # -> Run-Test/Idle
        (1,          1, False, [0x00]),        # -> Select-DR
        (2,          0, False, [0x00]),        # -> Capture-DR -> Shift-DR
        (31,         0, True,  [0x00] * 4),    # 移出 IDCODE[30:0]
        (1,          1, True,  [0x00]),        # 移出 IDCODE[31] 并 -> Exit1-DR
        (1,          1, False, [0x00]),        # -> Update-DR
        (1,          0, False, [0x00]),        # -> Run-Test/Idle
    ]

    tdo = jtag_sequence(seqs)
    if not tdo:
        raise RuntimeError("未捕获到任何 TDO 数据")

    value = 0
    for i, byte in enumerate(tdo):
        for bit in range(8):
            pos = i * 8 + bit
            if pos >= 32:
                break
            if byte & (1 << bit):
                value |= 1 << pos
    return value


if __name__ == "__main__":
    EXPECTED_ID = 0x10307A6D

    dap_init()          #
    cjtag_activate(2)   #

    idcode = read_idcode(0x01)  # 读 IDCODE：IR 写入 0x01，DR 移出 32 位
    print(f"读回 IDCODE  = 0x{idcode:08X}")
    print(f"期望 IDCODE  = 0x{EXPECTED_ID:08X}")
    print("IDCODE 匹配" if idcode == EXPECTED_ID else "IDCODE 不匹配")
    # speed_test()
    # 获取厂商信息 (ID=0x01)
    # info = dap_info(0x01)
    # print("厂商:", len(info))
    # print("厂商:", hex(info[0]))
    # print("厂商:", hex(info[1]))
    # ep_out.write(bytearray([0x7e, 1, 0x80, 1]))
    # try:
    #     data = ep_in.read(64, timeout=1000)
    #     print("接收数据:", [hex(x) for x in data])
    # except usb.core.USBError as e:
    #     print(f"USB错误: {e}")
    pass