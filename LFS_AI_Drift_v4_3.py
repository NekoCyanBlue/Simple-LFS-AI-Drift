"""LFS 轮速与车身侧偏角闭环 V4.3 | Python 3.9+ | 单机后驱车，空旷场地
退出游戏，编辑 cfg.txt 对应行，重启游戏后切到目标 AI 驾驶舱或自定义视角。
OutSim Mode 1
OutSim Delay 1
OutSim IP 127.0.0.1
OutSim Port 30000
OutSim ID 0
OutSim Opts 8c
游戏输入 /insim 29999，再运行此文件。Ctrl+C 停止。
仅测试稳态漂移，不控圆心和半径。UDP 为轮速实测，EST 依赖传动比与离合器结合。
"""
import statistics
import socket
import struct
import threading
import time
import math
import logging

from dataclasses import dataclass


# ============================================================
# 配置
# ============================================================

@dataclass
class Config:

    host: str = "127.0.0.1"
    port: int = 29999

    app_name: str = "LFS AI Drift"
    admin_password: str = ""

    # 如果知道 AI 名称，填写准确名称
    # 如果只有一个 AI，也可以使用空字符串自动识别
    ai_name: str = ""

    auto_add_ai: bool = True  # 仅首次进入比赛且无 AI 时尝试一次，手动清除后不补车

    direction: int = 1          # 1 左转，-1 右转
    gear: int = 1               # 1 或 2，二挡也先用一挡起步
    target_drift_deg: float = 25.  # 车头相对速度方向向弯内的角度
    wheel_rpm: float = 500.     # 后轮平均转速，非发动机转速
    entry_kmh: float = 24.      # 只用于入弯
    rpm_limit: float = 7100.    # 按车辆设定
    tire_radius: float = .31    # 后轮滚动半径 m
    total_ratio: float = 0.     # 当前挡传动比乘终传比，0 为估算
    front_m: float = 1.25       # 遥测参考点至前轴 m
    lock_deg: float = 36.       # 最大单侧前轮转角
    beta_kp: float = .34
    beta_kd: float = .045     # s，保留少量差分阻尼
    yaw_kd: float = .285      # s，快速横摆反馈
    course_tau: float = .65   # s，速度方向变化率的平滑时间
    trace: bool = False       # True 在运行目录创建 CSV，每个控制帧一行
    base_gas: float = .57       # 轮速 PI 的前馈油门
    require_udp: bool = False   # True 时缺少轮速则等待
    outsim_port: int = 30000
    ai_info_interval: int = 2
    control_interval: float = .005
    heartbeat_interval: float = 20.0

    player_scan_timeout: float = 2.0
    telemetry_timeout: float = .35
    telemetry_request_interval: float = 0.5


CFG = Config()


# ============================================================
# 日志
# ============================================================

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s"
)

log = logging.getLogger("LFS-DRIFT")


# ============================================================
# InSim 常量
# ============================================================

ISP_ISI = 1
ISP_TINY = 3
ISP_STA = 5
ISP_RST = 17
ISP_MST = 13
ISP_NPL = 21
ISP_PLP = 22
ISP_PLL = 23
TINY_MPE = 9
ISP_AIC = 68
ISP_AII = 69

TINY_NONE = 0
TINY_SST = 7
TINY_REN = 11
TINY_CLR = 12
TINY_NPL = 14
TINY_RST = 19

# AI Control Inputs
CS_MSX = 0
CS_THROTTLE = 1
CS_BRAKE = 2
CS_CHUP = 3
CS_CHDN = 4
CS_IGNITION = 5
CS_CLUTCH = 11
CS_HANDBRAKE = 12

CS_SEND_AI_INFO = 240
CS_REPEAT_AI_INFO = 241
CS_SET_HELP_FLAGS = 253
CS_RESET_INPUTS = 254
CS_STOP_CONTROL = 255

# AI Help Flags
PIF_AUTOCLUTCH = 512

# AI flags
AIFLAGS_IGNITION = 1

# Gear
GEAR_REVERSE = 0
GEAR_NEUTRAL = 1
GEAR_FIRST = 2


# ============================================================
# 工具函数
# ============================================================

def clamp(value, low, high):
    return max(low, min(high, value))


def wrap_angle(angle):

    while angle > math.pi:
        angle -= 2 * math.pi

    while angle < -math.pi:
        angle += 2 * math.pi

    return angle


def make_string(value, length):

    raw = value.encode(
        "ascii",
        errors="ignore"
    )

    return raw[:length - 1].ljust(
        length,
        b"\x00"
    )


def normalized_input(value):

    value = clamp(value, -1.0, 1.0)

    return int(
        32768 + value * 32767
    )


# ============================================================
# AI 遥测数据
# ============================================================

@dataclass
class AIData:

    plid: int = -1

    angvel_x: float = 0.0
    angvel_y: float = 0.0
    angvel_z: float = 0.0

    heading: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0

    accel_x: float = 0.0
    accel_y: float = 0.0
    accel_z: float = 0.0

    vel_x: float = 0.0
    vel_y: float = 0.0
    vel_z: float = 0.0

    x: float = 0.0
    y: float = 0.0
    z: float = 0.0

    flags: int = 0
    gear: int = 1

    rpm: float = 0.0

    @property
    def ignition(self):
        return bool(
            self.flags & AIFLAGS_IGNITION
        )

    @property
    def speed(self):

        return math.sqrt(
            self.vel_x ** 2 +
            self.vel_y ** 2
        )

    @property
    def speed_kmh(self):
        return self.speed * 3.6

    @property
    def velocity_heading(self):

        return math.atan2(
            -self.vel_x,
            self.vel_y
        )

    @property
    def drift_angle(self):

        return wrap_angle(
            self.velocity_heading -
            self.heading
        )


# ============================================================
# InSim 客户端
# ============================================================

class LFSInSim:

    def __init__(self, cfg):

        self.cfg = cfg

        self.sock = None
        self.running = False

        self.receiver_thread = None
        self.heartbeat_thread = None

        self.send_lock = threading.Lock()
        self.data_lock = threading.RLock()

        self.ai_plid = None
        self.ai_data = None

        # 保存当前赛道所有玩家
        # PLID -> 玩家信息
        self.players = {}

        self.request_id = 1
        self.race_in_progress = None
        self.pending = None
        self.deadline = self.next_scan = 0.
        self.pits = set()
        self.auto_add = cfg.auto_add_ai
        self.wait_reason = None
        self.last_packet_time = 0.

    def connect(self):

        log.info(
            "Connecting to LFS %s:%d",
            self.cfg.host,
            self.cfg.port
        )

        self.sock = socket.socket(
            socket.AF_INET,
            socket.SOCK_STREAM
        )

        self.sock.settimeout(5)

        self.sock.connect((
            self.cfg.host,
            self.cfg.port
        ))

        self.sock.settimeout(None)

        # IS_ISI 实际长度 44 bytes
        # Size = 44 / 4 = 11

        isi = struct.pack(
            "<4BHHBBH16s16s",
            11,
            ISP_ISI,
            1,
            0,
            0,
            0,
            10,
            0,
            0,
            make_string(
                self.cfg.admin_password,
                16
            ),
            make_string(
                self.cfg.app_name,
                16
            )
        )

        assert len(isi) == 44

        self.sock.sendall(isi)

        self.running = True

        self.receiver_thread = threading.Thread(
            target=self.receive_loop,
            daemon=True
        )

        self.receiver_thread.start()

        self.heartbeat_thread = threading.Thread(
            target=self.heartbeat_loop,
            daemon=True
        )

        self.heartbeat_thread.start()

        log.info("InSim connected")

    # --------------------------------------------------------
    # 发送数据
    # --------------------------------------------------------

    def send_raw(self, packet):

        if not self.running:
            return False

        if len(packet) < 4:
            raise ValueError("Packet too short")

        if len(packet) % 4 != 0:
            raise ValueError(
                "Packet length must be multiple of 4"
            )

        if packet[0] != len(packet) // 4:
            raise ValueError(
                "Invalid packet Size field"
            )

        with self.send_lock:

            try:

                self.sock.sendall(packet)
                return True

            except Exception as e:

                log.error(
                    "Send error: %s",
                    e
                )

                self.running = False
                return False

    # --------------------------------------------------------
    # TINY 数据包
    # --------------------------------------------------------

    def send_tiny(self, subtype, reqi=0):

        packet = struct.pack(
            "<4B",
            1,
            ISP_TINY,
            reqi,
            subtype
        )

        self.send_raw(packet)

    # --------------------------------------------------------
    # 请求当前所有玩家
    # --------------------------------------------------------

    def invalidate(self, reason, delay=.15):
        # 调用者持有 data_lock，先撤销旧身份，再允许任何下一次控制。
        if self.ai_plid is not None:
            log.info("[UNBIND] PLID=%d %s", self.ai_plid, reason)
        self.ai_plid = self.ai_data = self.pending = None
        self.last_packet_time = 0.
        self.players.clear()
        self.next_scan = time.monotonic() + delay
        if reason != self.wait_reason:
            log.info("[WAIT] %s", reason)
            self.wait_reason = reason

    def service(self, now):
        # 只向已确认的 PLID 发 AIC。超时后只查询名单和比赛状态。
        if self.ai_plid is not None:
            if now - self.last_packet_time <= self.cfg.telemetry_timeout:
                return
            self.invalidate("遥测中断，重新核对比赛及玩家", .5)
        if self.pending is not None:
            if now < self.deadline:
                return
            self.invalidate("名单查询超时", .5)
        if now < self.next_scan:
            return
        self.request_id = self.request_id % 255 + 1
        self.pending = self.request_id
        self.deadline = now + self.cfg.player_scan_timeout
        self.players.clear()
        # 同一 TCP 流中先请求名单，再用对应的状态响应确认当前场次。
        if self.race_in_progress in (1, 2):
            self.send_tiny(TINY_NPL, self.pending)
        self.send_tiny(TINY_SST, self.pending)

    def finish_scan(self):
        candidates = [(i, name) for i, name in self.players.items()
                      if i not in self.pits]
        target = self.cfg.ai_name.strip().casefold()
        if target:
            candidates = [(i,n) for i,n in candidates if n.casefold()==target]
        if self.players:
            self.auto_add = False
        if len(candidates) != 1:
            if not self.players and self.auto_add and not self.pits:
                self.auto_add = False
                self.add_ai()
            reason = "等待本地 AI"
            if self.players:
                reason = f"请在 ai_name 指定唯一的在场 AI，当前名单 {self.players}"
            self.invalidate(reason, 1.)
            return
        self.ai_plid, name = candidates[0]
        self.wait_reason = None
        self.ai_data = None
        self.last_packet_time = time.monotonic()
        log.info("[BIND] PLID=%d name=%s，重新订阅遥测", self.ai_plid, name)
        self.setup_ai()
        self.send_aic([(CS_SEND_AI_INFO, 0, 0)])

    def send_command(self, command):

        message = command.encode(
            "ascii",
            errors="ignore"
        )

        message = message[:63].ljust(
            64,
            b"\x00"
        )

        packet = struct.pack(
            "<4B64s",
            17,
            ISP_MST,
            0,
            0,
            message
        )

        self.send_raw(packet)

    # --------------------------------------------------------
    # IS_AIC
    # --------------------------------------------------------

    def send_aic(self, inputs):

        if (self.ai_plid is None or self.ai_plid not in self.players
                or self.race_in_progress not in (1, 2)):
            return

        if not 1 <= len(inputs) <= 20:
            raise ValueError(
                "Invalid IS_AIC input count"
            )

        body = bytearray()

        for input_id, hold_time, value in inputs:

            body.extend(
                struct.pack(
                    "<BBH",
                    input_id,
                    hold_time,
                    int(clamp(value, 0, 65535))
                )
            )

        packet_length = 4 + len(body)

        header = struct.pack(
            "<4B",
            packet_length // 4,
            ISP_AIC,
            0,
            self.ai_plid
        )

        packet = header + body

        self.send_raw(packet)

    # --------------------------------------------------------
    # AI 辅助设置
    # --------------------------------------------------------

    def setup_ai(self):

        if self.ai_plid is None:
            return

        log.info(
            "Configuring AI PLID=%d",
            self.ai_plid
        )

        # 清除可能遗留的按键/油门/刹车状态，只启用自动离合。
        self.send_aic([
            (CS_RESET_INPUTS, 0, 0)
        ])

        self.send_aic([
            (
                CS_SET_HELP_FLAGS,
                0,
                PIF_AUTOCLUTCH
            )
        ])

        self.send_aic([
            (
                CS_REPEAT_AI_INFO,
                self.cfg.ai_info_interval,
                0
            )
        ])

    # --------------------------------------------------------
    # 添加 AI
    # --------------------------------------------------------

    def add_ai(self):

        log.info(
            "Adding AI: %s",
            self.cfg.ai_name
        )

        name = self.cfg.ai_name.strip()

        if not name:
            name = "DriftBot"

        self.send_command(
            "/ai " + name
        )

    # --------------------------------------------------------
    # 接收线程
    # --------------------------------------------------------

    def receive_loop(self):

        buffer = bytearray()

        while self.running:

            try:

                data = self.sock.recv(4096)

                if not data:
                    break

                buffer.extend(data)

                while len(buffer) >= 4:

                    size_units = buffer[0]

                    if size_units < 1:
                        raise ValueError(
                            "Invalid incoming packet size"
                        )

                    packet_length = size_units * 4

                    if packet_length > 1020:
                        raise ValueError(
                            "Incoming packet too large"
                        )

                    if len(buffer) < packet_length:
                        break

                    packet = bytes(
                        buffer[:packet_length]
                    )

                    del buffer[:packet_length]

                    self.handle_packet(packet)

            except Exception as e:

                if self.running:
                    log.error(
                        "Receive error: %s",
                        e
                    )

                break

        self.running = False

        log.warning(
            "Receiver stopped"
        )

    # --------------------------------------------------------
    # 数据包分发
    # --------------------------------------------------------

    def handle_packet(self, packet):
        if len(packet)<4:
            return
        _, kind, req, arg = packet[:4]
        with self.data_lock:
            if kind == ISP_AII:
                self.handle_ai_info(packet)
            elif kind == ISP_TINY and arg in (TINY_REN,TINY_CLR,TINY_MPE):
                self.auto_add = False
                self.pits.clear()
                self.race_in_progress = 0
                self.invalidate("比赛结束或名单清空，等待重新进入比赛")
            elif kind == ISP_RST and not req:
                self.pits.clear()
                self.race_in_progress = None
                self.invalidate("比赛开始，重新确认场次")
            elif kind == ISP_STA and len(packet)==28:
                if req and req != self.pending:
                    return
                old = self.race_in_progress
                self.race_in_progress = packet[15]
                if self.race_in_progress not in (1,2):
                    if old in (1,2):
                        self.auto_add = False
                    self.pits.clear()
                    self.invalidate("等待比赛开始", 1.)
                elif old != self.race_in_progress:
                    self.invalidate("已进入比赛，查询当前名单")
                elif req and req == self.pending:
                    self.pending = None
                    if self.players and packet[12] < len(self.players):
                        self.invalidate("名单已变化，重新查询")
                    else:
                        self.finish_scan()
                elif packet[12]==0 and self.ai_plid is not None:
                    self.invalidate("赛道已清空")
            elif kind in (ISP_PLL, ISP_PLP):
                if kind == ISP_PLP:
                    self.pits.add(arg)
                else:
                    self.pits.discard(arg)
                self.players.pop(arg, None)
                if arg == self.ai_plid or self.ai_plid is None:
                    self.auto_add = False
                    self.invalidate("车手离开或进站，重新核对名单")
            elif kind == ISP_NPL and len(packet)==76 and arg:
                local_ai = (packet[5] & 6)==2
                if not req:
                    if not packet[73]:
                        return  # 仅为加入申请
                    self.pits.discard(arg)
                    if arg==self.ai_plid or self.ai_plid is None:
                        self.invalidate("玩家变动，重新查询名单")
                elif req == self.pending and local_ai:
                    self.players[arg] = packet[8:32].split(b'\0',1)[0].decode('latin1').strip()

    def handle_ai_info(self, packet):

        if len(packet) != 96:
            return

        plid = packet[3]

        if self.ai_plid is None or plid != self.ai_plid:
            return

        values = struct.unpack_from(
            "<12f3i4B3f4I",
            packet,
            4
        )

        if not all(math.isfinite(x) for x in (*values[:12],values[19])):
            return
        ai = AIData()

        ai.plid = plid

        ai.angvel_x = values[0]
        ai.angvel_y = values[1]
        ai.angvel_z = values[2]

        ai.heading = values[3]
        ai.pitch = values[4]
        ai.roll = values[5]

        ai.accel_x = values[6]
        ai.accel_y = values[7]
        ai.accel_z = values[8]

        ai.vel_x = values[9]
        ai.vel_y = values[10]
        ai.vel_z = values[11]

        ai.x = values[12] / 65536.0
        ai.y = values[13] / 65536.0
        ai.z = values[14] / 65536.0

        ai.flags = values[15]
        ai.gear = values[16]

        ai.rpm = values[19]

        with self.data_lock:

            self.ai_data = ai

            self.last_packet_time = time.monotonic()

    # --------------------------------------------------------
    # 获取遥测
    # --------------------------------------------------------

    def get_ai_data(self):

        with self.data_lock:
            return self.ai_data

    # --------------------------------------------------------
    # 保活
    # --------------------------------------------------------

    def heartbeat_loop(self):

        while self.running:

            self.send_tiny(
                TINY_NONE,
                0
            )

            time.sleep(
                self.cfg.heartbeat_interval
            )

    # --------------------------------------------------------
    # 断开
    # --------------------------------------------------------

    def disconnect(self):

        self.running = False

        try:

            if self.sock:
                self.sock.shutdown(
                    socket.SHUT_RDWR
                )

        except Exception:
            pass

        try:

            if self.sock:
                self.sock.close()

        except Exception:
            pass


# ============================================================
# AI 起步状态机
# ============================================================

class RearWheels:
    """OutSim Opts 8c = TIME + MAIN + WHEELS。单机观看目标车。"""
    def __init__(self, port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.sock.bind(('127.0.0.1', port))
            self.sock.setblocking(False)
        except OSError as exc:
            log.warning('OutSim 不可用 %s', exc)
            self.sock.close()
            self.sock = None
        self.bad = False
        self.reset()

    def reset(self):
        self.sample = None
        self.stamp = None
        self.matches = 0
        self.drain()

    def drain(self):
        packet = None
        if self.sock:
            for _ in range(512):
                try:
                    packet = self.sock.recv(2048)
                except BlockingIOError:
                    break
        return packet

    def read(self, ai, now):
        packet = self.drain()
        if packet is not None:
            if len(packet)!=224:
                if not self.bad:
                    log.warning('UDP %d bytes, expected 224. Check OutSim Opts 8c',len(packet))
                    self.bad = True
                self.sample = None
                self.matches = 0
                return None
            stamp = struct.unpack_from('<I',packet)[0]
            if self.stamp is None or 0 < (stamp-self.stamp)%2**32 < 2**31:
                self.stamp = stamp
                x,y,z = struct.unpack_from('<3i',packet,52)
                h = struct.unpack_from('<f',packet,16)[0]
                # 每轮 40 字节，AngVel 位于第 20 字节，单位 rad/s
                pair = tuple(struct.unpack_from('<f',packet,k)[0]*30/math.pi for k in (84,124))
                if (math.dist((x/65536,y/65536,z/65536),(ai.x,ai.y,ai.z))<1.5
                        and math.isfinite(h) and abs(h)<100 and abs(wrap_angle(h-ai.heading))<.22
                        and all(-100<n<4000 for n in pair)):
                    self.sample = now,pair
                    self.matches += 1
                else:
                    self.matches = 0
                    self.sample = None
        if self.sample and now-self.sample[0]<.12:
            if self.matches>=3:
                return self.sample[1]
        else:
            self.matches = 0
            self.stamp = None if self.sample is None or now-self.sample[0]>.6 else self.stamp
        return None


class FixedGear:
    """先以一挡起步，必要时升二挡，仅在挡位不符时短按拨杆。"""
    def __init__(self, client):
        self.client = client
        self.reset_for_race_event()

    def reset_for_race_event(self):
        self.next_press = self.next_help = self.confirm = 0.
        self.state = 'WAIT'
        self.attempts = 0
        self.want = 2

    def update(self, ai):
        now = time.monotonic()
        cfg = self.client.cfg
        if now>=self.next_help:
            self.client.send_aic([(CS_SET_HELP_FLAGS,0,PIF_AUTOCLUTCH)])
            self.next_help = now+3
        if cfg.gear==2 and ai.gear==2 and ai.speed_kmh>=24:
            self.want = 3
        if cfg.gear==2 and ai.gear==3 and ai.speed_kmh>14:
            self.want = 3
        if ai.speed_kmh<7 or cfg.gear==1:
            self.want = 2
        if ai.ignition and ai.gear==self.want:
            self.attempts = 0
            if not self.confirm:
                self.confirm = now
            if (self.want==cfg.gear+1 and now-self.confirm>.22 and
                    ai.speed_kmh>=(13 if cfg.gear==1 else 19)):
                self.state = 'LOCKED'
                return True
            gas = .56
            self.state = 'LAUNCH'
        else:
            self.confirm = 0.
            self.state = 'SHIFT'
            gas = .17 if ai.gear==1 and ai.ignition else 0.
            if now>=self.next_press:
                if not ai.ignition:
                    cmd = (CS_IGNITION,0,3)
                elif ai.gear>self.want and ai.rpm>cfg.rpm_limit*.58:
                    cmd = None  # 等待降速再降挡
                else:
                    cmd = (CS_CHUP if ai.gear<self.want else CS_CHDN,10,1)
                if cmd:
                    self.client.send_aic([cmd])
                    self.attempts += 1
                    log.info('[GEAR] raw=%d request=%d input=%d',ai.gear,self.want-1,cmd[0])
                self.next_press = now+(.8 if self.attempts<6 else 2.)
        self.client.send_aic([(CS_MSX,25,32768),(CS_THROTTLE,25,int(gas*65535)),
                              (CS_BRAKE,25,0),(CS_HANDBRAKE,25,0)])
        return False


class DriftController:
    """仅控制侧偏与后轮均速。弯内为正，转向输出右正。"""
    def __init__(self,cfg):
        self.cfg = cfg
        self.reset_for_race_event()

    def reset_for_race_event(self):
        self.phase = 'TURN_IN'
        self.trace_row = None
        self.last = self.prev = self.filtered = None
        self.age = self.good = self.spin = self.lost = 0.
        self.steer = self.gas = self.rate = self.integ = self.bias = 0.
        self.source = ''
        self.next_log = 0.
        self.course_rate = None
        self.kick = 0.
        self.samples = []
        self.ratio = self.cfg.total_ratio or (11.5 if self.cfg.gear==1 else 7.6)

    def change(self,name):
        if self.phase!=name:
            log.info('[PHASE] %s -> %s',self.phase,name)
            self.phase = name
            self.age = self.good = self.lost = 0.

    def update(self,ai,now,pair):
        c = self.cfg
        dt = .02 if self.last is None else clamp(now-self.last,.001,.065)
        if self.last is not None and now-self.last>.11:
            self.course_rate = None
            self.good = self.rate = 0.
            self.prev = None
            if self.phase in ("STEADY","EST_HOLD"):
                self.change("SLIDE")
        gap = now-self.last if self.last is not None else 0.
        self.last = now
        self.trace_row = None
        self.age += dt
        d = c.direction
        b = -d*ai.drift_angle if ai.speed>1.5 else 0.
        beta = math.degrees(b)
        yaw = d*ai.angvel_z
        # b = d*(车头航向-速度航向)。把低频轨迹旋转与快速横摆扰动分开。
        # 速度航向变化率约为 yaw - db/dt；稳态时参考值跟随实际横摆。
        if self.course_rate is None or self.phase in ('TURN_IN','SPIN','WAIT_UDP'):
            self.course_rate = yaw
        self.course_rate += dt/(c.course_tau+dt)*(yaw-self.rate-self.course_rate)
        yaw_error = yaw-self.course_rate
        vx = ai.speed*math.cos(b)
        if self.prev is not None:
            db = clamp(wrap_angle(b-self.prev)/dt,-3,3)
            self.rate += dt/(.03+dt)*(db-self.rate)
        self.prev = b
        # 仅在起漂前低负荷直行段校准。估算须假定离合器结合、后驱、有效轮径正确。
        rolling = max(0,vx)*30/(math.pi*c.tire_radius)
        if self.phase=='TURN_IN' and not c.total_ratio and vx>4.8 and abs(beta)<5 and self.age>.2:
            ratio = ai.rpm/max(sum(pair)/2 if pair else rolling,1)
            if 3<ratio<20:
                self.samples = self.samples[-24:] + [ratio]
                if len(self.samples)>=9:
                    self.ratio = statistics.median(self.samples)
        src = 'UDP' if pair else 'EST'
        rpm = sum(pair)/2 if pair else ai.rpm/self.ratio
        if src!=self.source:
            self.source = src
            self.filtered = rpm
            self.integ = self.good = 0.
            log.info('[WHEEL] %s ratio=%.2f',src,self.ratio)
            if self.phase in ('STEADY','EST_HOLD'):
                self.change('SLIDE')
        self.filtered += dt/(.038+dt)*(rpm-self.filtered)
        wheel = self.filtered
        err = c.wheel_rpm-wheel
        slip = wheel-rolling
        if c.require_udp and pair is None:
            self.change('WAIT_UDP')
            self.gas = self.steer = self.bias = self.rate = 0.
            self.prev = None
            if now>=self.next_log:
                log.warning('等待目标 AI 的 OutSim 8c 数据')
                self.next_log = now+1
            return 0.,0.
        if self.phase=='WAIT_UDP':
            self.change('TURN_IN')
        if abs(beta)>64 or abs(yaw)>2.8:
            self.spin += dt
        else:
            self.spin = 0.
        if self.spin>.18:
            self.change('SPIN')
        if self.phase=='SPIN' and abs(beta)<25 and abs(yaw)<1.2:
            self.change('TURN_IN')
            self.integ = self.bias = 0.
        if self.phase=='TURN_IN' and ai.speed_kmh>=c.entry_kmh and self.age>.60:
            self.change('POWER')
            log.info('[POWER] ratio=%.2f target engine approx %.0f rpm',self.ratio,c.wheel_rpm*self.ratio)
            if c.wheel_rpm*self.ratio>c.rpm_limit:
                log.warning('目标轮速可能超出本挡转速范围，请降低目标或改用二挡')
        if self.phase=='POWER' and (beta>5 or (slip>55 and yaw>.25)):
            self.change('SLIDE')
        # 侧偏角反馈 + 侧偏增长率阻尼。角度越大，前轮速度方向越偏向弯外。
        be = math.radians(c.target_drift_deg-beta)
        front = math.atan2(c.front_m*yaw-ai.speed*math.sin(b),max(vx,2))
        if self.phase=='TURN_IN':
            delta = math.radians(12)*clamp((self.age-.20)/.5,0,1)
            gas = clamp(.27+.055*(c.entry_kmh-ai.speed_kmh),.16,.68)
        elif self.phase=='SPIN':
            delta = -math.copysign(math.radians(c.lock_deg),b if abs(b)>.15 else yaw)
            gas = .08
        else:
            trim = .10*be*dt
            delta = front+math.radians(5)+c.beta_kp*be-c.beta_kd*self.rate-c.yaw_kd*yaw_error+self.bias
            reachable = abs(delta + d*self.steer*math.radians(c.lock_deg)) < math.radians(6)
            if (self.phase!='POWER' and abs(be)<.25 and abs(self.rate)<.25
                    and abs(yaw_error)<.18 and reachable and abs(delta)<math.radians(c.lock_deg)):
                self.bias = clamp(self.bias+trim,-.14,.14)
            delta -= .18*max(0,yaw-1.5)
            # 全油门破抓地；进入滑移后持续供油，轮速 PI 调节驱动扭矩。
            if self.phase=='POWER':
                gas = 1. if err>20 else .74
            else:
                raw = c.base_gas+.0035*err+self.integ
                if .20<raw<1 or (raw>=1 and err<0) or (raw<=.20 and err>0):
                    self.integ = clamp(self.integ+.004*err*dt,-.38,.4)
                gas = clamp(raw,.20,1.)
                # 丢失侧偏时继续用动力重建，避免收油后反复切回抓地控制。
                self.lost = self.lost+dt if beta<4 and slip<32 else 0.
                if self.lost>.55:
                    self.change('POWER')
                    self.integ = 0.
                if beta>c.target_drift_deg+18:
                    gas = min(gas,.34)
            if self.phase=='POWER' and self.age>3:
                # 抓地冲到限转时先轻降速再给油，避免长期顶着限转器。
                self.kick = now+.45
                self.age = 0.
                log.warning('未建立侧偏，重新加载驱动力')
            if self.phase=='POWER' and now<self.kick:
                gas = .20

        # 连续使用实际角度、轮速、横摆与轮速差确认稳态。
        ok = (self.phase in ('SLIDE','EST_HOLD','STEADY') and
              abs(beta-c.target_drift_deg)<=3 and abs(rpm-c.wheel_rpm)<=c.wheel_rpm*.08
              and abs(self.rate)<.17 and .22<yaw<2.8 and vx>3 and slip>30
              and (not pair or (min(pair)>rolling+10 and abs(pair[0]-pair[1])<.35*c.wheel_rpm)))
        self.good = self.good+dt if ok else 0.
        if self.good>=2:
            if self.phase=='SLIDE':
                self.change('STEADY' if pair else 'EST_HOLD')
        elif not ok and self.phase in ('STEADY','EST_HOLD'):
            self.change('SLIDE')
        target = -d*clamp(math.degrees(delta)/c.lock_deg,-1,1)
        self.steer += clamp((target-self.steer)*dt/(.02+dt),-4.8*dt,4.8*dt)
        self.gas += clamp(gas-self.gas,-5*dt,10*dt)
        if ai.rpm>=c.rpm_limit or rpm>1.33*c.wheel_rpm:
            self.gas = min(self.gas,.12)
        if now>=self.next_log:
            wheels = '%.0f/%.0f'%pair if pair else '--/--'
            log.info('[%s] %s G%d motor=%.0f RL/RR=%s mean=%.0f/%.0f slip=%+.0f rpm '
                     'beta=%+.1f/%.1f yaw=%.2f v=%.1f steer=%+.2f gas=%.2f',
                     self.phase,src,ai.gear-1,ai.rpm,wheels,rpm,c.wheel_rpm,slip,
                     beta,c.target_drift_deg,yaw,ai.speed_kmh,self.steer,self.gas)
            self.next_log = now+.2
        if c.trace:
            self.trace_row = (now,gap,self.phase,src,beta,self.rate,yaw,self.course_rate,
                              ai.speed_kmh,rpm,target,self.steer,self.gas,self.bias)
        return self.steer,self.gas


class LFSAIDrift:

    def __init__(self, cfg):

        self.cfg = cfg

        self.client = LFSInSim(cfg)

        self.wheels = RearWheels(cfg.outsim_port)
        self.starter = FixedGear(
            self.client
        )

        self.controller = DriftController(
            cfg
        )

        self.running = False

    # --------------------------------------------------------
    # 等待玩家列表
    # --------------------------------------------------------

    def run(self):
        self.client.connect()
        self.running = True
        trace_file = None
        previous = None
        last_log = 0.
        try:
            if self.cfg.trace:
                import csv
                try:
                    trace_file = open(f"drift_{time.time_ns()}.csv","x",newline="",encoding="utf-8")
                    writer = csv.writer(trace_file)
                    writer.writerow("time_s,gap_s,phase,source,beta_deg,beta_rate_rad_s,yaw_rad_s,course_rate_rad_s,kmh,wheel_rpm,steer_target,steer_cmd,gas,bias_rad".split(","))
                    log.info("Trace: %s",trace_file.name)
                except OSError as e:
                    log.warning("CSV unavailable: %s",e)
                    if trace_file:
                        trace_file.close()
                    trace_file = None
            while self.running and self.client.running:
                with self.client.data_lock:
                    self.client.service(time.monotonic())
                    ai = self.client.ai_data
                    if ai is None:
                        if previous is not None:
                            self.starter.reset_for_race_event()
                            self.controller.reset_for_race_event()
                            self.wheels.reset()
                            previous = None
                    elif ai is previous:
                        ai = None
                    else:
                        previous = ai
                        now = time.monotonic()
                        pair = self.wheels.read(ai,now)
                        if self.cfg.require_udp and pair is None:
                            self.controller.update(ai,self.client.last_packet_time,None)
                            self.starter.reset_for_race_event()
                            self.client.send_aic([(CS_MSX,25,32768),(CS_THROTTLE,25,0),
                                                  (CS_BRAKE,25,0),(CS_HANDBRAKE,25,0)])
                        elif self.starter.update(ai):
                            steer,gas = self.controller.update(ai,self.client.last_packet_time,pair)
                            self.client.send_aic([(CS_MSX,25,normalized_input(steer)),
                                                  (CS_THROTTLE,25,int(gas*65535)),
                                                  (CS_BRAKE,25,0),(CS_HANDBRAKE,25,0)])
                        elif self.controller.last is not None:
                            self.controller.reset_for_race_event()
                if ai is None:
                    time.sleep(.003)
                    continue

                if trace_file and self.controller.trace_row:
                    writer.writerow(self.controller.trace_row)
                if self.controller.last is None and time.monotonic() - last_log >= 1:

                    log.info(

                        "Speed=%5.1f km/h | "
                        "Gear(raw)=%d | "
                        "RPM=%5.0f | "
                        "Ignition=%s | "
                        "raw_beta=%5.1f deg",

                        ai.speed_kmh,
                        ai.gear,
                        ai.rpm,
                        ai.ignition,
                        math.degrees(ai.drift_angle)
                    )

                    last_log = time.monotonic()

                time.sleep(
                    self.cfg.control_interval
                )

        except KeyboardInterrupt:

            log.info(
                "Keyboard interrupt"
            )

        except Exception:

            log.exception(
                "Program error"
            )

        finally:

            self.stop()
            if trace_file:
                trace_file.close()

    # --------------------------------------------------------
    # 停止
    # --------------------------------------------------------

    def stop(self):

        self.running = False

        with self.client.data_lock:
            if (self.client.running and self.client.ai_data is not None and
                    time.monotonic()-self.client.last_packet_time < self.cfg.telemetry_timeout):
                self.client.send_aic([(CS_THROTTLE,20,0),(CS_BRAKE,20,65535),
                                      (CS_MSX,20,32768)])
                stopping = self.client.ai_plid
            else:
                stopping = None
        if stopping is not None:
            time.sleep(.2)
            with self.client.data_lock:
                if self.client.ai_plid == stopping:
                    self.client.send_aic([(CS_STOP_CONTROL,0,0)])

        if self.wheels.sock:
            self.wheels.sock.close()
        self.client.disconnect()

        log.info(
            "Program stopped"
        )


# ============================================================
# 程序入口
# ============================================================

if __name__ == "__main__":

    if not (CFG.direction in (-1,1) and CFG.gear in (1,2)
            and 8<=CFG.target_drift_deg<=45 and CFG.wheel_rpm>0
            and CFG.entry_kmh>=15 and CFG.rpm_limit>0 and CFG.total_ratio>=0
            and 0<CFG.outsim_port<65536 and CFG.lock_deg>0 and CFG.front_m>0
            and CFG.tire_radius>0 and 0<=CFG.base_gas<=1):
        raise ValueError("检查 Config 中的挡位、方向、目标角度、转速及车辆参数")
    program = LFSAIDrift(CFG)

    program.run()
