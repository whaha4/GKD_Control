"""Data and analysis for the infantry_tunnel chassis oscilloscope. Python 3.10+, no dependencies."""
from collections import deque
from dataclasses import dataclass
from math import cos, isfinite, pi, sin, sqrt, tanh
from statistics import fmean

FLOAT32_MAX = float.fromhex("0x1.fffffep+127")
WHEELS = ("左前  ID 4", "右前  ID 1", "右后  ID 2", "左后  ID 3")
WHEEL_IDS = (4, 1, 2, 3)
WHEEL_FF = tuple(f"ff_id{i}" for i in WHEEL_IDS)
WHEEL_PI = tuple((f"kp_id{i}", f"ki_id{i}") for i in WHEEL_IDS)
WHEEL_PI_KEYS = tuple(key for pair in WHEEL_PI for key in pair)
OPTIONAL_CHASSIS_PARAMS = ("kd", *WHEEL_FF, *WHEEL_PI_KEYS)
# label, axis unit, trace colour
TRACES = {
    "tgt": ("目标速度", "m/s", "#ffbc62"),
    "meas": ("实测速度", "m/s", "#26dccc"),
    "err": ("速度误差", "m/s", "#ff7891"),
    "cur": ("输出电流", "raw", "#95aaff"),
    "fb": ("反馈电流", "raw", "#ed8dfc"),
    "p": ("比例项 P", "raw", "#72d6fb"),
    "i": ("积分项 I", "raw", "#b2dc6a"),
    "rpm": ("转子转速", "rpm", "#ff9768"),
    "temp": ("电机温度", "°C", "#ffda71"),
}
PARAMS = {
    "kp": ("Kp", 15000, -FLOAT32_MAX, None),
    "ki": ("Ki", 10, -FLOAT32_MAX, None),
    "kd": ("Kd", 0, -FLOAT32_MAX, None),
    "max_out": ("输出限幅", 14000, 0, 16384),
    "max_iout": ("积分限幅", 2000, 0, 16384),
    "accel_mps2": ("加速度 m/s²", 2.5, 0, 50),
    "max_wheel_mps": ("轮速上限 m/s", 0.7, 0.05, 2.5),
    **{key: (name, value, -FLOAT32_MAX, None)
       for key, name, value in zip(WHEEL_FF, WHEELS, (730, 360, 640, 420))},
}
for wheel, (kp, ki) in zip(WHEELS, WHEEL_PI):
    PARAMS[kp] = (f"{wheel} Kp", *PARAMS["kp"][1:])
    PARAMS[ki] = (f"{wheel} Ki", *PARAMS["ki"][1:])
DEFAULTS = {k: v[1] for k, v in PARAMS.items()}
REQUIRED = {f"chassis_{name}{i}" for name in ("tgt", "meas", "cur") for i in range(4)}


# ---- 达妙电机 / CAN_GIMBAL 其它模块的页面数据（供底盘调试助手扩展使用）----
# traces: key -> (显示名, 单位, 颜色, ScopeServer 通道名)
# params: 参数名 -> (显示名, 默认值, 最小, 最大)，None 表示只有车端 float 的表示范围限制
# metrics: 底部 4 个读数 -> (标题, 通道名, 单位)
DM_MODULES = {
    "neck": {
        "name": "颈部 DM4340",
        "bus": "CAN_GIMBAL  ID 2  /  Master 0x12  ·  MIT 软件位置环",
        "traces": {
            "actual": ("实际位置", "°", "#26dccc", "neck_actual_deg"),
            "velocity": ("实际速度", "°/s", "#72d6fb", "neck_velocity_deg_s"),
            "torque": ("实际力矩", "N·m", "#ff7891", "neck_torque"),
            "target": ("目标位置", "°", "#ffbc62", "neck_target_deg"),
            "plan": ("目标速度", "°/s", "#d3a2ff", "neck_plan_deg_s"),
            "tff": ("MIT 前馈力矩", "N·m", "#b2dc6a", "neck_tff_nm"),
            "tau_est": ("估算总力矩", "N·m", "#e9b3ff", "neck_tau_est_nm"),
            "cmd": ("指令角度", "°", "#f0f4ff", "neck_cmd_deg"),
            "gravity": ("重力基准", "N·m", "#95aaff", "gravity_hold_nm"),
            "preload": ("预紧力矩", "N·m", "#ed8dfc", "preload_nm"),
            "status": ("状态码", "raw", "#ff9768", "neck_status"),
            "imu": ("IMU pitch", "°", "#ffda71", "imu_pitch_deg"),
        },
        "default": ["actual", "velocity", "torque", "target", "plan", "tff"],
        "metrics": [
            ("实际位置", "neck_actual_deg", "°"),
            ("实际速度", "neck_velocity_deg_s", "°/s"),
            ("实际力矩", "neck_torque", "N·m"),
            ("预紧力矩", "preload_nm", "N·m"),
        ],
        "params": {
            "neck_pos_kp": ("位置环 Kp", 50, 0, 300),
            "neck_ki": ("位置环 Ki", 80, 0, 500),
            "neck_max_torque_nm": ("力矩上限 N·m", 10, 0, 10),
            "neck_speed_deg_s": ("升降速度 °/s", 120, 0, 120),
            "neck_accel_deg_s2": ("升降加速度 °/s²", 1400, 0, 1400),
            "neck_head_ff": ("实测颈速联动", 1, 0.5, 1.5),
            "neck_gravity_scale": ("重力补偿比例", 1.0, 0.0, 1.2),
            "neck_default_gravity_nm": ("默认重力基准 N·m", 2.45, 0, 15),
        },
    },
    "head": {
        "name": "头部 DM4310",
        "bus": "CAN_GIMBAL  ID 5  /  Master 0x15  ·  MIT 速度控制",
        "traces": {
            "target": ("世界 Pitch 目标角", "°", "#ffbc62", "pitch_target_deg"),
            "imu": ("IMU 欧拉角", "°", "#95aaff", "imu_pitch_deg"),
            "pitch_plan": ("世界目标速度", "°/s", "#ffda71", "pitch_plan_deg_s"),
            "imu_rate": ("IMU 实测速度", "°/s", "#73dc83", "imu_pitch_rate_deg_s"),
            "status": ("状态码", "raw", "#ff9768", "head_status"),
            "mit_vel": ("MIT 指令速度", "°/s", "#ed8dfc", "head_mit_vel_deg_s"),
            "velocity": ("电机实测速度", "°/s", "#72d6fb", "head_velocity_deg_s"),
            "actual": ("4310 编码器角度", "°", "#c6d7ef", "head_actual_deg"),
            "tff": ("MIT 前馈力矩", "N·m", "#b2dc6a", "head_tff_nm"),
            "torque": ("实际力矩", "N·m", "#ff7891", "head_torque"),
            "tau_est": ("估算总力矩", "N·m", "#e9b3ff", "head_tau_est_nm"),
        },
        "default": ["target", "imu", "pitch_plan", "imu_rate", "mit_vel", "velocity", "tff", "torque"],
        "metrics": [
            ("世界目标速度", "pitch_plan_deg_s", "°/s"),
            ("IMU 实测速度", "imu_pitch_rate_deg_s", "°/s"),
            ("MIT 指令速度", "head_mit_vel_deg_s", "°/s"),
            ("电机实测速度", "head_velocity_deg_s", "°/s"),
        ],
        "params": {
            "head_jog_speed_deg_s": ("ch1 手动速度 °/s", 230, 0, 230),
            "head_pos_kp": ("位置 Kp (s⁻¹)", 12, 0, 30),
            "head_pos_ki": ("位置 Ki (s⁻²)", 10, 0, 30),
            "head_motor_kd": ("MIT 速度 Kd (N·m·s/rad)", 1.05, 0, 5),
            "head_gravity_scale": ("重力补偿比例", 1.0, 0.0, 1.2),
        },
    },
    "trigger": {
        "name": "拨弹 DM4310",
        "bus": "CAN_GIMBAL  ID 6  /  Master 0x16  ·  速度模式 (0x206)",
        "traces": {
            "target": ("目标速度", "rad/s", "#ffbc62", "trigger_target"),
            "vel": ("实际速度", "rad/s", "#26dccc", "trigger_vel"),
            "torque": ("力矩", "N·m", "#ff7891", "trigger_torque"),
            "status": ("状态码", "raw", "#ff9768", "trigger_status"),
            "tmos": ("MOS 温度", "°C", "#95aaff", "trigger_temp_mos"),
            "trot": ("线圈温度", "°C", "#ed8dfc", "trigger_temp_rot"),
            "ready": ("摩擦轮达标", "raw", "#b2dc6a", "friction_ready"),
            "fire": ("拨弹请求", "raw", "#ffda71", "fire"),
            "jam": ("卡弹状态", "raw", "#f4a261", "trigger_jam_state"),
            "jam_n": ("脱困次数", "raw", "#e76f51", "trigger_jam_retries"),
        },
        "default": ["target", "vel", "torque", "trot"],
        "metrics": [
            ("目标速度", "trigger_target", "rad/s"),
            ("实际速度", "trigger_vel", "rad/s"),
            ("力矩", "trigger_torque", "N·m"),
            ("线圈温度", "trigger_temp_rot", "°C"),
        ],
        "params": {
            "trigger_speed_rad_s": ("拨弹目标速度 rad/s", 10, 0, 30),
            "trigger_jam_speed_rad_s": ("恢复正常转动阈值 rad/s", 1, 0, 10),
            "trigger_jam_torque_nm": ("判卡力矩阈值 N·m", 10, 0, 10),
            "trigger_jam_detect_s": ("判卡持续时间 s", 0.15, 0.02, 1),
            "trigger_jam_back_speed_rad_s": ("脱困反转速度 rad/s", 4, 0, 30),
            "trigger_jam_back_time_s": ("脱困反转时长 s", 0.15, 0, 1),
        },
    },
    "yaw": {
        "name": "云台 yaw DM4310",
        "bus": "CAN_CHASSIS  ·  ID 7  ·  Master 0x17  ·  MIT",
        "traces": {
            "world": ("世界 yaw", "°", "#26dccc", "yaw_world_deg"),
            "world_tgt": ("世界目标", "°", "#ffbc62", "yaw_world_target_deg"),
            "rel": ("相对角", "°", "#72d6fb", "yaw_rel_deg"),
            "actual": ("编码器角", "°", "#95aaff", "yaw_actual_deg"),
            "cmd": ("指令角", "°", "#ed8dfc", "yaw_cmd_deg"),
            "torque": ("力矩", "N·m", "#ff7891", "yaw_torque"),
            "status": ("状态码", "raw", "#ff9768", "yaw_status"),
            "follow_rel": ("follow 相对角", "°", "#b2dc6a", "follow_rel_deg"),
            "follow_w": ("follow 混控 w", "m/s", "#ffda71", "follow_w_mps"),
            "ch0": ("ch0 输入", "raw", "#c6d7ef", "ch0"),
            "imu": ("IMU yaw", "°", "#ff9768", "imu_yaw_deg"),
            "world_ctl": ("世界闭环", "raw", "#95aaff", "yaw_world_control"),
            "error": ("控制误差", "°", "#26dccc", "yaw_error_deg"),
            "velocity": ("ID7 相对速度", "°/s", "#90bfff", "yaw_velocity_deg_s"),
            "id7_diff": ("ID7 角度差分", "°/s", "#ffbc62", "yc_id7_diff_deg_s"),
            "id7_pred": ("ID7 速度预测", "°/s", "#ed8dfc", "yc_id7_pred_deg_s"),
            "rel_budget": ("相对速度预限值", "°/s", "#24dccc", "yc_rel_budget_deg_s"),
            "drive_scale": ("同向力矩系数", "比例", "#ed86b1", "yc_torque_scale"),
            "reverse": ("反打减速", "raw", "#65d3c8", "yc_reverse_brake"),
            "follow_scale": ("跟随系数", "比例", "#ffbc62", "yc_follow_scale"),
            "gyro_raw": ("未滤波世界角速度", "°/s", "#6bc2da", "yaw_world_raw_deg_s"),
            "yaw_ff": ("速度前馈力矩", "N·m", "#ed86b1", "yaw_rate_ff_nm"),
            "follow_ff": ("跟随前馈", "m/s", "#c4bdff", "follow_ff_mps"),
            "gyro": ("IMU 世界速度", "°/s", "#73dc83", "yaw_world_rate_deg_s"),
            "rate": ("编码器目标速度", "°/s", "#ffbc62", "yaw_target_rate_deg_s"),
            "rate_err": ("内环速度误差", "°/s", "#c7a1ff", "yc_rate_error_deg_s"),
            "stick_rate": ("摇杆角速度", "°/s", "#67befc", "yc_stick_deg_s"),
            "tau_limit": ("力矩饱和 0/1", "raw", "#f67985", "yc_saturated"),
            "effective_tau": ("有效限矩", "N·m", "#ffbc62", "yc_effective_tau_nm"),
            "tff": ("前馈力矩", "N·m", "#ce98ff", "yaw_tff_nm"),
            "integral": ("积分力矩", "N·m", "#f9dc84", "yaw_integral_nm"),
            "angle_i": ("位置 I 输出", "°/s", "#8df2ba", "yc_angle_i_deg_s"),
            "angle_d": ("位置 D 输出", "°/s", "#fea4d0", "yc_angle_d_deg_s"),
            "rate_d": ("速度 D 力矩", "N·m", "#8aceff", "yc_rate_d_nm"),
            "brake": ("松杆减速", "raw", "#65d3c8", "yaw_release_brake"),
            "rel_trip": ("相对速度阈值", "°/s", "#ff9696", "yaw_rel_trip_deg_s"),
            "rel_limited": ("相对速度预限 0/1", "raw", "#d68dff", "yc_rel_limited"),
            "osc_ff": ("往复速度前馈", "°/s", "#25c7c0", "yc_osc_ff_deg_s"),
            "osc_center": ("往复中心", "°", "#a3b5e0", "yc_osc_center_deg"),
            "over_ms": ("连续超速", "ms", "#f8c39b", "yaw_over_ms"),
        },
        "default": ["error", "velocity", "torque", "tff"],
        "metrics": [
            ("世界 yaw", "yaw_world_deg", "°"),
            ("世界目标", "yaw_world_target_deg", "°"),
            ("相对角", "yaw_rel_deg", "°"),
            ("力矩", "yaw_torque", "N·m"),
        ],
        "params": {
            "yaw_pos_kp": ("世界角 Kp", 20, -FLOAT32_MAX, None),
            "yaw_angle_kp": ("位置环 Kp", 6.5, -FLOAT32_MAX, None),
            "yaw_angle_ki": ("位置环 Ki", .2, -FLOAT32_MAX, None),
            "yaw_angle_kd": ("位置环 Kd", .2, -FLOAT32_MAX, None),
            "yaw_rate_kp": ("速度环 Kp", 2.0, -FLOAT32_MAX, None),
            "yaw_rate_ki": ("速度环 Ki", .6, -FLOAT32_MAX, None),
            "yaw_rate_kd": ("速度环 Kd", .008, -FLOAT32_MAX, None),
            "yaw_mode_a_mit_kp": ("A MIT Kp", 4.5, 0, 500),
            "yaw_mode_a_mit_kd": ("A MIT Kd", 1.2, 0, 5),
            "yaw_rate_limit": ("世界限速 °/s", 420, 5, 2000),
            "yaw_tau_limit": ("串级限矩 N·m", 10, .1, 10),
            "yaw_ki": ("世界角 Ki", 0, -FLOAT32_MAX, None),
            "yaw_damp_nm_s_per_rad": ("世界角阻尼", 0.7, 0, 10),
            "yaw_rate_ff": ("速度前馈比例", 0.6, 0, 1),
            "follow_rate_ff": ("跟随前馈比例", 1.0, 0, 3),
            "yaw_speed_deg_s": ("最大速度 °/s", 200, 0, 2000),
            "yaw_accel_deg_s2": ("起速斜坡 °/s²", 5000, 10, 5000),
            "yaw_rel_kp": ("相对角 Kp", 12, -FLOAT32_MAX, None),
            "yaw_rel_damp": ("相对角附加阻尼", 0, 0, 5),
            "yaw_rel_limit_nm": ("归零前限矩 N·m", 1.2, 0, 10),
            "yaw_max_torque_nm": ("共用限矩 N·m", 10, 0, 10),
            "yaw_ch0_sign": ("ch0 方向 ±1", -1, -1, 1),
            "follow_kp": ("跟随 Kp", 2, 0, None),
            "follow_deadband_deg": ("跟随死区 °", 0.5, 0, 180),
            "follow_ki": ("跟随 Ki / 2 ms", 0, 0, None),
            "follow_kd": ("跟随 Kd / 2 ms", 10, 0, None),
            "follow_max_out": ("follow 输出限幅", 6, 0, 20),
            "follow_max_iout": ("跟随积分限幅 m/s", .2, 0, 10),
        },
    },
    "friction": {
        "name": "摩擦轮 2×M3508",
        "bus": "CAN_GIMBAL  ID 1 / 3  ·  软件速度环",
        "traces": {
            "rotor0": ("左轮速度", "rad/s", "#26dccc", "friction_rotor0"),
            "cur0": ("左轮电流", "raw", "#95aaff", "friction_cur0"),
            "temp0": ("左轮温度", "°C", "#ffda71", "friction_temp0"),
            "rotor1": ("右轮速度", "rad/s", "#72d6fb", "friction_rotor1"),
            "cur1": ("右轮电流", "raw", "#ed8dfc", "friction_cur1"),
            "temp1": ("右轮温度", "°C", "#ff7891", "friction_temp1"),
            "fire": ("拨弹请求", "raw", "#b2dc6a", "fire"),
            "ready": ("摩擦轮达标", "raw", "#ffbc62", "friction_ready"),
        },
        "default": ["rotor0", "cur0", "rotor1", "cur1", "ready"],
        "metrics": [
            ("左轮速度", "friction_rotor0", "rad/s"),
            ("右轮速度", "friction_rotor1", "rad/s"),
            ("左轮温度", "friction_temp0", "°C"),
            ("右轮温度", "friction_temp1", "°C"),
        ],
        "params": {
            "friction_speed_rad_s": ("摩擦轮目标 rad/s", 25, 0, 80),
            "friction_ready_ratio": ("达标比例", 0.95, 0.3, 1.05),
        },
    },
}


def yaw_osc_demand(amplitude, period, limits):
    """Peak speed and acceleration of the requested sine, before the rate ramp."""
    omega = 2 * pi / period
    speed = abs(amplitude) * omega
    acceleration = speed * omega
    warnings = []
    if "yaw_rate_limit" in limits and speed > limits["yaw_rate_limit"]:
        warnings.append("超限速")
    if not limits.get("yc_continuous") and acceleration > limits.get("yaw_accel_deg_s2", float("inf")):
        warnings.append("超起速斜坡")
    return f"需求 {speed:.0f}°/s、{acceleration:.0f}°/s²", "、".join(warnings)


def yaw_cap(values):
    if (values.get("yc_continuous") and values.get("mode") == ord("A")
            and not values.get("homing") and "yaw_mode_a_mit_kp" in values):
        return None  # 电调内置 PD 的实际力矩上限不由软件串级限矩决定。
    if "yaw_tau_limit" in values and "yaw_max_torque_nm" in values:
        cap = min(values["yaw_tau_limit"], values["yaw_max_torque_nm"])
        return min(cap, values.get("yc_output_limit_nm", cap)) if values.get("yc_active") else cap
    return None


def number(value, low, high, label):
    try:
        n = float(value)
        if isfinite(n) and low <= n <= (FLOAT32_MAX if high is None else high):
            return n
    except (TypeError, ValueError, OverflowError):
        pass
    if high is None:
        if low == -FLOAT32_MAX:
            raise ValueError(f"{label} 应为车端 float 能表示的有限数值")
        raise ValueError(f"{label} 应为不小于 {low:g} 且车端能表示的有限数值")
    raise ValueError(f"{label} 应在 {low:g} 至 {high:g} 之间")


class Protocol:
    def __init__(self):
        self.channels = []
        self.params = {}
        self.all_params = {}
        self.last_lock = (0, "")

    def parse(self, line):
        key, _, text = line.partition(" ")
        if key == "CH":
            self.channels = text.split(",")
            if not REQUIRED.issubset(self.channels):
                raise ValueError("缺少底盘遥测通道")
        elif key == "PAR":
            raw = {}
            for field in text.split(","):
                if "=" in field:
                    k, v = field.split("=", 1)
                    try:
                        raw[k.strip()] = float(v)
                    except ValueError:
                        pass
            self.all_params = raw
            self.params = {k: number(raw.get("chassis_" + k), low, high, label)
                           for k, (label, _, low, high) in PARAMS.items()
                           if k not in OPTIONAL_CHASSIS_PARAMS or "chassis_" + k in raw}
        elif key == "LOCK":
            seq, _, reason = text.partition(" ")
            self.last_lock = (int(seq), reason)
        elif key == "D":
            values = list(map(float, text.split()))
            if (not self.channels or len(values) != len(self.channels) + 1
                    or not all(map(isfinite, values))):
                raise ValueError("遥测数据不完整")
            d = dict(zip(self.channels, values[1:]))
            d["t"] = values[0]
            cap = yaw_cap(d)
            if cap is not None and d.get("yc_enabled"):
                d["yc_effective_tau_nm"] = cap
            if "lock_count" in d:
                seq, reason = self.last_lock
                d["last_lock_reason"] = reason if d["lock_count"] == seq else ""
            for i in range(4):
                d[f"chassis_err{i}"] = d[f"chassis_tgt{i}"] - d[f"chassis_meas{i}"]
            return d


@dataclass
class Report:
    rise: str = "—"
    overshoot: str = "—"
    settling: str = "—"
    bias: str = "—"
    note: str = "等待单轮测试或从静止开始的恒速指令"


class Response:
    """Measure a ramp-limited step from rest. Freeze the result on stop."""
    def __init__(self):
        self.samples = []
        self.result = Report()
        self.start = None
        self.rest = False
        self.peak = 0
        self.plateau = 0
        self.clipped = False

    def push(self, t, target, measured, current, limit):
        if abs(target) < 0.005:
            self.rest = abs(measured) < 0.025
            self.start = None
            return
        if self.start is None:
            if not self.rest:
                return
            self.start = t
            self.rest = False
            self.peak = 0
            self.samples.clear()
            self.clipped = False
            self.result = Report(note="采集中，等待目标速度稳定")
        if (self.samples and (t - self.samples[-1][0] > 0.06 or
                              target * self.peak < 0 or abs(target) < abs(self.peak) - 0.002)):
            self.result = Report(note="目标变化或采样中断，请从静止重新测试")
            self.start = None
            return
        if t - self.start > 12:
            return
        if abs(target - self.peak) > 0.0001:
            self.peak = target
            self.plateau = t
            self.result = Report(note="斜坡加速中，等待恒速段")
        self.samples.append((t, measured))
        self.clipped |= limit > 0 and abs(current) >= limit - 1
        if t - self.plateau >= 0.1 and len(self.samples) % 5 == 0:
            self.calculate()

    def calculate(self):
        goal = self.peak
        t = self.samples[-1][0]
        ratios = [(x, y / goal) for x, y in self.samples]
        first = lambda p: next((x for x, r in ratios if r >= p), None)
        a, b = first(0.1), first(0.9)
        rise = f"{(b-a)*1000:.0f} ms" if b is not None else "—"
        overshoot = max(0, max(r for x, r in ratios) - 1) * 100
        tol = max(0.05, 0.01 / abs(goal))
        last_bad = max((x for x, r in ratios if abs(r-1) > tol), default=self.start)
        settled = next((x for x, r in ratios if x > last_bad and x >= self.plateau), t)
        settle = f"{(settled-self.start)*1000:.0f} ms" if t-settled >= 0.25 else "—"
        bias = "—"
        notes = []
        if self.clipped:
            notes.append("输出触限，先检查负载与加速度")
        if overshoot > 10:
            notes.append("超调偏大，可小幅降低 Kp 或 Ki")
        if t - self.plateau >= 0.5:
            tail = [goal-y for x, y in self.samples if x >= t-0.5]
            avg = fmean(tail)
            sigma = sqrt(fmean((v-avg)**2 for v in tail))
            bias = f"{avg:+.3f} m/s"
            if sigma > abs(goal)*tol:
                notes.append("末段波动大，检查机械间隙和增益")
            elif abs(avg) > abs(goal)*tol and not self.clipped:
                notes.append("末段偏差大，确认负载后可小幅增加 Ki")
            if not notes:
                notes.append("末段跟踪平稳" if settle != "—" else "仍在观察误差带")
        else:
            notes.append("恒速不足 0.5 s，继续采样")
        self.result = Report(rise, f"{overshoot:.1f} %", settle, bias,
                             f"{goal:+.2f} m/s  ·  " + "，".join(notes))


class Demo:
    """Illustrative delayed first-order plant. No hardware I/O."""
    def __init__(self):
        self.params = DEFAULTS.copy()
        self.tick = 0
        self.wheel = -1
        self.target = self.goal = self.end = 0
        self.velocity = [0.] * 4
        self.integral = [0.] * 4
        self.last_error = [0.] * 4
        self.delay = [deque([0.] * 11) for _ in WHEELS]
        self.preview = True

    def run(self, wheel, speed, seconds):
        self.stop()
        self.wheel = wheel
        self.goal = speed
        self.end = self.tick + round(seconds * 100)

    def stop(self):
        self.preview = False
        self.wheel = -1
        self.goal = self.target = 0
        self.integral = [0.] * 4
        self.last_error = [0.] * 4

    def sample(self, selected):
        self.tick += 1
        t = self.tick * 0.01
        p = self.params
        if self.preview:
            self.wheel = selected
            self.goal = (0, 0.38, 0.38, 0, -0.26, -0.26, 0, 0)[(self.tick // 100) % 8]
        elif self.tick >= self.end:
            self.wheel = -1
            self.goal = 0
        d = dict(t=t, wheel_index=self.wheel, bench=1, wheel_ready=1, wheels_ok=1)
        for _ in range(5):
            step = p["accel_mps2"] * 0.002
            self.target += (max(-step, min(step, self.goal - self.target))
                            if step and self.goal else self.goal-self.target)
            for i in range(4):
                target = self.target if i == self.wheel else 0.
                v = self.velocity[i] + 0.002 * sin(t*87+i) + 0.001 * sin(t*33)
                err = target - v
                kp, ki = WHEEL_PI[i]
                prop = p[kp] * err
                deriv = p["kd"] * (err - self.last_error[i])
                self.last_error[i] = err
                self.integral[i] = max(-p["max_iout"], min(p["max_iout"],
                                                          self.integral[i] + p[ki] * err))
                if abs(target) < 0.01:
                    prop = deriv = self.integral[i] = self.last_error[i] = 0
                ff = p[WHEEL_FF[i]] * tanh(target / .10)
                cmd = int(max(-p["max_out"], min(p["max_out"], prop+self.integral[i]+deriv+ff)))
                self.delay[i].append(cmd)
                fb = self.delay[i].popleft()
                self.velocity[i] += (fb * 0.00032 - self.velocity[i]) * 0.002 / (0.09 + i*0.005)
                if _ == 4:
                    for k, val in zip(TRACES, (target, v, err, cmd, fb, prop, self.integral[i],
                                               v * 19 * 60 / (2*pi*0.075), 32+i+abs(v)*4)):
                        d[f"chassis_{k}{i}"] = val
        # 离线仿真给达妙电机页面也提供一组演示曲线（实车会被真实遥测覆盖）
        sw = sin(t * 0.9)
        follow_deg = 1.2 * sin(t * 0.5)
        follow_params = DM_MODULES["yaw"]["params"]
        follow_rate = .6 * cos(t * .5)  # derivative of the demo angle in deg/s
        follow_w = ((follow_params["follow_kp"][1] * follow_deg +
                     follow_params["follow_kd"][1] * .002 * follow_rate) * (pi / 180)
                    if abs(follow_deg) >= follow_params["follow_deadband_deg"][1] else 0.)
        d.update({
            "neck_actual_deg": -67.1 + 0.15 * sw,
            "neck_target_deg": -67.0 + 0.1 * sw,
            "neck_cmd_deg": -67.05 + 0.1 * sw,
            "neck_torque": 2.6 + 0.15 * sw,
            "neck_status": 1,
            "neck_state": 2,
            "gravity_hold_nm": 2.45,
            "preload_nm": 0.5,
            # B 模式示例，世界俯仰为正时头部电机反转。
            "pitch_target_deg": 10 * sin(t * 1.1),
            "head_target_deg": 141.58 - 10 * sin(t * 1.1),
            "pitch_plan_deg_s": 11 * cos(t * 1.1),
            "imu_pitch_rate_deg_s": 10.78 * cos(t * 1.1 - 0.04),
            "imu_pitch_deg": 9.8 * sin(t * 1.1 - 0.04) + 0.05 * sin(t * 16),
            "head_actual_deg": 141.58 - 9.8 * sin(t * 1.1 - 0.04),
            "head_mit_vel_deg_s": -11 * cos(t * 1.1) + 0.2 * sin(t * 1.1),
            "head_velocity_deg_s": -10.78 * cos(t * 1.1 - 0.04),
            "head_torque": -0.45 + 0.1 * sin(t * 1.1),
            "head_tff_nm": -0.45 + 0.1 * sin(t * 1.1 + 0.04),
            "head_status": 1,
            "trigger_target": -10.0 if d.get("chassis_meas0", 0) > 0.25 else 0.0,
            "trigger_vel": -9.9 if d.get("chassis_meas0", 0) > 0.25 else 0.0,
            "trigger_torque": -3.5 if d.get("chassis_meas0", 0) > 0.25 else 0.0,
            "trigger_status": 1 if d.get("chassis_meas0", 0) > 0.25 else 0,
            "trigger_temp_mos": 32 + 2 * sin(t * 0.2),
            "trigger_temp_rot": 38 + 2 * sin(t * 0.2),
            "trigger_jam_state": 0,
            "trigger_jam_retries": 0,
            "fire": 1 if d.get("chassis_meas0", 0) > 0.25 else 0,
            "shoot_allowed": 1,
            "friction_ready": 1,
            "yaw_world_deg": 12.0 + 3.0 * sin(t * 0.5),
            "yaw_world_target_deg": 12.0 + 2.5 * sin(t * 0.5),
            "yaw_world_control": 1,
            "yaw_velocity_deg_s": 0.6 * cos(t * 0.5),
            "yaw_world_rate_deg_s": 1.5 * cos(t * 0.5),
            "yaw_target_rate_deg_s": 1.25 * cos(t * 0.5),
            "yc_rate_error_deg_s": -0.25 * cos(t * 0.5),
            "yaw_error_deg": -0.5 * sin(t * 0.5),
            "yaw_tff_nm": -0.175 * sin(t * 0.5) - 0.013 * cos(t * 0.5),
            "yaw_integral_nm": 0.0,
            "yaw_rel_deg": 1.2 * sin(t * 0.5),
            "yaw_actual_deg": -93.1 + 1.2 * sin(t * 0.5),
            "yaw_target_deg": 0.0,
            "yaw_cmd_deg": 1.2 * sin(t * 0.5),
            "yaw_torque": 0.3 * sin(t * 0.5),
            "yaw_status": 1,
            "follow_rel_deg": follow_deg,
            "follow_w_mps": follow_w,
            "ch0": 0.0,
            "imu_yaw_deg": 12.0 + 3.0 * sin(t * 0.5),
            "mode": 66,
            "friction_rotor0": 25 * 19.2 * (0.5 + 0.5 * sin(t * 0.8)),
            "friction_cur0": 300 * (0.5 + 0.5 * sin(t * 0.8)),
            "friction_temp0": 25 + 2 * sin(t * 0.2),
            "friction_rotor1": -25 * 19.2 * (0.5 + 0.5 * sin(t * 0.8)),
            "friction_cur1": -300 * (0.5 + 0.5 * sin(t * 0.8)),
            "friction_temp1": 25 + 2 * sin(t * 0.2),
            "state": 1,
            "armed": 1,
            "fault": 0,
        })
        return d
