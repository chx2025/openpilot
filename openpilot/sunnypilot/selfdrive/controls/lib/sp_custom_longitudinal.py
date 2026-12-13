"""
sp_custom_longitudinal.py — sunnypilot 自定义纵向控制功能合集（单一文件）

本文件集中了从 DP 分支 (chx2025/openpilot4 dpegpu02) 移植到 sp261209 的全部自定义纵向功能，
避免分散在多个模块。包含：

  1. GasLongCancel        — 踩油门挂起纵向 / 松油门延时恢复（params: GasLongCancel, GasLongCancelResumeMs）
  2. TurnDecelController  — 打转向灯减速到 15km/h + 大角度(60°)不加速（params: TurnDecel）
  3. SteeringNoAccelController — 独立大角度(55°)禁止主动加速，v>15km/h，与转向灯无关（params: SteeringNoAccel）

接线位置（不要改这些文件的 import 结构，它们只从本文件导入）：
  - selfdrive/controls/controlsd.py          -> GasLongCancel
  - selfdrive/controls/lib/longitudinal_planner.py -> TurnDecelController, SteeringNoAccelController

改 params 默认值请改 common/params_keys.h（C++ 头文件，改动后需重新编译 libparams_c.so；
分支里删除 prebuilt 标记即可触发开机自动编译）。
"""
from __future__ import annotations

import time
import time as _time
from dataclasses import dataclass

from openpilot.common.realtime import DT_CTRL, DT_MDL

import numpy as np



# ============================================================================
# 模块 1/3: 踩油门挂起纵向
# ============================================================================
GAS_LONG_CANCEL_ENABLE: bool = True
# 运行期开关（BOOL，默认 "1" = 开；dp 2026-10-20 由 "0" 改为默认开启）。声明见 common/params_keys.h。
GAS_LONG_CANCEL_PARAM_KEY: str = "GasLongCancel"
# 恢复延时（INT，单位 ms）。默认 "200" = 松油门 0.2 s 后接管（dp 2026-10-20 需求）。声明见 common/params_keys.h。
GAS_LONG_CANCEL_RESUME_PARAM_KEY: str = "GasLongCancelResumeMs"
# 参数轮询周期（s）：1 Hz，拨开关后约 1 s 内生效，**不需要重启**。
GAS_LONG_CANCEL_PARAMS_PERIOD_S: float = 1.0

# ==== 数值 ==================================================================
# 松油门后恢复纵向的等待时间（秒）。★ 这里只是「参数读不到时的兜底值 + 首帧种子」；
# 实际生效值来自 GasLongCancelResumeMs（声明里默认 "200" ⇒ 0.2 s）。
GAS_LONG_CANCEL_RESUME_S: float = 0.2
# 参数允许范围（夹取，防止手写参数把控制流卡死）
GAS_LONG_CANCEL_RESUME_S_MIN: float = 0.0
GAS_LONG_CANCEL_RESUME_S_MAX: float = 5.0

# ==== 诊断 ==================================================================
# 探针开关（关掉后模块行为逐位不变，只是不打日志）。
GAS_LONG_CANCEL_DIAG: bool = True
# 挂起期间的 1 Hz 心跳周期（s）；<= 0 表示只打相位跳变、不打心跳。
GAS_LONG_CANCEL_HEARTBEAT_S: float = 1.0

# ==== 相位（探针用；也是本模块唯一的状态描述）==============================
PHASE_OFF = "off"        # 未开启：代码级关闭 / 参数为 0 / engaged=False（含被刹车·按键取消）
PHASE_READY = "ready"    # 已开启且 engaged，但没在挂起 —— 纵向正常交给原逻辑
PHASE_HELD = "held"      # 正踩着油门 ⇒ 挂起中（longActive 被压掉）
PHASE_WAIT = "wait"      # 已松油门，恢复倒计时中 ⇒ 仍挂起


class GasLongCancel:
  """踩油门挂起纵向 / 松油门延时恢复。

  用法（controlsd.state_control 内）：

      if self.gas_long_cancel.update(bool(CS.gasPressed), CC.enabled, CS.vEgo, CS.aEgo):
        CC.longActive = False

  必须放在 `CC.longActive = ...` 之后、`if not CC.longActive: self.LoC.reset()` 之前，
  这样挂起与恢复都会顺带执行 LoC.reset()。
  """

  def __init__(self, params=None, enabled: bool | None = None):
    self._params = params
    self.enabled = GAS_LONG_CANCEL_ENABLE if enabled is None else bool(enabled)
    self.resume_frames = self._frames_from_s(GAS_LONG_CANCEL_RESUME_S)
    self._param_t = -GAS_LONG_CANCEL_PARAMS_PERIOD_S   # 第一帧就立刻读一次
    self._param_note = None                            # 参数变化待播报（延迟到下次输出）
    self._log_next_t = 0.0
    self._last_sig = None
    self._frame = 0

    # ---- 状态 ----
    self.armed = False        # 本次挂起是否由「踩油门」发起（被 true-cancel 打断则清掉）
    self.timer = 0            # 松油门后的恢复倒计时（帧）
    self.prev_gas = False
    self.suspended = False    # 对外输出：True ⇒ 应当把 longActive 压成 False
    self.phase = PHASE_OFF

    # ---- 诊断计数（跨会话累计，便于日志里一眼看出"踩了多少脚"）----
    self.n_suspend = 0   # 武装次数（= 踩下油门的次数）
    self.n_resume = 0    # 自动恢复次数
    self.n_disarm = 0    # 因 engaged 掉线而解除武装的次数（刹车/按键取消）

  # --------------------------------------------------------------------------
  @staticmethod
  def _frames_from_s(seconds: float) -> int:
    seconds = min(max(float(seconds), GAS_LONG_CANCEL_RESUME_S_MIN), GAS_LONG_CANCEL_RESUME_S_MAX)
    return int(round(seconds / DT_CTRL))

  @staticmethod
  def _to_float(value, fallback: float) -> float:
    try:
      if isinstance(value, bytes):
        value = value.decode()
      return float(value)
    except (TypeError, ValueError):
      return fallback

  @staticmethod
  def _as_bool(value) -> bool:
    """★ 必须显式解析：Params.get() 返回的是 '0'/'1' 字符串（或 bytes），
    而 bool('0') 是 True —— 直接 bool() 会让开关永远关不掉。"""
    if isinstance(value, bytes):
      value = value.decode()
    if isinstance(value, bool):
      return value
    return str(value).strip().lower() not in ('', '0', 'false', 'off', 'none')

  def _refresh_params(self, now: float) -> None:
    """1 Hz 热刷新两个参数。任何异常都只影响"能不能开关"，绝不影响纵向控制。"""
    if self._params is None:
      return
    if now - self._param_t < GAS_LONG_CANCEL_PARAMS_PERIOD_S:
      return
    self._param_t = now

    try:
      value = self._params.get(GAS_LONG_CANCEL_PARAM_KEY)   # 不带默认回退：None = 从未写过
    except Exception:   # 参数未声明 / 读取失败 ⇒ 保持当前值
      return
    if value is None:
      # dp: 首次运行把声明里的默认值落盘。UI 的 get_bool() 不走 params_keys.h 的
      # default ⇒ 不落盘就会出现"开关显示关、控制侧按默认开在跑"的分裂。
      try:
        self._params.put_bool(GAS_LONG_CANCEL_PARAM_KEY, bool(self.enabled))
      except Exception:
        pass
    else:
      new_enabled = self._as_bool(value)
      if new_enabled != self.enabled:
        self._param_note = (f"[GasLongCancel] param {GAS_LONG_CANCEL_PARAM_KEY}"
                            f" -> {'on' if new_enabled else 'off'}")
      self.enabled = new_enabled

    try:
      ms = self._params.get(GAS_LONG_CANCEL_RESUME_PARAM_KEY)
    except Exception:
      return
    if ms is None:
      try:
        self._params.put(GAS_LONG_CANCEL_RESUME_PARAM_KEY,
                         int(round(GAS_LONG_CANCEL_RESUME_S * 1000.0)))
      except Exception:
        pass
    else:
      seconds = self._to_float(ms, GAS_LONG_CANCEL_RESUME_S * 1000.0) / 1000.0
      self.resume_frames = self._frames_from_s(seconds)

  # --------------------------------------------------------------------------
  def update(self, gas_pressed: bool, engaged: bool, v_ego: float = 0.0, a_ego: float = 0.0) -> bool:
    """每帧调用一次（controlsd 的 100 Hz 主循环）。

    :param gas_pressed: CS.gasPressed
    :param engaged:     CC.enabled（= selfdriveState.enabled；刹车/按键取消后为 False）
    :param v_ego:       仅用于日志
    :param a_ego:       仅用于日志
    :return:            True ⇒ 本帧应把 CC.longActive 压成 False
    """
    now = time.monotonic()
    self._frame += 1
    self._refresh_params(now)

    gas = bool(gas_pressed)
    prev_gas = self.prev_gas
    self.prev_gas = gas

    if not (GAS_LONG_CANCEL_ENABLE and self.enabled and engaged):
      # 关闭 / 未激活。★ 需求 3 就落在这里：一旦 engaged 掉线（刹车取消、按键取消、
      # 超时取消……），立刻解除武装，之后踩油门 / 松油门都不再有任何作用 ——
      # 纵向能不能回来只由 CC.enabled 决定，即必须用户重新 engage。
      if self.armed:
        self.n_disarm += 1
      self.armed = False
      self.timer = 0
      self.suspended = False
      self.phase = PHASE_OFF
      self._maybe_log(now, gas, engaged, v_ego, a_ego)
      return False

    # 只在「油门上升沿」武装（详见模块头「已知取舍」）。
    # 若要改成"engage 那一刻脚已在油门上也算武装"，在此处加：
    #   or (gas and engaged and not self.prev_engaged)
    # 并在 update() 里维护 self.prev_engaged 与 self.prev_gas 同步更新即可。
    if gas and not prev_gas:
      self.armed = True
      self.n_suspend += 1

    if self.armed:
      if gas:
        self.timer = self.resume_frames
        self.suspended = True
        self.phase = PHASE_HELD
      elif self.timer > 0:
        self.timer -= 1
        self.suspended = True
        self.phase = PHASE_WAIT
      else:
        # 倒计时走完 ⇒ 恢复纵向。LoC / long_pid 的积分器已在挂起期间被 reset 过，
        # 这里是"从零重新接管"，不带挂起期的累积量。
        self.armed = False
        self.suspended = False
        self.n_resume += 1
        self.phase = PHASE_READY
    else:
      self.suspended = False
      self.phase = PHASE_READY

    self._maybe_log(now, gas, engaged, v_ego, a_ego)
    return self.suspended

  # --------------------------------------------------------------------------
  def _maybe_log(self, now: float, gas: bool, engaged: bool, v_ego: float, a_ego: float) -> None:
    """探针：相位跳变必打 + 挂起期间 1 Hz 心跳。

    ★ 变化检测签名**只放离散量**（phase / armed）—— 踩过的坑：签名里放连续量
    会让节流被击穿，变成每帧一条（`comma-swaglog-forensics` 硬规则）。
    """
    if not GAS_LONG_CANCEL_DIAG:
      return

    sig = (self.phase, self.armed)
    changed = sig != self._last_sig
    heartbeat = bool(self.suspended) and GAS_LONG_CANCEL_HEARTBEAT_S > 0.0 and now >= self._log_next_t
    note = self._param_note
    if not (changed or heartbeat or note is not None):
      return
    self._last_sig = sig
    self._param_note = None
    if heartbeat or changed:
      self._log_next_t = now + GAS_LONG_CANCEL_HEARTBEAT_S

    prefix = f"{note} " if note else ""
    msg = (f"{prefix}[GasLongCancel] phase={self.phase} gas={int(gas)} armed={int(self.armed)} "
           f"on={int(bool(self.enabled))} eng={int(bool(engaged))} t={self.timer} "
           f"resume_ms={int(round(self.resume_frames * DT_CTRL * 1000))} "
           f"v={self._to_float(v_ego, 0.0):.1f} a={self._to_float(a_ego, 0.0):.2f} "
           f"n_susp={self.n_suspend} n_res={self.n_resume} n_dis={self.n_disarm}")
    self._emit(msg)

  @staticmethod
  def _emit(msg: str) -> None:
    """惰性 import cloudlog（保持本模块零依赖），且**永不上抛异常**。"""
    try:
      from openpilot.common.swaglog import cloudlog   # noqa: PLC0415
      cloudlog.info(msg)
    except Exception:
      pass

# ============================================================================
# 模块 2/3: 打转向灯减速 + 大角度不加速
# ============================================================================
_PROBE_STATE: dict = {"t": 0.0, "sig": None}


def _emit_probe(res, *, left_blinker: bool, right_blinker: bool, blinker_on: bool,
                blinker_on_time: float, decel_a: float,
                v_ego: float, steering_angle_deg: float) -> None:
  """打一行 `[TurnDecel]` 探针。任何异常都吞掉——绝不能影响控制回路。"""
  try:
    now = _time.monotonic()
    ovr = None if res.a_target_override is None else round(res.a_target_override, 2)
    # ⚠️ 变化检测里**绝不能放连续变化的量**：`a_target_override` 在 deceling 期
    #   每帧都随 ramp 变（0.50→0.51→…）⇒ 若把它计入 sig，`changed` 恒为真 ⇒
    #   100 Hz 每帧一条，swaglog 会被瞬间淹掉（2026-09-27 真机冒烟实测：
    #   20 s 打了 71 条而非 ~20 条）。sig 只放**离散量**。
    sig = (res.phase, bool(res.active), bool(res.block_accel),
           bool(left_blinker), bool(right_blinker))
    changed = sig != _PROBE_STATE["sig"]
    if not changed and not (res.phase != "idle" and now - _PROBE_STATE["t"] >= 1.0):
      return
    _PROBE_STATE["t"] = now
    _PROBE_STATE["sig"] = sig

    bl = ('L' if left_blinker else '') + ('R' if right_blinker else '')
    if not bl:
      bl = 'on' if blinker_on else '-'
    a_ovr = 'None' if ovr is None else f'{ovr:.2f}'

    from openpilot.common.swaglog import cloudlog
    cloudlog.info(
      f"[TurnDecel] phase={res.phase} act={int(res.active)} blk={int(res.block_accel)} "
      f"aOvr={a_ovr} blink={bl} blinkT={blinker_on_time:.2f} decelA={decel_a:.2f} "
      f"v={v_ego * 3.6:.1f} steer={steering_angle_deg:+.1f}")
  except Exception:
    pass


# === 开关（dp 2026-10-20：UI 按钮，默认开）=================================
# 运行期开关（BOOL，默认 "1" = 开）。声明见 common/params_keys.h。
# 1 Hz 轮询 ⇒ 拨开关后约 1 s 内生效，不需要重启。
# 关闭时本模块逐位透明：不减速、不 block 加速，输出与未安装时完全一致。
TURN_DECEL_PARAM_KEY: str = "TurnDecel"
TURN_DECEL_PARAMS_PERIOD_S: float = 1.0


def _as_bool(value) -> bool:
  """★ Params.get() 返回 '0'/'1' 字符串（或 bytes），而 bool('0') 是 True。
  直接 bool() 会让开关永远关不掉，必须显式解析。"""
  if isinstance(value, bytes):
    value = value.decode()
  if isinstance(value, bool):
    return value
  return str(value).strip().lower() not in ('', '0', 'false', 'off', 'none')

# === 配置常量（按用户需求固定） ===
# 转向灯开启后等多久开始减速（秒）
BLINKER_DEBOUNCE_S: float = 2.0
# 初始减速度（m/s²）：减速刚启动即用这个温和值
DECEL_INITIAL_M_S2: float = 0.5
# 最大减速度（m/s²）：随时间慢慢从 initial 升到该值封顶
DECEL_MAX_M_S2: float = 1.2
# 减速度递增速率（m/s² 每秒，即 jerk）：决定"慢慢往上升"的快慢
DECEL_RAMPUP_M_S3: float = 0.2
# 目标速度：减速到此速度后停止减速（km/h）
TARGET_V_KPH: float = 15.0
TARGET_V_MS: float = TARGET_V_KPH / 3.6  # ≈ 4.167 m/s
# 方向盘角度 > 此值时暂停减速（deg）但仍阻止加速
STEERING_PAUSE_DEG: float = 15.0
# 方向盘角度 > 此值且 v_ego > 目标速度时阻止加速（deg，独立约束）
STEERING_BLOCK_ACCEL_DEG: float = 60.0

# ==== 驾驶员加速意图让位（2026-09-21 新增）================================
# 【现象】用户 2026-09-21 实车反馈，第二条给了可复现条件：
#   「转弯时再踩油门，等方向盘回正时就有可能出现加速无力」
#   「问题在于方向盘摆直了他也不加速」
#
# 【证据】`[E2eTrace]` 探针（设备 /data/ife/archive/probe_archive.jsonl）。
#   2026-09-21 13:05 北京连续 6 秒：
#     05:05:52 aE2e=+1.108 aTgt=0.000 src=4 turn=paused | gas=1 vEgo=19 vCruiseUI=55
#     05:05:53 aE2e=+1.224 aTgt=0.000 src=4 turn=paused | gas=1 vEgo=22 vCruiseUI=55
#   当时三条候选 aMpc=2.330 / aCruise=2.000 / aE2e=+1.224 **全为正**，
#   min() 数学上**不可能**得到 0 —— 唯一来源就是本模块的 block_accel。
#   全量 1034 帧统计（aE2e - aTgt 均值 / 「模型要 >+0.2 却被压成 0」帧数）：
#     idle（对照） 981 帧  +0.058 / 1
#     paused        24 帧  +0.740 / 14
#     big_angle_guard 19 帧 +0.640 / 9
#     waiting        9 帧   0.000 / 0
#   压制**全部**集中在非 idle 相位，对照组干净。
#
# 【机理】gas 按下时执行层被驾驶员油门盖住，本模块的压制看不出效果；一旦松油门
#   （典型时刻正是方向盘回正），压制立刻"接住"输出 -> 体感加速无力。
#   而 at_target（转向灯仍亮 + v_ego <= 15 km/h）会**持续** block，
#   表现为"方向盘摆直了也不加速"。
#
# 【判据】gas 踩下 —— 或 gas 释放后 TURN_DECEL_GAS_RELEASE_HOLD_S 秒内 ——
#   本模块**完全让位**（既不 block 也不减速）。
#
# 【为什么是安全的】踩油门是驾驶员对纵向的明确接管意图，此时
#   (a) 执行层本来就被油门覆盖，压制没有任何实际执行效果；
#   (b) 本模块本来就只 block **正**加速、从不参与制动。
#   所以让位不会放松任何减速/制动能力，只是把"想加速"的意愿还给驾驶员。
#   让位期间 **清零 blinker_on_time 且不累计**（见 update 内注释）：
#   否则宽限窗口一结束就立刻进入 deceling（主动减速到 15 km/h），
#   等于把上面那个 bug 推迟 2 秒再犯一遍。
#
# 【调参】嫌恢复慢 -> 调小 TURN_DECEL_GAS_RELEASE_HOLD_S；要立刻恢复 -> 设 0.0；
#   TURN_DECEL_DRIVER_OVERRIDE_ENABLE = False 一键回退成原行为。
TURN_DECEL_DRIVER_OVERRIDE_ENABLE: bool = True
TURN_DECEL_GAS_RELEASE_HOLD_S: float = 2.0


@dataclass
class TurnDecelResult:
  a_target_override: float | None  # 负值（减速）；None = 控制器不强制
  block_accel: bool               # True 时不允许任何正加速度
  active: bool                    # 控制器是否在主动减速
  phase: str                      # 'idle' / 'waiting' / 'paused' / 'deceling'
                                  #   / 'at_target' / 'big_angle_guard'
                                  #   / 'driver_override' / 'off'
                                  # 'off': UI 开关关闭（参数 TurnDecel = 0）
                                  # 'big_angle_guard': 转向灯关闭但大角度条件仍成立
                                  # 'driver_override': 驾驶员在踩油门 / 刚松开（见文件头）


class TurnDecelController:
  """无状态机，每帧由 longitudinal_planner 调 update()。

  状态在内部维护：累计 blinker 开启时间、当前减速 ramp 值、转向灯上一次的
  状态（用于检测上升沿和关闭事件）。
  """

  def __init__(self, params=None) -> None:
    self._blinker_on_time: float = 0.0    # 转向灯累计开启时长（dt 累加）
    self._blinker_on_last: bool = False   # 上一帧转向灯状态（用于检测下降沿）
    self._decel_a: float = 0.0            # 当前 ramp 后的减速度（0..DECEL_MAX_M_S2）
    self._gas_hold_left: float = 0.0      # [2026-09-21] 驾驶员让位窗口剩余时长（s）
    # ---- 运行期开关（dp 2026-10-20）----
    self._params = params                 # None ⇒ 首次 update 时懒加载
    self.enabled: bool = True             # 参数读不到时的兜底：开
    self._param_t: float = -TURN_DECEL_PARAMS_PERIOD_S   # 负值 ⇒ 第一帧立刻读一次

  def _refresh_params(self, now: float) -> None:
    """1 Hz 热刷新开关。任何异常都只影响"能不能开关"，绝不影响纵向控制。"""
    if self._params is None:
      try:
        from openpilot.common.params import Params
        self._params = Params()
      except Exception:
        self._params = False    # 建不出来就不再重试（保持兜底值）
        return
    if self._params is False:
      return
    if now - self._param_t < TURN_DECEL_PARAMS_PERIOD_S:
      return
    self._param_t = now
    try:
      raw = self._params.get(TURN_DECEL_PARAM_KEY)   # 不带默认回退：None = 从未写过
    except Exception:     # 参数未声明 / 读取失败 ⇒ 保持当前值
      return
    if raw is None:
      # dp: 首次运行把声明里的默认值（"1"）落盘。否则 UI 的 get_bool() 读不到
      # params_keys.h 的 default ⇒ 开关显示"关"，但控制侧按默认值在跑，两边打架。
      try:
        self._params.put_bool(TURN_DECEL_PARAM_KEY, bool(self.enabled))
      except Exception:
        pass
      return
    self.enabled = _as_bool(raw)

  def reset(self) -> None:
    """外部强制重置（disengage、模式切换等）。"""
    self._blinker_on_time = 0.0
    self._blinker_on_last = False
    self._decel_a = 0.0
    self._gas_hold_left = 0.0

  def update(
    self,
    *,
    blinker_on: bool,
    v_ego: float,
    steering_angle_deg: float,
    dt: float,
    gas_pressed: bool = False,
    left_blinker: bool = False,
    right_blinker: bool = False,
  ) -> TurnDecelResult:
    """每帧调用一次。

    Args:
      blinker_on: 左/右任一转向灯开启（True=开启）
      v_ego: 当前车速（m/s）
      steering_angle_deg: 方向盘绝对角度（deg）
      dt: 帧间隔（s），通常 0.05 (DT_MDL)
      gas_pressed: 驾驶员踩油门（carState.gasPressed）。见文件头「驾驶员加速意图让位」。
        默认 False 以保持旧调用方（含测试）行为不变。
      left_blinker / right_blinker: 仅**诊断探针**用来区分左右灯（2026-09-27 加）。
        默认 False ⇒ 旧调用方（含 tests/）行为逐位不变；**不参与任何控制判断**
        —— 控制只看 blinker_on（左转与右转在本模块行为完全相同）。

    Returns:
      TurnDecelResult 含 a_target_override / block_accel / active / phase
    """
    now = _time.monotonic()
    self._refresh_params(now)
    if not self.enabled:
      # UI 开关关闭 ⇒ 逐位透明（不减速、不 block）。顺带清掉累计态，
      # 重新打开时不会按"灯已开很久"的旧状态立刻减速。
      self.reset()
      res = TurnDecelResult(None, False, False, "off")
    else:
      res = self._update_impl(
        blinker_on=blinker_on,
        v_ego=v_ego,
        steering_angle_deg=steering_angle_deg,
        dt=dt,
        gas_pressed=gas_pressed,
      )
    _emit_probe(res,
                left_blinker=left_blinker,
                right_blinker=right_blinker,
                blinker_on=blinker_on,
                blinker_on_time=self._blinker_on_time,
                decel_a=self._decel_a,
                v_ego=v_ego,
                steering_angle_deg=steering_angle_deg)
    return res

  def _update_impl(
    self,
    *,
    blinker_on: bool,
    v_ego: float,
    steering_angle_deg: float,
    dt: float,
    gas_pressed: bool = False,
  ) -> TurnDecelResult:
    """真正的控制逻辑。**与加探针之前逐位相同**（探针在 update() 里包一层）。"""
    # ---- 0a. 驾驶员加速意图让位（最早评估：让位优先级高于一切本模块约束）----
    # 见文件头「驾驶员加速意图让位」。放在 big_angle_lock 之前，所以
    # big_angle_guard（>60° 安全锁）在驾驶员踩油门时同样让位 —— 理由见文件头：
    # 此时执行层已被油门覆盖，压制无执行效果，只会在松开瞬间变成"踩空"。
    if TURN_DECEL_DRIVER_OVERRIDE_ENABLE:
      if gas_pressed:
        self._gas_hold_left = TURN_DECEL_GAS_RELEASE_HOLD_S
      else:
        self._gas_hold_left = max(0.0, self._gas_hold_left - dt)
      if gas_pressed or self._gas_hold_left > 0.0:
        # 让位期间**清零并停止累计** blinker_on_time：
        # 否则宽限窗口结束的下一帧就会直接满足 debounce 进入 deceling（主动减速
        # 到 15 km/h），把上面那个 bug 推迟 2 秒再犯。清零 = 让位结束后重新计时。
        self._blinker_on_time = 0.0
        self._blinker_on_last = bool(blinker_on)
        self._decel_a = 0.0
        return TurnDecelResult(None, False, False, "driver_override")

    # ---- 0b. 大角度安全锁（独立于转向灯状态，最先评估）----
    # 方向盘 > 60° 且 v_ego > 15 km/h：不主动加速。
    # 必须在 blinker-off 分支之前评估——这是规则 4 的"与转向灯无关"。
    # 适用于：U-turn、入库、螺旋匝道等驾驶员不打转向灯的极端大角度场景。
    big_angle_block = (
      abs(steering_angle_deg) > STEERING_BLOCK_ACCEL_DEG
      and v_ego > TARGET_V_MS
    )

    # ---- 1. 跟踪 blinker 开启/下降沿 ----
    if blinker_on:
      self._blinker_on_time += dt
    else:
      # 转向灯关闭：完全退出减速流程（清 ramp / 清等待计时）。
      if self._blinker_on_last:
        self.reset()
      self._decel_a = 0.0
      # 但若大角度条件成立，仍要保留 block_accel（独立安全约束）。
      if big_angle_block:
        return TurnDecelResult(None, True, False, "big_angle_guard")
      return TurnDecelResult(None, False, False, "idle")

    self._blinker_on_last = True

    # ---- 2. 还在 2s debounce 等待期 ----
    if self._blinker_on_time < BLINKER_DEBOUNCE_S:
      # 等待期不减速，但大角度时仍 block accel
      return TurnDecelResult(None, big_angle_block, False, "waiting")

    # ---- 3. 方向盘 > 15° 暂停减速（弯道几何减速接管）----
    if abs(steering_angle_deg) > STEERING_PAUSE_DEG:
      # ramp 立即清零，避免恢复时阶跃
      self._decel_a = 0.0
      # 已通过 debounce 进入主动管理流程，规则 1 要求"保证不加速"。
      # 此分支涵盖 steering > 60° 的情况，所以不再叠加 big_angle_block：
      #   不论 steering 15~60°（弯道几何接管）还是 > 60°（安全锁），
      #   都属于"驾驶员打灯想拐"的管理态，统一阻断主动加速。
      return TurnDecelResult(None, True, False, "paused")

    # ---- 4. 已到目标速度 15 km/h：停减速但保持不加速 ----
    if v_ego <= TARGET_V_MS:
      self._decel_a = 0.0
      # 到目标后保持不加速（让弯道自己处理 + 驾驶员能加油门改主意）
      return TurnDecelResult(None, True, False, "at_target")

    # ---- 5. 主动减速 ----
    # 渐进式 ramp：首次进入给 initial 0.5，之后随时间慢慢升到 max 1.2。
    # 不会阶跃到 max（避免急刹），又能在需要时果断减速到目标。
    if self._decel_a < DECEL_INITIAL_M_S2:
      self._decel_a = DECEL_INITIAL_M_S2
    else:
      self._decel_a = min(DECEL_MAX_M_S2, self._decel_a + dt * DECEL_RAMPUP_M_S3)
    return TurnDecelResult(
      a_target_override=-self._decel_a,
      block_accel=True,
      active=True,
      phase="deceling",
    )

# ============================================================================
# 模块 3/3: 独立大角度(55°)禁止主动加速
# ============================================================================
SNA_MIN_SPEED_KPH: float = 15.0
SNA_MIN_SPEED_MS: float = SNA_MIN_SPEED_KPH / 3.6  # ≈ 4.167 m/s
# 方向盘角度绝对值超过此值即禁止主动加速（deg）。用户指定 55°。
SNA_BLOCK_ACCEL_DEG: float = 55.0
# 驾驶员踩油门让位：松开后保持让位的秒数（避免松开瞬间"踩空"）。
SNA_GAS_RELEASE_HOLD_S: float = 0.2
# 参数开关（PERSISTENT，默认开）。
SNA_PARAM_KEY: str = "SteeringNoAccel"
SNA_PARAM_PERIOD_S: float = 1.0


@dataclass
class SteeringNoAccelResult:
  block_accel: bool       # True = 禁止主动加速（截到 0，保留制动）
  active: bool            # True = 大角度条件成立
  driver_override: bool   # True = 驾驶员踩油门让位中
  phase: str              # 诊断用相位名


class SteeringNoAccelController:
  """大转向角禁止主动加速控制器（零外部依赖，纯状态机）。"""

  def __init__(self, params=None):
    # planner 无参构造时懒加载 Params，保证 UI 的 SteeringNoAccel 开关真正生效；
    # Params 建不出来时保持兜底 _enabled=True（与 params_keys.h 默认值 "1" 一致）。
    if params is None:
      try:
        from openpilot.common.params import Params
        params = Params()
      except Exception:
        params = False
    self._params = params
    self._gas_hold_left = 0.0
    self._frame = 0
    self._enabled = True
    if self._params is not False:
      try:
        v = self._params.get(SNA_PARAM_KEY)
        self._enabled = True if v is None else str(v).strip().lower() not in ('', '0', 'false', 'off', 'none')
      except Exception:
        self._enabled = True

  def reset(self):
    self._gas_hold_left = 0.0
    self._frame = 0

  def _refresh_params(self):
    if self._params is False:
      return
    if self._params is None:
      try:
        from openpilot.common.params import Params
        self._params = Params()
      except Exception:
        self._params = False
        return
    self._frame += 1
    if self._frame % max(1, int(1.0 / 0.05)) == 0:  # 约每秒刷一次（DT_MDL=0.05）
      try:
        v = self._params.get(SNA_PARAM_KEY)
        self._enabled = True if v is None else str(v).strip().lower() not in ('', '0', 'false', 'off', 'none')
      except Exception:
        pass

  def update(self, v_ego: float, steering_angle_deg: float, gas_pressed: bool = False,
             dt: float = 0.05) -> SteeringNoAccelResult:
    self._refresh_params()
    if not self._enabled:
      return SteeringNoAccelResult(False, False, False, "disabled")

    # 驾驶员踩油门让位：踩下时重置保持计时，松开后维持 SNA_GAS_RELEASE_HOLD_S
    if gas_pressed:
      self._gas_hold_left = SNA_GAS_RELEASE_HOLD_S
    else:
      self._gas_hold_left = max(0.0, self._gas_hold_left - dt)
    if gas_pressed or self._gas_hold_left > 0.0:
      return SteeringNoAccelResult(False, False, True, "driver_override")

    # 核心条件：车速 > 15 km/h 且方向盘角度绝对值 > 55°
    big_angle = abs(steering_angle_deg) > SNA_BLOCK_ACCEL_DEG
    fast_enough = v_ego > SNA_MIN_SPEED_MS
    if big_angle and fast_enough:
      return SteeringNoAccelResult(True, True, False, "big_angle")

    return SteeringNoAccelResult(False, False, False, "idle")


# ==============================================================================
# 模块 4/4: 刹车解除防抖（StopHold，#2178 backport）
# ==============================================================================

RELEASE_DEBOUNCE_FRAMES = round(0.1 / DT_MDL)


class StopHold:
  def __init__(self):
    self.should_stop = False
    self.release_frames = 0

  def update(self, should_stop: bool) -> bool:
    self.release_frames = 0 if should_stop else self.release_frames + 1
    self.should_stop = should_stop or (self.should_stop and self.release_frames < RELEASE_DEBOUNCE_FRAMES)
    return self.should_stop


# ==============================================================================
# 模块 5/5: 三段加速度手动可调（从 DP accel_controller.py 移植，纯整数实现）
# ==============================================================================
# DP 原版依赖 cereal.custom.LongitudinalPlanDP.AccelerationPersonality（SP 的 cereal 无此类型），
# 故改用纯整数 personality：0=eco, 1=normal, 2=sport，与 params AccelPersonality 一致。
#
# 两档调节：
#   (a) AccelPersonality (eco/normal/sport) —— 三套完整加速度曲线（A_MAX_V / COAST_DRAG_V / A_MIN_FLOOR_V）
#   (b) dp_accel_tbl_*_pct —— 低/中/高速三段倍率 50%~150%，直接乘在加速度上限上
#
# 作用方式：在 longitudinal_planner 的 candidates min() 之后，把正的 output_a_target
#   截到 get_max_accel(v_ego) 以内（负值/制动放行）。平滑用 rate limit 防止突变。

ACCEL_PERSONALITY_OPTIONS = (0, 1, 2)  # 0=eco, 1=normal, 2=sport

# 加速度上限断点 (m/s)
_AP_MAX_BP = [0.0, 0.5, 1.0, 4.0, 6.0, 9.0, 11.0, 16.0, 20.0, 25.0, 30.0, 55.0]
# 三档 personality 的加速度上限曲线 (m/s²)
_AP_MAX_V = {
  0: [1.00, 0.60, 1.00, 1.40, 1.20, 1.00, 0.80, 0.60, 0.50, 0.40, 0.12, 0.08],  # eco
  1: [1.60, 0.80, 1.20, 1.80, 1.40, 1.20, 1.00, 0.80, 0.70, 0.60, 0.24, 0.10],  # normal
  2: [2.00, 1.00, 1.40, 2.00, 1.60, 1.40, 1.20, 1.00, 0.90, 0.80, 0.36, 0.12],  # sport
}

# 三段倍率的速度分界 (km/h)：低速 0-30 / 中速 30-70 / 高速 >70
_TBL_MID_KPH, _TBL_HIGH_KPH = 30.0, 70.0
# 倍率平滑过渡时间 (s)：避免行驶中调整倍率造成加速度突变
_TBL_SMOOTH_S = 1.5
# 加速度上限变化率 (m/s³)
_AP_MAX_RATE = 2.5


class AccelPersonalityController:
  """三段加速度手动可调：personality 三档 + 低/中/高速三段倍率。

  纯数值控制器，不依赖 cereal custom 类型。per-frame：
    update(sm) 刷新参数（1Hz），get_max_accel(v_ego) 返回当前速度下的加速度上限。
  """

  def __init__(self, params=None):
    # planner 无参构造时懒加载 Params，保证三段加速度的 UI 开关/档位真正生效；
    # Params 建不出来时保持 _params=False，各开关维持“关”的兜底值。
    if params is None:
      try:
        from openpilot.common.params import Params
        params = Params()
      except Exception:
        params = False
    self._params = params
    self._frame = 0
    self._personality = 1       # 默认 normal
    self._enabled = False       # 默认关（与 params AccelPersonalityEnabled=0 一致）
    self._tbl_enabled = False   # dp_accel_tbl_enabled 默认 0
    self._pct_low = 1.0
    self._pct_mid = 1.0
    self._pct_high = 1.0
    self._a_max = 1.5           # rate-limit 状态
    self._smooth_pct = 1.0
    self._read_params(force=True)

  def _as_int(self, v, default):
    try:
      if v is None:
        return default
      if isinstance(v, bytes):
        v = v.decode()
      return int(v)
    except Exception:
      return default

  def _read_params(self, force=False):
    if self._params is None or self._params is False:
      return
    if not force and self._frame % max(1, int(1.0 / max(DT_MDL, 1e-3))) != 0:
      return
    try:
      p = self._personality
      self._personality = self._as_int(self._params.get("AccelPersonality"), 1)
      ev = self._params.get("AccelPersonalityEnabled")
      self._enabled = True if ev is None else str(ev).strip().lower() not in ('', '0', 'false', 'off', 'none')
      te = self._params.get("dp_accel_tbl_enabled")
      self._tbl_enabled = True if te is None else str(te).strip().lower() not in ('', '0', 'false', 'off', 'none')
      self._pct_low = self._as_int(self._params.get("dp_accel_tbl_low_pct"), 100) / 100.0
      self._pct_mid = self._as_int(self._params.get("dp_accel_tbl_mid_pct"), 100) / 100.0
      self._pct_high = self._as_int(self._params.get("dp_accel_tbl_high_pct"), 100) / 100.0
    except Exception:
      pass

  def update(self, sm=None):
    self._frame += 1
    self._read_params()

  def is_active(self) -> bool:
    """两开关任一开启才介入；都关时完全透明（不改原 SP 加速度）。"""
    return self._enabled or self._tbl_enabled

  def reset(self):
    self._a_max = 1.5
    self._smooth_pct = 1.0

  def cycle_personality(self):
    idx = self._personality if self._personality in ACCEL_PERSONALITY_OPTIONS else 1
    self._personality = ACCEL_PERSONALITY_OPTIONS[(idx + 1) % len(ACCEL_PERSONALITY_OPTIONS)]
    if self._params is not None and self._params is not False:
      try:
        self._params.put("AccelPersonality", self._personality)
      except Exception:
        pass
    return self._personality

  def _target_multiplier(self, v_ego_kph):
    """按车速选三段倍率（低速/中速/高速）。"""
    if not self._tbl_enabled:
      return 1.0
    if v_ego_kph < _TBL_MID_KPH:
      return self._pct_low
    if v_ego_kph < _TBL_HIGH_KPH:
      return self._pct_mid
    return self._pct_high

  def get_max_accel(self, v_ego):
    """返回当前速度下的加速度上限（含 personality 曲线 + 三段倍率 + rate limit）。"""
    v = max(0.0, float(v_ego))
    # 三档 personality 曲线（关闭时用 normal 作为基础表，仍吃三段倍率）
    pers = self._personality if self._enabled else 1
    base = float(np.interp(v, _AP_MAX_BP, _AP_MAX_V[pers]))
    # 三段倍率（1.5s 平滑过渡）
    target_mul = self._target_multiplier(v * 3.6)
    step = max(DT_MDL, 1e-3) / _TBL_SMOOTH_S
    if target_mul > self._smooth_pct:
      self._smooth_pct = min(target_mul, self._smooth_pct + step)
    else:
      self._smooth_pct = max(target_mul, self._smooth_pct - step)
    target = base * self._smooth_pct
    # rate limit 防止加速度上限突变
    step_a = _AP_MAX_RATE * max(DT_MDL, 1e-3)
    self._a_max = float(np.clip(target, self._a_max - step_a, self._a_max + step_a))
    return max(0.0, self._a_max)
