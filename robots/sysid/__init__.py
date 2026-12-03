# Copyright (c) 2025, Unitree Robotics Co., Ltd. All Rights Reserved.
# License: Apache License, Version 2.0
"""Real-robot response parameters of the simulated mobile robots, one module per robot.

The simulated base is velocity-controlled; to make it respond like the real one, the commanded twist goes through
the response of each axis (action_provider/base_response.py):

    command (0 after ``cmd_timeout`` without a message) -> dead time ``delay`` -> ``gain`` -> rate limit
    (``accel`` while speeding up, ``decel`` while slowing down / reversing; ``accel_neg`` / ``decel_neg`` for the
    negative direction if it differs) -> first-order lag ``tau`` -> base velocity

and the published base state (odometry, lift) lags the simulated motion by ``odom_latency``.

Adding / updating a robot: identify it on the real robot (record its DDS topics while driving it, fit the model above;
the recording / fitting tools are kept outside this repository), write ``robots/sysid/<robot>.py`` with a
``MobileBaseSysID`` (``identified=True``, where / how it was measured in ``source``) and set ``SYSID`` in the robot's
action provider. Robots without an identification use nominal values (``identified=False``).
"""

from dataclasses import dataclass, field
from typing import Optional


@dataclass(frozen=True)
class AxisResponse:
    """Response of one velocity axis (units of the axis: m/s or rad/s)."""

    delay: float = 0.0  # [s] dead time
    gain: float = 1.0
    accel: Optional[float] = None  # [unit/s^2] while speeding up; None: no limit
    decel: Optional[float] = None  # [unit/s^2] while slowing down or reversing; None: no limit
    tau: float = 0.0  # [s] first-order lag; 0: none
    # negative direction (backward / turning right / down), if it differs: speeding up towards negative values,
    # slowing down from negative values; None: same as accel / decel
    accel_neg: Optional[float] = None
    decel_neg: Optional[float] = None


@dataclass(frozen=True)
class JointSysID:
    """What a real arm / waist joint has on top of the simulated one (identified with the launcher's arm excitation,
    launcher/arm_fit.py; real minus simulator). Applied by the wheeled robots' action provider."""

    delay: float = 0.0  # [s] extra command delay
    armature: float = 0.0  # [kg m^2] rotor inertia (PhysX joint armature)
    viscous: float = 0.0  # [N m s/rad] viscous friction (PhysX joint friction)
    coulomb: float = 0.0  # [N m] Coulomb (dynamic) friction while moving (PhysX dynamic joint friction)
    static: Optional[float] = None  # [N m] static friction at rest (PhysX static joint friction); None: = coulomb
    bias: float = 0.0  # [N m] constant torque the real joint needs on top (gravity independent)
    gravity_scale: float = 0.0  # real gravity torque = (1 + gravity_scale) x the model's


@dataclass(frozen=True)
class WaistPitchSysID:
    """Friction of a waist pitch transmission whose friction grows with the load (worm / screw drive, G1-D):
    Coulomb friction = coulomb + coulomb_load x |gravity torque of the upper body| (static = dynamic, PhysX joint
    friction, updated with the pose), plus viscous friction and a constant bias torque the joint needs on top."""

    coulomb: float = 0.0  # [N m] at no load
    coulomb_load: float = 0.0  # [-] per N m of gravity torque at the joint
    viscous: float = 0.0  # [N m s/rad]
    bias: float = 0.0  # [N m] constant torque on top of the model's gravity (sign of the joint axis)
    source: str = ""


@dataclass(frozen=True)
class MobileBaseSysID:
    robot: str
    identified: bool  # False: nominal values, not measured on the real robot
    linear: AxisResponse  # forward velocity
    angular: AxisResponse  # yaw rate
    lift: AxisResponse = field(default_factory=AxisResponse)  # lift / column speed
    lift_max_speed: float = 0.1  # [m/s] lift speed at a full (normalised) command
    cmd_timeout: float = 0.5  # [s] the base / lift stop when no command arrives for this long
    odom_latency: float = 0.0  # [s] published base state lags the motion by this
    state_rate: Optional[float] = None  # [Hz] publish rate of the base state topics; None: DDS default
    source: str = ""  # how / when the values were obtained
    joints: dict = field(default_factory=dict)  # arm / waist joint name -> JointSysID (empty: the joints as modelled)
    joints_source: str = ""  # how / when the joint values were obtained
    waist_pitch: Optional[WaistPitchSysID] = None  # waist pitch transmission friction (None: frictionless)


# ------------------------------------------------------------------------------------------------ on / off switch
# UNITREE_SIM_ALIGN=0 (launcher option "真机对齐参数"): the simulator without the identified real-robot behaviour -
# the base / lift follow the command at once (no dead time, no acceleration limits, no lag, no state latency) and
# the arm / waist joints are the modelled ones (no extra armature, friction, bias, gravity scale, command delay).
# Kept, since they define what a command means or how the interface behaves: the command timeout, the lift speed of a
# full command, the state publish rate (and the robot's speed gears). The arms' gravity load (arm_gravity.py) is
# physics, not identification, and stays.
import os as _os  # noqa: E402
from dataclasses import replace as _replace  # noqa: E402

ALIGN = _os.environ.get("UNITREE_SIM_ALIGN", "1").strip().lower() not in ("0", "false", "off", "no")


def selected(sysid: MobileBaseSysID) -> MobileBaseSysID:
    """``sysid`` when the real-robot alignment is on (default), else its ideal counterpart."""
    if ALIGN:
        return sysid
    return _replace(sysid, linear=AxisResponse(), angular=AxisResponse(), lift=AxisResponse(), odom_latency=0.0,
                    joints={}, joints_source="", waist_pitch=None, identified=False,
                    source="real-robot alignment off (UNITREE_SIM_ALIGN=0): ideal response")
