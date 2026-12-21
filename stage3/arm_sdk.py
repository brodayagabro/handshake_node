"""Unitree G1 PR / arm7 packet layout used by g1_json_upper.py."""
import numpy as np
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.utils.crc import CRC

DT = .02
CRC32 = CRC()
UPPER = range(12, 29)
KP = [250.] * 3 + [60.] * 14
KD = [6.] * 3 + [1.5] * 14


def positions(msg):
    if msg.mode_pr != 0 or len(msg.motor_state) != 35 or msg.crc != CRC32.Crc(msg):
        raise ValueError('Некорректный пакет PR LowState')
    q = np.array([m.q for m in msg.motor_state[:29]], dtype=float)
    if not np.isfinite(q[12:]).all():
        raise ValueError('Нечисловые углы в LowState')
    return q


def command(target, weight):
    if np.shape(target) != (17,) or not np.isfinite(target).all() or not 0 <= weight <= 1:
        raise ValueError('Некорректная команда Arm SDK')
    cmd = unitree_hg_msg_dds__LowCmd_()
    for j, q, kp, kd in zip(UPPER, target, KP, KD):
        motor = cmd.motor_cmd[j]
        motor.q, motor.kp, motor.kd = float(q), kp, kd
        motor.dq = motor.tau = 0.
    cmd.motor_cmd[29].q = weight
    cmd.crc = CRC32.Crc(cmd)
    return cmd
