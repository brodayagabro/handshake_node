import numpy as np
import mujoco

from envs.g1b_handshake_env import G1BHandshakeEnv


class G1BHandshakeStage3Env(G1BHandshakeEnv):
    HOLD_STEPS = 100
    """
    Stage 3:
    G1-B starts in the colleague-provided standard standing pose.
    Only the right arm is controlled.
    Hold and return retain the validated Stage 2 implementation.

    Waist yaw/roll/pitch are temporarily assumed to be zero.
    """
    # Stage 3 handshake orientation tolerance: 24 degrees.
    ORIENTATION_LIMIT = np.deg2rad(28.0)
    STAGE3_EXTRA_KD = np.array(
        [2.0, 2.0, 1.5, 1.5, 0.5, 0.5, 0.5],
        dtype=np.float64,
    )
    STAGE3_DAMPING_STEPS = 5
    START_POSE_DEG = np.array(
        [14.50, -15.62, 5.18, 45.95, -0.22, 0.78, 0.28],
        dtype=np.float64,
    )

    ELBOW_RANDOMIZATION_DEG = 25.0

    STANDARD_BODY_POSE_DEG = {
        "g1b_left_hip_pitch_joint": -7.49,
        "g1b_left_hip_roll_joint": -1.93,
        "g1b_left_hip_yaw_joint": 0.76,
        "g1b_left_knee_joint": 18.33,
        "g1b_left_ankle_pitch_joint": -10.47,
        "g1b_left_ankle_roll_joint": 1.06,

        "g1b_right_hip_pitch_joint": -7.29,
        "g1b_right_hip_roll_joint": -0.07,
        "g1b_right_hip_yaw_joint": 0.52,
        "g1b_right_knee_joint": 18.63,
        "g1b_right_ankle_pitch_joint": -11.28,
        "g1b_right_ankle_roll_joint": -0.41,

        # Provisional assumptions: colleague did not specify waist angles.
        "g1b_waist_yaw_joint": 0.0,
        "g1b_waist_roll_joint": 0.0,
        "g1b_waist_pitch_joint": 0.0,

        "g1b_left_shoulder_pitch_joint": 14.82,
        "g1b_left_shoulder_roll_joint": 15.00,
        "g1b_left_shoulder_yaw_joint": -5.19,
        "g1b_left_elbow_joint": 48.08,
        "g1b_left_wrist_roll_joint": 0.14,
        "g1b_left_wrist_pitch_joint": 1.03,
        "g1b_left_wrist_yaw_joint": -0.64,

        "g1b_right_shoulder_pitch_joint": 14.50,
        "g1b_right_shoulder_roll_joint": -15.62,
        "g1b_right_shoulder_yaw_joint": 5.18,
        "g1b_right_elbow_joint": 45.95,
        "g1b_right_wrist_roll_joint": -0.22,
        "g1b_right_wrist_pitch_joint": 0.78,
        "g1b_right_wrist_yaw_joint": 0.28,
    }

    MAX_JOINT_SPEED = np.array(
        [0.8, 0.8, 0.8, 1.0, 1.2, 1.2, 1.2], dtype=np.float64
    )
    MAX_ANGULAR_SPEED = 0.35
    APPROACH_TARGET_SPEED = np.deg2rad(30.0)
    HOLD_PRELOAD = 0.002

    def _compute_arm_torque(self, q, dq):
        torque = self.kp * (self.desired_arm - q) - self.kd * dq
        return np.clip(torque, -self.torque_limit, self.torque_limit)

    def step(self, action):
        phase_before = self.phase

        if self.phase == 0:
            action = np.asarray(action, dtype=np.float64)
            action = np.clip(action, -1.0, 1.0)

            control_dt = self.model.opt.timestep * self.frame_skip
            max_target_delta = self.APPROACH_TARGET_SPEED * control_dt

            action_delta = action * self.max_action_step

            action_delta = np.clip(
                action_delta,
                -max_target_delta,
                max_target_delta,
            )

            action = action_delta / self.max_action_step

        result = super().step(action)

        if phase_before == 0 and self.phase == 1:
            mujoco.mj_forward(self.model, self.data)

            a_pos = self.data.geom_xpos[self.a_geom].copy()
            a_rot = self.data.geom_xmat[self.a_geom].reshape(3, 3).copy()

            b_pos = self.data.geom_xpos[self.b_geom].copy()
            b_rot = self.data.geom_xmat[self.b_geom].reshape(3, 3).copy()

            palm_a_normal = a_rot[:, 0].copy()
            preload_direction = -palm_a_normal
            preload_pos = b_pos + preload_direction * self.HOLD_PRELOAD

            self._hold_relative_pos = a_rot.T @ (preload_pos - a_pos)
            self._hold_relative_rot = a_rot.T @ b_rot

        return result
    def reset(self, *args, **kwargs):
        self._hold_relative_pos = None
        self._hold_relative_rot = None

        obs, info = super().reset(*args, **kwargs)

        elbow_offset = self.np_random.uniform(
            -self.ELBOW_RANDOMIZATION_DEG,
            self.ELBOW_RANDOMIZATION_DEG,
        )
        elbow_index = 3
        elbow_deg = self.START_POSE_DEG[elbow_index] + elbow_offset

        self.data.qpos[self.qpos_ids[elbow_index]] = np.deg2rad(elbow_deg)

        # Synchronize PD target with the randomized physical start pose.
        self.desired_arm = self.data.qpos[self.qpos_ids].copy()

        mujoco.mj_forward(self.model, self.data)

        self.previous_distance = self._palm_state()[2]
        obs = self._observation()

        info["start_elbow_deg"] = float(elbow_deg)
        info["elbow_randomization_deg"] = float(elbow_offset)

        return obs, info

    def __init__(self, render_mode=None, frame_skip=10):
        super().__init__(
            render_mode=render_mode,
            frame_skip=frame_skip,
            curriculum_stage=2,
        )
        self._hold_relative_pos = None
        self._hold_relative_rot = None

        # Validated contact target obtained by orientation-only IK
        # and MuJoCo palm collision diagnostics.
        self.target_arm = np.deg2rad(
            np.array(
                [-6.6209, -4.2031, 1.7323, 23.3184,
                 11.0053, -21.2284, 1.2348],
                dtype=np.float64,
            )
        )

        if np.any(self.target_arm < self.lower) or np.any(self.target_arm > self.upper):
            raise ValueError("Stage 3 handshake target violates joint limits")

        # Overlay the complete standard G1-B pose by joint name.
        for joint_name, angle_deg in self.STANDARD_BODY_POSE_DEG.items():
            jid = mujoco.mj_name2id(
                self.model,
                mujoco.mjtObj.mjOBJ_JOINT,
                joint_name,
            )
            if jid < 0:
                raise ValueError(f"Missing Stage 3 joint: {joint_name}")

            qpos_adr = int(self.model.jnt_qposadr[jid])
            angle_rad = np.deg2rad(angle_deg)
            lower, upper = self.model.jnt_range[jid]

            if not lower <= angle_rad <= upper:
                raise ValueError(
                    f"{joint_name}: {angle_deg} deg violates joint limits"
                )

            self.base_qpos[qpos_adr] = angle_rad

        # Keep the Stage 3 home pose explicit and consistent.
        self.start_pose = np.deg2rad(self.START_POSE_DEG.copy())
        self.home = self.start_pose.copy()

        # Ensure the seven controlled joints match the standard pose.
        self.base_qpos[self.qpos_ids] = self.home

        print("STAGE 3 ENVIRONMENT INITIALIZED")
        print("Standard G1-B joints:", len(self.STANDARD_BODY_POSE_DEG))
        print("Controlled joints:", len(self.qpos_ids))
        print("Start arm pose [deg]:", self.START_POSE_DEG)
        print("Target arm pose [deg]:", np.rad2deg(self.target_arm))
