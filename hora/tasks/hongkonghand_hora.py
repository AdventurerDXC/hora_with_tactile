# --------------------------------------------------------
# In-Hand Object Rotation via Rapid Motor Adaptation
# https://arxiv.org/abs/2210.04887
# Copyright (c) 2022 Haozhi Qi
# Licensed under The MIT License [see LICENSE for details]
# --------------------------------------------------------

from pathlib import Path

import torch
import torch.nn.functional as F
import numpy as np
from isaacgym import gymtorch
from isaacgym import gymapi
from isaacgym.torch_utils import to_torch, unscale, quat_apply, tensor_clamp, quat_conjugate, quat_mul
from hora.utils.misc import tprint
from .allegro_hand_hora import compute_hand_reward, quat_to_axis_angle
from .base.vec_task import VecTask


def ball_grasp_cache_path(directory, scale):
    return Path(directory) / f'hongkonghand_ball_grasp_s{float(scale)}.npy'


class HongKongHandHora(VecTask):
    # Policy action and observation order follows the URDF.
    JOINT_NAMES = (
        'thumb_cmc_fe_joint', 'thumb_cmc_ro_joint', 'thumb_mcp_fe_joint',
        'thumb_pip_fe_joint', 'thumb_dip_fe_joint',
        'index_mcp_aa_joint', 'index_mcp_fe_joint', 'index_pip_fe_joint', 'index_dip_fe_joint',
        'middle_mcp_aa_joint', 'middle_mcp_fe_joint', 'middle_pip_fe_joint', 'middle_dip_fe_joint',
        'ring_mcp_aa_joint', 'ring_mcp_fe_joint', 'ring_pip_fe_joint', 'ring_dip_fe_joint',
    )
    PROPRIO_FRAMES = 3
    BALL_RADIUS = 0.04  # assets/ball.urdf, in meters at scale 1.0
    DEFAULT_BALL_GRASP = (
        0.85, 0.86, 0.78, 0.70, 0.50,  # thumb
        0.02, 0.86, 1.05, 0.60,  # index
        0.0, 0.90, 1.00, 0.70,  # middle
        -0.02, 0.91, 1.00, 0.65,  # ring
    )

    # TODO: replace with optimized grasp
    DEFAULT_GRASP = (
        0.65, 0.85, 0.6, 0.65, 0.55,  # thumb
        0.02, 0.3, 0.9, 0.65,  # index
        0.0, 0.3, 0.9, 0.65,  # middle
        -0.02, 0.3, 0.9, 0.65,  # ring
    )

    def __init__(self, config, sim_device, graphics_device_id, headless):
        self.config = config
        self.asset_root = Path(__file__).resolve().parents[2]
        env_config = config['env']
        self.is_ball_task = env_config['object']['type'] in ('ball', 'simple_tennis_ball')
        self.proprio_frame_size = 2 * len(self.JOINT_NAMES)
        if (env_config['numActions'] != len(self.JOINT_NAMES)
                or env_config['numObservations'] != self.PROPRIO_FRAMES * self.proprio_frame_size):
            raise ValueError('HongKongHandHora requires 17 actions and 102 observations')
        if env_config['controller']['torque_control']:
            raise ValueError('HongKongHandHora requires position control')
        # before calling init in VecTask, need to do
        # 1. setup randomization
        self._setup_domain_rand_config(config['env']['randomization'])
        # 2. setup privileged information
        self._setup_priv_option_config(config['env']['privInfo'])
        # 3. setup object assets
        self._setup_object_info(config['env']['object'])
        # 4. setup reward
        self._setup_reward_config(config['env']['reward'])
        self.base_obj_scale = config['env']['baseObjScale']
        self.aggregate_mode = self.config['env']['aggregateMode']
        self.up_axis = 'z'
        self.reset_z_threshold = self.config['env']['reset_height_threshold']
        self.evaluate = self.config['on_evaluation']
        self.priv_info_dict = {
            'obj_position': (0, 3),
            'obj_scale': (3, 4),
            'obj_mass': (4, 5),
            'obj_friction': (5, 6),
            'obj_com': (6, 9),
        }

        super().__init__(config, sim_device, graphics_device_id, headless)

        self.debug_viz = self.config['env']['enableDebugVis']
        self.max_episode_length = self.config['env']['episodeLength']
        self.dt = self.sim_params.dt

        if self.viewer:
            cam_pos = gymapi.Vec3(0.0, 0.4, 1.5)
            cam_target = gymapi.Vec3(0.0, 0.0, 0.5)
            self.gym.viewer_camera_look_at(self.viewer, None, cam_pos, cam_target)

        # get gym GPU state tensors
        actor_root_state_tensor = self.gym.acquire_actor_root_state_tensor(self.sim)
        dof_state_tensor = self.gym.acquire_dof_state_tensor(self.sim)
        rigid_body_tensor = self.gym.acquire_rigid_body_state_tensor(self.sim)

        # create some wrapper tensors for different slices
        self.dof_state = gymtorch.wrap_tensor(dof_state_tensor)
        self.hand_dof_state = self.dof_state.view(self.num_envs, -1, 2)[:, :self.num_hand_dofs]
        self.hand_dof_pos = self.hand_dof_state[..., 0]
        self.hand_dof_vel = self.hand_dof_state[..., 1]

        self.rigid_body_states = gymtorch.wrap_tensor(rigid_body_tensor).view(self.num_envs, -1, 13)
        self.num_bodies = self.rigid_body_states.shape[1]

        self.root_state_tensor = gymtorch.wrap_tensor(actor_root_state_tensor).view(-1, 13)
        self.object_state = torch.empty_like(self.object_init_state)
        self.object_pose = self.object_state[:, :7]
        self.object_pos = self.object_state[:, :3]
        self.object_rot = self.object_state[:, 3:7]
        self.object_linvel = self.object_state[:, 7:10]

        self._refresh_gym()

        self.num_dofs = self.gym.get_sim_dof_count(self.sim) // self.num_envs

        self.prev_targets = torch.zeros((self.num_envs, self.num_dofs), dtype=torch.float, device=self.device)
        self.cur_targets = torch.zeros((self.num_envs, self.num_dofs), dtype=torch.float, device=self.device)
        # object apply random forces parameters
        self.force_scale = self.config['env'].get('forceScale', 0.0)
        self.random_force_prob_scalar = self.config['env'].get('randomForceProbScalar', 0.0)
        self.force_decay = self.config['env'].get('forceDecay', 0.99)
        self.force_decay_interval = self.config['env'].get('forceDecayInterval', 0.08)
        self.force_decay = to_torch(self.force_decay, dtype=torch.float, device=self.device)
        self.rb_forces = torch.zeros((self.num_envs, self.num_bodies, 3), dtype=torch.float, device=self.device)

        self.rot_axis = to_torch([0.0, 0.0, -1.0], device=self.device)

        # useful buffers
        self.object_rot_prev = self.object_rot.clone()
        self.object_pos_prev = self.object_pos.clone()
        self.init_pose_buf = torch.zeros((self.num_envs, self.num_dofs), device=self.device, dtype=torch.float)
        self.torques = torch.zeros((self.num_envs, self.num_actions), device=self.device, dtype=torch.float)

        # debug and understanding statistics
        self.env_timeout_counter = torch.zeros(self.num_envs, dtype=torch.long, device=self.device)
        self.stat_sum_rewards = 0
        self.stat_sum_rotate_rewards = 0
        self.stat_sum_episode_length = 0
        self.stat_sum_obj_linvel = 0
        self.stat_sum_torques = 0
        self.env_evaluated = 0
        self.max_evaluate_envs = 500000

    def _create_envs(self, num_envs, spacing, num_per_row):
        self._create_ground_plane()
        lower = gymapi.Vec3(-spacing, -spacing, 0.0)
        upper = gymapi.Vec3(spacing, spacing, spacing)

        self._create_object_asset()

        hand_dof_props = self._configure_hand_dofs()
        self.grasp_cache = self._load_ball_grasp_cache()

        hand_pose, obj_pose = self._init_object_pose()

        # compute aggregate size
        self.num_hand_bodies = self.gym.get_asset_rigid_body_count(self.hand_asset)
        self.num_hand_shapes = self.gym.get_asset_rigid_shape_count(self.hand_asset)
        max_agg_bodies = self.num_hand_bodies + 2
        max_agg_shapes = self.num_hand_shapes + 2

        self.envs = []

        self.object_init_state = []

        self.hand_indices = []
        self.object_indices = []

        object_rb_count = 1
        self.object_rb_handles = list(range(self.num_hand_bodies, self.num_hand_bodies + object_rb_count))

        for i in range(num_envs):
            # create env instance
            env_ptr = self.gym.create_env(self.sim, lower, upper, num_per_row)
            if self.aggregate_mode >= 1:
                self.gym.begin_aggregate(env_ptr, max_agg_bodies * 20, max_agg_shapes * 20, True)

            # Use the hand asset's self-collision filters.
            hand_actor = self.gym.create_actor(env_ptr, self.hand_asset, hand_pose, 'hand', i, -1, 0)
            self.gym.set_actor_dof_properties(env_ptr, hand_actor, hand_dof_props)
            hand_idx = self.gym.get_actor_index(env_ptr, hand_actor, gymapi.DOMAIN_SIM)
            self.hand_indices.append(hand_idx)

            # add object
            object_type_id = np.random.choice(len(self.object_type_list), p=self.object_type_prob)
            object_asset = self.object_asset_list[object_type_id]

            object_handle = self.gym.create_actor(env_ptr, object_asset, obj_pose, 'object', i, 0, 0)
            object_idx = self.gym.get_actor_index(env_ptr, object_handle, gymapi.DOMAIN_SIM)
            self.object_indices.append(object_idx)

            obj_scale = self.base_obj_scale
            if self.randomize_scale and self.scale_list_init:
                num_scales = len(self.randomize_scale_list)
                nominal_scale = self.randomize_scale_list[i % num_scales]
                obj_scale = nominal_scale
                if nominal_scale not in self.grasp_cache and self.scale_list_jitter:
                    obj_scale = np.random.uniform(nominal_scale - self.scale_list_jitter,
                                                  nominal_scale + self.scale_list_jitter)
            elif self.randomize_scale:
                obj_scale = np.random.uniform(self.randomize_scale_lower, self.randomize_scale_upper)
            self.gym.set_actor_scale(env_ptr, object_handle, obj_scale)
            self._update_priv_buf(env_id=i, name='obj_scale', value=obj_scale)
            spawn_z = obj_pose.p.z
            if self.is_ball_task:
                spawn_z += self.BALL_RADIUS * (obj_scale - 1.0)
            self.object_init_state.append([
                obj_pose.p.x, obj_pose.p.y, spawn_z,
                obj_pose.r.x, obj_pose.r.y, obj_pose.r.z, obj_pose.r.w,
                0, 0, 0, 0, 0, 0
            ])

            obj_com = [0, 0, 0]
            if self.randomize_com:
                prop = self.gym.get_actor_rigid_body_properties(env_ptr, object_handle)
                assert len(prop) == 1
                obj_com = [np.random.uniform(self.randomize_com_lower, self.randomize_com_upper),
                           np.random.uniform(self.randomize_com_lower, self.randomize_com_upper),
                           np.random.uniform(self.randomize_com_lower, self.randomize_com_upper)]
                prop[0].com.x, prop[0].com.y, prop[0].com.z = obj_com
                self.gym.set_actor_rigid_body_properties(env_ptr, object_handle, prop)
            self._update_priv_buf(env_id=i, name='obj_com', value=obj_com)

            obj_friction = 1.0
            if self.randomize_friction:
                rand_friction = np.random.uniform(self.randomize_friction_lower, self.randomize_friction_upper)
                hand_props = self.gym.get_actor_rigid_shape_properties(env_ptr, hand_actor)
                for p in hand_props:
                    p.friction = rand_friction
                self.gym.set_actor_rigid_shape_properties(env_ptr, hand_actor, hand_props)

                object_props = self.gym.get_actor_rigid_shape_properties(env_ptr, object_handle)
                for p in object_props:
                    p.friction = rand_friction
                self.gym.set_actor_rigid_shape_properties(env_ptr, object_handle, object_props)
                obj_friction = rand_friction
            self._update_priv_buf(env_id=i, name='obj_friction', value=obj_friction)

            if self.randomize_mass:
                prop = self.gym.get_actor_rigid_body_properties(env_ptr, object_handle)
                for p in prop:
                    p.mass = np.random.uniform(self.randomize_mass_lower, self.randomize_mass_upper)
                self.gym.set_actor_rigid_body_properties(env_ptr, object_handle, prop)
                self._update_priv_buf(env_id=i, name='obj_mass', value=prop[0].mass)
            else:
                prop = self.gym.get_actor_rigid_body_properties(env_ptr, object_handle)
                self._update_priv_buf(env_id=i, name='obj_mass', value=prop[0].mass)

            if self.aggregate_mode > 0:
                self.gym.end_aggregate(env_ptr)

            self.envs.append(env_ptr)

        self.object_init_state = to_torch(self.object_init_state, device=self.device, dtype=torch.float).view(self.num_envs, 13)
        self.object_rb_handles = to_torch(self.object_rb_handles, dtype=torch.long, device=self.device)
        self.hand_indices = to_torch(self.hand_indices, dtype=torch.long, device=self.device)
        self.object_indices = to_torch(self.object_indices, dtype=torch.long, device=self.device)

    def _configure_hand_dofs(self):
        # PhysX may reorder the branches of the URDF. Keep simulator tensors
        # in its order and map actions/observations at the policy boundary.
        asset_names = self.gym.get_asset_dof_names(self.hand_asset)
        if len(asset_names) != self.num_actions or set(asset_names) != set(self.JOINT_NAMES):
            raise ValueError(f'Unexpected HongKong Hand asset DOFs: {asset_names}')
        self.num_hand_dofs = len(asset_names)
        self.policy_to_sim = to_torch([self.JOINT_NAMES.index(name) for name in asset_names],
                                      dtype=torch.long, device=self.device)
        self.sim_to_policy = torch.argsort(self.policy_to_sim)

        controller = self.config['env']['controller']
        low_gain_joints = set(controller['lowGainJoints'])
        if low_gain_joints - set(asset_names):
            raise ValueError(f'Unknown low-gain joints: {low_gain_joints - set(asset_names)}')
        stiffness = [controller['lowPGain'] if name in low_gain_joints else self.p_gain for name in asset_names]
        damping = [controller['lowDGain'] if name in low_gain_joints else self.d_gain for name in asset_names]

        props = self.gym.get_asset_dof_properties(self.hand_asset)
        props['driveMode'][:] = gymapi.DOF_MODE_POS
        props['stiffness'][:] = stiffness
        props['damping'][:] = damping
        props['friction'][:] = 0.01
        props['armature'][:] = 0.001
        self.p_gain = to_torch(stiffness, device=self.device)
        self.d_gain = to_torch(damping, device=self.device)
        self.hand_dof_lower_limits = to_torch(props['lower'], device=self.device)
        self.hand_dof_upper_limits = to_torch(props['upper'], device=self.device)
        self.hand_dof_effort_limits = to_torch(props['effort'], device=self.device)
        default_grasp = self.DEFAULT_BALL_GRASP if self.is_ball_task else self.DEFAULT_GRASP
        self.default_grasp = to_torch(default_grasp, device=self.device)[self.policy_to_sim]
        if torch.any((self.default_grasp < self.hand_dof_lower_limits)
                     | (self.default_grasp > self.hand_dof_upper_limits)):
            raise ValueError('The default grasp must be within the HongKong Hand joint limits')
        return props

    def _load_ball_grasp_cache(self):
        directory = self.config['env'].get('graspCacheDir')
        if not self.is_ball_task or not directory:
            return {}
        if self.randomize_scale and not self.scale_list_init:
            return {}
        scales = self.randomize_scale_list if self.randomize_scale else [self.base_obj_scale]
        caches = {}
        for scale in scales:
            path = ball_grasp_cache_path(self.asset_root / directory, scale)
            if not path.is_file():
                continue
            states = np.load(path, allow_pickle=False)
            if (states.ndim != 2 or not len(states) or states.shape[1] != self.num_hand_dofs + 7
                    or not np.isfinite(states).all()):
                raise ValueError(f'Invalid ball grasp cache: {path}')
            states = to_torch(states, device=self.device)
            joint_pos = states[:, :self.num_hand_dofs][:, self.policy_to_sim]
            object_pose = states[:, self.num_hand_dofs:]
            valid_joints = (joint_pos >= self.hand_dof_lower_limits) & (joint_pos <= self.hand_dof_upper_limits)
            valid_quats = (torch.linalg.vector_norm(object_pose[:, 3:], dim=-1) - 1).abs() < 1e-3
            if not valid_joints.all() or not valid_quats.all():
                raise ValueError(f'Invalid joint limits or object quaternions in {path}')
            caches[scale] = joint_pos, object_pose
            print(f'Loaded {len(states)} ball grasps from {path}')
        return caches

    def reset_idx(self, env_ids):
        joint_pos = self.default_grasp.expand(len(env_ids), -1).clone()
        object_state = self.object_init_state[env_ids]
        if self.grasp_cache:
            scales = self.randomize_scale_list if self.randomize_scale else [self.base_obj_scale]
            scale_ids = env_ids % len(scales)
            for slot, scale in enumerate(scales):
                if scale not in self.grasp_cache:
                    continue
                indices = (scale_ids == slot).nonzero(as_tuple=True)[0]
                cached_joints, cached_object_pose = self.grasp_cache[scale]
                sample = torch.randint(len(cached_joints), indices.shape, device=self.device)
                joint_pos[indices] = cached_joints[sample]
                object_state[indices, :7] = cached_object_pose[sample]
        self._set_reset_state(env_ids, joint_pos, object_state)

    def _set_reset_state(self, env_ids, joint_pos, object_state):
        object_indices = self.object_indices[env_ids]
        self.root_state_tensor[object_indices] = object_state
        self.object_state[env_ids] = object_state
        self.hand_dof_pos[env_ids] = joint_pos
        self.hand_dof_vel[env_ids] = 0
        self.prev_targets[env_ids] = joint_pos
        self.cur_targets[env_ids] = joint_pos
        self.init_pose_buf[env_ids] = joint_pos

        object_indices = object_indices.to(torch.int32)
        self.gym.set_actor_root_state_tensor_indexed(self.sim, gymtorch.unwrap_tensor(self.root_state_tensor), gymtorch.unwrap_tensor(object_indices), len(object_indices))
        hand_indices = self.hand_indices[env_ids].to(torch.int32)
        self.gym.set_dof_state_tensor_indexed(self.sim, gymtorch.unwrap_tensor(self.dof_state), gymtorch.unwrap_tensor(hand_indices), len(env_ids))

        self.progress_buf[env_ids] = 0
        self.rb_forces[env_ids] = 0
        self.at_reset_buf[env_ids] = 1

    def compute_observations(self):
        joint_noise = (torch.rand_like(self.hand_dof_pos) * 2.0 - 1.0) * self.joint_noise_scale
        joint_pos = unscale(self.hand_dof_pos + joint_noise,
                            self.hand_dof_lower_limits, self.hand_dof_upper_limits)
        current_frame = torch.cat((joint_pos[:, self.sim_to_policy],
                                   self.cur_targets[:, self.sim_to_policy]), dim=-1)
        prev_frames = self.obs_buf_lag_history[:, 1:].clone()
        self.obs_buf_lag_history[:, :-1] = prev_frames
        self.obs_buf_lag_history[:, -1] = current_frame

        # Fill the history of reset environments from the initial pose and target.
        at_reset = self.at_reset_buf.nonzero(as_tuple=False).squeeze(-1)
        reset_pos = unscale(self.hand_dof_pos[at_reset],
                            self.hand_dof_lower_limits, self.hand_dof_upper_limits)
        reset_frame = torch.cat((reset_pos[:, self.sim_to_policy],
                                 self.cur_targets[at_reset][:, self.sim_to_policy]), dim=-1)
        self.obs_buf_lag_history[at_reset] = reset_frame.unsqueeze(1)
        self.at_reset_buf[at_reset] = 0

        self.obs_buf[:] = self.obs_buf_lag_history[:, -self.PROPRIO_FRAMES:].reshape(self.num_envs, -1)
        self.proprio_hist_buf[:] = self.obs_buf_lag_history[:, -self.prop_hist_len:]
        self._update_priv_buf(env_id=slice(None), name='obj_position', value=self.object_pos)

    def compute_reward(self):
        # pose diff penalty
        pose_diff_penalty = ((self.hand_dof_pos - self.init_pose_buf) ** 2).sum(-1)
        # Estimate position-drive effort for the original torque and work costs.
        drive_effort = self.p_gain * (self.cur_targets - self.hand_dof_pos) - self.d_gain * self.hand_dof_vel
        self.torques[:] = tensor_clamp(drive_effort, -self.hand_dof_effort_limits, self.hand_dof_effort_limits)
        torque_penalty = (self.torques ** 2).sum(-1)
        work_penalty = ((self.torques * self.hand_dof_vel).sum(-1)) ** 2
        # Compute offset in radians. Radians -> radians / sec
        relative_rot = quat_mul(self.object_rot, quat_conjugate(self.object_rot_prev))
        relative_rot = torch.where(relative_rot[:, 3:4] < 0.0, -relative_rot, relative_rot)
        angdiff = quat_to_axis_angle(relative_rot)
        object_angvel = angdiff / (self.control_freq_inv * self.dt)
        vec_dot = (object_angvel * self.rot_axis).sum(-1)
        rotate_reward = torch.clip(vec_dot, max=self.angvel_clip_max, min=self.angvel_clip_min)
        off_axis_angvel = object_angvel - vec_dot.unsqueeze(-1) * self.rot_axis
        off_axis_penalty = torch.linalg.vector_norm(off_axis_angvel, dim=-1)
        object_dropped = self.object_pos[:, 2] < self.reset_z_threshold
        # linear velocity: use position difference instead of self.object_linvel
        object_linvel = (self.object_pos - self.object_pos_prev) / (self.control_freq_inv * self.dt)
        object_linvel_penalty = torch.norm(object_linvel, p=1, dim=-1)

        dense_reward = compute_hand_reward(
            object_linvel_penalty, self.object_linvel_penalty_scale,
            rotate_reward, self.rotate_reward_scale,
            pose_diff_penalty, self.pose_diff_penalty_scale,
            torque_penalty, self.torque_penalty_scale,
            work_penalty, self.work_penalty_scale,
        )
        dense_reward += off_axis_penalty * self.off_axis_penalty_scale
        # Positive, monotonic shaping keeps all rotation and cost signals on
        # surviving steps and removes the incentive to end negative returns early.
        held_reward = F.softplus(dense_reward, beta=2.0)
        self.rew_buf[:] = torch.where(object_dropped, self.drop_penalty_scale, held_reward)
        timed_out = (self.progress_buf >= self.max_episode_length) & ~object_dropped
        self.timeout_buf[:] = timed_out
        self.reset_buf[:] = object_dropped | timed_out
        self.extras['reward_before_shaping'] = (dense_reward + object_dropped * self.drop_penalty_scale).mean()
        self.extras['shaped_step_reward'] = self.rew_buf.mean()
        self.extras['off_axis_angvel'] = off_axis_penalty.mean()
        self.extras['object_drop_rate'] = object_dropped.float().mean()
        self.extras['rotation_reward'] = rotate_reward.mean()
        self.extras['object_linvel_penalty'] = object_linvel_penalty.mean()
        self.extras['pose_diff_penalty'] = pose_diff_penalty.mean()
        self.extras['work_done'] = work_penalty.mean()
        self.extras['torques'] = torque_penalty.mean()
        self.extras['roll'] = object_angvel[:, 0].mean()
        self.extras['pitch'] = object_angvel[:, 1].mean()
        self.extras['yaw'] = object_angvel[:, 2].mean()

        if self.evaluate:
            finished_episode_mask = self.reset_buf == 1
            self.stat_sum_rewards += self.rew_buf.sum()
            self.stat_sum_rotate_rewards += rotate_reward.sum()
            self.stat_sum_torques += self.torques.abs().sum()
            self.stat_sum_obj_linvel += (self.object_linvel ** 2).sum(-1).sum()
            self.stat_sum_episode_length += (self.reset_buf == 0).sum()
            self.env_evaluated += (self.reset_buf == 1).sum()
            self.env_timeout_counter[finished_episode_mask] += 1
            info = f'progress {self.env_evaluated} / {self.max_evaluate_envs} | ' \
                   f'reward: {self.stat_sum_rewards / self.env_evaluated:.2f} | ' \
                   f'eps length: {self.stat_sum_episode_length / self.env_evaluated:.2f} | ' \
                   f'rotate reward: {self.stat_sum_rotate_rewards / self.env_evaluated:.2f} | ' \
                   f'lin vel (x100): {self.stat_sum_obj_linvel * 100 / self.stat_sum_episode_length:.4f} | ' \
                   f'estimated drive effort: {self.stat_sum_torques / self.stat_sum_episode_length:.2f}'
            tprint(info)
            if self.env_evaluated >= self.max_evaluate_envs:
                exit()

    def post_physics_step(self):
        self.progress_buf += 1
        self.reset_buf[:] = 0
        self._refresh_gym()
        self.compute_reward()
        env_ids = self.reset_buf.nonzero(as_tuple=False).squeeze(-1)
        if len(env_ids) > 0:
            self.reset_idx(env_ids)
        self.compute_observations()

        if self.viewer and self.debug_viz:
            # draw axes on target object
            self.gym.clear_lines(self.viewer)

            for i in range(self.num_envs):
                objectx = (self.object_pos[i] + quat_apply(self.object_rot[i], to_torch([1, 0, 0], device=self.device) * 0.2)).cpu().numpy()
                objecty = (self.object_pos[i] + quat_apply(self.object_rot[i], to_torch([0, 1, 0], device=self.device) * 0.2)).cpu().numpy()
                objectz = (self.object_pos[i] + quat_apply(self.object_rot[i], to_torch([0, 0, 1], device=self.device) * 0.2)).cpu().numpy()

                p0 = self.object_pos[i].cpu().numpy()
                self.gym.add_lines(self.viewer, self.envs[i], 1, [p0[0], p0[1], p0[2], objectx[0], objectx[1], objectx[2]], [0.85, 0.1, 0.1])
                self.gym.add_lines(self.viewer, self.envs[i], 1, [p0[0], p0[1], p0[2], objecty[0], objecty[1], objecty[2]], [0.1, 0.85, 0.1])
                self.gym.add_lines(self.viewer, self.envs[i], 1, [p0[0], p0[1], p0[2], objectz[0], objectz[1], objectz[2]], [0.1, 0.1, 0.85])

    def _create_ground_plane(self):
        plane_params = gymapi.PlaneParams()
        plane_params.normal = gymapi.Vec3(0.0, 0.0, 1.0)
        self.gym.add_ground(self.sim, plane_params)

    def pre_physics_step(self, actions):
        sim_actions = actions.to(self.device)[:, self.policy_to_sim]
        targets = self.prev_targets + 1 / 24 * sim_actions
        self.cur_targets[:] = tensor_clamp(targets, self.hand_dof_lower_limits, self.hand_dof_upper_limits)
        self.prev_targets[:] = self.cur_targets
        self.object_rot_prev[:] = self.object_rot
        self.object_pos_prev[:] = self.object_pos

        if self.force_scale > 0.0:
            self.rb_forces *= torch.pow(self.force_decay, self.dt / self.force_decay_interval)
            # apply new forces
            obj_mass = to_torch(
                [self.gym.get_actor_rigid_body_properties(env, self.gym.find_actor_handle(env, 'object'))[0].mass for
                 env in self.envs], device=self.device)
            prob = self.random_force_prob_scalar
            force_indices = (torch.less(torch.rand(self.num_envs, device=self.device), prob)).nonzero()
            self.rb_forces[force_indices, self.object_rb_handles, :] = torch.randn(
                self.rb_forces[force_indices, self.object_rb_handles, :].shape,
                device=self.device) * obj_mass[force_indices, None] * self.force_scale
            self.gym.apply_rigid_body_force_tensors(self.sim, gymtorch.unwrap_tensor(self.rb_forces), None, gymapi.ENV_SPACE)

    def step(self, actions):
        obs, rewards, resets, extras = super().step(actions)
        obs['priv_info'] = self.priv_info_buf.to(self.rl_device)
        obs['proprio_hist'] = self.proprio_hist_buf.to(self.rl_device)
        return obs, rewards, resets, extras

    def update_low_level_control(self):
        self.gym.set_dof_position_target_tensor(self.sim, gymtorch.unwrap_tensor(self.cur_targets))

    def _refresh_gym(self):
        self.gym.refresh_dof_state_tensor(self.sim)
        self.gym.refresh_actor_root_state_tensor(self.sim)
        self.object_state[:] = self.root_state_tensor[self.object_indices]

    def _setup_domain_rand_config(self, rand_config):
        self.randomize_mass = rand_config['randomizeMass']
        self.randomize_mass_lower = rand_config['randomizeMassLower']
        self.randomize_mass_upper = rand_config['randomizeMassUpper']
        self.randomize_com = rand_config['randomizeCOM']
        self.randomize_com_lower = rand_config['randomizeCOMLower']
        self.randomize_com_upper = rand_config['randomizeCOMUpper']
        self.randomize_friction = rand_config['randomizeFriction']
        self.randomize_friction_lower = rand_config['randomizeFrictionLower']
        self.randomize_friction_upper = rand_config['randomizeFrictionUpper']
        self.randomize_scale = rand_config['randomizeScale']
        self.scale_list_init = rand_config['scaleListInit']
        self.randomize_scale_list = rand_config['randomizeScaleList']
        self.scale_list_jitter = rand_config.get('scaleListJitter', 0.025)
        self.randomize_scale_lower = rand_config['randomizeScaleLower']
        self.randomize_scale_upper = rand_config['randomizeScaleUpper']
        self.joint_noise_scale = rand_config['jointNoiseScale']

    def _setup_priv_option_config(self, p_config):
        self.enable_priv_obj_position = p_config['enableObjPos']
        self.enable_priv_obj_mass = p_config['enableObjMass']
        self.enable_priv_obj_scale = p_config['enableObjScale']
        self.enable_priv_obj_com = p_config['enableObjCOM']
        self.enable_priv_obj_friction = p_config['enableObjFriction']

    def _update_priv_buf(self, env_id, name, value):
        s, e = self.priv_info_dict[name]
        if getattr(self, f'enable_priv_{name}'):
            if isinstance(value, list):
                value = to_torch(value, dtype=torch.float, device=self.device)
            self.priv_info_buf[env_id, s:e] = value
        else:
            self.priv_info_buf[env_id, s:e] = 0

    def _setup_object_info(self, o_config):
        raw_prob = o_config['sampleProb']
        primitive_list = o_config['type'].split('+')
        if len(raw_prob) != len(primitive_list) or not np.isclose(sum(raw_prob), 1.0):
            raise ValueError('Provide one object sampling probability per type, summing to 1')
        self.object_type_prob = []
        self.object_type_list = []
        self.asset_files_dict = {
            'block': 'assets/cube.urdf',
            'ball': 'assets/ball.urdf',
            'simple_tennis_ball': 'assets/ball.urdf',
        }
        for primitive, prob in zip(primitive_list, raw_prob):
            family, _, subset = primitive.partition('_')
            if family in ('cuboid', 'cylinder') and subset:
                assets = sorted((self.asset_root / 'assets' / family / subset).glob('*.urdf'))
                if not assets:
                    raise ValueError(f'No object assets found for {primitive}')
                for asset in assets:
                    name = f'{primitive}_{asset.stem}'
                    self.asset_files_dict[name] = str(asset.relative_to(self.asset_root))
                    self.object_type_list.append(name)
                    self.object_type_prob.append(prob / len(assets))
            else:
                if primitive not in self.asset_files_dict:
                    raise ValueError(f'Unknown object type: {primitive}')
                self.object_type_list.append(primitive)
                self.object_type_prob.append(prob)

    def _allocate_task_buffer(self, num_envs):
        # extra buffers for observe randomized params
        self.prop_hist_len = self.config['env']['hora']['propHistoryLen']
        self.num_env_factors = self.config['env']['hora']['privInfoDim']
        self.priv_info_buf = torch.zeros((num_envs, self.num_env_factors), device=self.device, dtype=torch.float)
        self.proprio_hist_buf = torch.zeros((num_envs, self.prop_hist_len, self.proprio_frame_size),
                                            device=self.device, dtype=torch.float)

    def _setup_reward_config(self, r_config):
        self.angvel_clip_min = r_config['angvelClipMin']
        self.angvel_clip_max = r_config['angvelClipMax']
        self.rotate_reward_scale = r_config['rotateRewardScale']
        self.object_linvel_penalty_scale = r_config['objLinvelPenaltyScale']
        self.pose_diff_penalty_scale = r_config['poseDiffPenaltyScale']
        self.torque_penalty_scale = r_config['torquePenaltyScale']
        self.work_penalty_scale = r_config['workPenaltyScale']
        self.off_axis_penalty_scale = r_config['offAxisPenaltyScale']
        self.drop_penalty_scale = r_config['dropPenaltyScale']

    def _create_object_asset(self):
        asset_root = str(self.asset_root)
        hand_asset_file = self.config['env']['asset']['handAsset']
        # load hand asset
        hand_asset_options = gymapi.AssetOptions()
        hand_asset_options.flip_visual_attachments = False
        hand_asset_options.fix_base_link = True
        hand_asset_options.collapse_fixed_joints = True
        hand_asset_options.disable_gravity = True
        hand_asset_options.thickness = 0.001
        hand_asset_options.angular_damping = 0.01

        hand_asset_options.default_dof_drive_mode = gymapi.DOF_MODE_POS
        self.hand_asset = self.gym.load_asset(self.sim, asset_root, hand_asset_file, hand_asset_options)
        if self.hand_asset is None:
            raise RuntimeError(f'Failed to load HongKong Hand asset: {hand_asset_file}')

        # load object asset
        self.object_asset_list = []
        for object_type in self.object_type_list:
            object_asset_file = self.asset_files_dict[object_type]
            object_asset_options = gymapi.AssetOptions()
            object_asset = self.gym.load_asset(self.sim, asset_root, object_asset_file, object_asset_options)
            if object_asset is None:
                raise RuntimeError(f'Failed to load object asset: {object_asset_file}')
            self.object_asset_list.append(object_asset)

    def _init_object_pose(self):
        hand_start_pose = gymapi.Transform()
        hand_start_pose.p = gymapi.Vec3(0.0, 0.0, 0.5)
        # Finger flexion points toward local +X. Map it to world +Z.
        hand_start_pose.r = gymapi.Quat.from_axis_angle(gymapi.Vec3(0, 1, 0), -np.pi / 2)

        object_start_pose = gymapi.Transform()
        # Place the object slightly above the palm so it can settle under gravity.
        if self.is_ball_task:
            object_start_pose.p = hand_start_pose.transform_point(gymapi.Vec3(0.070, 0.003, 0.145))
        else:
            object_start_pose.p = hand_start_pose.transform_point(gymapi.Vec3(0.064, -0.003, 0.128))
        return hand_start_pose, object_start_pose
