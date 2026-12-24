"""Sample and replay HongKong Hand ball grasps in headless CPU PhysX."""

import argparse
import tempfile
from pathlib import Path

from isaacgym import gymapi
import numpy as np
import torch
from hydra import compose, initialize_config_dir

import train  # registers the resolvers used by the shared Hydra configs
from hora.tasks.hongkonghand_hora import HongKongHandHora, ball_grasp_cache_path
from hora.utils.reformat import omegaconf_to_dict


class BallGraspSampler:
    def __init__(self, env):
        self.env = env
        self.env_ids = torch.arange(env.num_envs)
        self.joint_noise = torch.tensor([
            0.55, 0.60, 0.65, 0.65, 0.50,
            0.28, 0.48, 0.45, 0.55,
            0.26, 0.48, 0.45, 0.55,
            0.28, 0.48, 0.45, 0.55,
        ])[env.policy_to_sim]
        first_env = env.envs[0]
        hand = env.gym.find_actor_handle(first_env, 'hand')
        ball = env.gym.find_actor_handle(first_env, 'object')
        self.ball_body = env.gym.get_actor_rigid_body_index(first_env, ball, 0, gymapi.DOMAIN_ENV)
        self.finger_bodies = {}
        for index, name in enumerate(env.gym.get_actor_rigid_body_names(first_env, hand)):
            finger = name.split('_', 1)[0]
            if finger in ('thumb', 'index', 'middle', 'ring'):
                body = env.gym.get_actor_rigid_body_index(first_env, hand, index, gymapi.DOMAIN_ENV)
                self.finger_bodies[body] = finger

    def _settle(self, env_ids, joint_pos, object_state):
        env = self.env
        env._set_reset_state(env_ids, joint_pos, object_state)
        env.update_low_level_control()
        for _ in range(round(2.2 / env.dt)):
            env.gym.simulate(env.sim)
            env.gym.fetch_results(env.sim, True)
        env._refresh_gym()

    def _has_grip_contact(self, env_id):
        pairs = self.env.gym.get_env_rigid_contacts(self.env.envs[env_id])
        body0, body1 = pairs['body0'], pairs['body1']
        partners = np.concatenate((body0[body1 == self.ball_body], body1[body0 == self.ball_body]))
        fingers = {self.finger_bodies[int(body)] for body in partners if int(body) in self.finger_bodies}
        return 'thumb' in fingers and len(fingers) >= 2

    def _held(self, env_ids):
        state = self.env.object_state[env_ids]
        slow = (state[:, 7:10].norm(dim=-1) < 0.02) & (state[:, 10:13].norm(dim=-1) < 1.0)
        near_palm = (state[:, 2] > self.env.reset_z_threshold) & (state[:, 2] < 0.625)
        candidates = (slow & near_palm).nonzero(as_tuple=True)[0]
        return candidates[torch.tensor(
            [self._has_grip_contact(i) for i in env_ids[candidates].tolist()], dtype=torch.bool
        )]

    def sample(self, num_scales, envs_per_scale):
        env = self.env
        joint_pos = env.default_grasp + (2 * torch.rand(env.num_envs, env.num_actions) - 1) * self.joint_noise
        joint_pos = joint_pos.clamp(env.hand_dof_lower_limits, env.hand_dof_upper_limits)
        object_state = env.object_init_state.clone()
        object_state[:, :3] += (2 * torch.rand(env.num_envs, 3) - 1) * torch.tensor([0.020, 0.018, 0.004])
        self._settle(self.env_ids, joint_pos, object_state)
        held = self._held(self.env_ids)
        if not len(held):
            return torch.empty(0, dtype=torch.long), torch.empty(0, env.num_actions + 7)

        joint_pos = env.hand_dof_pos[held].clamp(env.hand_dof_lower_limits, env.hand_dof_upper_limits)
        object_pose = env.object_pose[held].clone()
        object_pose[:, 3:] = torch.nn.functional.normalize(object_pose[:, 3:], dim=-1)

        # Replay from rest with the cached joint angles as targets, on a
        # different actor with the same ball scale and new randomized properties.
        replay_ids = (held + num_scales * (envs_per_scale // 2)) % env.num_envs
        replay_state = env.object_init_state[replay_ids].clone()
        replay_state[:, :7] = object_pose
        self._settle(replay_ids, joint_pos, replay_state)
        stable = self._held(replay_ids)
        drift = (env.object_pos[replay_ids] - object_pose[:, :3]).norm(dim=-1)
        stable = stable[drift[stable] < 0.010]
        rows = torch.cat((joint_pos[stable][:, env.sim_to_policy], object_pose[stable]), dim=1)
        return held[stable] % num_scales, rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scales', type=float, nargs='+', help='Defaults to task.env.randomization.randomizeScaleList.')
    parser.add_argument('--samples-per-scale', type=int, default=256)
    parser.add_argument('--envs-per-scale', type=int, default=128)
    parser.add_argument('--max-rounds', type=int, default=24)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--output-dir', type=Path, default=Path('cache'))
    parser.add_argument('--overwrite', action='store_true')
    args = parser.parse_args()
    if min(args.samples_per_scale, args.max_rounds) < 1 or args.envs_per_scale < 2:
        parser.error('Use positive sample and round counts and at least two environments per scale.')
    root = Path(__file__).resolve().parent
    with initialize_config_dir(config_dir=str(root / 'configs'), version_base='1.1'):
        cfg = compose(config_name='config', overrides=[
            'task=HongKongHandHora', 'pipeline=cpu', 'sim_device=cpu', 'rl_device=cpu',
        ])
    task = omegaconf_to_dict(cfg.task)
    env_config = task['env']
    randomization = env_config['randomization']
    scales = args.scales or randomization['randomizeScaleList']
    if not scales or len(set(scales)) != len(scales) or any(not np.isfinite(s) or s <= 0 for s in scales):
        parser.error('Provide distinct, positive, finite scales.')
    paths = [ball_grasp_cache_path(root / args.output_dir, scale) for scale in scales]
    existing = [str(path) for path in paths if path.exists()]
    if existing and not args.overwrite:
        parser.error(f'Use --overwrite to replace existing caches: {", ".join(existing)}')

    env_config.update(numEnvs=len(scales) * args.envs_per_scale, graspCacheDir=None, forceScale=0.0)
    env_config['object'].update(type='ball', sampleProb=[1.0])
    randomization.update(randomizeScale=True, scaleListInit=True, randomizeScaleList=scales, scaleListJitter=0.0)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)
    env = HongKongHandHora(task, sim_device='cpu', graphics_device_id=-1, headless=True)
    sampler = BallGraspSampler(env)
    caches = [[] for _ in scales]
    counts = [0] * len(scales)
    for batch in range(1, args.max_rounds + 1):
        slots, rows = sampler.sample(len(scales), args.envs_per_scale)
        for slot, chunks in enumerate(caches):
            accepted = rows[slots == slot][:args.samples_per_scale - counts[slot]]
            chunks.append(accepted)
            counts[slot] += len(accepted)
        print(f'Round {batch}: {dict(zip(scales, counts))}', flush=True)
        if min(counts) == args.samples_per_scale:
            break
    if min(counts) < args.samples_per_scale:
        raise SystemExit(f'Insufficient replay-validated grasps after {args.max_rounds} rounds: {dict(zip(scales, counts))}')

    for path, chunks in zip(paths, caches):
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as output:
            temp_path = Path(output.name)
            np.save(output, torch.cat(chunks).numpy(), allow_pickle=False)
        temp_path.replace(path)
        print(f'Saved {args.samples_per_scale} grasps to {path}')


if __name__ == '__main__':
    main()
