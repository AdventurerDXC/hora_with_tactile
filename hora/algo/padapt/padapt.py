# --------------------------------------------------------
# In-Hand Object Rotation via Rapid Motor Adaptation
# https://arxiv.org/abs/2210.04887
# Copyright (c) 2022 Haozhi Qi
# Licensed under The MIT License [see LICENSE for details]
# --------------------------------------------------------

import os
import time
import torch

from hora.utils.misc import AverageScalarMeter, tprint
from hora.algo.models.models import ActorCritic
from hora.algo.models.running_mean_std import RunningMeanStd
from tensorboardX import SummaryWriter


class ProprioAdapt(object):
    def __init__(self, env, output_dir, full_config):
        self.device = full_config['rl_device']
        self.network_config = full_config.train.network
        self.ppo_config = full_config.train.ppo
        # ---- build environment ----
        self.env = env
        self.num_actors = self.ppo_config['num_actors']
        self.observation_space = self.env.observation_space
        self.obs_shape = self.observation_space.shape
        self.action_space = self.env.action_space
        self.actions_num = self.action_space.shape[0]
        # ---- Priv Info ----
        self.priv_info = self.ppo_config['priv_info']
        self.priv_info_dim = self.ppo_config['priv_info_dim']
        self.proprio_adapt = self.ppo_config['proprio_adapt']
        if not self.priv_info or not self.proprio_adapt:
            raise ValueError('ProprioAdapt requires priv_info=True and proprio_adapt=True')
        history_shape = tuple(self.env.proprio_hist_buf.shape[1:])
        if self.priv_info_dim != self.env.priv_info_buf.shape[-1]:
            raise ValueError('priv_info_dim must match the task privileged observation width')
        # ---- Model ----
        net_config = {
            'actor_units': self.network_config.mlp.units,
            'priv_mlp_units': self.network_config.priv_mlp.units,
            'actions_num': self.actions_num,
            'input_shape': self.obs_shape,
            'priv_info': self.priv_info,
            'proprio_adapt': self.proprio_adapt,
            'priv_info_dim': self.priv_info_dim,
            'proprio_hist_shape': history_shape,
        }
        self.model = ActorCritic(net_config)
        self.model.to(self.device)
        self.model.eval()
        self.running_mean_std = RunningMeanStd(self.obs_shape).to(self.device)
        self.running_mean_std.eval()
        self.sa_mean_std = RunningMeanStd(history_shape).to(self.device)
        self.sa_mean_std.train()
        # ---- Output Dir ----
        self.output_dir = output_dir
        self.nn_dir = os.path.join(self.output_dir, 'stage2_nn')
        self.tb_dir = os.path.join(self.output_dir, 'stage2_tb')
        os.makedirs(self.nn_dir, exist_ok=True)
        os.makedirs(self.tb_dir, exist_ok=True)
        writer = SummaryWriter(self.tb_dir)
        self.writer = writer
        self.direct_info = {}
        # ---- Misc ----
        self.batch_size = self.num_actors
        self.mean_eps_reward = AverageScalarMeter(window_size=20000)
        self.mean_eps_length = AverageScalarMeter(window_size=20000)
        self.best_rewards = -10000
        self.agent_steps = 0
        # ---- Optim ----
        self.model.requires_grad_(False)
        self.model.adapt_tconv.requires_grad_(True)
        self.optim = torch.optim.Adam(self.model.adapt_tconv.parameters(), lr=3e-4)
        # ---- Training Misc
        adapt_config = full_config.train.get('adaptation', {})
        self.max_agent_steps = int(adapt_config.get('max_agent_steps', 1_000_000_000))
        self.save_interval = int(adapt_config.get('save_interval', 100_000_000))
        if self.max_agent_steps < 1:
            raise ValueError('Stage 2 max_agent_steps must be positive')
        batch_size = self.num_actors
        self.step_reward = torch.zeros(batch_size, dtype=torch.float32, device=self.device)
        self.step_length = torch.zeros(batch_size, dtype=torch.float32, device=self.device)

    def set_eval(self):
        self.model.eval()
        self.running_mean_std.eval()
        self.sa_mean_std.eval()

    def test(self):
        self.set_eval()
        obs_dict = self.env.reset()
        while True:
            input_dict = {
                'obs': self.running_mean_std(obs_dict['obs']),
                'proprio_hist': self.sa_mean_std(obs_dict['proprio_hist'].detach()),
            }
            mu = self.model.act_inference(input_dict)
            mu = torch.clamp(mu, -1.0, 1.0)
            obs_dict, r, done, info = self.env.step(mu)

    def train(self):
        _t = time.time()
        _last_t = time.time()

        obs_dict = self.env.reset()
        while self.agent_steps < self.max_agent_steps:
            input_dict = {
                'obs': self.running_mean_std(obs_dict['obs']).detach(),
                'priv_info': obs_dict['priv_info'],
                'proprio_hist': self.sa_mean_std(obs_dict['proprio_hist'].detach()),
            }
            mu, _, _, e, e_gt = self.model._actor_critic(input_dict)
            loss = ((e - e_gt.detach()) ** 2).mean()
            self.optim.zero_grad()
            loss.backward()
            self.optim.step()

            mu = mu.detach()
            mu = torch.clamp(mu, -1.0, 1.0)
            obs_dict, r, done, info = self.env.step(mu)
            self.agent_steps += self.batch_size

            # ---- statistics
            self.step_reward += r
            self.step_length += 1
            done_indices = done.nonzero(as_tuple=False)
            self.mean_eps_reward.update(self.step_reward[done_indices])
            self.mean_eps_length.update(self.step_length[done_indices])

            not_dones = 1.0 - done.float()
            self.step_reward = self.step_reward * not_dones
            self.step_length = self.step_length * not_dones

            self.direct_info['adaptation_loss'] = loss.detach().item()
            self.log_tensorboard()

            previous_steps = self.agent_steps - self.batch_size
            if self.save_interval > 0 and self.agent_steps // self.save_interval > previous_steps // self.save_interval:
                self.save(os.path.join(self.nn_dir, f'step_{self.agent_steps}'))
                self.save(os.path.join(self.nn_dir, 'model_last'))

            mean_rewards = self.mean_eps_reward.get_mean()
            if len(self.mean_eps_reward) and mean_rewards > self.best_rewards:
                self.save(os.path.join(self.nn_dir, 'model_best'))
                self.best_rewards = mean_rewards

            all_fps = self.agent_steps / (time.time() - _t)
            last_fps = self.batch_size / (time.time() - _last_t)
            _last_t = time.time()
            info_string = f'Agent Steps: {int(self.agent_steps // 1e6):04}M | FPS: {all_fps:.1f} | ' \
                          f'Last FPS: {last_fps:.1f} | ' \
                          f'Current Best: {self.best_rewards:.2f}'
            tprint(info_string)

        self.save(os.path.join(self.nn_dir, 'model_last'))
        self.writer.flush()

    def log_tensorboard(self):
        self.writer.add_scalar('episode_rewards/step', self.mean_eps_reward.get_mean(), self.agent_steps)
        self.writer.add_scalar('episode_lengths/step', self.mean_eps_length.get_mean(), self.agent_steps)
        for k, v in self.direct_info.items():
            self.writer.add_scalar(f'{k}/frame', v, self.agent_steps)

    def restore_train(self, fn):
        if not fn:
            raise ValueError('Pass a trained Stage 1 checkpoint with checkpoint=path/to/best.pth')
        checkpoint = torch.load(fn, map_location='cpu')
        if 'sa_mean_std' in checkpoint:
            self.model.load_state_dict(checkpoint['model'])
            self.sa_mean_std.load_state_dict(checkpoint['sa_mean_std'])
        else:
            missing, unexpected = self.model.load_state_dict(checkpoint['model'], strict=False)
            adapter_keys = {f'adapt_tconv.{name}' for name in self.model.adapt_tconv.state_dict()}
            if set(missing) != adapter_keys or unexpected:
                raise ValueError(f'Incompatible Stage 1 checkpoint {fn}. Missing keys: {missing}. '
                                 f'Unexpected keys: {unexpected}')
        self.running_mean_std.load_state_dict(checkpoint['running_mean_std'])

    def restore_test(self, fn):
        if not fn:
            return
        checkpoint = torch.load(fn, map_location='cpu')
        self.running_mean_std.load_state_dict(checkpoint['running_mean_std'])
        self.model.load_state_dict(checkpoint['model'])
        self.sa_mean_std.load_state_dict(checkpoint['sa_mean_std'])

    def save(self, name):
        weights = {
            'model': self.model.state_dict(),
        }
        if self.running_mean_std:
            weights['running_mean_std'] = self.running_mean_std.state_dict()
        if self.sa_mean_std:
            weights['sa_mean_std'] = self.sa_mean_std.state_dict()
        torch.save(weights, f'{name}.ckpt')
