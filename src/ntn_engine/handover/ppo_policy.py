# Copyright (c) 2026 Raghavendra Pratap Singh. All rights reserved. Proprietary & confidential.
from .policies import Policy
from ..rl.ppo import SetPPOAgent
from ..rl.obs import build_obs
from ..rl.env import action_to_decision


class PPOPolicy(Policy):
    """Deterministic (greedy) set-PPO handover brain; works for any number of drones."""
    name = "ppo"

    def __init__(self, n_ues, agent: SetPPOAgent):
        super().__init__(n_ues)
        self.agent = agent

    def observe(self, t, feats, online):
        self.feats, self.online = feats, online

    def decide(self, u, serving, sinr_row, dt, ctx=None):
        a, _, _ = self.agent.act(build_obs(sinr_row, self.feats, self.online, serving, ctx), greedy=True)
        return action_to_decision(a, serving, ctx["sf"] if ctx else sinr_row, self.online)
