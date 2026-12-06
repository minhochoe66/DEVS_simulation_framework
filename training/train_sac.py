import os
import sys
from multiprocessing import Pool
import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.monitor import Monitor
from sac_env import NavigationEnv, load_configuration, ROOT

OUTPUT = os.path.join(ROOT, "training", "runs")
POLICY = os.path.join(ROOT, "Algorithm", "PathPlanning", "Local_path", "sac_policy.npz")


def export(model, path):
    layers = [m for m in model.policy.actor.latent_pi if isinstance(m, torch.nn.Linear)] + [model.policy.actor.mu]
    np.savez(path, **{k + str(i): getattr(layer, name).detach().cpu().numpy()
                      for i, layer in enumerate(layers) for k, name in (("w", "weight"), ("b", "bias"))})


def validate(model, configuration, episodes):
    env, arrived = NavigationEnv(configuration), 0
    for episode in range(episodes):
        obs, _ = env.reset(seed=10 ** 6 + episode)
        done = False
        while not done:
            action, _ = model.predict(obs, deterministic=True)
            obs, _, terminated, truncated, info = env.step(action)
            done = terminated or truncated
        arrived += info['arrived']
    return arrived / episodes


def train(seed):
    torch.set_num_threads(4)
    configuration = load_configuration()
    g = configuration.getConfiguration
    env = Monitor(NavigationEnv(configuration), os.path.join(OUTPUT, f"seed{seed}"))
    model = SAC("MlpPolicy", env, learning_rate=g("learningRate"), buffer_size=g("bufferSize"), batch_size=g("batchSize"),
                gamma=g("discount"), tau=g("softUpdate"), policy_kwargs={"net_arch": g("network")}, seed=seed, device="cpu")
    model.learn(total_timesteps=g("trainingTimesteps"))
    model.save(os.path.join(OUTPUT, f"seed{seed}"))
    export(model, os.path.join(OUTPUT, f"seed{seed}.npz"))
    return seed, validate(model, configuration, g("validationEpisodes"))


if __name__ == "__main__":
    os.makedirs(OUTPUT, exist_ok=True)
    seeds = load_configuration().getConfiguration("trainingSeeds")
    with Pool(len(seeds)) as pool:
        scores = dict(pool.map(train, seeds))
    with open(os.path.join(OUTPUT, "validation.csv"), "w") as f:
        f.write("seed,success\n" + "".join(f"{s},{r}\n" for s, r in scores.items()))
    best = max(scores, key=scores.get)
    os.replace(os.path.join(OUTPUT, f"seed{best}.npz"), POLICY)
    print(scores, "selected seed", best)
