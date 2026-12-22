"""SAC 로 주차 보정 정책을 학습하고, 같은 문제로 기준선과 비교한다.

  pip install -r requirements.txt
  python train.py --steps 1000000 --envs 8        # 노트북에서
"""
import argparse

from stable_baselines3 import SAC
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

from env import ParallelParkingEnv, baseline, success_rate


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', type=int, default=1_000_000)
    ap.add_argument('--envs', type=int, default=8)
    ap.add_argument('--condition', default='all_large')
    ap.add_argument('--radius', type=float, default=1.4)
    ap.add_argument('--eval-episodes', type=int, default=200)
    ap.add_argument('--out', default='parking_sac')
    a = ap.parse_args()

    kw = {'condition': a.condition, 'radius': a.radius}
    env = make_vec_env(ParallelParkingEnv, n_envs=a.envs, env_kwargs=kw, vec_env_cls=SubprocVecEnv)
    model = SAC('MlpPolicy', env, verbose=1, train_freq=4, gradient_steps=4, learning_starts=min(10_000, a.steps // 4))
    model.learn(total_timesteps=a.steps)
    model.save(a.out)
    env.close()

    for name, policy in (('기준선(기하)', baseline), ('강화학습', lambda o: model.predict(o, deterministic=True)[0])):
        print(f'{name}: {success_rate(policy, a.eval_episodes, a.condition, a.radius):.1%}')


if __name__ == '__main__':
    main()
