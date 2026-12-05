| Показатель (holdout, 20 штатных + 12 с возмущениями) | Первая версия residual | После 8 ч дообучения |
|---|---:|---:|
| Успешные штатные эпизоды | 20/20 | 20/20 |
| Медианное время на 3 м, с | 6.54 | 5.31 |
| Среднее |боковое| штатно, м | 0.154 | 0.032 |
| Успешные эпизоды с возмущениями | 12/12 | 12/12 |
| Среднее |боковое| с возмущениями, м | 0.281 | 0.079 |

```json
{
 "total_steps": 21583374,
 "best_steps": 5554176,
 "elapsed_h": 8.03,
 "config": {
  "seed": 11262026,
  "workers": 6,
  "rollout_steps": 512,
  "batch_size": 768,
  "epochs": 5,
  "learning_rate": 0.00012,
  "min_learning_rate": 2.5e-05,
  "gamma": 0.992,
  "gae_lambda": 0.95,
  "clip_range": 0.15,
  "target_kl": 0.015,
  "initial_log_std": -1.55,
  "command_min_mps": 0.38,
  "command_max_mps": 0.6,
  "episode_seconds": 12.0,
  "starting_difficulty": 0.2,
  "max_difficulty": 0.85,
  "early_validation_s": 80,
  "validation_interval_s": 420,
  "checkpoint_interval_s": 240
 },
 "train_rows": 7025,
 "validations": 68
}
```
