# Базовое обучение Kp40 с нуля

Исходные материалы предоставлены автором в `main_model_previous.zip` как
предыдущий запуск, из которого затем дообучалась основная Kp40-Task1.
Сохранённый `agent.yaml` содержит **`resume=false`**, а TensorBoard-журнал
начинается с итерации **0**. Учебная задача — `Unitree-Go1-Real-Flat-Kp40`.

Все исходные файлы перенесены без изменения содержимого. Приложенный ONNX
побайтово совпал с [../../kp40/policy.onnx](../../kp40/policy.onnx), deploy-конфиг —
с [../../kp40/deploy.yaml](../../kp40/deploy.yaml). Поэтому ONNX не дублируется
в каталоге доказательств, а остаётся в существующем каталоге запасной Kp40.

## Состав доказательств

| Материал | Файл |
| --- | --- |
| Окружение: робот, физика, награды, команды, curriculum и рандомизации | [params/env.yaml](params/env.yaml) |
| PPO, seed, сеть и `resume=false` | [params/agent.yaml](params/agent.yaml) |
| Контракт экспорта политики | [params/deploy.yaml](params/deploy.yaml) |
| Снимок конфигурации реального Go1 и варианта Kp40 | [params/velocity_env_cfg_real.py](params/velocity_env_cfg_real.py) |
| Сохранённые Git status/diff | [git/unitree_rl_lab.diff](git/unitree_rl_lab.diff) |
| Источник и проверка конфигурации по истории Git | [git/source_repositories.json](git/source_repositories.json) |
| Исходный журнал TensorBoard | [logs/events.out.tfevents.1796466240.asus.5543.0](logs/events.out.tfevents.1796466240.asus.5543.0) |
| Checkpoint с весами и состоянием оптимизатора | [checkpoints/model_1000.pt](checkpoints/model_1000.pt) |
| TorchScript-экспорт | [exported/policy.pt](exported/policy.pt) |
| Все scalar-точки и сводка | [summary/scalars.csv](summary/scalars.csv), [summary/metrics.json](summary/metrics.json) |
| Графики из исходного журнала | [summary/training_curves.png](summary/training_curves.png) |
| Соответствие исходным файлам и SHA-256 | [artifact_manifest.json](artifact_manifest.json), [SHA256SUMS](SHA256SUMS) |

SHA-256:

```text
c9093e105b053ecaf4b757b802475dedfcb37fd03eaae061c3710ad660f98442  kp40/policy.onnx
d414c3557001146ff051314773b352a9d940b6c942c9f734c3dd359dd7d0f022  kp40/deploy.yaml
b1c1541b6c2c7c37bcd485635a5e2213865244265db6790b107a7535f9904a9e  model_1000.pt
```

## Обучение и настройки

- IsaacLab / RSL-RL, PPO, `seed=42`, `device=cuda:0`, 6500 параллельных сред.
- Плоская поверхность, физический шаг 0,002 с, `decimation=10`, политика 50 Гц.
- 225 входных признаков политики (45 × 5 кадров истории), 12 суставных действий.
- Actor/critic `[256,128]`, ELU, нормализация наблюдений, начальный `noise_std=1.0`.
- Rollout 32 шага, 5 PPO-эпох, 4 minibatch, clip 0,2, gamma 0,99, lambda 0,95.
- Настроенный learning rate 0,001, adaptive schedule, entropy coefficient 0,01.
- `resume=false`; `max_iterations=10000` — настроенное значение, а не число точек приложенного журнала.
- DelayedPDActuator, **Kp=40, Kd=1**, задержка 0–8 физических шагов (0–16 мс).
- Масштаб действий hip 0,125, thigh/calf 0,25; ограничения суставов, шага целей и моментов.
- Рандомизации трения, дополнительной массы, центра масс, gains, параметров суставов и толчков.
- Curriculum линейной скорости; его значение присутствует в журнале как `Curriculum/lin_vel_cmd_levels`.

Снимок `velocity_env_cfg_real.py` определяет и мягкий вариант Kp20, и stiff-вариант
Kp40. Фактически сохранённый `env.yaml` и `deploy.yaml` относятся к **Kp40/Kd1**;
вводный docstring о Kp20 не следует принимать за параметры этого запуска.

## Что записано в журнале

Журнал содержит **52 349 TFRecord-записей, 46 scalar-тегов и 52 348 scalar-значений**;
для каждого тега — 1138 точек. Учебные итерации: **0–1137**. Для тегов `/time`
ось step обозначает время обучения. Все TFRecord проверены по CRC32C.

По часам обучающей машины scalar-записи охватывают
`2026-12-05 10:24:07.698 UTC` — `12:13:09.965 UTC`, около 1 ч 49 мин 2 с.
Приложенный checkpoint хранит **`iter=1000`**, а не 1137. Именно
`model_1000.pt` указан в `load_checkpoint` следующего этапа дообучения.

| Метрика на итерации выбранного checkpoint 1000 | Значение |
| --- | ---: |
| `Train/mean_reward` | 35,2147 |
| `Train/mean_episode_length` | 995,25 шага |
| `Metrics/base_velocity/error_vel_xy` | 0,07040 м/с |
| `Metrics/base_velocity/error_vel_yaw` | 0,09486 рад/с |

![Журнал базового обучения Kp40](summary/training_curves.png)

Графики построены без сглаживания. Пунктиром отмечена итерация 1000; более поздние
точки исходного журнала сохранены. CSV содержит все исходные значения, JSON —
также отдельные значения на итерации 1000 и в конце журнала.

## Связь со следующим этапом

Далее автор продолжил обучение Kp40 для задания 1:
[main_model — Kp40-Task1](../main_model/README.md).
В его конфигурации сохранены `resume=true` и `load_checkpoint=model_1000.pt`.
Базовый checkpoint теперь доступен в этом комплекте, его контрольная сумма
зафиксирована в [общей цепочке обучения](../training_chain.json).

Назначение предыдущего запуска как источника дообучения подтверждено автором.
Имя checkpoint соответствует параметрам resume; хеш загруженного файла во время
самого resume не записывался. Метрики двух запусков описывают разные награды и
распределения команд, поэтому их нельзя использовать как контролируемое
сравнение качества или утверждать улучшение в отношении их total reward.

## Проверка исходников по истории Git

В сохранённом Git-отчёте указаны `go1_modifications` и clean working tree,
но нет SHA HEAD. Автор указал, что это один из предыдущих коммитов
[unitree_rl_lab/go1_modifications](https://github.com/pavelmino44/unitree_rl_lab/tree/go1_modifications).

В истории найден коммит
[`a66dcef3ec76bfd61dedab8236e8b4f4971d457d`](https://github.com/pavelmino44/unitree_rl_lab/commit/a66dcef3ec76bfd61dedab8236e8b4f4971d457d)
от `2026-12-05 12:24:56 +03:00`, предшествующий началу журнала. Его
[velocity_env_cfg_real.py](https://github.com/pavelmino44/unitree_rl_lab/blob/a66dcef3ec76bfd61dedab8236e8b4f4971d457d/source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/go1/velocity_env_cfg_real.py)
**побайтово совпадает** с сохранённым снимком. SHA-256 файла:
`ed746a940832017661e0daad29bb5b381a26314b6984a3d530f1e78b73e35bf9`.

Это проверенная ссылка на совпавший исторический исходник, а не утверждение о
доказанном HEAD всего рабочего дерева во время обучения. Training-time SHA в
метаданных оставлен `null`. Физические и сравнительные испытания выполняются
отдельно и не заменяются журналом обучения.

Просмотр журналов обоих этапов из корня репозитория:

```bash
tensorboard --logdir src/go1_control/models/training \
  --host 127.0.0.1 --port 6006
```

Проверка контрольных сумм:

```bash
cd src/go1_control/models/training/main_model_previous
sha256sum -c SHA256SUMS
```
