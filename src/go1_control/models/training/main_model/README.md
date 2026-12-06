# Доказательства обучения основной политики Kp40-Task1

Материалы предоставлены командой в архиве `main_model.zip`. Исходные конфиги,
Git-отчёт, TensorBoard-журнал, checkpoint и TorchScript-экспорт скопированы без
изменения содержимого. Основной ONNX уже присутствует двумя уровнями выше:
он побайтово совпал с `exported/policy.onnx` из архива, поэтому не дублируется.

## Связь с моделью контроллера

- Задача: `Unitree-Go1-Real-Flat-Kp40-Task1`.
- Policy ID комплекта: `go1-kp40-task1-model-1500`.
- Рабочая модель: [../../policy.onnx](../../policy.onnx).
- Рабочий deploy-конфиг: [../../deploy.yaml](../../deploy.yaml).
- Checkpoint: [checkpoints/model_1500.pt](checkpoints/model_1500.pt); внутри записано `iter=1500`, есть `model_state_dict` и `optimizer_state_dict`.
- Экспорт TorchScript: [exported/policy.pt](exported/policy.pt).
- Побайтовое соответствие исходным материалам и SHA-256: [artifact_manifest.json](artifact_manifest.json).

SHA-256 рабочей модели:

```text
bac8abaeeeeedea996361892d6151fd0b68cb89fc4e751dd4d803bbaa12537d0  policy.onnx
e2db4875b76abda541e0a85b9121c84d0c3bf6632e438f16235446ada3838440  deploy.yaml
```

Этот каталог относится к основной Kp40-Task1. Доказательства базовой Kp40 из
`models/kp40` теперь находятся отдельно в
[main_model_previous](../main_model_previous/README.md). Материалы `v6_sim`
в этот комплект не входят.

## Исходные материалы

| Файл | Что подтверждает |
| --- | --- |
| [params/env.yaml](params/env.yaml) | Сохранённое окружение: модель робота, физика, 6500 сред, наблюдения, действия, награды, команды и рандомизации |
| [params/agent.yaml](params/agent.yaml) | PPO, seed, сеть actor/critic, logger и параметры resume |
| [params/deploy.yaml](params/deploy.yaml) | Контракт экспорта: частота, порядок суставов, масштабы наблюдений/действий, Kp/Kd |
| [params/velocity_env_cfg_task1.py](params/velocity_env_cfg_task1.py) | Снимок собственной конфигурации дообучения под задание 1 |
| [git/unitree_rl_lab.diff](git/unitree_rl_lab.diff) | Сохранённые при запуске `git status` и `git diff`: ветка `go1_modifications`, clean working tree |
| [git/source_repositories.json](git/source_repositories.json) | Источник обучения, проверенные ссылки на ревизии и границы подтверждённого происхождения |
| [logs/events.out.tfevents.1796481445.asus.34391.0](logs/events.out.tfevents.1796481445.asus.34391.0) | Исходный журнал TensorBoard: reward, длина эпизода, tracking, PPO losses, noise, FPS и termination metrics |
| [checkpoints/model_1500.pt](checkpoints/model_1500.pt) | Промежуточный результат обучения, веса actor/critic, нормализация и состояние оптимизатора |

## Настройки запуска

Из сохранённых конфигов:

- IsaacLab / RSL-RL, алгоритм PPO, `seed=42`, `device=cuda:0`.
- 6500 параллельных сред на плоской поверхности.
- Физический шаг 0,002 с, `decimation=10`: политика 50 Гц; эпизод до 20 с.
- Наблюдение политики: 45 признаков × 5 кадров истории = 225; действие — 12 суставных целей.
- Actor и critic: скрытые слои `[256, 128]`, ELU, нормализация наблюдений.
- Rollout: 32 шага на среду; PPO: 5 эпох, 4 minibatch, clip 0,2, gamma 0,99, lambda 0,95.
- Настроенный learning rate 0,0003 с adaptive schedule; фактический LR меняется и сохранён в журнале. Entropy coefficient 0,005.
- Kp=40, Kd=1; action scale: hip 0,125, thigh/calf 0,25.
- `resume=true`, `load_run=last`, `load_checkpoint=model_1000.pt`.
- `max_iterations=3000` — значение конфигурации, а не утверждение о числе выполненных итераций приложенного журнала.

Представленный запуск — **дообучение**, а не обучение с нулевой итерации.
В конфигурации изменены распределение команд задания 1, узкие tracking-награды,
награда за шаг при развороте и торсионное трение стоп. Точные значения и
унаследованные настройки доступны в исходных YAML/Python-файлах выше.

## Журнал и графики

Исходный журнал содержит **23 595 TFRecord-записей, 47 scalar-тегов и 23 594
scalar-значения**. Для каждого тега — 502 точки. Учебная ось идёт от 1000 до 1501;
теги `/time` используют отдельную ось времени обучения. Все TFRecord проверены
по CRC32C. Время scalar-записей по часам обучающей машины:
`2026-12-05 14:37:33.384 UTC` — `15:25:23.745 UTC`, около 47 мин 50 с.

Производные материалы построены из журнала без сглаживания и изменения значений:

- [summary/scalars.csv](summary/scalars.csv) — все исходные scalar-точки с тегом, step, wall_time и value.
- [summary/metrics.json](summary/metrics.json) — диапазон журнала, число записей, первые/последние значения и отдельные значения на итерации выбранного checkpoint.
- [summary/training_curves.png](summary/training_curves.png) — reward, длина эпизода и ошибки отслеживания; пунктиром отмечена итерация 1500.

![Журнал дообучения Kp40-Task1](summary/training_curves.png)

На итерации **1500**, соответствующей сохранённому checkpoint:

| Scalar-тег | Значение |
| --- | ---: |
| `Train/mean_reward` | 72,3175 |
| `Train/mean_episode_length` | 1000 шагов |
| `Metrics/base_velocity/error_vel_xy` | 0,03384 м/с |
| `Metrics/base_velocity/error_vel_yaw` | 0,05715 рад/с |

Это метрики обучающего окружения, а не результаты отдельного испытания на роботе.
Первые точки после resume содержат переходные статистики эпизодов; рост reward
от первой точки не следует считать контролируемым сравнением с исходной Kp40.
Журнал доходит до 1501, выбранный checkpoint хранит итерацию 1500 — они не
объявляются одной и той же последней итерацией.

Для просмотра исходных логов из корня репозитория в окружении с TensorBoard:

```bash
tensorboard --logdir src/go1_control/models/training/main_model/logs \
  --host 127.0.0.1 --port 6006
```

Проверка целостности из корня репозитория:

```bash
cd src/go1_control/models/training/main_model
sha256sum -c SHA256SUMS
```

## Репозиторий обучения и ревизии

Репозиторий, указанный автором обучения:
[pavelmino44/unitree-go2-rl, go1_modifications](https://github.com/pavelmino44/unitree-go2-rl/tree/go1_modifications).
Учебный код находится в подмодуле
[pavelmino44/unitree_rl_lab](https://github.com/pavelmino44/unitree_rl_lab/tree/go1_modifications).

При подготовке комплекта проверен внешний репозиторий на
[`9faf03782f167bb5f2dad0d7833aa87c86bea410`](https://github.com/pavelmino44/unitree-go2-rl/commit/9faf03782f167bb5f2dad0d7833aa87c86bea410).
Он ссылается на `unitree_rl_lab`:
[`50b6b85bde215186b3389abf330649cfddaf1329`](https://github.com/pavelmino44/unitree_rl_lab/commit/50b6b85bde215186b3389abf330649cfddaf1329).
Сохранённый `params/velocity_env_cfg_task1.py` **побайтово совпадает** с
[файлом этой ревизии](https://github.com/pavelmino44/unitree_rl_lab/blob/50b6b85bde215186b3389abf330649cfddaf1329/source/unitree_rl_lab/unitree_rl_lab/tasks/locomotion/robots/go1/velocity_env_cfg_task1.py).

**SHA HEAD на момент обучения не записан в приложенном Git-отчёте.** Поэтому
проверенные сейчас ревизии указаны как ссылки на исходники и совпавший снимок
конфига, а не как доказанный HEAD запуска. В частности, внешний commit создан
позже обучения. Поле training-time commit в JSON оставлено `null`.
Отсутствие diff подтверждает только сохранённый clean status, не полный Git log.

Автор дополнительно предоставил базовый checkpoint
[model_1000.pt](../main_model_previous/checkpoints/model_1000.pt),
[его конфиги и журнал обучения](../main_model_previous/README.md).
Там сохранено `resume=false`, журнал начинается с итерации 0 и доходит до 1137;
для данного resume выбран checkpoint 1000, а не последний шаг базового журнала.
Цепочка двух этапов и хеши зафиксированы в [training_chain.json](../training_chain.json).

Это дополняет доказательства самостоятельного обучения исходным запуском.
Сопоставимое сравнение «исходная политика → дообученная» всё ещё требует отдельных
протоколов оценки при одинаковых условиях; функции наград и команды двух учебных
запусков различаются. Физические испытания этими журналами не заменяются.
