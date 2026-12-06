# Модели go1_control

| Каталог | Политика | Kp / Kd | Масштаб действия | Обучение |
|---|---|---|---|---|
| `models/` (по умолчанию) | **Kp40-Task1**, задача `Unitree-Go1-Real-Flat-Kp40-Task1`, `model_1500.pt` (запуск `2026-12-05_17-37-12_task1`) | 40 / 1.0 | 0.125 / 0.25 / 0.25 | дообучение Kp40: команды задания 1 (разворот на месте, прямая, дуга, медленно назад), узкие награды отслеживания, шаги при развороте, торсионное трение стоп |
| `models/kp40/` (запасная) | Kp40, задача `Unitree-Go1-Real-Flat-Kp40`, `model_1000.pt` | 40 / 1.0 | 0.125 / 0.25 / 0.25 | рандомизация трения, массы и ЦМ, Kp/Kd, задержки 0–16 мс, толчков |
| `models/v6_sim/` (запасная) | v6, задача `Unitree-Go1-T3-Flat` (заочный этап, MuJoCo-модель) | 100 / 0 → на роботе Kd 1/2/2 | 0.15 / 0.35 / 0.35 | без рандомизации |

Контракт Kp40-Task1 и Kp40 одинаковый (наблюдения 225, действия, Kp/Kd, пределы, ограничитель шага);
в deploy.yaml отличаются только диапазоны команд: Kp40-Task1 — vx [-0.3, 0.7], vy ±0.05, wz ±0.8.

Sim2sim Kp40-Task1 в unitree_mujoco (go2_policy_runner, сценарии go1_sim2sim_eval.py):

| Команда | Kp40 | Kp40-Task1 |
|---|---|---|
| 0.1 / 0.3 / 0.6 м/с | 0 % / ~65 % / 82 % | 54 % / 84 % / 91 % |
| 0.1 / 0.3 / 0.6 рад/с | 0 % / 10 % / 52 % | 8 % / 54 % / 72 % |
| прямая 0.35 м/с, 3 м | 70 %, увод 0.008 м | 86 %, увод 0.027 м |
| дуга 0.35 / 0.10 | R 3.83 м | R 3.52 м |

Набор вариантов `sim2sim_mujoco.py --suite` (груз +1.5 кг, трение ×0.6, задержка 10 мс,
демпфирование 0.3, Kp ×0.8, всё вместе): падений нет, отказов по моменту нет; `turn` помечен FAIL
только потому, что за фиксированные 2π с поворачивает на 107–133° вместо 180° (оператор держит
стик дольше). Полный стек go1_control (UDP, 200 Гц) в MuJoCo: task1 OK, совпадает с режимом policy.

SHA-256:
- `policy.onnx`  bac8abaeeeeedea996361892d6151fd0b68cb89fc4e751dd4d803bbaa12537d0
- `deploy.yaml`  e2db4875b76abda541e0a85b9121c84d0c3bf6632e438f16235446ada3838440
- `kp40/policy.onnx`  c9093e105b053ecaf4b757b802475dedfcb37fd03eaae061c3710ad660f98442
- `kp40/deploy.yaml`  d414c3557001146ff051314773b352a9d940b6c942c9f734c3dd359dd7d0f022
- `v6_sim/policy.onnx`  ca83acab6e0ecac2a14c7838afa1d9aba14d9c38bf50c53ca053dda17671b1b8
- `v6_sim/deploy.yaml`  1c7c207047f1c385e355d3fc4dc2aaef8bdd6315c2a05ccd3c71ffc21e622d6e

Переключение: `ros2 launch go1_control go1_control.launch.py model_dir:=<share>/models/kp40`
(Kp/Kd не трогать) или `model_dir:=<share>/models/v6_sim` + в `go1_control.yaml`
раскомментировать `kd: [1.0, 2.0, 2.0]`.

Материалы самостоятельного обучения для пункта 3.4 ТЗ включены в
[training](training/README.md):

- [main_model_previous](training/main_model_previous/README.md) — исходная **Kp40**,
  `resume=false`, журнал 0–1137, выбранный `model_1000.pt` с `iter=1000`.
- [main_model](training/main_model/README.md) — основная **Kp40-Task1**,
  `resume=true`, `load_checkpoint=model_1000.pt`, журнал 1000–1501,
  `model_1500.pt` с `iter=1500`.

Для каждого этапа сохранены исходные конфиги, Git status/diff, TensorBoard,
checkpoint, TorchScript, CSV, графики и SHA-256. Приложенные ONNX/deploy
побайтово совпали с `kp40/policy.onnx` / `kp40/deploy.yaml` и основной
`policy.onnx` / `deploy.yaml` соответственно. Цепочка — в
[training_chain.json](training/training_chain.json).

SHA HEAD запусков в Git-отчётах отсутствуют. Для базового конфига найдено
побайтовое совпадение с `unitree_rl_lab` на `a66dcef`, для Task1 — на `50b6b85`;
они указаны как проверенные исходники, а не как доказанный HEAD обучения.
Материалы не относятся к `v6_sim` и не заменяют отдельные протоколы sim2sim
или испытания на роботе, описанные выше.
