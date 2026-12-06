# Самостоятельное обучение: Kp40 → Kp40-Task1

Репозиторий обучения:
[pavelmino44/unitree-go2-rl, go1_modifications](https://github.com/pavelmino44/unitree-go2-rl/tree/go1_modifications),
учебный код — подмодуль `unitree_rl_lab` той же ветки.

| Этап | Настройка resume | Полный журнал итераций | Выбранный checkpoint | Используемый ONNX |
| --- | --- | --- | --- | --- |
| [Базовое обучение Kp40](main_model_previous/README.md) | `false` | 0–1137 | [model_1000.pt](main_model_previous/checkpoints/model_1000.pt), `iter=1000` | [../kp40/policy.onnx](../kp40/policy.onnx) |
| [Дообучение под задание 1](main_model/README.md) | `true`, `load_checkpoint=model_1000.pt` | 1000–1501 | [model_1500.pt](main_model/checkpoints/model_1500.pt), `iter=1500` | [../policy.onnx](../policy.onnx) |

Архивы двух запусков предоставлены автором. Конфиги, Git-отчёты, TensorBoard,
checkpoints и TorchScript сохранены без изменения содержимого. ONNX и deploy
каждого архива побайтово совпали с существующими файлами соответствующих моделей.
Рабочие политики контроллера не заменялись.

[training_chain.json](training_chain.json) связывает этапы, пути и SHA-256.
В каждом каталоге есть манифест файлов, SHA256SUMS, исходный журнал, полная CSV-выгрузка,
JSON-сводка и графики без сглаживания. В README этапов приведены ссылки на
побайтово совпавшие исторические конфиги в Git.

Представленные материалы подтверждают базовый запуск с `resume=false` и
последующее дообучение. В исходных Git-отчётах нет SHA HEAD; совпадение отдельных
конфигов с историей не объявляется доказательством полного training-time HEAD.
Исходный `model_1000.pt` теперь включён. Связь этапов опирается на указание автора
и сохранённые параметры resume; хеш загружаемого checkpoint в момент resume не записан.

Total reward и ошибки tracking из двух учебных запусков не являются независимым
сравнительным тестом: награды, curriculum и команды различаются. Для оценки
улучшения нужны одинаковые условия sim2sim/физического испытания. Комплект не
относится к запасной политике `v6_sim`.

```bash
# Из корня репозитория; требуется TensorBoard.
tensorboard --logdir src/go1_control/models/training \
  --host 127.0.0.1 --port 6006
```
