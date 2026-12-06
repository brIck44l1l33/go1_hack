# Подтверждение самостоятельного обучения

Материалы базового обучения Kp40 и дообучения Kp40-Task1 размещены рядом с политиками:
[src/go1_control/models/training](../../src/go1_control/models/training/README.md).
Описание для организаторов — в
[README go1_control](../../src/go1_control/README.md#подтверждение-самостоятельного-обучения).

Для каждого этапа есть конфиги окружения/PPO/deploy, снимок Python-конфига,
Git status/diff, исходный TensorBoard, checkpoint, TorchScript, графики, CSV и SHA-256.
Рабочие ONNX и deploy обоих этапов побайтово совпадают с приложенными экспортами.

- **Базовая Kp40:** `resume=false`, журнал 0–1137, выбранный checkpoint `model_1000.pt`.
- **Kp40-Task1:** `resume=true`, загрузка `model_1000.pt`, журнал 1000–1501, checkpoint `model_1500.pt`.

Цепочка зафиксирована в
[training_chain.json](../../src/go1_control/models/training/training_chain.json).
Git-отчёты не содержат SHA HEAD запусков; найдены побайтово совпадающие исторические
конфиги (`a66dcef` для базового, `50b6b85` для Task1). Ограничения описаны в README
этапов. Метрики обучения не заменяют сопоставимые испытания двух политик и физический протокол.
