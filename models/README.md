# Политики

В этом каталоге находится общий шаблон `policy.example.json`.
Рабочие политики контроллера размещены в
[src/go1_control/models](../src/go1_control/models/MODEL_INFO.md).

Конфиги, Git-отчёты, логи, checkpoints и графики двух этапов — базового обучения
Kp40 с нуля и дообучения Kp40-Task1:
[src/go1_control/models/training](../src/go1_control/models/training/README.md).
Соответствие обоих приложенных ONNX существующим моделям проверено по SHA-256.

Большие новые веса и журналы следует хранить во внешнем хранилище или Git LFS.
Перед запуском проверять SHA-256 и соответствие deploy-конфига выбранной политике.
