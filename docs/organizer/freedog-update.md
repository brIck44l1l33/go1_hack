# Обновление источника FreeDog от 04.12.2026

Предоставлена актуальная ссылка: https://github.com/Urika000/free-dog-unitree-safety.
Закреплён `b91bb9d87c0e7d1e00c0c14c43b301fe324ca619`. Она заменяет ссылку cyberbanana777 в историческом repositories.md.
Исходный снимок repositories.md сохранён для provenance и не используется как dependency.

В новом SDK есть защищённый low-level Go1Client.send_safe с PositionLimit/PowerProtect.
Collision hook подключается отдельно и обязателен для активного адаптера проекта.
Установку native binding и Python/Jetson ABI описывает [SDK guide](../freedog_sdk.md).
