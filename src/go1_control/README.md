# go1_control

Реализован command_gate с immutable source, monotonic watchdog и ограничениями
0,6 м/с и 0,6 рад/с. Не поддерживаемые компоненты Twist отклоняются.
Собственная policy adapter ещё не реализована. Dev публикует только нули.
Входной Twist не содержит stamp: driver должен иметь независимый watchdog.
