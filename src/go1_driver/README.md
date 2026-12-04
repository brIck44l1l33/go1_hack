# go1_driver

Реализован только абстрактный Python-контракт FreeDogBackend.
Ни одного hardware executable и соединения с роботом пока нет.
Нужно реализовать узел и SDK-specific adapter, stock/custom взаимное исключение,
один hardware owner, чтение состояния, проверку возраста и обязательную защиту форка.
Если форк C++ без bindings — реализовать backend/узел на C++ без изменения топиков.
