# Исходники из neurohumanoid_ROS

Взяты из [neurohumanoid_ROS, c0a3d32](https://github.com/AlexArutiunian/neurohumanoid_ROS/tree/c0a3d32fcd38595a5931e0d4441bca9f2a404a74) под [лицензией MIT](g1_interfaces/LICENSE). Сборка и тесты работают без доступа к этому репозиторию.

- `g1_interfaces/` содержит оригинальные файлы пакета. Включены все определения, чтобы ROS генерировал тот же набор типов, что в общей системе.
- [test/mock_tracker.py](../test/mock_tracker.py) объединяет `g1_control/utils/priority.py` и класс из `g1_control/nodes/mock_tracker_node.py`. Импорты адаптированы для тестов, отдельная точка запуска исключена. Файл не устанавливается с сервером.

При изменении контракта обновите определения из одной ревизии для всех участников системы. Проверьте `./build.sh` и `./test/run.sh`.
