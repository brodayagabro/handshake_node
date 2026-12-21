# handshake_node

Один принятый запрос `handshake` запускает один цикл Stage 3 с возвратом в исходную позу. Цель фиксирована в [stage3/run.py](stage3/run.py) как `DEFAULT_TARGET = (0.446, -0.048, 0.089)`. Это центр ладони виртуального партнёра относительно таза G1, в метрах по осям вперёд, влево и вверх. Камера и CV не нужны. Модель определяет контакт по геометрии MuJoCo. Наличие человека и физический контакт с ним она не проверяет.

## Автономный запуск G1 без LocoTracker

Параметр `standalone:=true` выбирается при запуске сервера. По умолчанию он выключен. Без трекера никто не проверяет завершение ходьбы и поворота ногами. Перед запуском убедитесь, что G1 устойчив и неподвижен, другие контроллеры движения остановлены, рядом есть страховка, свободная зона и независимая аварийная остановка. Сервер не опрашивает пульт.

Сервер на keks и клиент на ПК используют **домен ROS 2 `42`** и Cyclone DDS. Unitree SDK работает с приводами в **домене DDS `0`**, заданном в [stage3/run.py](stage3/run.py). Такое разделение позволяет избежать повторного создания домена `0`, когда ROS 2 и SDK используют одну библиотеку Cyclone DDS.

### Сервер на роботе keks

После смены домена остановите прежний сервер через Ctrl+C и дождитесь завершения процесса. В терминале робота выполните команды ниже. Для проверки в MuJoCo задайте `dry_run:=true`.

```bash
cd ~/deploy/handshake_node
source env.sh
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run handshake_node arm_control --ros-args -p standalone:=true -p dry_run:=false
```

### Клиент на ПК

В терминале WSL укажите путь к своей копии проекта. Если запускаете клиент на самом роботе, используйте `cd ~/deploy/handshake_node`. Выполните блок в каждом новом терминале клиента.

```bash
cd ~/g1/handshake_node
source env.sh
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=0
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 action info /arm_control/execute_motion
ros2 param get /handshake_node dry_run
```

Проверьте, что виден ровно один сервер `/handshake_node`. Команды выше не запускают движение. **При `dry_run=false` следующая команда запускает реальное движение G1.**

```bash
RID="handshake-$(date +%s)"
ros2 action send_goal /arm_control/execute_motion g1_interfaces/action/ExecuteMotion \
  "{motion_name: handshake, reservation_id: '$RID'}" --feedback
```

Один запрос заменяет Enter из `g1_stage3_enter`. Поле `reservation_id` остаётся непустым для совместимости с клиентом. В автономном режиме это метка запроса. Вызовов захвата и освобождения резерва нет. Сервер проверяет, доступен ли сервис трекера. Если при `dry_run=false` обнаружен активный `ReserveArm` или `mock_tracker`, автономное движение отклоняется. Проверки LowState и чужих команд в `rt/arm_sdk` работают в обоих режимах.


## Развёртывание

Инструкция рассчитана на **Ubuntu 22.04 x86_64, Bash, ROS 2 Humble и Python 3.10**. Подходит для WSL 2. В примерах проект лежит в `~/handshake_node`. Если вы уже работаете из другой папки, используйте её путь. Для готовой установки переходите к [запуску без робота](#проверка-без-робота).

| Что нужно | Откуда берётся |
|---|---|
| ROS 2, `ros2`, `rclpy`, `colcon` | Системные пакеты Ubuntu и ROS. Сборка и CLI используют системный Python |
| PyTorch CPU, MuJoCo, Gymnasium, NumPy, Python-библиотека Cyclone DDS | [requirements.txt](requirements.txt) и окружение `.venv` для сервера |
| Типы `ExecuteMotion` и `ReserveArm` | [vendor/g1_interfaces](vendor/g1_interfaces). Скрипт [build.sh](build.sh) генерирует их при сборке |
| Модель Stage 3, сцены, сетки и Unitree SDK2 Python | Уже в [stage3](stage3), включая библиотеки CRC для x86_64 и aarch64 |
| Тестовый трекер | [test/mock_tracker.py](test/mock_tracker.py). Используется только в тестах |

Для сборки, тестов и автономного режима хватает этого репозитория. Подключать `neurohumanoid_ROS` отдельно не требуется. Настоящий LocoTracker нужен только для совместного управления с трекером.

### 1. Установите системные пакеты

На свежей Ubuntu 22.04 установите обновления системы, включая `systemd` и `udev`, и используйте локаль UTF-8. Это рекомендации из [инструкции ROS 2 Humble для Ubuntu](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html). Если ROS 2 уже установлен из deb-пакетов, пропустите подключение репозитория.

<details>
<summary>Подключение репозитория ROS 2 на чистой Ubuntu 22.04 (Jammy)</summary>

Версия и контрольная сумма пакета взяты из [релиза ros2-apt-source 1.3.0](https://github.com/ros-infrastructure/ros-apt-source/releases/tag/1.3.0).

```bash
sudo apt update
sudo apt install curl software-properties-common
sudo add-apt-repository universe
(
  set -e
  cd "$(mktemp -d)"
  curl -fsSL -o ros2-apt-source.deb \
    https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.3.0/ros2-apt-source_1.3.0.jammy_all.deb
  echo '110b9a462d55252decb8b7c816f61c2ba0d9890ce5fb93ac504e97cae5860d76  ros2-apt-source.deb' | sha256sum -c -
  sudo dpkg -i ros2-apt-source.deb
)
```

</details>

Установите инструменты сборки, базовый набор ROS и генераторы интерфейсов.

```bash
sudo apt update
sudo apt install git build-essential cmake python3-dev python3-venv python3-setuptools libgl1 \
  ros-humble-ros-base ros-dev-tools python3-colcon-common-extensions \
  ros-humble-ament-cmake ros-humble-rosidl-default-generators \
  ros-humble-sensor-msgs ros-humble-std-srvs ros-humble-rmw-cyclonedds-cpp
source /opt/ros/humble/setup.bash
echo "$ROS_DISTRO"
```

Ожидается `humble`. В WSL выполняйте все команды в Ubuntu. Для первой проверки камера, G1, CUDA и графический интерфейс не нужны.

### 2. Подготовьте Python для сервера

Если каталог проекта уже есть, пропустите распаковку. Для новой установки выберите один вариант.

- Из архива с текущей версией проекта выполните `tar -xzf handshake_node-deploy.tar.gz -C ~` в папке с архивом. Папка `~/handshake_node` должна быть свободна.
- Из Git выполните `git clone https://github.com/brodayagabro/handshake_node.git ~/handshake_node` для версии, содержащей `build.sh` и `vendor/g1_interfaces/`.

В чистом терминале Bash выполните следующие команды. Виртуальное окружение активировать не нужно. Если машина использует ARM64, сначала прочитайте [раздел про Cyclone DDS](#cyclone-dds-и-arm64).

```bash
cd ~/handshake_node
/usr/bin/python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install --no-deps torch==2.2.2 --index-url https://download.pytorch.org/whl/cpu
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m pip check
```

Команда с `--no-deps` загружает только [CPU-сборку PyTorch](https://pytorch.org/get-started/previous-versions/#v222). Затем `pip` устанавливает её зависимости и остальные библиотеки из PyPI. Дождитесь `No broken requirements found.`

Если у вас уже есть подготовленный Python 3.10 с этими библиотеками, можно пропустить создание `.venv`. Перед `source env.sh` укажите путь к интерпретатору в `HANDSHAKE_PYTHON`.

### 3. Соберите ROS-пакеты и проверьте установку

```bash
cd ~/handshake_node
./build.sh
source env.sh
echo "$HANDSHAKE_PYTHON"
ros2 pkg prefix g1_interfaces
ros2 pkg executables handshake_node
./test/run.sh
```

Сборка сначала генерирует `g1_interfaces`, затем устанавливает `handshake_node`. Ожидается `2 packages finished`. Для новой установки команды покажут путь к `.venv/bin/python`, каталог `install/g1_interfaces` и строку `handshake_node arm_control`.

Тесты запускают MuJoCo и локальные ROS-клиенты в домене 89 с отдельными именами action и сервисов. Исполнитель команд G1 в модульных тестах подменён. В конце успешного прогона есть строка `OK: standalone, regular ID, no ReserveArm server`.

**При следующем запуске** откройте нужный каталог и выполните `source env.sh` в каждом терминале. После изменения исходников или модели повторите `./build.sh`, затем `source env.sh` и перезапустите сервер. При переносе на другую машину заново создайте `.venv` и пересоберите пакеты. Каталоги `build/`, `install/`, `log/` и `.venv/` переносить не нужно.

## Проверка без робота

Для локальной симуляции используйте два терминала на одной машине и домен `89`, как в [test/run.sh](test/run.sh). Запустите сервер в первом терминале.

```bash
cd ~/handshake_node
source env.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89
ros2 run handshake_node arm_control --ros-args -p dry_run:=true
```

Во втором терминале отправьте цель.

```bash
cd ~/handshake_node
source env.sh
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=89
ros2 action send_goal /arm_control/execute_motion g1_interfaces/action/ExecuteMotion \
  "{motion_name: handshake, reservation_id: simulation}" --feedback
```

Для этой пары `dry_run=true` и `reservation_id=simulation` трекер не нужен. Виртуальная рука движется в MuJoCo по командам той же нейросети. Каналы Unitree не открываются. Ожидаемые фазы — `ramp → approach → hold → return → home_hold → release → done`, результат — `SUCCEEDED` и `simulated`. Удержание длится 2 с. После завершения сервер готов к следующей цели.

Ctrl+C в клиенте запрашивает отмену. В фазе `ramp` контроллер плавно уменьшает вес. Во время подхода или удержания он сначала возвращает руку. Уже начавшийся возврат продолжается. Результат `CANCELED` приходит после завершения цикла. Ctrl+C в терминале сервера запускает штатное завершение ноды.

## Дополнительные настройки

[env.sh](env.sh) подключает ROS Humble и локальную сборку. Скрипт не запускает движение. Пути к библиотекам и рабочим каталогам задайте до `source env.sh`. Настройки ROS задайте до запуска сервера и клиента.

| Переменная | Когда задавать |
|---|---|
| `HANDSHAKE_PYTHON` | Чтобы выбрать другой интерпретатор сервера. По умолчанию сначала проверяется `.venv/bin/python`, затем `~/miniconda3/envs/g1_arm_control/bin/python`, затем `/usr/bin/python3`. После смены окружения выполните `unset HANDSHAKE_PYTHON` и снова `source env.sh` |
| `NEUROHUMANOID_WS` | Если нужен уже собранный внешний workspace. Например, `export NEUROHUMANOID_WS="$HOME/neurohumanoid_ROS"`. Его пакеты получат приоритет. Проверьте `ros2 pkg prefix g1_interfaces` и совпадение типов с клиентом |
| `CYCLONEDDS_HOME` | Путь к отдельной установке Cyclone DDS с `include/` и `lib/`. Сохраняется поддержка старого расположения `../cyclonedds/install` |
| `ROS_DOMAIN_ID` | `42` на роботе и ПК, включая подключённые MainLogic и LocoTracker. Для локальных тестов используйте `89`. Домен Unitree SDK остаётся `0` |
| `ROS_LOCALHOST_ONLY` | `0` на обеих машинах для связи по сети. Для локальных тестов на одной машине используйте `1` |
| `RMW_IMPLEMENTATION` | Для связи ПК с keks задайте `rmw_cyclonedds_cpp` на обеих сторонах. После изменения перезапустите ноды. Если CLI использует прежний RMW, в выбранном домене выполните `ros2 daemon stop`, затем `ros2 daemon start` |

### Cyclone DDS и ARM64

На Linux x86_64 в проверенной конфигурации [готовый пакет cyclonedds 0.10.2](https://pypi.org/project/cyclonedds/0.10.2/) уже содержит нативную библиотеку. Если `pip` собирает пакет из исходников и пишет `Could not locate cyclonedds`, установите [Cyclone DDS 0.10.5](https://github.com/eclipse-cyclonedds/cyclonedds/tree/0.10.5) отдельно. Этот вариант пригодится на ARM64. На самом G1 он не проверялся.

```bash
cd ~/handshake_node
git clone --branch 0.10.5 --depth 1 https://github.com/eclipse-cyclonedds/cyclonedds.git ../cyclonedds
export CYCLONEDDS_HOME="$(cd ../cyclonedds && pwd)/install"
cmake -S ../cyclonedds -B ../cyclonedds/build \
  -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$CYCLONEDDS_HOME"
cmake --build ../cyclonedds/build --target install --parallel 2
```

При наличии готовой установки задайте только `CYCLONEDDS_HOME`. На ARM64 в шаге 2 пропустите строку с `--index-url`, чтобы установить [PyTorch для aarch64](https://pypi.org/project/torch/2.2.2/) через `requirements.txt`. Сборка ROS остаётся прежней.

### Если что-то пошло не так

| Симптом | Что проверить |
|---|---|
| `Unable to locate package ros-humble-ros-base` | Репозиторий ROS 2 для Ubuntu 22.04 подключён и выполнен `sudo apt update` |
| `No module named g1_interfaces` | Выполните `./build.sh` из корня и `source env.sh` в текущем терминале. Сборка только `handshake_node` пропускает вложенный пакет интерфейсов |
| `No module named rclpy` или `torch` | После `source env.sh` проверьте `"$HANDSHAKE_PYTHON" -c 'import rclpy, torch'`. Интерпретатор должен быть Python 3.10 |
| `Waiting for an action server` | Дождитесь `Ready`. Для связи с keks проверьте `ROS_DOMAIN_ID=42` и `ROS_LOCALHOST_ONLY=0` на обеих машинах. Команда `ros2 action info /arm_control/execute_motion` должна показать один сервер |
| `[ChannelFactory] create domain error` | Проверьте, что сервер перезапущен с `ROS_DOMAIN_ID=42`, а Unitree SDK использует домен `0`. Проверьте наличие интерфейса `eth0` на G1 командой `ip -br -4 addr show eth0` |
| `ReserveArm service unavailable` | Цель дошла до сервера. Для работы без трекера выберите `standalone:=true` при запуске сервера. Для совместной работы проверьте, что трекер предоставляет `/loco/reserve_arm` |
| `Нет данных rt/lowstate на eth0` | Проверьте интерфейс `eth0` и связь с G1. Прекратите повторные запросы движения до восстановления телеметрии |

## Контракт и подключение к neurohumanoid_ROS

- Сервер `/arm_control/execute_motion` использует `g1_interfaces/action/ExecuteMotion`. Одновременно на этом имени должен работать только один сервер. При запуске общего bringup отключите стандартный ArmControl через `arm:=false`.
- Принимается только `motion_name=handshake` с непустым `reservation_id`. Параллельная цель отклоняется. При `standalone=false` все идентификаторы кроме специального тестового требуют подтверждения `/loco/reserve_arm` с тем же ID, включая режим с тестовым трекером. Ожидание ответа ограничено 4 с.
- В режиме с трекером резерв принадлежит вызывающей стороне. Она запрашивает его до action и снимает через `ReserveArm(acquire=false)` с тем же ID после подтверждения окончания. При прямом вызове с обычным ID сервер тоже может получить резерв. Снять его должен клиент. При `unconfirmed` проверьте состояние робота и резерва до повторной команды.
- `dry_run` по умолчанию включён и задаётся только при запуске. Режим `dry_run=false` управляет G1. При `standalone=false` ему требуется настоящий трекер. Идентификатор `simulation` в нём запрещён. Не запускайте с MockTracker, другим владельцем Arm SDK или параллельным интерактивным контроллером. Нужны страховка, свободная зона и независимая аварийная остановка. Сервер не опрашивает пульт.
- В режиме G1 сохранены интерфейс `eth0`, домен Unitree DDS 0, чтение `rt/lowstate`, контроль стороннего писателя и команды `rt/arm_sdk` для рук и пояса с периодом 20 мс. Параметр `ROS_DOMAIN_ID` меняет только домен ROS 2. Статус `completed` означает, что цикл завершился и отправлен нулевой вес. Это не подтверждает физическую остановку от прошивки.
- Существующий MainLogic маршрутизирует только `wave_hand`. Для интеграции потребуется добавить маршрут `handshake`, обработать `completed` и увеличить таймаут ожидания результата с 15 с, например до 30 с. Полный цикл при позднем контакте занимает около 19,5 с плюс подготовка. Этот проект не меняет MainLogic.
