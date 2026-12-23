# GrblCore — ветка `Pibot` (PiBot FluidNC ESP32 GRBL CNC V4.96 Pro)

Ядро управления 4-осевым станком (X, Y, Z, A) и вакуумным захватом на базе **PiBot FluidNC ESP32 GRBL CNC V4.96 Pro** и внешних драйверов **DM542**.

Вся логика собрана в одном Python-пакете `grbl_core`: её одинаково импортируют:
- основная программа под управлением **компьютерным зрением (CV)**;
- лёгкая **GUI-панель** (`examples/cnc_gui.py`);
- безопасная **тестовая программа** (`examples/axis_selftest.py`);
- клавиатурный пульт (`examples/keyboard_jog.py`).

> [!IMPORTANT]
> **Ветка основана на последней версии ветки `fork`** (сохранена совместимость со схемой `common_cathode` и legacy-контроллером `grbl-Mega-5X` при `CONTROLLER = "grbl"`).

---

## 1. Архитектура

```text
  Программа компьютерного зрения / GUI (cnc_gui.py) / Самотест (axis_selftest.py)
        ↓  cnc.move_to(...) / cnc.home() / cnc.discover_limits() / cnc.get_snapshot()
  GrblCore  (grbl_core/core.py)
        ↓  USB Serial 115200 (обычно /dev/ttyUSB0 на Pi или COMx на Windows)
  PiBot FluidNC ESP32 GRBL CNC V4.96 Pro  (config.yaml на ESP32 flash)
        ↓  I2SO / STEP / DIR  (внешние драйверы DM542, общий катод)
  Шаговые моторы: X, Z, A + вертикальная ось Y (⚠ хрупкий вакуумный захват)
```

| Ось | Назначение | Единицы | Особенности |
|---|---|---|---|
| **X** | Горизонтальная ось, ШВП | мм | Обычный режим |
| **Y** | **Вертикальная ось (вакуумный захват)** | мм | **⚠ ХРУПКАЯ** — ограниченные подача и шаг, паркуется первой (`homing_cycle: 1`) |
| **Z** | Линейная ось, ШВП | мм | Обычный режим |
| **A** | Поворотный стол | град | `homing_cycle: 0` (по умолчанию без концевика) |

Помпа / вакуумный клапан — отдельный дискретный выход (`M64/M65 P0` или синхронизированный `M62/M63 P0`).

---

## 2. Что нового в ветке `Pibot`

1. **Переход на PiBot FluidNC ESP32 V4.96 Pro**:
   - В `grbl_core/machine_config.py` контроллер по умолчанию переведён на `CONTROLLER = "fluidnc"`, порт `/dev/ttyUSB0`, `RESET_SETTLE_S = 1.5`.
   - Парсинг статуса в `grbl_core/link.py` теперь читает пины концевиков/probe **`Pn:`**, баннер FluidNC (`Grbl 3.x [FluidNC ...]`), координаты **`[PRB:...]`** и многострочные ответы (`$I`, `$Config/Dump`, `$#`).
   - Генератор `grbl_core/fluidnc.py` собирает готовый `config.yaml` прямо из `machine_config.py` (единый источник правды). Готовый шаблон лежит в [`config/pibot_v496_pro_fluidnc.yaml`](config/pibot_v496_pro_fluidnc.yaml).
   - Обратная совместимость с Arduino Mega (`grbl-Mega-5X`) сохранена: достаточно `CNC_CONTROLLER=grbl` и `CNC_PORT=/dev/ttyACM0`.

2. **Самостоятельное определение положения и пределов** (`grbl_core/limits.py`):
   - **Homing (`cnc.home()`, `cnc.home_axis("X")`)** — поиск машинного нуля по концевикам или StallGuard (в FluidNC поддерживается через `config.yaml`). Вертикальная ось `Y` настроена на `homing_cycle: 1` (отходит вверх первой!).
   - **Автопоиск пределов (`cnc.discover_limits(...)`)** — два режима:
     - `method="switches"`: осторожный пошаговый поиск обеих границ по сигналам `Pn:` / `ALARM:1`/`ALARM:2` с автоматическим отходом (`pulloff_mm`);
     - `method="probe"`: поиск границ через `G38.3`.
   - **Ручная фиксация (`cnc.teach_limit(axis, "min" | "max")`)** — если датчиков пока нет или для бережной калибровки хрупкой оси `Y`.
   - **Сохранение в JSON (`machine_limits.json`)** — найденные пределы переживают перезапуск программы и сразу защищают команды `move_to()` / `move_rel()`.
   - **Защита хрупкой оси `Y`**: слепой автопоиск пределов по `Y` заблокирован без явного `allow_fragile=True` и всегда идёт на пониженной скорости и коротком окне.

3. **Безопасная тестовая программа** (`grbl_core/selftest.py`, `examples/axis_selftest.py`):
   - Прогоняет оси небольшим шагом туда-обратно, сверяет фактическую дельту `MPos` и ошибку возврата, формирует отчёт `PASS / FAIL / SKIP` (в том числе в JSON для стартовой диагностики CV-программы).
   - **Ось `Y` по умолчанию пропускается** (защита вакуумного захвата!). Для её осторожного прогона (по умолчанию `≤ 2 мм`, подача `≤ 180 мм/мин`, сначала вверх `Y+`) нужно явно передать `--include-y` или подтвердить через `--ask-fragile`.

4. **Небольшая GUI-панель** (`examples/cnc_gui.py`):
   - Построена на стандартном `tkinter` (никаких тяжёлых зависимостей, работает на Raspberry Pi и Windows).
   - Отображает состояние (`Idle` / `Jog` / `Hold` / `Alarm` / `Disconnected`), прошивку, концевики `Pn:`, флаги `Home / Позиция известна / Пределы`, таблицы координат `MPos` и `WPos`.
   - Удобные кнопки со стрелками для `X`, `Y`, `Z`, `A` в режимах **«Шаг»** и **«Удержание»**.
   - Отдельный жёлтый блок для **хрупкой оси `Y`** с галочкой **«Осторожно Y (≤2 мм, ≤240)»**.
   - Большая красная кнопка **СТОП (Пробел)**, разблокировка `$X`, помпа, `Homing ($H)`, обнуление `WPos`, `Запомнить MIN / MAX`, автопоиск пределов, кнопка **Самотест всех осей** и журнал событий.

5. **Готовность к работе как ядро компьютерного зрения**:
   - Потокобезопасный `cnc.get_snapshot()` (JSON-совместимый словарь для CV-пайплайна).
   - Безопасные синхронные перемещения `cnc.move_to({...})` и `cnc.move_rel({...})` с проверкой границ **до** отправки команды на контроллер.
   - Пример встраивания: [`examples/cv_integration_example.py`](examples/cv_integration_example.py).

---

## 3. Подключение PiBot V4.96 Pro и DM542

> [!WARNING]
> **Сверено с реальной платой `V49PBV496PRO` (FluidNC v3.9.9) и фото с обеих сторон:**
> 1. **Две жёлтые перемычки возле чёрного реле `JQC-3FF` (КРИТИЧНО!):**
>    - Верхняя **`+5V | SWVCC | VMOT`**: питание концевиков `SW_VCC` (**оставить `+5V ↔ SWVCC`**, 5 В).
>    - Нижняя **`+5V | VDD | 3V3` (`Driver Logic Signal level`)**: **для DM542 переставить на `+5V ↔ VDD` (5 В)!** С завода стояла на `3V3`.
> 2. **Внешние драйверы DM542 — левый ряд, 7 зелёных 4-контактных клеммников сверху вниз от USB-C:**
>    - **1-й зелёный (вплотную под USB-C, без чёрной панельки и конденсатора)** — **НЕ МОТОР!** Это SPI-разъём (`SDI-IN / SCK-IN / SDO-IN / PC-5V-IN`) — **оставить пустым!**
>    - **2-й зелёный (`Motor 1`, 1-й конденсатор `CK 100 50V`, `IS.0/2/1`)** → **X**
>    - **3-й зелёный (`Motor 2`, 2-й конденсатор, `IS.7/5/4`)** → **Y** ⚠ *(вертикальная ось, захват)*
>    - **4-й зелёный (`Motor 3`, 3-й конденсатор, `IS.8/10/9`)** → **Z**
>    - **5-й зелёный (`Motor 4`, 4-й конденсатор, `IS.15/13/12`)** → **A** *(поворотный стол)*
>    - **6-й зелёный (`Motor 5`, `IS.16/18/17`)** → **B** *(резерв — пустой)*
>    - **7-й зелёный (`Motor 6`, `IS.23/21/20`)** → **C** *(резерв — пустой)*
>    - Перемычки в чёрных панельках слотов `Motor 1..6` уже надеты (сигналы идут на зелёные клеммники).
>    - Точный порядок винтов на **каждом** клеммнике `Motor 1..6` сверху вниз (USB-C сверху слева): **`Gnd` | `Dir` | `Stp` | `EnA`**.
>    - Схема **общий катод**: `Gnd` → перемычкой на `PUL-` и `DIR-`, `Dir` → `DIR+`, `Stp` → `PUL+`, **`EnA` не подключать** (`ENA+`/`ENA-` оставить пустыми).
> 3. **Концевики и Probe — правый ряд, 7 бирюзовых разъёмов сверху вниз:**
>    - 1-й (4 контакта, у SD-карты): **`IO.2`** (Probe `gpio.2:low:pu`) | `Gnd` | `IO.26` *(не занимать — реле!)* | `Gnd`.
>    - 2-й (`io33`, 3 контакта): **X** (`IO.33 | Gnd | SW_VCC`).
>    - 3-й (`io32`, 3 контакта): **Y** (`IO.32 | Gnd | SW_VCC`).
>    - 4-й (`io35`, 3 контакта): **Z** (`IO.35 | Gnd | SW_VCC`).
>    - 5-й (`io34`, 3 контакта): **A** (`IO.34 | Gnd | SW_VCC`).
>    - 6-й (`io39`, 3 контакта): **B** (`IO.39 | Gnd | SW_VCC`).
>    - 7-й (`io36`, 3 контакта): **C** (`IO.36 | Gnd | SW_VCC`).
> 4. **Оранжевые клеммники снизу (слева направо):**
>    - 2-конт.: **`+ | Gnd` (`VMot-Driver`)** (для StepStick; при внешних DM542 не обязательно).
>    - 2-конт.: **`+ | Gnd` (`VMot 9-30VDC`)** (основное питание платы PiBot).
>    - 3-конт.: **`Io.4 (MOSFET) | VMot (2.5A Max) | Io.12 (MOSFET)`** (силовые выходы до 2.5 А).
>    - 3-конт.: **`NO | Common | NC`** (сухие контакты реле `JQC-3FF`, управляется `gpio.26`).
> 5. **Бортовое реле `JQC-3FF` (`gpio.26`)**: в нашем шаблоне [pibot_v496_pro_fluidnc.yaml](config/pibot_v496_pro_fluidnc.yaml) оно переведено в `user_outputs.digital0_pin: gpio.26` (`M64/M65 P0`). На заводском `Factory_Test_XYZABC` используйте `CNC_PUMP_MODE=relay` (`M3 S1` / `M5`).
> 6. Ток и микрошаг DM542 задаются DIP-переключателями на корпусе драйвера (`CURRENT_A`, `MICROSTEP` в `machine_config.py`).

### Загрузка `config.yaml` в FluidNC

1. При необходимости обновите числа в `grbl_core/machine_config.py`.
2. Проверьте расчёт:
   ```bash
   python3 -m grbl_core.machine_config
   ```
3. Сгенерируйте актуальный YAML:
   ```bash
   python3 examples/axis_selftest.py --simulate --export-yaml config/pibot_v496_pro_fluidnc.yaml
   ```
4. Откройте WebUI FluidNC (Wi-Fi точка доступа платы, обычно `http://192.168.0.1`) и загрузите файл как `config.yaml`, затем перезагрузите контроллер.

---

## 4. Установка и быстрый старт

```bash
pip install -r requirements.txt
```

На Raspberry Pi добавьте пользователя в группу `dialout` (нужно для `/dev/ttyUSB0`):
```bash
sudo usermod -aG dialout $USER
```

### Проверка без железа (симулятор)

```bash
# 1. Самотест всех осей (с осторожным прогоном Y)
python3 examples/axis_selftest.py --simulate --include-y --test-pump

# 2. GUI-панель в режиме симуляции
python3 examples/cnc_gui.py --simulate --auto-connect

# 3. Пример интеграции с компьютерным зрением
python3 examples/cv_integration_example.py

# 4. Внутренние тесты
python3 -m pytest -v
```

### Работа с реальной платой PiBot V4.96 Pro

```bash
# 1. Самотест X, Z, A (ось Y пока пропущена!)
python3 examples/axis_selftest.py --port /dev/ttyUSB0

# 2. Когда пространство под вакуумным захватом свободно — осторожный тест всех осей включая Y
python3 examples/axis_selftest.py --port /dev/ttyUSB0 --include-y --test-pump

# 3. GUI-панель оператора
python3 examples/cnc_gui.py --port /dev/ttyUSB0

# 4. Клавиатурный пульт
python3 examples/keyboard_jog.py --port /dev/ttyUSB0
```

---

## 5. Использование как ядро из программы компьютерного зрения

```python
from grbl_core import GrblCore

with GrblCore(port="/dev/ttyUSB0") as cnc:
    cnc.apply_machine()

    # Если установлены концевики / настроен StallGuard:
    cnc.home()

    # Иначе — после ручной или CV-привязки нуля:
    # cnc.set_zero()

    # Потокобезопасный снимок для CV-цикла:
    snap = cnc.get_snapshot()
    print(snap["state"], snap["mpos"], snap["pins"], snap["limits_known"])

    # Безопасные перемещения (проверка границ ДО отправки команды):
    cnc.move_to({"X": 45.0, "Z": 30.0}, feed=1200)
    cnc.move_to({"Y": 20.0}, feed=240)   # осторожно, вертикальная ось!
    cnc.set_pump(True)
    cnc.move_to({"Y": 80.0}, feed=240)
    cnc.move_rel({"X": 1.5, "Z": -0.8}, feed=600)
    cnc.set_pump(False)
```

---

## 6. Важное ограничение (честно о физике)

- **Без концевиков или датчиков положения** контроллер после отключения питания физически **не знает**, где именно остались каретки. Поэтому после перезапуска:
  - пределы из `machine_limits.json` загружаются (`limits_known=True`),
  - но флаг **`position_known`** честно остаётся **`False`**, пока не выполнен `home()` (`$H`) или ручная/CV привязка `set_zero()`.
- На FluidNC кинематика (`steps_per_mm`, `max_rate`, `acceleration`, пины и homing) хранится в `config.yaml` на флеш-памяти ESP32, а не в EEPROM `$100..$130`, поэтому `apply_machine()` на реальной плате FluidNC не перезаписывает `$100..$130` — используйте `cnc.export_fluidnc_yaml("config.yaml")`.

---

## 7. Структура репозитория

```text
grbl_core/
  __init__.py          — публичный импорт ядра
  machine_config.py    — единый конфиг станка (PiBot, оси, хрупкая Y, env-переопределения)
  profile.py           — распиновка PiBot V4.96 Pro / Mega, таблица DIP DM542, класс Axis
  link.py              — serial-протокол FluidNC/GRBL, парсер Pn:/PRB, симулятор SimSerial
  fluidnc.py           — генератор config.yaml для FluidNC
  limits.py            — поиск пределов (switches/probe), JSON-хранилище границ
  selftest.py          — безопасный самотест всех осей (защита оси Y)
  core.py              — фасад GrblCore (jog, move_to/rel, home, limits, selftest, snapshot)
config/
  pibot_v496_pro_fluidnc.yaml — автосгенерированный шаблон для FluidNC WebUI
examples/
  cnc_gui.py                  — Tkinter GUI (координаты, состояние, стрелки, калибровка)
  axis_selftest.py            — CLI-программа безопасного прогона по всем осям
  keyboard_jog.py             — ручной клавиатурный пульт
  cv_integration_example.py   — минимальный пример интеграции с компьютерным зрением
tests/
  test_core.py                — базовые тесты ядра (из fork)
  test_pibot_fluidnc.py       — тесты FluidNC, пределов, самотеста, хрупкой Y, YAML и GUI
```
