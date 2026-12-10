# MQB MFSW → PQ25 — адаптер мультикерма

LIN-адаптер для встановлення мультикерма VW MQB Evo (2020+, з кнопкою VIEW) на автомобілі платформи PQ25 (VW T5/T6 тощо).
STM32F103C8T6, прошивка — Keil MDK 5, плата — версія V1.1.

Заснований на проєкті [mka1ugin/LIN_MFSW_Adapter](https://github.com/mka1ugin/LIN_MFSW_Adapter) (адаптер керма Skoda MQB для PQ46).

![Плата адаптера](hardware/PCB.png)

[English below](#english)

## Структура репозиторію

| Папка | Вміст |
|---|---|
| `software/` | прошивка (проєкт Keil, CubeMX, вихідні коди) |
| `hardware/` | схема, Gerber, BOM, інтерактивний BOM, зображення плати |

## Можливості

- Мультимедійні кнопки, керування меню панелі приладів, телефон, голосове керування
- Підсвітка керма з яскравістю від штатного BCM
- Емуляція діагностичних відповідей (кермо виглядає для BCM як штатне PQ)
- **Круїз-контроль**: кнопки SET / RES / + / − з керма MQB, кнопка O/I, скасування (Cancel)
- Вхід клаксона

## Як працює круїз

Адаптер стоїть у розриві LIN між BCM та кермом:

- `LIN_SW` — шина керма, адаптер на ній ведучий (master);
- `LIN_CAR` — шина BCM, адаптер на ній ведений (slave).

Кнопки круїзу MQB-керма адаптер зчитує кадром `0xCF`. На запит BCM `0x4C` (ID 0x0C) адаптер відповідає готовим кадром GRA_Neu. BCM T6 (7E0 937 090), що працює як шлюз, транслює цей кадр без змін у CAN-шину приводу як повідомлення **0x38A**, і ECU приймає його як штатне.

### Формат кадру (4 байти)

| Байт | Біти | Сигнал | Значення |
|:---:|:---:|---|---|
| 0 | 0–7 | Контрольна сума | XOR байтів 1, 2 і 3 |
| 1 | 0 | Головний вимикач | 1 — круїз увімкнено |
| 1 | 1 | Скасування (Cancel) | 1 — натиснуто |
| 1 | 2 | «−» | 1 — зменшити швидкість |
| 1 | 3 | «+» | 1 — збільшити швидкість |
| 1 | 4–7 | — | 0 |
| 2 | 0 | SET | 1 — запам'ятати поточну швидкість |
| 2 | 1 | RES | 1 — відновити збережену швидкість |
| 2 | 2–3 | Тип джерела (Sender) | значення `GRA_SENDER`, див. нижче |
| 2 | 4–7 | Лічильник | 0…15, +1 у кожному кадрі |
| 3 | 0–7 | Тип вимикача, помилки | `0x00` — вимикач з фіксацією, помилок немає |

Контрольну суму й лічильник адаптер рахує сам для кожного кадру. Без них ECU не приймає кадр.

Поведінку кнопок задає `GRA_SENDER` у `software/Core/Src/main.c`:

- `1` (за замовчуванням) — кожна кнопка має свою функцію: SET запам'ятовує швидкість, RES відновлює, «+» і «−» змінюють її;
- `3` — кнопки працюють парами: «−» і SET — запам'ятати / зменшити, «+» і RES — відновити / збільшити.

### Кнопка O/I (головний вимикач)

Кнопка подає +12 В на вхід `IO_SW`, поки її тримають. Адаптер утримує +12 В на виході `IO_CAR` і дублює цей стан у біті головного вимикача, тому ECU завжди бачить однакові значення на дроті й у CAN (немає помилки E45).

| Дія | Результат |
|---|---|
| натискання, коли круїз вимкнено | увімкнути |
| коротке натискання | скасування (300 мс) |
| два коротких натискання підряд (до 800 мс) | вимкнути |
| утримання 1 с і довше | одразу скасування, вимкнення — після відпускання |

### Перевірено

VW T6 з BCM 7E0 937 090 і ECU EDC16U1 070906016AJ (T5 AXD 2.5 TDI) на **штатній** прошивці ECU.

### Обмеження

ECU EDC16U1 (070906016AJ), на якому проводилось тестування, не вміє надсилати повідомлення `0x56A`, з якого панель приладів бере задану швидкість. Тому задана швидкість круїзу на панелі не відображається.

## Збирання та прошивка

- Keil MDK 5, ARM Compiler 6, пакет `Keil.STM32F1xx_DFP.2.4.1`
- Відкрити `software/MDK-ARM/LIN_MFSW_ADAPTER.uvprojx` і зібрати (Build)
- Прошити через J-Link або ST-Link: контакти SWD на платі підписані `3V3`, `IO`, `CLK`, `GND`
- `DEBUG_STANDALONE` і `HW_BRINGUP_TEST` у `software/Core/Src/main.c` мають бути `0` для робочої збірки

## Підключення

Роз'єм CN1, підписи як на платі:

| Контакт | Підпис | Призначення |
|:---:|---|---|
| 9 | `HORN_IN` | вхід клаксона |
| 8 | `IO_CAR` | вихід +12 В головного вимикача круїзу (до BCM і ECU) |
| 7 | `12V_CAR` | живлення +12 В від автомобіля |
| 6 | `LIN_CAR` | LIN-шина BCM |
| 5 | `GND_CAR` | маса автомобіля |
| 4 | `IO_SW` | кнопка O/I круїзу з керма (+12 В при натисканні) |
| 3 | `12V_SW` | живлення керма +12 В |
| 2 | `LIN_SW` | LIN-шина керма |
| 1 | `GND_SW` | маса керма |

---

## English

LIN adapter that retrofits a VW MQB Evo multifunction steering wheel (2020+, with VIEW button) onto PQ25 vehicles (VW T5/T6 and others). STM32F103C8T6, Keil MDK 5, board V1.1. Based on [mka1ugin/LIN_MFSW_Adapter](https://github.com/mka1ugin/LIN_MFSW_Adapter).

- `software/` — firmware (Keil project, CubeMX, sources)
- `hardware/` — schematic, Gerbers, BOM, interactive BOM, board render

**Features:** media/menu/phone/voice buttons, wheel backlight from the BCM, diagnostic emulation, cruise control (SET / RES / + / − / Cancel / O/I main switch), horn input.

**Cruise control.**
- The adapter reads the MQB cruise buttons via frame `0xCF` on `LIN_SW`.
- It answers the BCM's `0x4C` request on `LIN_CAR` with a complete GRA_Neu frame:
  - byte 0: XOR checksum of bytes 1–3;
  - byte 1: main switch, cancel, «−», «+»;
  - byte 2: SET, RES, sender type (`GRA_SENDER`), rolling counter 0…15;
  - byte 3: `0x00`.
- The T6 BCM (7E0 937 090), acting as gateway, forwards it unchanged to the powertrain CAN as **0x38A**. A stock ECU accepts it.

**O/I button.**
- `IO_SW` is the +12 V button input; `IO_CAR` is the latched +12 V main-switch output to the BCM and ECU.
- The output and the main-switch bit come from the same state, so the ECU never sees a mismatch (no E45).
- A long press cancels at once and switches off on release.

**Tested:** VW T6, BCM 7E0 937 090, ECU EDC16U1 070906016AJ on stock software.

**Limitation:** the tested EDC16U1 (070906016AJ) cannot send message `0x56A`, which the instrument cluster uses to show the set speed. So the cluster does not display it.

**Build:** Keil MDK 5 with ARM Compiler 6 and `Keil.STM32F1xx_DFP.2.4.1`; open `software/MDK-ARM/LIN_MFSW_ADAPTER.uvprojx`. SWD pads on the board: `3V3`, `IO`, `CLK`, `GND`.

**Connector CN1 (labels as on the board):** 9 `HORN_IN`, 8 `IO_CAR`, 7 `12V_CAR`, 6 `LIN_CAR`, 5 `GND_CAR`, 4 `IO_SW`, 3 `12V_SW`, 2 `LIN_SW`, 1 `GND_SW`.
