# MQB MFSW → PQ25 — прошивка адаптера

Прошивка LIN-адаптера для встановлення мультикерма VW MQB Evo (2020+, з кнопкою VIEW) на автомобілі платформи PQ25 (VW T5/T6 тощо).
STM32F103C8T6, Keil MDK 5.

Заснована на проєкті [mka1ugin/LIN_MFSW_Adapter](https://github.com/mka1ugin/LIN_MFSW_Adapter) (адаптер керма Skoda MQB для PQ46).

[English below](#english)

## Можливості

- Мультимедійні кнопки, керування меню панелі приладів, телефон, голосове керування
- Підсвітка керма з яскравістю від штатного BCM
- Емуляція діагностичних відповідей (кермо виглядає для BCM як штатне PQ)
- **Круїз-контроль**: кнопки SET / RES / + / − з керма MQB, кнопка O/I, Cancel
- Вхід клаксона

## Як працює круїз

Адаптер стоїть у розриві LIN між BCM та кермом. USART2 — сторона автомобіля (slave), USART1 — сторона керма (master).

- Кнопки круїзу MQB-керма адаптер читає кадром `0xCF`.
- На запит BCM `0x4C` (ID 0x0C) адаптер відповідає готовим кадром **GRA_Neu**.
- BCM T6 (7E0 937 090, режим шлюзу) пересилає ці 4 байти без змін у CAN **0x38A**.

Формат кадру:

| Байт | Вміст |
|---|---|
| 0 | контрольна сума = байт1 ^ байт2 ^ байт3 |
| 1 | біт0 Hauptschalter, біт1 Cancel, біт2 Down_kurz («−»), біт3 Up_kurz («+») |
| 2 | біт0 SET (Neu_Setzen), біт1 RES (Recall), біти2-3 Sender, біти4-7 лічильник 0…15 |
| 3 | `0x00` (Typ_Hauptschalt = 0, вимикач з фіксацією) |

`GRA_SENDER` у `software/Core/Src/main.c`:
- `1` (за замовчуванням) — SET, RES, «+», «−» окремі функції;
- `3` — «−» = SET/зменшити, «+» = RES/збільшити.

### Кнопка O/I (головний вимикач)

Кнопка дає +12 В, поки її тримають. Адаптер утримує +12 В на виході **PB1 (CRUISE_OUT)** і дублює стан у біті Hauptschalter, тому ЕБУ бачить однакові значення на дроті й у CAN (немає помилки E45).

| Дія | Результат |
|---|---|
| натискання, коли вимкнено | увімкнути |
| коротке натискання | Cancel (300 мс) |
| два коротких підряд (≤ 800 мс) | вимкнути |
| утримання ≥ 1 с | одразу Cancel, вимкнення — при відпусканні |

### Перевірено

VW T6 з BCM 7E0 937 090 + EDC16U1 070906016AJ (T5 AXD 2.5 TDI) на **штатній** прошивці ЕБУ. У шлюзі (BCM) адресу 13 (ACC) прибрано зі списку встановлених блоків.

Обмеження: задана швидкість круїзу не показується на панелі — EDC16 не надсилає повідомлення `0x56A` (ACC_GRA_Anzeige).

## Збирання

- Keil MDK 5, ARM Compiler 6, пакет `Keil.STM32F1xx_DFP.2.4.1`
- Відкрити `software/MDK-ARM/LIN_MFSW_ADAPTER.uvprojx`, Build, прошити через J-Link / ST-Link
- `DEBUG_STANDALONE` і `HW_BRINGUP_TEST` у `software/Core/Src/main.c` мають бути `0` для робочої збірки

## Висновки (піни)

| Пін | Призначення |
|---|---|
| USART1 | LIN до керма (master) |
| USART2 | LIN до BCM (slave) |
| PA11 / PA4 | SLP трансиверів LIN1 / LIN2 |
| PB10 | вхід кнопки O/I круїзу |
| PB1 | вихід +12 В головного вимикача (CRUISE_OUT) |
| PB11 | вхід клаксона |
| PC13 | світлодіод |

---

## English

Firmware for a LIN adapter that retrofits a VW MQB Evo multifunction steering wheel (2020+, with VIEW button) onto PQ25 vehicles (VW T5/T6 and others). STM32F103C8T6, Keil MDK 5. Based on [mka1ugin/LIN_MFSW_Adapter](https://github.com/mka1ugin/LIN_MFSW_Adapter).

**Features:** media/menu/phone/voice buttons, wheel backlight from the BCM, diagnostic emulation, cruise control (SET / RES / + / − / Cancel / O/I main switch), horn input.

**Cruise control.**
- The adapter reads the MQB cruise buttons via frame `0xCF`.
- It answers the BCM's `0x4C` header with a complete **GRA_Neu** frame: XOR checksum, rolling counter, Sender (`GRA_SENDER`), Typ = 0.
- The T6 BCM (7E0 937 090, gateway mode) forwards it unchanged to CAN **0x38A**, so a stock EDC16 accepts it.

**O/I button.**
- The +12 V main-switch line (PB1) and the CAN main bit are driven from the same state, so pin and CAN always agree (no E45).
- A long press sends Cancel immediately and switches off on release.

**Tested:** VW T6, BCM 7E0 937 090, EDC16U1 070906016AJ (stock software), ACC address 13 removed from the gateway list.

**Build:** Keil MDK 5 with ARM Compiler 6 and `Keil.STM32F1xx_DFP.2.4.1`; open `software/MDK-ARM/LIN_MFSW_ADAPTER.uvprojx`.
