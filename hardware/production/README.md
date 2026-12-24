# NADIR (Rampa PCB1) — výrobní soubory (export 2026-12-24)

Finální produkční verze desky rampy, export z EasyEDA Pro (deska `PCB1`, 4 vrstvy, 100 × 100 mm,
zelená maska, bílý potisk, HASL).

| Soubor | Obsah | K čemu |
|---|---|---|
| `Nadir_2026-12-24_Gerber.zip` | Gerbery + vrtání + test flying probe | výroba DPS |
| `Nadir_2026-12-24_BOM.xlsx` | kusovník, 55 řádků, čísla LCSC | osazení |
| `Nadir_2026-12-24_PickAndPlace.xlsx` | souřadnice a natočení součástek | osazení |
| `Nadir_2026-12-24_Netlist.enet` | netlist, 191 součástek | kontrola proti firmwaru |
| `Nadir_2026-12-24_EasyEDA-Pro.epro2` | schéma + PCB | úpravy v EasyEDA Pro |
| `Nadir_2026-12-24_3D.step.zip` | 3D model (rozbalený 51 MB) | mechanika, CAD |

![Horní strana](../../docs/img/nadir_top.jpg)
![Spodní strana](../../docs/img/nadir_bottom.jpg)

Rendery vznikly ze STEP modelu a z Gerberů (měď, maska, potisk). Pico 2 (`U7`) ve STEP exportu není,
proto jsou vidět jen jeho pady.

## ⚠ Chyba v potisku: J11 je na spodní straně popsaný „PYRO 1“

Prostřední konektor v řadě J9–J11 je **termistor**, ne pyro. Na horní straně je popsaný správně
(TEMP 1). **Rozbušku tam nezapojuj**: je na něm trvale 5 V přes 10 kΩ a rampa ho neodpálí.
Pyro 1–3 jsou jen velké svorky J5–J7.

| Konektor | síť v netlistu | potisk nahoře | potisk dole |
|---|---|---|---|
| J9 | `PRESSURE` | PRESSURE | PRESSURE |
| J11 | `THERM2` | TEMP 1 | **PYRO 1** (má být TEMP 1) |
| J10 | `THERM1` | TEMP 2 | TEMP 2 |

Pozor i na číslování: TEMP 1 na desce je `THERM2` v netlistu a naopak.

## Co bylo zkontrolováno

- Netlist je zapojením shodný s `hardware/RampaPCBnet.enet`, podle kterého je psaný firmware.
  Jediný rozdíl je typ bzučáku (YS-SBZ9650DYB05 místo MLT-9650).
- Polarita na potisku u XT60, J4–J7, J15 a pogo konektorů J3/J14 souhlasí s netlistem.

Měď v Gerberech (šířky cest, izolační mezery) v této kontrole **nebyla**.
