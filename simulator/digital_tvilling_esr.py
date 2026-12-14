#!/usr/bin/env python3
"""
===============================================================================
Filnavn:  digital_tvilling_esr.py
Formaal:  Interaktiv Digital Tvilling & Fysik-Simulator for Arduino Uno /
          ATmega328P Puls-ESR Meter (Bob Parker Klon - Revision 3.0)
Standard: SPEC-ESR-AVR-001 (100 % 1:1 overensstemmelse med pulse_esr_meter.ino)
Miljoe:   Python 3.10+ og PySide6 (ingen yderligere eksterne afhaengigheder)

===============================================================================
ARKITEKTUR- OG DESIGNGENNEMGANG ("FORSTAA ALT")
===============================================================================
Denne applikation emulerer hele ESR-metrets fysiske analogkredsloeb og hele
ATmega328P-firmwaren fra pulse_esr_meter.ino side om side i realtid:

1. ANALOG KREDSLOEBSMODEL (AnalogHardwareModel):
   - 9 V batteri (0,0 - 9,6 V) eller USB-stroem (VIN = 0,0 V, AVCC = 5,0 V).
   - 10 kOhm / 10 kOhm spaendingsdeler (R10/R11) til analog indgang A1
     (HW-PWR-004, SW-DSP-005).
   - NCP1117 5,0 V regulator-dropout under ~6,5 V, som paavirker baade
     pulsstroem og ADC-reference (HW-PWR-003).
   - High-side stroempulsgenerator Q1 (BC557B, V_CE(sat) ~ 0,20 V), R3 (82 Ohm)
     og tilbageloebsdiode D4 (1N4007, V_F ~ 0,70 V), der leverer ~50 mA
     gennem Node_Beskyttelse (HW-PG-001..004).
   - Beskyttelsesdioder D1/D2 (1N5408, antiparallel klipning ved ~0,88 V) og
     nulstillende PTC-sikring (~1,80 Ohm) + prober (~0,15 Ohm), som skaber en
     realistisk raa zeroOffset paa ~180-210 ADC-trin (HW-PRT-001..003).
   - Aktiv afladning via Q2 (2N7000) og R7 (100 Ohm / 1 W) i 1000 us foer
     hver maaling (HW-DIS-001..003, SW-TIM-001).
   - Rail-to-rail forstaerker U1 (MCP6002, Gain = 1 + 20k/1k = 21x) og
     peak-detektor D3 (1N4148) + C1 (10 nF) med 10-bit ADC-kvantisering
     [0..1023], hvid Gaussisk stoej samt tilfaeldige/injicerede spikes
     (HW-AFE-001..006).
   - Eksakt fysisk modellering af opladningseffekten paa smaa kondensatorer:
         delta_V_C = (I_puls * 3,50 us) / C
     som for 1 uF giver +3,50 Ohm ekstra tilsyneladende ESR (SPEC afsnit 1.2).

2. 1:1 FIRMWARE-EMULATOR (AvrFirmwareEmulator):
   - Replikerer praecist pulse_esr_meter.ino: direkte register-sekvens (PD6/PD3
     1000 us afladning, 10 us settling, noInterrupts() + 56x NOP = 3,50 us paa
     PD2), 3-trins DSP-kaede (Trimmed Mean med 25 %/25 % trim, EMA med
     alpha = 0,35 og spring-bypass > 2,0 Ohm, doedbaand 0,015 Ohm), SW1 kort/
     langt tryk (< 2,5 s / >= 2,5 s), EEPROM-lagring (esr_eeprom.json med
     magic = 0x42 paa adresse 0 og float paa adresse 4) samt buzzer-baand.

3. GRAFISK BRUGERGRENSEFLADE I PYSIDE6:
   - Virtuelt 128x64 OLED-display tegnet med QPainter i 1:1 logiske pixels
     (med indbygget 5x7 ASCII bitmap-font svarende til Adafruit_GFX).
   - Real-time QPainter tidsdomaene-oscilloskop (PD6/PD3, PD2, V_Node, V_C1).
   - Interaktiv testobjekt-vaelger (DUT), 9V/USB-styring, stoejinjektor,
     SW1-trykknap (understoetter baade fysisk hold og hurtig-knapper) samt
     visuel buzzer-frekvensindikator.

Opstart:
    pip install PySide6
    python digital_tvilling_esr.py
===============================================================================
"""

from __future__ import annotations  # Tillader moderne type-annotationer i Python 3.10+

import json                         # Ikke-flygtig lagring af simuleret ATmega328P EEPROM (SW-CAL-004/005)
import math                         # Matematiske funktioner (exp, isnan, fabs) til kredsloebs- og DSP-model
import random                       # Generering af realistisk hvid ADC-stoej og transiente spikes
import sys                          # Adgang til kommandolinjeargumenter og exit-kode for QApplication
import time                         # Hoejoploeselig monotonisk tid til SW1 trykvarighed og opstartstimer
from dataclasses import dataclass, field  # Strukturerede dataklasser til DUT, maale-frames og konfiguration
from pathlib import Path            # Plattformsuafhaengig stihaandtering til lokal JSON-EEPROM fil
from typing import Dict, List, Optional, Tuple  # Eksplicitte typer for fuld laesbarhed

from PySide6.QtCore import Qt, QRect, QRectF, QTimer, Signal  # Qt kernetimere, geometri og signaler
from PySide6.QtGui import (         # Qt tegneklasser til OLED-framebuffer og oscilloskop
    QColor,                         # Farvedefinitioner til skarp laboratorie-visualisering
    QFont,                          # Monospace- og UI-skrifttyper til maalevaerdier og akser
    QImage,                         # 128x64 logisk pixelbuffer til det virtuelle SSD1306 OLED-display
    QPainter,                       # 2D vektorgrafik-motor til OLED, oscilloskop og buzzer-indikator
    QPainterPath,                   # Kurvebaner til praecise oscilloskop-signaler
    QPen,                           # Linjestilarter til kurver, gitter og rammer
)
from PySide6.QtWidgets import (     # Standard PySide6 layout- og kontrol-widgets
    QApplication,                   # Hovedinstans for Qt event-loop
    QCheckBox,                      # Afkrydsningsfelter til USB-stroem og ekstra stoej
    QComboBox,                      # Valgboks til hurtige DUT-presets (OL, Kort, 4.70R, kondensatorer)
    QDoubleSpinBox,                 # Praecis talindtastning for ESR og kapacitans
    QFrame,                         # Visuelle adskillere og kortpaneler
    QGridLayout,                    # Gitter-layout til maaleinstrumenter og noegletal
    QGroupBox,                      # Grupperede kontrolpaneler for overskuelig brugerflade
    QHBoxLayout,                    # Vandret boks-layout
    QLabel,                         # Tekstetiketter og live telemetri-tal
    QMainWindow,                    # Applikationens hovedvindue
    QPushButton,                    # Interaktive knapper (SW1, stoej-puls, nulstil EEPROM)
    QSlider,                        # Skyder til 9 V batterispaending, ESR og kapacitans
    QVBoxLayout,                    # Lodret boks-layout
    QWidget,                        # Basis-widget til brugerdefinerede QPainter-komponenter
)


# =============================================================================
# KONSTANTER FRA KRAVSPECIFIKATIONEN (SPEC-ESR-AVR-001 — 1:1 MED FIRMWARE)
# =============================================================================
PULSE_WIDTH_US: float = 3.50          # Eksakt 56 NOP * 62,5 ns = 3,50 us pulsbredde (SW-TIM-003)
DISCHARGE_TIME_US: float = 1000.0     # 1000 us (1,0 ms) aktiv afladning af DUT og C1 (SW-TIM-001)
SETTLING_TIME_US: float = 10.0        # 10 us hviletid efter Q2 lukkes foer pulsen starter (SW-TIM-002)

SAMPLES_NORMAL: int = 32              # Antal pulser pr. normal maaling (SW-DSP-001)
SAMPLES_CALIBRATION: int = 64         # Antal pulser ved nulpunkt- og EEPROM-kalibrering (SW-DSP-001)
SAMPLES_MENU_LIVE: int = 24           # Antal pulser ved live Netto-ADC i kalibreringsmenu (SW-CAL-003)

EMA_ALPHA: float = 0.35               # Udglatningskoefficient alpha = 0,35 i EMA-filter (SW-DSP-003)
EMA_BYPASS_JUMP_OHMS: float = 2.0     # Spring over 2,0 Ohm omgaar EMA for hurtig respons (SW-DSP-003)
ZERO_DEADBAND: float = 0.015          # Vaerdier under 0,015 Ohm laases til 0,00 R (SW-DSP-004)
OPEN_CIRCUIT_ADC: float = 950.0       # Raa ADC > 950 svarer til aabne prober / OL (SW-UI-002)

EEPROM_MAGIC_BYTE: int = 0x42         # Kontrol-byte paa EEPROM-adresse 0 (SW-CAL-004, SW-CAL-005)
DEFAULT_OHMS_PER_STEP: float = 0.045  # Standard skaleringsfaktor foer kalibrering (SW-CAL-005)
CAL_RESISTOR_OHMS: float = 4.70       # Referencemodstand 4,70 Ohm +/-1 % (SW-CAL-003, SW-CAL-004)
CAL_MIN_NET_ADC: float = 10.0         # Mindste tilladte Netto-ADC ved lagring (SW-CAL-004)

LONG_PRESS_SEC: float = 2.5           # 2,5 sekunders holdetid paa SW1 aabner kalibreringsmenu (SW-CAL-001)
UI_REFRESH_MS: int = 100              # 100 ms opdateringsinterval paa OLED og buzzer (SW-UI-002)

EEPROM_FILE_PATH: Path = Path(__file__).with_name("esr_eeprom.json")  # Lokal ikke-flygtig EEPROM-fil


# =============================================================================
# MINIMAL 5x7 BITMAP-FONT (REN ASCII — 1:1 MED ADAFRUIT_GFX STANDARD FONT)
# =============================================================================
# Hvert tegn repræsenteres som 5 lodrette kolonner (bit 0 = oeverste raekke,
# bit 6 = nederste raekke), noejagtig som i Adafruit_GFX glcdfont.c. Dette
# garanterer 100 % autentisk 128x64 pixel-gengivelse paa alle platforme.
FONT_5X7: Dict[str, Tuple[int, int, int, int, int]] = {
    " ": (0x00, 0x00, 0x00, 0x00, 0x00),  # Mellemrum
    "!": (0x00, 0x00, 0x5F, 0x00, 0x00),  # Udraabstegn til advarsler ("LAV BAT!", "HOEJ ESR!")
    "(": (0x00, 0x1C, 0x22, 0x41, 0x00),  # Venstre parentes til "(3.5 us)" og "(EEPROM)"
    ")": (0x00, 0x41, 0x22, 0x1C, 0x00),  # Hoejre parentes
    "+": (0x08, 0x08, 0x3E, 0x08, 0x08),  # Plustegn
    "-": (0x08, 0x08, 0x08, 0x08, 0x08),  # Minustegn
    ".": (0x00, 0x60, 0x60, 0x00, 0x00),  # Decimalpunktum
    "/": (0x20, 0x10, 0x08, 0x04, 0x02),  # Skraastreg til "AABEN / OL" og "KORT / LAV ESR"
    "0": (0x3E, 0x51, 0x49, 0x45, 0x3E),  # Ciffer 0
    "1": (0x00, 0x42, 0x7F, 0x40, 0x00),  # Ciffer 1
    "2": (0x42, 0x61, 0x51, 0x49, 0x46),  # Ciffer 2
    "3": (0x21, 0x41, 0x45, 0x4B, 0x31),  # Ciffer 3
    "4": (0x18, 0x14, 0x12, 0x7F, 0x10),  # Ciffer 4
    "5": (0x27, 0x45, 0x45, 0x45, 0x39),  # Ciffer 5
    "6": (0x3C, 0x4A, 0x49, 0x49, 0x30),  # Ciffer 6
    "7": (0x01, 0x71, 0x09, 0x05, 0x03),  # Ciffer 7
    "8": (0x36, 0x49, 0x49, 0x49, 0x36),  # Ciffer 8
    "9": (0x06, 0x49, 0x49, 0x29, 0x1E),  # Ciffer 9
    ":": (0x00, 0x36, 0x36, 0x00, 0x00),  # Kolon til "Z:", "BAT:", "Status:"
    "=": (0x14, 0x14, 0x14, 0x14, 0x14),  # Ligmed-tegn til "= GEM"
    ">": (0x41, 0x22, 0x14, 0x08, 0x00),  # Stoerre-end-tegn til "(>40R)"
    "A": (0x7E, 0x11, 0x11, 0x11, 0x7E),  # Stort A
    "B": (0x7F, 0x49, 0x49, 0x49, 0x36),  # Stort B
    "C": (0x3E, 0x41, 0x41, 0x41, 0x22),  # Stort C
    "D": (0x7F, 0x41, 0x41, 0x22, 0x1C),  # Stort D
    "E": (0x7F, 0x49, 0x49, 0x49, 0x41),  # Stort E
    "F": (0x7F, 0x09, 0x09, 0x09, 0x01),  # Stort F
    "G": (0x3E, 0x41, 0x49, 0x49, 0x7A),  # Stort G
    "H": (0x7F, 0x08, 0x08, 0x08, 0x7F),  # Stort H
    "I": (0x00, 0x41, 0x7F, 0x41, 0x00),  # Stort I
    "J": (0x20, 0x40, 0x41, 0x3F, 0x01),  # Stort J
    "K": (0x7F, 0x08, 0x14, 0x22, 0x41),  # Stort K
    "L": (0x7F, 0x40, 0x40, 0x40, 0x40),  # Stort L
    "M": (0x7F, 0x02, 0x0C, 0x02, 0x7F),  # Stort M
    "N": (0x7F, 0x04, 0x08, 0x10, 0x7F),  # Stort N
    "O": (0x3E, 0x41, 0x41, 0x41, 0x3E),  # Stort O
    "P": (0x7F, 0x09, 0x09, 0x09, 0x06),  # Stort P
    "Q": (0x3E, 0x41, 0x51, 0x21, 0x5E),  # Stort Q
    "R": (0x7F, 0x09, 0x19, 0x29, 0x46),  # Stort R
    "S": (0x46, 0x49, 0x49, 0x49, 0x31),  # Stort S
    "T": (0x01, 0x01, 0x7F, 0x01, 0x01),  # Stort T
    "U": (0x3F, 0x40, 0x40, 0x40, 0x3F),  # Stort U
    "V": (0x1F, 0x20, 0x40, 0x20, 0x1F),  # Stort V
    "W": (0x3F, 0x40, 0x38, 0x40, 0x3F),  # Stort W
    "X": (0x63, 0x14, 0x08, 0x14, 0x63),  # Stort X
    "Y": (0x07, 0x08, 0x70, 0x08, 0x07),  # Stort Y
    "Z": (0x61, 0x51, 0x49, 0x45, 0x43),  # Stort Z
    "a": (0x20, 0x54, 0x54, 0x54, 0x78),  # Lille a
    "b": (0x7F, 0x48, 0x44, 0x44, 0x38),  # Lille b
    "c": (0x38, 0x44, 0x44, 0x44, 0x20),  # Lille c
    "d": (0x38, 0x44, 0x44, 0x48, 0x7F),  # Lille d
    "e": (0x38, 0x54, 0x54, 0x54, 0x18),  # Lille e
    "f": (0x08, 0x7E, 0x09, 0x01, 0x02),  # Lille f
    "g": (0x0C, 0x52, 0x52, 0x52, 0x3E),  # Lille g
    "h": (0x7F, 0x08, 0x04, 0x04, 0x78),  # Lille h
    "i": (0x00, 0x44, 0x7D, 0x40, 0x00),  # Lille i
    "j": (0x20, 0x40, 0x44, 0x3D, 0x00),  # Lille j
    "k": (0x7F, 0x10, 0x28, 0x44, 0x00),  # Lille k
    "l": (0x00, 0x41, 0x7F, 0x40, 0x00),  # Lille l
    "m": (0x7C, 0x04, 0x18, 0x04, 0x78),  # Lille m
    "n": (0x7C, 0x08, 0x04, 0x04, 0x78),  # Lille n
    "o": (0x38, 0x44, 0x44, 0x44, 0x38),  # Lille o
    "p": (0x7C, 0x14, 0x14, 0x14, 0x08),  # Lille p
    "q": (0x08, 0x14, 0x14, 0x18, 0x7C),  # Lille q
    "r": (0x7C, 0x08, 0x04, 0x04, 0x08),  # Lille r
    "s": (0x48, 0x54, 0x54, 0x54, 0x20),  # Lille s
    "t": (0x04, 0x3F, 0x44, 0x40, 0x20),  # Lille t
    "u": (0x3C, 0x40, 0x40, 0x20, 0x7C),  # Lille u
    "v": (0x1C, 0x20, 0x40, 0x20, 0x1C),  # Lille v
    "w": (0x3C, 0x40, 0x30, 0x40, 0x3C),  # Lille w
    "x": (0x44, 0x28, 0x10, 0x28, 0x44),  # Lille x
    "y": (0x0C, 0x50, 0x50, 0x50, 0x3C),  # Lille y
    "z": (0x44, 0x64, 0x54, 0x4C, 0x44),  # Lille z
}


# =============================================================================
# DATASTRUKTURER TIL TESTOBJEKT (DUT) OG MAALETELEMETRI
# =============================================================================
@dataclass
class DutConfiguration:
    """
    Repraesenterer det fysiske testobjekt (DUT), der er forbundet mellem
    Probe (+) og Probe (-) paa ESR-metret.

    Attributter:
        name:            Beskrivende navn til brugerfladen.
        is_open:         True hvis proberne er aabne (ingen elektrisk kontakt).
        esr_ohms:        DUT'ens rene seriemodstand ESR i Ohm.
        capacitance_uf:  Kapacitans i mikrofarad (None = ren ohmsk modstand).
    """

    name: str = "Aabne prober (OL)"          # Standardtilstand ved opstart er aabne prober
    is_open: bool = True                     # True betyder uendelig modstand (open loop / OL)
    esr_ohms: float = 0.0                    # Fysisk seriemodstand i Ohm (0,00 til 25,0+ Ohm)
    capacitance_uf: Optional[float] = None   # None for modstande/kortslutning; ellers uF (1..4700)


@dataclass
class AnalogSnapshot:
    """
    Indeholder alle oejeblikkelige fysiske spaendinger, stroemme og ADC-tal fra
    én fuld maaleblok, saa baade firmware-emulatoren og oscilloskopet bruger de
    eksakt samme fysikdata.
    """

    v_batt_actual: float = 9.0               # Faktisk batterispaending paa VIN i Volt (0 V i USB-tilstand)
    v_cc_rail: float = 5.0                   # Reguleret +5,0 V rail fra NCP1117 (falder under ~6,5 V)
    i_pulse_ma: float = 0.0                  # Beregnet spidsstroem fra Q1/R3/D4 i milliampere
    v_node_res_mv: float = 0.0               # Resistivt spaendingsfald over PTC + probe + ESR i mV
    delta_vc_mv: float = 0.0                 # Kapacitiv opladningsrampe delta_V_C = (I*3,5us)/C i mV
    v_node_peak_mv: float = 0.0              # Samlet spidsspaending i Node_Beskyttelse (klippet af D1) i mV
    v_opamp_peak_v: float = 0.0              # Udgangsspaending fra MCP6002 (21x gain, rail-begraenset) i V
    v_sh_peak_v: float = 0.0                 # Spidsspaending lagret paa S&H kondensator C1 (10 nF) i V
    raw_samples: List[int] = field(default_factory=list)  # Alle raa 10-bit ADC-samples foer sortering
    outlier_count: int = 0                   # Antal stoejspidser der ramte denne maaleblok
    adc_battery: int = 921                   # 10-bit ADC-tal paa A1 fra 10k/10k spændingsdeleren


@dataclass
class DisplayFrame:
    """
    Logisk beskrivelse af OLED-billedets tilstand og buzzerens aktive frekvens,
    genereret af AvrFirmwareEmulator i hvert 100 ms trin.
    """

    mode: str = "BOOT"                       # Tilstand: BOOT, NORMAL, ZEROING, HOLD_PROMPT, CAL_MENU, CAL_MSG
    zero_offset: float = 195.0               # Aktuel zeroOffset (vises som Z:<heltal> i topbjaelken)
    ohms_per_step: float = DEFAULT_OHMS_PER_STEP  # Aktiv skaleringsfaktor (gemt i EEPROM)
    batt_volts: float = 9.0                  # Maalt batterispaending fra A1 (SW-DSP-005)
    raw_adc: float = 990.0                   # Filtreret raa ADC fra Trimmed Mean (SW-DSP-001)
    net_adc: float = 0.0                     # Netto-ADC efter fratraekning af zeroOffset (SW-DSP-002)
    instant_esr: float = 0.0                 # Ufiltreret ESR foer EMA (SW-DSP-002)
    filtered_esr: float = 0.0                # Udglattet ESR efter EMA (SW-DSP-003)
    display_esr: float = 0.0                 # Faerdig ESR efter 0,015 Ohm doedbaand (SW-DSP-004)
    is_open: bool = True                     # True naar raw_adc > 950 -> viser "AABEN / OL"
    buzzer_hz: int = 0                       # Aktiv buzzer-frekvens i Hz (0 = stille) (SW-UI-003)
    message_lines: Tuple[str, ...] = ()      # Tekstlinjer til midlertidige skaermbilleder (BOOT/ZERO/CAL)
    analog: AnalogSnapshot = field(default_factory=AnalogSnapshot)  # Tilhoerende analog fysik-snapshot


# =============================================================================
# KLASSE 1: AnalogHardwareModel — FYSISK & ELEKTRISK KREDSLOEBSMODEL
# =============================================================================
class AnalogHardwareModel:
    """
    Simulerer hele den analoge hardware-kaede fra SPEC-ESR-AVR-001:
    9 V batteri / USB -> NCP1117 5V regulator -> Q1 (BC557B) + R3 (82 Ohm) +
    D4 (1N4007) -> D1/D2 (1N5408) + PTC (~1,80 Ohm) + DUT -> U1 (MCP6002, 21x)
    -> D3 (1N4148) + C1 (10 nF) -> ATmega328P 10-bit ADC (A0 & A1).

    Hvorfor denne struktur:
        Ved at adskille den fysiske kredsloebsmodel fra firmwaren kan brugeren
        se praecist hvordan analoge faenomener (regulator-dropout, PTC-offset,
        kapacitiv opladning delta_V_C og stoejspidser) omsaettes af den digitale
        signalbehandling i ATmega328P.
    """

    def __init__(self) -> None:
        """Initialiserer de fysiske komponentparametre iht. styklisten (BOM)."""
        self.battery_volts: float = 9.0      # Justerbar 9 V batterispaending [0,0 .. 9,6 V]
        self.usb_power_mode: bool = False    # True simulerer USB-forsyning uden 9 V batteri paa VIN
        self.dut: DutConfiguration = DutConfiguration()  # Aktuelt tilsluttet testobjekt (DUT)

        # Fysiske komponentvaerdier fra SPEC-ESR-AVR-001 sektion 2 og 4.4:
        self.r3_ohms: float = 82.0           # Stroembegraensermodstand R3 (HW-PG-003)
        self.r_ptc_ohms: float = 1.80        # Nulstillende PTC-sikrings indre modstand (~1,8 Ohm, HW-PRT-002)
        self.r_probe_ohms: float = 0.15      # Korte maaleledninger og krokodillenaeb (HW-PRT-003)
        self.v_ce_sat_q1: float = 0.20       # Maetningsspaending over PNP-transistor Q1 BC557B (HW-PG-003)
        self.v_f_d4: float = 0.70            # Fremadspaendingsfald over tilbageloebsdiode D4 1N4007 (HW-PG-004)
        self.v_clamp_d1: float = 0.88        # Klippespaending for beskyttelsesdioder D1/D2 1N5408 (HW-PRT-001)
        self.opamp_gain: float = 21.0        # MCP6002 ikke-inverterende forstaerkning 1 + 20k/1k (HW-AFE-004)

        # Stoej- og outlier-parametre til demonstration af Trimmed Mean-filteret:
        self.base_noise_lsb: float = 1.15    # Realistisk hvid ADC-stoej (standardafvigelse i LSB)
        self.continuous_emi: bool = False    # Kan slaas til for konstant haard skiftestoej
        self.spike_burst_remaining: int = 0  # Nedtaeller ved manuel "Injekter Stoej/Spikes" knap

    def trigger_spike_burst(self, bursts: int = 12) -> None:
        """
        Aktiverer en kraftig byge af elektriske stoejspidser (outliers) over de
        naeste maaleblokke, saa brugeren kan se Trimmed Mean afvise dem i realtid.

        Parametre:
            bursts: Antal 100 ms maaleblokke med injicerede spikes.
        """
        self.spike_burst_remaining = bursts  # Saetter nedtaeller for aktiv stoejinjektion

    def compute_vcc_rail(self) -> Tuple[float, float]:
        """
        Beregner den aktuelle VIN-spaending og den regulerede +5,0 V rail fra
        Arduino Unos NCP1117 spændingsregulator (HW-PWR-003).

        Hvorfor:
            Under ca. 6,5 V paa VIN har den lineaere regulator ikke laengere
            tilstraekkelig headroom (dropout + beskyttelsesdiode), saa +5,0 V
            skinnen begynder at falde, hvilket giver maalbar kalibreringsdrift.

        Returnerer:
            Tuple (v_vin, v_cc) i Volt.
        """
        if self.usb_power_mode:              # I USB-tilstand leveres +5,0 V via USB, mens VIN = 0,0 V
            return 0.0, 5.0                  # A1 aflaeser 0 V -> OLED viser "USB PWR" (SW-UI-002)

        v_vin = max(0.0, min(9.6, self.battery_volts))  # Begraenser batterispaending til fysisk interval
        if v_vin >= 6.5:                     # Over 6,5 V regulerer NCP1117 stabilt til praecis 5,00 V
            v_cc = 5.0                       # Nominel +5,0 V analog reference (AVCC)
        else:                                # Under 6,5 V indtraeder regulator-dropout
            v_cc = max(2.2, 5.0 - (6.5 - v_vin) * 0.85)  # Lineaer dropout-karakteristik ned til brown-out
        return v_vin, v_cc                   # Returnerer baade VIN og den resulterende 5 V rail

    def sample_block(self, num_samples: int) -> AnalogSnapshot:
        """
        Simulerer opsamlingen af 'num_samples' 3,50 us maalingscyklusser gennem
        hele den analoge signalkaede inkl. 10-bit ADC-kvantisering og stoej.

        Hvordan:
            1. Beregner +5V rail og 10k/10k batteridelerens ADC-vaerdi paa A1.
            2. Beregner pulsstroem I_puls gennem Q1/R3/D4, PTC-modstand og DUT.
            3. Beregner det resistive spaendingsfald + den kapacitive ladning
               delta_V_C = (I_puls * 3,50 us) / C over 3,50 us pulsen.
            4. Modellerer MCP6002 (Gain 21x) og S&H kondensator C1 (10 nF) inkl.
               PTC'ens grund-offset (~195 ADC-trin) og realistiske spikes.

        Parametre:
            num_samples: Antal individuelle pulser (24, 32 eller 64).

        Returnerer:
            AnalogSnapshot med alle fysiske node-spaendinger og raa ADC-tal.
        """
        v_vin, v_cc = self.compute_vcc_rail()  # Bestemmer aktuel VIN og reguleret +5 V rail
        v_drive = max(0.0, v_cc - self.v_ce_sat_q1 - self.v_f_d4)  # Effektiv drivspaending (~4,10 V ved 5 V)
        drive_ratio = v_drive / 4.10         # Relativ drivfaktor (1,000 ved 5,00 V, falder ved regulator-dropout)

        # --- Batterispaending paa A1 via R10=10k / R11=10k (HW-PWR-004) ---
        v_a1 = v_vin * 0.5                   # Halveret VIN-spaending paa analog indgang A1
        adc_batt_ideal = (v_a1 / v_cc) * 1023.0 if v_cc > 0.1 else 0.0  # Kvantisering relativt til AVCC = V_CC
        adc_batt = int(max(0, min(1023, round(adc_batt_ideal + random.gauss(0.0, 0.4)))))  # 10-bit A1-maaling

        r_parasitic = self.r_ptc_ohms + self.r_probe_ohms  # Samlet grundmodstand (1,80 + 0,15 = 1,95 Ohm)

        if self.dut.is_open:                 # --- TILFAELDE A: Aabne prober (OL) ---
            i_pulse_a = max(0.0, (v_drive - self.v_clamp_d1) / self.r3_ohms)  # Stroem loeber i klippediode D1
            v_node_res = min(self.v_clamp_d1, v_drive)  # Node_Beskyttelse klippes af D1 til ~0,88 V
            delta_vc = 0.0                   # Ingen kondensator tilsluttet
            v_node_peak = v_node_res         # Spidsspaending paa Node_Beskyttelse
            v_opamp_peak = max(0.0, v_cc - 0.02)  # MCP6002 maettes helt op mod +5 V rail
            v_sh_ideal = max(0.0, v_cc - 0.14)    # C1 oplades til ~4,86 V -> ADC ~ 994 (> 950 -> OL)
        else:                                # --- TILFAELDE B: Tilsluttet DUT (modstand eller kondensator) ---
            r_dut = max(0.0, self.dut.esr_ohms)  # DUT'ens fysiske seriemodstand ESR i Ohm
            r_total_loop = self.r3_ohms + r_parasitic + min(r_dut, 1000.0)  # Samlet sloejfemodstand i pulsvejen
            i_pulse_a = v_drive / r_total_loop  # Pulsstroem i Ampere (~48,8 mA ved kortsluttede prober)

            v_node_res = i_pulse_a * (r_parasitic + r_dut)  # Rent resistivt spaendingsfald i Volt

            if self.dut.capacitance_uf is not None and self.dut.capacitance_uf > 0.0:  # Elektrolytkondensator
                c_farads = self.dut.capacitance_uf * 1e-6  # Omregner kapacitans fra uF til Farad
                delta_vc = (i_pulse_a * (PULSE_WIDTH_US * 1e-6)) / c_farads  # delta_V_C = (I * 3,50 us) / C
                r_cap_apparent = (PULSE_WIDTH_US * 1e-6) / c_farads  # Tilsyneladende ESR-bidrag (3,50 us / C)
            else:                            # Ren modstand eller direkte kortslutning (C = uendelig)
                delta_vc = 0.0               # Ingen kapacitiv opladningsrampe
                r_cap_apparent = 0.0         # Intet kapacitansbidrag til ESR-udlaesningen

            v_node_peak = min(self.v_clamp_d1, v_node_res + delta_vc)  # Klipning ved D1 (1N5408) hvis > 0,88 V
            v_opamp_peak = min(max(0.0, v_cc - 0.02), self.opamp_gain * v_node_peak)  # MCP6002 21x udgang

            # Realistisk S&H-ladning paa C1 (10 nF) under 3,50 us pulsen:
            # 1) PTC (1,80 Ohm) + prober (0,15 Ohm) giver en grund-piedestal paa ~0,953 V -> ~195 ADC-trin.
            # 2) Hver ekstra Ohm i r_apparent = r_dut + r_cap_apparent loefter C1 med ~0,1086 V (~22,22 trin/Ohm
            #    svarende til den nominelle faktor 0,0450 Ohm/trin ved 4,70 Ohm kalibrering).
            r_apparent = r_dut + r_cap_apparent  # Samlet effektiv modstand set af 3,50 us pulsen
            v_sh_zero = 0.953 * drive_ratio      # Nulpunktsspaending fra PTC + prober (~195 ADC ved 5,0 V)
            v_sh_signal = r_apparent * (5.0 / (1023.0 * DEFAULT_OHMS_PER_STEP)) * drive_ratio  # ESR-signal
            v_sh_ideal = min(max(0.0, v_cc - 0.14), v_sh_zero + v_sh_signal)  # Begraenset af rail minus D3

        # --- Generering af 'num_samples' 10-bit ADC-maalinger med stoej & spikes ---
        adc_center = (v_sh_ideal / v_cc) * 1023.0 if v_cc > 0.1 else 0.0  # Ideel ADC-vaerdi mod AVCC = V_CC
        spike_active = self.continuous_emi or (self.spike_burst_remaining > 0)  # Er stoej-injektion aktiv?
        if self.spike_burst_remaining > 0:   # Taeller manuel stoej-byge én blok ned
            self.spike_burst_remaining -= 1  # Reducerer resterende antal stoejblokke

        samples: List[int] = []              # Liste over de opsamlede raa 10-bit ADC-samples
        outlier_count = 0                    # Taeller hvor mange samples der rammes af outliers i denne blok

        for _ in range(num_samples):         # Simulerer hver enkelt 3,50 us maaling i blokken
            noise = random.gauss(0.0, self.base_noise_lsb * (2.2 if spike_active else 1.0))  # Hvid Gaussisk stoej
            spike_prob = 0.20 if spike_active else 0.03  # 20 % spike-risiko ved injektion, 3 % i normal drift
            spike = 0.0                      # Standard intet transiente udsving
            if random.random() < spike_prob: # Tilfaeldig elektromagnetisk spike eller kontaktprel
                magnitude = random.uniform(45.0, 210.0) if spike_active else random.uniform(18.0, 65.0)
                spike = magnitude if random.random() < 0.5 else -magnitude  # Positiv eller negativ stoejspids
                outlier_count += 1           # Registrerer outlier til telemetri-visning

            quantized = int(max(0, min(1023, round(adc_center + noise + spike))))  # 10-bit ADC-kvantisering
            samples.append(quantized)        # Tilfoejer den kvantiserede sample til maaleblokken

        return AnalogSnapshot(               # Pakker hele fysik-tilstanden i ét uforanderligt snapshot
            v_batt_actual=v_vin,
            v_cc_rail=v_cc,
            i_pulse_ma=i_pulse_a * 1000.0,
            v_node_res_mv=v_node_res * 1000.0,
            delta_vc_mv=delta_vc * 1000.0,
            v_node_peak_mv=v_node_peak * 1000.0,
            v_opamp_peak_v=v_opamp_peak,
            v_sh_peak_v=v_sh_ideal,
            raw_samples=samples,
            outlier_count=outlier_count,
            adc_battery=adc_batt,
        )


# =============================================================================
# KLASSE 2: AvrFirmwareEmulator — 1:1 PORT AF pulse_esr_meter.ino
# =============================================================================
class AvrFirmwareEmulator:
    """
    Emulerer hele ATmega328P-firmwaren (DSP, tilstandsmaskine, SW1-knaplogik,
    EEPROM-persistens, OLED-tekst og buzzer-frekvenser) 1:1 efter SPEC-ESR-AVR-001.
    """

    def __init__(self, hardware: AnalogHardwareModel, eeprom_path: Path = EEPROM_FILE_PATH) -> None:
        """
        Initialiserer firmware-emulatoren og simulerer setup() fra Arduino-koden.

        Parametre:
            hardware:     Reference til den fysiske kredsloebsmodel.
            eeprom_path:  Sti til lokal JSON-fil der emulerer ATmega328P EEPROM.
        """
        self.hw: AnalogHardwareModel = hardware  # Kobling til den simulerede analoge hardware
        self.eeprom_path: Path = eeprom_path     # Sti til lokal ikke-flygtig EEPROM-fil

        # Tilstandsvariable identiske med pulse_esr_meter.ino:
        self.zero_offset: float = 195.0          # Start-offset (kan straks nulstilles med SW1)
        self.ohms_per_step: float = DEFAULT_OHMS_PER_STEP  # Indlaeses fra EEPROM herunder (SW-CAL-005)
        self.filtered_esr: float = 0.0           # EMA-tilstand i Ohm (SW-DSP-003)
        self.first_reading: bool = True          # Omgaar EMA paa foerste maaling (SW-DSP-003)

        # Tilstandsmaskine for skærmbilleder og SW1 trykknap:
        self.mode: str = "BOOT"                  # Starter i 1000 ms opstartsbillede (SW-UI-001)
        self.mode_until: float = time.monotonic() + 1.0  # Sluttidspunkt for tidsstyrede beskeder
        self.message_lines: Tuple[str, ...] = () # Tekstlinjer til midlertidige beskeder
        self.override_buzzer_hz: int = 2000      # 2000 Hz opstartstone ved boot (SW-UI-001)
        self.override_buzzer_until: float = time.monotonic() + 0.18  # Synlig/hoerbar opstartstone

        # SW1 knap-tilstand (SW-CAL-001):
        self.sw1_pressed: bool = False           # True mens brugeren holder SW1 nede
        self.sw1_press_start: float = 0.0        # Tidsstempel for knaptryk i sekunder
        self.sw1_long_triggered: bool = False    # True naar >= 2,5 s holdetid er opnaaet

        self.load_eeprom()                       # Indlaeser magic-byte 0x42 og ohmsPerStep (SW-CAL-005)
        self.message_lines = (                   # Opbygger opstartsskaerm (SW-UI-001)
            "PULSE ESR (3.5 us)",
            f"Faktor: {self.ohms_per_step:.4f}",
        )

    def load_eeprom(self) -> None:
        """
        Indlaeser skaleringsfaktoren ohmsPerStep fra den lokale JSON-EEPROM fil,
        hvis adresse 0 indeholder magic-byten 0x42 (SW-CAL-005).
        """
        try:
            if self.eeprom_path.exists():        # Undersoeger om tidligere gemt EEPROM-fil findes
                data = json.loads(self.eeprom_path.read_text(encoding="utf-8"))  # Indlaeser JSON-data
                magic = int(data.get("addr_0_magic", 0))  # Aflaeser simuleret EEPROM-adresse 0
                factor = float(data.get("addr_4_ohms_per_step", DEFAULT_OHMS_PER_STEP))  # Adresse 4
                if magic == EEPROM_MAGIC_BYTE and (not math.isnan(factor)) and 0.0005 < factor < 2.0:
                    self.ohms_per_step = factor  # Anvender valideret gemt kalibreringsfaktor
                    return                       # Afslutter uden fallback
        except (OSError, ValueError, TypeError): # Ved filfejl eller korrupt JSON bruges sikker standard
            pass                                 # Ignorerer korrupt fil og falder tilbage til standard
        self.ohms_per_step = DEFAULT_OHMS_PER_STEP  # Fabriksstandard 0,045 Ohm/ADC-trin (SW-CAL-005)

    def save_eeprom(self, factor: float) -> None:
        """
        Skriver magic-byten 0x42 paa adresse 0 og float-faktoren paa adresse 4
        til den ikke-flygtige JSON-EEPROM fil (SW-CAL-004).

        Parametre:
            factor: Ny beregnet skaleringsfaktor ohmsPerStep (4,70 / calNet).
        """
        payload = {                              # Strukturerer indholdet med eksplicitte EEPROM-adresser
            "addr_0_magic": EEPROM_MAGIC_BYTE,   # 0x42 (66) paa EEPROM-adresse 0
            "addr_4_ohms_per_step": round(factor, 6),  # 4-byte float paa EEPROM-adresse 4
            "cal_resistor_ohms": CAL_RESISTOR_OHMS,    # Referencevaerdi 4,70 Ohm
        }
        try:
            self.eeprom_path.write_text(json.dumps(payload, indent=2), encoding="utf-8")  # Gemmer til disk
        except OSError:                          # Hvis filsystemet er skrivebeskyttet fortsaetter simuleringen
            pass                                 # Bevarer den nye faktor i RAM uden at crashe UI

    def reset_eeprom(self) -> None:
        """Sletter den lokale EEPROM-fil og gendanner standardfaktoren 0,0450."""
        try:
            if self.eeprom_path.exists():        # Fjerner kun filen hvis den allerede eksisterer
                self.eeprom_path.unlink()        # Sletter simuleret EEPROM-lager paa disk
        except OSError:                          # Haandterer eventuel rettighedsfejl sikkert
            pass                                 # Fortsaetter til nulstilling i hukommelsen
        self.ohms_per_step = DEFAULT_OHMS_PER_STEP  # Gendanner standardfaktor 0,045 (SW-CAL-005)
        self.first_reading = True                # Nulstiller EMA-historik ved faktorskift

    @staticmethod
    def trimmed_mean(readings: List[int]) -> float:
        """
        Udfoerer noejagtig samme Insertion Sort og 25 % / 25 % Trimmed Mean som
        measureFilteredAdc() i pulse_esr_meter.ino (SW-DSP-001).

        Parametre:
            readings: Liste af raa 10-bit ADC-heltal [0..1023].

        Returnerer:
            Aritmetisk gennemsnit af de midterste 50 % som float.
        """
        arr = list(readings)                     # Laver kopi saa original-listen bevares til telemetri
        n = len(arr)                             # Antal opsamlede pulser i blokken
        if n < 4:                                # Sikrer mod for faa samples ved edge-cases
            return float(sum(arr) / max(1, n))   # Simpelt snit hvis faerre end 4 samples

        # Insertion Sort i stigende raekkefoelge (identisk med C++ firmwaren):
        for i in range(1, n):                    # Indsaetter hvert element i den sorterede venstredel
            key = arr[i]                         # Elementet der skal placeres
            j = i - 1                            # Sammenligningsindeks mod venstre
            while j >= 0 and arr[j] > key:       # Forskyd stoerre maalinger ét trin til hoejre
                arr[j + 1] = arr[j]              # Flytter elementet op
                j -= 1                           # Gaar et trin til venstre
            arr[j + 1] = key                     # Indsaetter noeglen paa sin korrekte plads

        trim = n // 4                            # Bortkaster praecis 25 % i bund og 25 % i top (SW-DSP-001)
        kept = arr[trim : n - trim]              # Beholder kun de midterste 50 % robuste maalinger
        return sum(kept) / float(len(kept))      # Returnerer float-gennemsnit med sub-LSB oploesning

    def measure_filtered_adc(self, samples: int) -> Tuple[float, AnalogSnapshot]:
        """
        Opsamler 'samples' pulser fra AnalogHardwareModel og anvender Trimmed Mean.

        Parametre:
            samples: 24 (menu), 32 (normal) eller 64 (kalibrering).

        Returnerer:
            Tuple (filtreret_adc, analog_snapshot).
        """
        snap = self.hw.sample_block(samples)     # Koerer analog fysikmodel for hele sample-blokken
        filtered = self.trimmed_mean(snap.raw_samples)  # Anvender 25%/25% Trimmed Mean (SW-DSP-001)
        return filtered, snap                    # Returnerer baade DSP-resultat og analog telemetri

    def sw1_press(self) -> None:
        """Kaldes naar brugeren trykker SW1 ned (D4 gaar LAV) (SW-CAL-001)."""
        if self.mode == "CAL_MENU":              # I kalibreringsmenuen bekraefter et tryk lagringen (SW-CAL-004)
            self._commit_calibration()           # Maaler 64 samples, validerer calNet > 10 og gemmer i EEPROM
            return                               # Faerdig med dette knaptryk

        if self.mode != "NORMAL":                # Ignorerer knaptryk under boot eller besked-visninger
            return                               # Forhindrer utilsigtet dobbeltaktivering

        self.sw1_pressed = True                  # Registrerer at SW1 holdes nede
        self.sw1_press_start = time.monotonic()  # Starter tidsmaaling mod 2,5 sekunders graensen
        self.sw1_long_triggered = False          # Nulstiller langt-tryk flaget

    def sw1_release(self) -> None:
        """Kaldes naar brugeren slipper SW1 (D4 gaar HOEJ) (SW-CAL-001)."""
        if not self.sw1_pressed:                 # Ignorerer slip hvis knappen ikke var registreret som nede
            return                               # Sikrer ren tilstandsovergang

        was_long = self.sw1_long_triggered       # Aflaeser om holdetiden naaede >= 2,5 sekunder
        self.sw1_pressed = False                 # Marker at knappen nu er sluppet
        self.sw1_long_triggered = False          # Nulstiller flag til naeste aktivering

        if was_long:                             # Langt tryk (>= 2,5 s) -> aabn kalibreringsmenu (SW-CAL-003)
            self.mode = "CAL_MENU"               # Skifter til interaktiv live EEPROM-kalibrering
            self.message_lines = ()              # Menuen tegner selv sin dynamiske live-visning
        else:                                    # Kort tryk (< 2,5 s) -> udfoer nulpunktskalibrering (SW-CAL-002)
            self.trigger_zero_calibration()      # Starter 64-sample zeroOffset kalibrering

    def trigger_zero_calibration(self) -> None:
        """
        Udfoerer nulpunktskalibrering (SW-CAL-002) med 64 Trimmed Mean samples,
        nulstilling af EMA-filter og 2500 Hz -> 3000 Hz kvitteringstone.
        """
        new_zero, _ = self.measure_filtered_adc(SAMPLES_CALIBRATION)  # 64-sample praecisionsmaaling
        self.zero_offset = new_zero              # Opdaterer aktivt nulpunkt (PTC + prober + diode)
        self.filtered_esr = 0.0                  # Nulstiller EMA-historikken til 0,00 Ohm (SW-CAL-002)
        self.first_reading = True                # Tvinger naeste maaling til at omgaa EMA (SW-CAL-002)

        now = time.monotonic()                   # Aktuelt tidspunkt til 300 ms visning af "NULSTIL..."
        self.mode = "ZEROING"                    # Viser "NULSTIL..." paa det virtuelle OLED-display
        self.mode_until = now + 0.35             # Kort tydelig feedback til brugeren
        self.message_lines = ("NULSTIL...",)     # Paakraevet tekst fra SW-CAL-002
        self.override_buzzer_hz = 3000           # Viser dobbelt-tonens hoeje 3000 Hz kvittering
        self.override_buzzer_until = now + 0.28  # Varighed for lydindikationen

    def trigger_enter_calibration_menu(self) -> None:
        """
        Hjaelpemetode saa brugeren ogsaa kan aabne kalibreringsmenuen direkte
        uden at skulle holde musen nede i 2,5 sekunder.
        """
        now = time.monotonic()                   # Aktuelt tidspunkt
        self.sw1_pressed = False                 # Sikrer at manuel knap-hold er nulstillet
        self.mode = "CAL_MENU"                   # Skifter direkte ind i EEPROM-kalibreringsmenuen
        self.override_buzzer_hz = 1500           # 1500 Hz kvitteringstone (SW-CAL-001)
        self.override_buzzer_until = now + 0.18  # 150-180 ms toneindikation

    def _commit_calibration(self) -> None:
        """
        Implementerer SW-CAL-004: maaler 64 samples mod 4,70 Ohm referencen,
        validerer calNet > 10,0 og gemmer i EEPROM (eller afviser med 400 Hz fejl).
        """
        cal_raw, _ = self.measure_filtered_adc(SAMPLES_CALIBRATION)  # 64 filtrerede pulser (SW-CAL-004)
        cal_net = cal_raw - self.zero_offset     # Netto ADC-udslag over nulpunktet
        now = time.monotonic()                   # Aktuelt tidspunkt til 1500 ms resultatvisning

        if cal_net > CAL_MIN_NET_ADC:            # Gyldig kalibrering (> 10,0 ADC-trin) (SW-CAL-004)
            self.ohms_per_step = CAL_RESISTOR_OHMS / cal_net  # Beregner 4,70 / calNet (SW-CAL-004)
            self.save_eeprom(self.ohms_per_step) # Skriver 0x42 + float til lokal EEPROM-fil
            self.first_reading = True            # Nulstiller EMA ved tilbagevenden til maaling
            self.mode = "CAL_MSG"                # Skifter til 1500 ms bekraeftelsesskaerm
            self.mode_until = now + 1.5          # 1500 ms visningstid (SW-CAL-004)
            self.message_lines = (               # Paakraevet succesbesked med 4 decimaler
                "KALIBRERING GEMT!",
                f"Faktor: {self.ohms_per_step:.4f}",
                f"Netto ADC: {cal_net:.1f}",
            )
            self.override_buzzer_hz = 3000       # 2000 Hz -> 3000 Hz stigende succestone (SW-CAL-004)
            self.override_buzzer_until = now + 0.35
        else:                                    # Ugyldig kalibrering (<= 10,0 ADC-trin) (SW-CAL-004)
            self.mode = "CAL_MSG"                # Viser fejlbesked i 1500 ms uden at overskrive EEPROM
            self.mode_until = now + 1.5          # 1500 ms visningstid (SW-CAL-004)
            self.message_lines = (               # Paakraevet fejlmeddelelse (SW-CAL-004)
                "FEJL: Lavt signal!",
                "Intet blev gemt.",
            )
            self.override_buzzer_hz = 400        # 400 Hz fejltone i 500 ms (SW-CAL-004)
            self.override_buzzer_until = now + 0.50

    def step(self) -> DisplayFrame:
        """
        Udfoerer én 100 ms firmware-cyklus (svarende til loop() i Arduino-koden)
        og returnerer den komplette DisplayFrame til OLED, oscilloskop og buzzer.

        Returnerer:
            DisplayFrame med alle opdaterede maalevaerdier og UI-tilstande.
        """
        now = time.monotonic()                   # Monotonisk systemtid til knap-hold og menutimere

        # --- Tjek om SW1 har vaeret holdt inde >= 2,5 sekunder (SW-CAL-001) ---
        if self.sw1_pressed and (not self.sw1_long_triggered):  # Kun mens knappen holdes nede
            if (now - self.sw1_press_start) >= LONG_PRESS_SEC:  # Har holdetiden naaet 2500 ms?
                self.sw1_long_triggered = True   # Marker at langt tryk er opnaaet
                self.mode = "HOLD_PROMPT"        # Viser "SLIP KNAPPEN FOR KALIBRERING..." (SW-CAL-001)
                self.message_lines = ("SLIP KNAPPEN FOR", "KALIBRERING...")
                self.override_buzzer_hz = 1500   # 1500 Hz kvitteringstone i 150 ms (SW-CAL-001)
                self.override_buzzer_until = now + 0.20

        # --- Tilbagevenden til NORMAL efter tidsbegraensede beskeder ---
        if self.mode in ("BOOT", "ZEROING", "CAL_MSG") and now >= self.mode_until:
            self.mode = "NORMAL"                 # Gaa tilbage til normal kontinuerlig maaling
            self.message_lines = ()              # Ryd midlertidig besked

        # --- Vaelg antal samples iht. aktiv tilstand (SW-DSP-001, SW-CAL-003) ---
        sample_count = SAMPLES_MENU_LIVE if self.mode == "CAL_MENU" else SAMPLES_NORMAL
        raw_adc, snap = self.measure_filtered_adc(sample_count)  # Trimmed Mean filtrering

        # --- Batterispaendingsberegning paa A1 (SW-DSP-005) ---
        batt_volts = (snap.adc_battery * 5.0 / 1023.0) * 2.0  # Identisk formel med firmwaren

        # --- Nulpunktskorrektion og lineaer skalering (SW-DSP-002) ---
        net_adc = max(0.0, raw_adc - self.zero_offset)  # Afskaerer negative vaerdier til 0,0
        instant_esr = net_adc * self.ohms_per_step      # Beregner oejeblikkelig ESR i Ohm

        # --- EMA med alpha = 0,35 og spring-bypass (SW-DSP-003) ---
        is_open = raw_adc > OPEN_CIRCUIT_ADC     # Aabne prober / OL ved raw_adc > 950
        if self.mode == "NORMAL":                # Opdaterer kun EMA i normal maaletilstand
            bypass = is_open or self.first_reading or (abs(instant_esr - self.filtered_esr) > EMA_BYPASS_JUMP_OHMS)
            if bypass:                           # Oejeblikkelig opdatering ved OL, boot eller spring > 2,0 Ohm
                self.filtered_esr = instant_esr  # Omgaar filter-traeghed
                if not is_open:                  # Nulstiller kun first_reading ved gyldig kontakt
                    self.first_reading = False   # Aktiverer glat EMA fremadrettet
            else:                                # Stabil maaling -> foersteordens EMA (SW-DSP-003)
                self.filtered_esr = (EMA_ALPHA * instant_esr) + ((1.0 - EMA_ALPHA) * self.filtered_esr)

        # --- Nulpunkts-doedbaand (SW-DSP-004) ---
        display_esr = 0.0 if self.filtered_esr < ZERO_DEADBAND else self.filtered_esr  # Laas < 0,015 Ohm til 0,00

        # --- Akustisk ESR-indikation / Buzzer (SW-UI-003) ---
        if now < self.override_buzzer_until:     # Kvitterings- eller fejltoner har prioritet
            buzzer_hz = self.override_buzzer_hz  # Afspiller aktiv feedback-frekvens
        elif self.mode != "NORMAL":              # Stille i kalibreringsmenu og beskeder
            buzzer_hz = 0                        # Ingen maaletone uden for normal drift
        elif is_open or display_esr >= 10.0:     # Aabne prober eller ESR >= 10,0 Ohm -> stille (SW-UI-003)
            buzzer_hz = 0                        # noTone(D5)
        elif display_esr < 0.15:                 # Kortslutning / ultra-lav ESR (< 0,15 Ohm) (SW-UI-003)
            buzzer_hz = 2800                     # Hoej 2800 Hz tone
        elif display_esr < 2.0:                  # Sund elektrolytkondensator (0,15..2,0 Ohm) (SW-UI-003)
            buzzer_hz = 1800                     # Mellem 1800 Hz tone
        else:                                    # Forhoejet / slidt ESR (2,0..10,0 Ohm) (SW-UI-003)
            buzzer_hz = 800                      # Dyb 800 Hz tone

        return DisplayFrame(                     # Returnerer komplet tilstand til GUI-widgets
            mode=self.mode,
            zero_offset=self.zero_offset,
            ohms_per_step=self.ohms_per_step,
            batt_volts=batt_volts,
            raw_adc=raw_adc,
            net_adc=net_adc,
            instant_esr=instant_esr,
            filtered_esr=self.filtered_esr,
            display_esr=display_esr,
            is_open=is_open,
            buzzer_hz=buzzer_hz,
            message_lines=self.message_lines,
            analog=snap,
        )


# =============================================================================
# KLASSE 3: VirtualOledWidget — 128 x 64 PIXEL-NOEJAGTIGT SSD1306 DISPLAY
# =============================================================================
class VirtualOledWidget(QWidget):
    """
    Tegner det virtuelle 0,96" I2C OLED-display (128 x 64 logiske pixels) med
    QPainter og skarp heltalsopskalering, saa layoutet matcher pulse_esr_meter.ino
    og SW-UI-001 / SW-UI-002 / SW-CAL-003 helt ned paa enkeltpixel-niveau.
    """

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        """Opretter 128x64 framebuffer og fastsaetter passende minimumstoerrelse."""
        super().__init__(parent)                 # Kalder QWidget grundkonstruktoer
        self.frame: DisplayFrame = DisplayFrame()# Seneste modtagne firmware-tilstand
        self.fb: QImage = QImage(128, 64, QImage.Format.Format_RGB32)  # 1:1 logisk SSD1306 framebuffer
        self.setMinimumSize(420, 224)            # Sikrer skarp mindst 3x opskalering med bezel

    def update_frame(self, frame: DisplayFrame) -> None:
        """Modtager en ny DisplayFrame, tegner 128x64 bufferen og gentegner."""
        self.frame = frame                       # Gemmer aktuel frame-tilstand
        self._render_logical_framebuffer()       # Tegner alle 128x64 logiske OLED-pixels
        self.update()                            # Planlaegger Qt repaint paa skaermen

    def _set_pixel(self, x: int, y: int) -> None:
        """Taender én enkelt pixel paa (x, y) med klassisk SSD1306 gul/blaa OLED-farve."""
        if 0 <= x < 128 and 0 <= y < 64:         # Beskytter mod koordinater uden for 128x64 rammen
            # Autentisk dual-zone 0,96" OLED: oeverste 16 raekker er varme rav-gule, nederste 48 er isblaa
            color = 0xFFFFCC33 if y < 16 else 0xFF5CE1FF  # ARGB farvekoder for OLED-fosfor
            self.fb.setPixel(x, y, color)        # Skriver den taendte pixel i framebufferen

    def _draw_hline(self, x0: int, y: int, width: int) -> None:
        """Tegner en vandret 1-pixel linje fra (x0, y) med laengden 'width'."""
        for x in range(x0, x0 + width):          # Gennemloeber hvert vandret punkt
            self._set_pixel(x, y)                # Taender pixelen paa linjen

    def _draw_text(self, x: int, y: int, text: str, size: int = 1) -> None:
        """
        Tegner en ren ASCII tekststreng i den indbyggede 5x7 Adafruit_GFX-font
        med heltals-skalering (size = 1, 2 eller 3).
        """
        cursor_x = x                             # Vandret tegneposition i logiske OLED-pixels
        for ch in text:                          # Gennemloeber hvert tegn i tekststrengen
            glyph = FONT_5X7.get(ch, FONT_5X7[" "])  # Slaar 5-kolonners bitmap op (ukendte -> mellemrum)
            for col_idx, col_bits in enumerate(glyph):  # 5 kolonner pr. tegn
                for row_idx in range(7):         # 7 lodrette pixels pr. kolonne
                    if (col_bits >> row_idx) & 1:# Er bit for denne pixel taendt?
                        for dx in range(size):   # Vandret pixel-skalering (1x, 2x, 3x)
                            for dy in range(size):  # Lodret pixel-skalering (1x, 2x, 3x)
                                self._set_pixel(cursor_x + col_idx * size + dx, y + row_idx * size + dy)
            cursor_x += 6 * size                 # 5 px tegnbredde + 1 px mellemrum skaleret med 'size'

    def _render_logical_framebuffer(self) -> None:
        """Gengiver 1:1 firmware-skærmbilledet paa den 128 x 64 logiske OLED-buffer."""
        self.fb.fill(QColor(8, 12, 18))          # Slukker alle pixels til dyb OLED-sort baggrund
        f = self.frame                           # Kort lokal reference til aktuel tilstand

        if f.mode == "BOOT":                     # --- OPSTARTSBILLEDE (SW-UI-001) ---
            self._draw_text(4, 16, f.message_lines[0], 1)  # "PULSE ESR (3.5 us)"
            self._draw_text(14, 38, f.message_lines[1], 1) # "Faktor: X.XXXX"
            return                               # Afslutter optegning

        if f.mode == "ZEROING":                  # --- NULSTILLING (SW-CAL-002) ---
            self._draw_text(4, 24, "NULSTIL...", 2)  # Stor statusbesked ved kort tryk
            return                               # Afslutter optegning

        if f.mode == "HOLD_PROMPT":              # --- LANGT TRYK BEKRAEFTELSE (SW-CAL-001) ---
            self._draw_text(0, 18, "SLIP KNAPPEN FOR", 1)  # Foerste linje
            self._draw_text(0, 34, "KALIBRERING...", 1)    # Anden linje
            return                               # Afslutter optegning

        if f.mode == "CAL_MENU":                 # --- INTERAKTIV KALIBRERINGSMENU (SW-CAL-003) ---
            self._draw_text(0, 0, "KALIBRERING (EEPROM)", 1)  # Top-overskrift
            self._draw_hline(0, 10, 128)         # Skillelinje paa Y = 10
            self._draw_text(0, 16, f"1. Saet {CAL_RESISTOR_OHMS:.2f} R paa", 1)  # Referencemodstand
            self._draw_text(0, 32, f"Netto ADC: {f.net_adc:.1f}", 1)  # Live 24-sample Netto-ADC
            self._draw_text(0, 52, "2. Tryk knap = GEM", 1)  # Gem-instruktion i bunden
            return                               # Afslutter optegning

        if f.mode == "CAL_MSG":                  # --- GEMT / FEJL BESKED (SW-CAL-004) ---
            y_pos = 12                           # Starter oeverst i hovedfeltet
            for line in f.message_lines:         # Tegner hver beskedlinje fra firmwaren
                self._draw_text(0, y_pos, line, 1)  # Ren ASCII tekst i stoerrelse 1
                y_pos += 16                      # Luftig linjeafstand mellem beskederne
            return                               # Afslutter optegning

        # --- NORMAL HOVEDSKAERM (SW-UI-002) ---
        # Topbjaelke (Y = 0..10):
        self._draw_text(0, 0, f"Z:{int(round(f.zero_offset))}", 1)  # Venstre: aktiv zeroOffset

        if f.batt_volts < 2.0:                   # Hoejre (X = 62, Y = 0): stroemkildestatus
            batt_str = "USB PWR"                 # Under 2,0 V paa VIN -> USB-forsyning
        elif f.batt_volts < 6.8:                 # 2,0 V .. 6,79 V -> lavt batteri advarsel
            batt_str = "LAV BAT!"                # Advarsel foer 5 V regulator-dropout
        else:                                    # >= 6,8 V -> normal batterispaending
            batt_str = f"BAT:{f.batt_volts:.1f}V"  # Batterispaending med 1 decimal
        self._draw_text(62, 0, batt_str, 1)      # Tegner batteristatus paa X = 62 (SW-UI-002)
        self._draw_hline(0, 10, 128)             # Vandret skillelinje fra (0,10) til (128,10)

        # Hovedvisning (AABEN / OL eller ESR med 2 decimaler):
        if f.is_open:                            # Raa ADC > 950 -> aabne prober (SW-UI-002)
            self._draw_text(4, 20, "AABEN / OL", 2)  # Tekststoerrelse 2
            self._draw_text(2, 40, "Ingen kontakt (>40R)", 1)  # Tekststoerrelse 1
        else:                                    # Aktiv maaling inden for omraadet
            esr_str = f"{f.display_esr:.2f}"     # Formaterer ESR med praecis 2 decimaler
            self._draw_text(0, 20, esr_str, 3)   # Stor taludlaesning i tekststoerrelse 3
            unit_x = len(esr_str) * 18           # Beregner x-position umiddelbart efter tallene
            self._draw_text(unit_x, 27, " R", 2) # Enheden " R" i tekststoerrelse 2 (SW-UI-002)

            # Bundens statuslinje paa (X = 0, Y = 52) (SW-UI-002):
            if f.display_esr < 0.20:             # Under 0,20 Ohm -> kortslutning / lav ESR
                status = "Status: KORT / LAV ESR"
            elif f.display_esr < 3.0:            # 0,20 .. 2,99 Ohm -> god kondensator
                status = "Status: GOD KONDENS."
            else:                                # >= 3,00 Ohm -> hoej ESR advarsel
                status = "Status: HOEJ ESR!"
            self._draw_text(0, 52, status, 1)    # Tegner statuslinjen i bunden

    def paintEvent(self, _event) -> None:
        """Tegner OLED-modulet med PCB-ramme og skarp 1:1 opskalering af de 128x64 pixels."""
        painter = QPainter(self)                 # Initialiserer QPainter paa widgetens overflade
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)  # Bloede hjoerner paa kabinetrammen

        # Tegner fysisk PCB- og glas-ramme omkring det virtuelle OLED-display:
        outer = self.rect().adjusted(4, 4, -4, -4)  # Ydre ramme med 4 px margin
        painter.setBrush(QColor(15, 22, 34))     # Moerk instrument-ramme
        painter.setPen(QPen(QColor(45, 62, 84), 2))  # Diskret kantlinje
        painter.drawRoundedRect(outer, 10, 10)   # Afrundet display-bezel

        # Beregner stoerste 2:1 (128:64) visningsrektangel inden for rammen:
        inner = outer.adjusted(14, 14, -14, -14) # Indre glasvindue
        scale = max(1, min(inner.width() // 128, inner.height() // 64))  # Heltals-skaleringsfaktor
        draw_w = 128 * scale                     # Skarp opskaleret bredde
        draw_h = 64 * scale                      # Skarp opskaleret hoejde
        offset_x = inner.x() + (inner.width() - draw_w) // 2  # Vandret centrering
        offset_y = inner.y() + (inner.height() - draw_h) // 2 # Lodret centrering

        # Opskalerer 128x64 billedet med FastTransformation (bevarer knivskarpe OLED-pixels):
        scaled_img = self.fb.scaled(
            draw_w,
            draw_h,
            Qt.AspectRatioMode.IgnoreAspectRatio,
            Qt.TransformationMode.FastTransformation,
        )
        painter.drawImage(offset_x, offset_y, scaled_img)  # Tegner det skarpe OLED-billede
        painter.setPen(QPen(QColor(30, 41, 59), 1))        # Tynd glasramme omkring aktive pixels
        painter.setBrush(Qt.BrushStyle.NoBrush)            # Ingen fyld oven paa pixels
        painter.drawRect(QRect(offset_x, offset_y, draw_w, draw_h))  # Tegner glaskanten
        painter.end()                            # Afslutter QPainter korrekt


# =============================================================================
# KLASSE 4: OscilloscopeWidget — TIDSDOMAENE-VISNING AF MAALESEKVENSEN
# =============================================================================
class OscilloscopeWidget(QWidget):
    """
    Tegner 4 synkroniserede signalspor i tidsdomaenet med QPainter:
      CH1 (Rav):   PD6 / PD3 — 1,0 ms aktiv afladningsfase + 10 us settling
      CH2 (Cyan):  PD2       — 3,50 us aktiv-LAV stroempuls (56x NOP)
      CH3 (Groen): V_Node    — Spaending over DUT + PTC (inkl. delta_V_C rampe)
      CH4 (Lilla): V_OpAmp & V_C1 — MCP6002 udgang og S&H spidsspaending paa A0

    Hvorfor komprimeret tidsakse:
        Afladningen varer 1000 us, mens selve maalingen varer 3,50 us (næsten
        300 gange kortere). En opdelt tidsskala (komprimeret afladningszone +
        udvidet mikrosekund-zone for settling, puls og S&H-hold) goer det
        muligt at aflæse baade 1,0 ms afladningen og 3,50 us rampen tydeligt.
    """

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        """Opretter oscilloskop-widget med passende dimensioner."""
        super().__init__(parent)                 # Kalder QWidget grundkonstruktoer
        self.analog: AnalogSnapshot = AnalogSnapshot()  # Seneste analog-snapshot til kurvetegning
        self.setMinimumSize(520, 320)            # God plads til 4 tydelige kanaler og akse-labels

    def update_analog(self, analog: AnalogSnapshot) -> None:
        """Opdaterer de viste kurveformer med seneste fysiske maaledata."""
        self.analog = analog                     # Gemmer nyt snapshot
        self.update()                            # Gentegner oscilloskopet

    def paintEvent(self, _event) -> None:
        """Tegner gitter, tidszoner og de 4 analoge/digitale signalspor."""
        p = QPainter(self)                       # Initialiserer QPainter
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)  # Skarpe, bloede kurver

        w = self.width()                         # Aktuel widget-bredde i pixels
        h = self.height()                        # Aktuel widget-hoejde i pixels

        # Baggrund og instrumentramme:
        p.fillRect(self.rect(), QColor(10, 14, 22))  # Moerk laboratorie-oscilloskop baggrund
        p.setPen(QPen(QColor(35, 48, 68), 1))    # Diskret ydre kant
        p.drawRect(0, 0, w - 1, h - 1)           # Ramme omkring hele oscilloskopet

        margin_l, margin_r, margin_t, margin_b = 112, 16, 28, 26  # Plads til kanalnavne og tidslinje
        plot_x = margin_l                        # Venstre kant af grafomraadet
        plot_w = max(100, w - margin_l - margin_r)  # Grafomraadets bredde
        plot_h = max(120, h - margin_t - margin_b)  # Grafomraadets samlede hoejde

        # Opdeling af den vandrette tidsakse i de 4 fysiske faser:
        x_dis_end = plot_x + int(plot_w * 0.28)  # 0..28 %: 1,0 ms aktiv afladning (PD6 HOEJ, PD3 OUTPUT LAV)
        x_set_end = plot_x + int(plot_w * 0.40)  # 28..40 %: 10 us settling-tid (Q2 lukker, PD3 Hi-Z)
        x_pls_end = plot_x + int(plot_w * 0.68)  # 40..68 %: 3,50 us stroempuls (PD2 LAV, 56x NOP)
        x_end = plot_x + plot_w                  # 68..100 %: S&H hold-fase + A0 ADC-aflaesning (~104 us)

        # Tegner diskrete farvezoner for de 4 tidsfaser:
        p.fillRect(QRect(plot_x, margin_t, x_dis_end - plot_x, plot_h), QColor(245, 158, 11, 14))  # Afladning
        p.fillRect(QRect(x_dis_end, margin_t, x_set_end - x_dis_end, plot_h), QColor(148, 163, 184, 12))  # Settling
        p.fillRect(QRect(x_set_end, margin_t, x_pls_end - x_set_end, plot_h), QColor(6, 182, 212, 22))    # 3,50 us puls
        p.fillRect(QRect(x_pls_end, margin_t, x_end - x_pls_end, plot_h), QColor(168, 85, 247, 14))       # S&H + ADC

        # Tegner lodrette fase-skillelinjer og tidslabels i toppen:
        p.setPen(QPen(QColor(51, 65, 85), 1, Qt.PenStyle.DashLine))  # Stiplet fase-gitter
        for vx in (x_dis_end, x_set_end, x_pls_end):  # De tre fase-overgange
            p.drawLine(vx, margin_t, vx, margin_t + plot_h)  # Lodret skillelinje

        header_font = QFont("Monospace", 8)      # Kompakt monospace-skrifttype til fasetitler
        p.setFont(header_font)                   # Aktiverer skrifttypen
        p.setPen(QColor(148, 163, 184))          # Daempet neutral tekstfarve
        p.drawText(plot_x + 4, 18, "1. Aflad (1,0 ms)")         # Fase 1 label
        p.drawText(x_dis_end + 4, 18, "10 us")                  # Fase 2 label
        p.drawText(x_set_end + 4, 18, "3. Puls (3,50 us)")      # Fase 3 label
        p.drawText(x_pls_end + 4, 18, "4. S&H Hold -> A0 ADC")  # Fase 4 label

        lane_h = plot_h / 4.0                    # Hver af de 4 kanaler faar 25 % af grafhoejden
        a = self.analog                          # Lokal reference til analoge spids- og rampevaerdier

        def lane_y(lane_idx: int, norm_val: float) -> float:
            """Omregner en normaliseret amplitude [0.0 .. 1.0] til Y-pixel i kanal 'lane_idx'."""
            top = margin_t + lane_idx * lane_h + 10.0   # Oeverste grafgraense i kanalen
            bot = margin_t + (lane_idx + 1) * lane_h - 10.0  # Nederste 0V-linje i kanalen
            clamped = max(0.0, min(1.0, norm_val))      # Begraenser vaerdi til [0, 1]
            return bot - clamped * (bot - top)          # Invertér Y-aksen (hoejere spaending opad)

        # Tegner vandrette 0 V basislinjer for hver kanal:
        p.setPen(QPen(QColor(30, 41, 59), 1))    # Svag vandret reference-linje
        for idx in range(4):                     # Alle 4 kanaler
            y0 = lane_y(idx, 0.0)                # 0 V niveau for denne kanal
            p.drawLine(plot_x, int(y0), x_end, int(y0))  # Basislinje

        # --- KANAL 0: PD6 / PD3 (1,0 ms Aktiv Afladning, SW-TIM-001) ---
        path0 = QPainterPath()                   # Vektorsti til digitalt afladningssignal
        path0.moveTo(plot_x, lane_y(0, 1.0))     # PD6 HOEJ (Q2 tændt) og PD3 OUTPUT LAV (C1 toemmes)
        path0.lineTo(x_dis_end, lane_y(0, 1.0))  # Fastholdes i 1000 us (1,0 ms)
        path0.lineTo(x_dis_end, lane_y(0, 0.0))  # Slukkes ved t = 1000 us (SW-TIM-002)
        path0.lineTo(x_end, lane_y(0, 0.0))      # Forbliver inaktiv under settling, puls og ADC
        p.setPen(QPen(QColor(245, 158, 11), 2))  # Rav-gul kurvefarve
        p.drawPath(path0)                        # Tegner kanal 0

        # --- KANAL 1: PD2 (3,50 us Aktiv-LAV Stroempuls, SW-TIM-003) ---
        path1 = QPainterPath()                   # Vektorsti til aktiv-LAV pulsstyring paa PD2
        path1.moveTo(plot_x, lane_y(1, 1.0))     # Hviletilstand: PD2 HOEJ (Q1 BC557B spaerret)
        path1.lineTo(x_set_end, lane_y(1, 1.0))  # Forbliver HOEJ under afladning og 10 us settling
        path1.lineTo(x_set_end, lane_y(1, 0.0))  # Traekkes LAV via PORTD &= ~(1<<PD2) -> Q1 aabner!
        path1.lineTo(x_pls_end, lane_y(1, 0.0))  # Fastholdes i praecis 56 NOP = 3,50 us
        path1.lineTo(x_pls_end, lane_y(1, 1.0))  # Saettes HOEJ via PORTD |= (1<<PD2) -> Q1 lukker
        path1.lineTo(x_end, lane_y(1, 1.0))      # Forbliver HOEJ mens ADC aflaeser C1
        p.setPen(QPen(QColor(6, 182, 212), 2))   # Laser-cyan kurvefarve
        p.drawPath(path1)                        # Tegner kanal 1

        # --- KANAL 2: V_Node (DUT + PTC spaending inkl. delta_V_C rampe) ---
        v_res_norm = min(1.0, a.v_node_res_mv / 900.0)   # Resistivt trin normaliseret til 900 mV
        v_peak_norm = min(1.0, a.v_node_peak_mv / 900.0) # Slutspaending inkl. delta_V_C (klippet ved 880 mV)
        path2 = QPainterPath()                   # Vektorsti for Node_Beskyttelse
        path2.moveTo(plot_x, lane_y(2, 0.0))     # Afladet til 0 mV af Q2 + R7
        path2.lineTo(x_set_end, lane_y(2, 0.0))  # 0 mV gennem settling-tiden
        path2.lineTo(x_set_end, lane_y(2, v_res_norm))   # Oejeblikkeligt ohmsk spring I_puls * (PTC + ESR)
        path2.lineTo(x_pls_end, lane_y(2, v_peak_norm))  # Lineaer opladningsrampe delta_V_C = (I * dt) / C
        path2.lineTo(x_pls_end, lane_y(2, max(0.0, v_peak_norm - v_res_norm)))  # Restladning paa C efter puls
        path2.lineTo(x_end, lane_y(2, max(0.0, v_peak_norm - v_res_norm)))      # Afventer naeste 1 ms afladning
        p.setPen(QPen(QColor(34, 197, 94), 2))   # Groen signalfarve for DUT-node
        p.drawPath(path2)                        # Tegner kanal 2

        # --- KANAL 3: V_OpAmp (stiplet) og V_C1 Sample & Hold spids (fuldt optrukket) ---
        op_norm = min(1.0, a.v_opamp_peak_v / 5.0)  # MCP6002 udgang normaliseret til 5,0 V
        sh_norm = min(1.0, a.v_sh_peak_v / 5.0)     # S&H kondensator C1 normaliseret til 5,0 V

        # Stiplet MCP6002 op-amp udgang (falder tilbage efter pulsens slut):
        path_op = QPainterPath()                 # Vektorsti til op-ampens raa udgangspuls
        path_op.moveTo(plot_x, lane_y(3, 0.0))   # 0 V under afladning
        path_op.lineTo(x_set_end, lane_y(3, 0.0))# 0 V under settling
        path_op.lineTo(x_set_end + 8, lane_y(3, op_norm))  # Hurtig stigning (21x forstaerkning)
        path_op.lineTo(x_pls_end, lane_y(3, op_norm))      # Top-plateau under pulsen
        path_op.lineTo(x_pls_end + 8, lane_y(3, 0.05))     # Falder tilbage naar pulsen slukkes
        path_op.lineTo(x_end, lane_y(3, 0.05))             # Hviler taet paa 0 V
        p.setPen(QPen(QColor(148, 163, 184, 150), 1.5, Qt.PenStyle.DashLine))  # Stiplet graa op-amp kurve
        p.drawPath(path_op)                      # Tegner op-ampens udgangspuls

        # Fuldt optrukket C1 Sample & Hold spidsspaending (fastholdt af diode D3 frem til A0):
        path_sh = QPainterPath()                 # Vektorsti til Node_SH / C1 (10 nF)
        path_sh.moveTo(plot_x, lane_y(3, 0.0))   # 0 V fordi PD3 (OUTPUT LOW) toemte C1 gennem R6
        path_sh.lineTo(x_set_end, lane_y(3, 0.0))# 0 V (PD3 er nu Hi-Z)
        # Eksponentiel opladning af C1 under de 3,50 us:
        steps = 16                               # 16 segmenter giver en glat RC-ladekurve
        for s in range(1, steps + 1):            # Beregner ladekurven gennem pulsen
            frac = s / float(steps)              # Relativ fremdrift 0..1 gennem de 3,50 us
            x_pt = x_set_end + frac * (x_pls_end - x_set_end)  # X-koordinat
            y_val = sh_norm * (1.0 - math.exp(-3.2 * frac)) / (1.0 - math.exp(-3.2))  # Eksponentiel form
            path_sh.lineTo(x_pt, lane_y(3, y_val))  # Tilfoejer punkt paa ladekurven
        path_sh.lineTo(x_end, lane_y(3, sh_norm * 0.995))  # D3 spaerrer -> C1 holder spidsen til A0!
        p.setPen(QPen(QColor(192, 132, 252), 2.2))  # Tydelig lilla kurve for S&H paa A0
        p.drawPath(path_sh)                      # Tegner Sample & Hold kurven

        # Tegner venstre-kanalernes etiketter og live spidsvaerdier:
        labels = [
            ("PD6/PD3", "1,0 ms Aflad", QColor(245, 158, 11)),
            ("PD2 Puls", f"{a.i_pulse_ma:.1f} mA", QColor(6, 182, 212)),
            ("V_Node", f"{a.v_node_peak_mv:.0f} mV", QColor(34, 197, 94)),
            ("V_C1 (A0)", f"{a.v_sh_peak_v:.2f} V", QColor(192, 132, 252)),
        ]
        for idx, (title, val_str, col) in enumerate(labels):  # Tegner tekst til venstre for hver kanal
            y_mid = int(margin_t + idx * lane_h + lane_h * 0.45)  # Lodret midtpunkt i kanalen
            p.setPen(col)                        # Matcher tekstfarven med kurvefarven
            p.setFont(QFont("Monospace", 9, QFont.Weight.Bold))  # Tydelig kanaloverskrift
            p.drawText(8, y_mid, title)          # Kanalnavn
            p.setPen(QColor(203, 213, 225))      # Lys neutral farve til maalevaerdien
            p.setFont(QFont("Monospace", 8))     # Kompakt maalevaerdi
            p.drawText(8, y_mid + 14, val_str)   # Live numerisk spidsvaerdi

        # Bund-forklaring om kapacitansbidraget delta_V_C:
        p.setPen(QColor(148, 163, 184))          # Daempet fodnote-farve
        p.setFont(QFont("Monospace", 8))         # Monospace til formler og data
        footer = (
            f"delta_V_C = {a.delta_vc_mv:.2f} mV  |  "
            f"MCP6002 spids = {a.v_opamp_peak_v:.2f} V  |  "
            f"AVCC = {a.v_cc_rail:.2f} V  |  "
            f"Outliers i blok: {a.outlier_count}"
        )
        p.drawText(plot_x, h - 8, footer)        # Tegner samlet analog fodnote langs bunden
        p.end()                                  # Afslutter QPainter korrekt


# =============================================================================
# KLASSE 5: BuzzerIndicatorWidget — VISUEL AKUSTISK FEEDBACK (BZ1 paa D5)
# =============================================================================
class BuzzerIndicatorWidget(QWidget):
    """
    Viser piezo-buzzerens (BZ1 paa pin D5) aktive frekvens i realtid:
    2800 Hz (kort/lav ESR), 1800 Hz (god kondensator), 800 Hz (hoej ESR) eller
    Stille, med tydelig tekst- og boelgeindikation (SW-UI-003).
    """

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        """Opretter buzzer-indikatoren med kompakt instrument-hoejde."""
        super().__init__(parent)                 # Kalder QWidget grundkonstruktoer
        self.freq_hz: int = 0                    # Aktuel aktiv tonefrekvens (0 = stille)
        self.phase: int = 0                      # Animeret boelgefase for visuel puls
        self.setMinimumHeight(58)                # Fast plads til ikon, frekvens og bemaerkning

    def set_frequency(self, freq_hz: int) -> None:
        """Opdaterer buzzer-frekvensen og fremrykker den visuelle lydboelge."""
        self.freq_hz = freq_hz                   # Gemmer aktuel frekvens i Hz
        if freq_hz > 0:                          # Animerer kun naar buzzeren rent faktisk lyder
            self.phase = (self.phase + 1) % 3    # Cykler mellem 3 lydboelge-trin
        self.update()                            # Gentegner indikatoren

    def paintEvent(self, _event) -> None:
        """Tegner buzzer-tilstanden med farve + eksplicit frekvenstekst."""
        p = QPainter(self)                       # Initialiserer QPainter
        p.setRenderHint(QPainter.RenderHint.Antialiasing, True)  # Bloede former

        rect = self.rect().adjusted(2, 2, -2, -2)# Indre kortramme
        p.setBrush(QColor(15, 22, 34))           # Moerk instrument-baggrund
        p.setPen(QPen(QColor(35, 48, 68), 1))    # 1 px haarlinje-kant
        p.drawRoundedRect(rect, 6, 6)            # Tegner baggrundskortet

        # Bestemmer farve og pædagogisk beskrivelse ud fra frekvensbaandet (SW-UI-003):
        if self.freq_hz == 0:                    # Lydloes tilstand
            accent = QColor(100, 116, 139)       # Neutral skifer-graa
            title = "BZ1 (D5): Stille"           # Eksplicit tilstandstekst
            sub = "noTone(D5) — Aaben / >= 10 Ohm"
        elif self.freq_hz >= 2500:               # 2800 Hz eller 3000 Hz kvittering
            accent = QColor(6, 182, 212)         # Klar cyan
            title = f"BZ1 (D5): {self.freq_hz} Hz"
            sub = "Hoej tone — Kort / Ultra-lav ESR (< 0,15 R)" if self.freq_hz == 2800 else "Kvitteringstone"
        elif self.freq_hz >= 1500:               # 1800 Hz god kondensator eller 1500/2000 Hz systemtone
            accent = QColor(34, 197, 94)         # Sund groen
            title = f"BZ1 (D5): {self.freq_hz} Hz"
            sub = "Mellemtone — God kondensator (0,15 - 2,0 R)" if self.freq_hz == 1800 else "Systemtone"
        elif self.freq_hz >= 700:                # 800 Hz forhoejet / slidt ESR
            accent = QColor(245, 158, 11)        # Advarsels-rav
            title = f"BZ1 (D5): {self.freq_hz} Hz"
            sub = "Dyb tone — Forhoejet / slidt ESR (2,0 - 10 R)"
        else:                                    # 400 Hz fejltone
            accent = QColor(239, 68, 68)         # Fejl-roed
            title = f"BZ1 (D5): {self.freq_hz} Hz"
            sub = "Fejltone — Ugyldig kalibrering / I2C-fejl"

        # Tegner lille piezo-symbol og animerede lydbuer til venstre:
        cx, cy = 28, self.height() // 2          # Center for piezo-skiven
        p.setBrush(accent if self.freq_hz > 0 else QColor(30, 41, 59))  # Lyser op naar aktiv
        p.setPen(QPen(accent, 1.5))              # Kontur om piezo-elementet
        p.drawEllipse(cx - 8, cy - 8, 16, 16)    # Selve piezo-membranen

        if self.freq_hz > 0:                     # Tegner lydboelge-buer naar buzzeren afgiver tone
            for ring in range(1, 4):             # Op til 3 koncentriske lydbuer
                if ring <= (self.phase + 1):     # Pulserer i takt med opdateringen
                    r = 9 + ring * 5             # Radius for hver bue
                    p.setPen(QPen(accent, 1.5))  # Boelgefarve
                    p.drawArc(cx - r, cy - r, r * 2, r * 2, -45 * 16, 90 * 16)  # Hoejrevendt lydbue

        # Tegner frekvenstekst og beskrivelse:
        p.setPen(QColor(241, 245, 249))          # Hoej kontrast til hovedlinje
        p.setFont(QFont("Monospace", 10, QFont.Weight.Bold))  # Tydelig frekvensangivelse
        p.drawText(64, 24, title)                # Frekvens i Hz eller "Stille"
        p.setPen(QColor(148, 163, 184))          # Daempet undertekst
        p.setFont(QFont("Sans Serif", 8))        # Forklarende statusbeskrivelse
        p.drawText(64, 42, sub)                  # Beskrivelse af lydbaandet
        p.end()                                  # Afslutter QPainter korrekt


# =============================================================================
# KLASSE 6: EsrDigitalTwinWindow — HOVEDVINDUE OG BRUGERGRENSEFLADE
# =============================================================================
class EsrDigitalTwinWindow(QMainWindow):
    """
    Samler hele den digitale tvilling i ét overskueligt laboratorie-vindue med
    kontrolpanel til venstre (DUT, stroemforsyning, SW1, stoejinjektion) samt
    OLED-display, buzzer, DSP-telemetri og oscilloskop til hoejre.
    """

    def __init__(self) -> None:
        """Opbygger modeller, UI-widgets og 100 ms realtidstimeren."""
        super().__init__()                       # Initialiserer QMainWindow
        self.setWindowTitle("AVR Puls-ESR Meter — Digital Tvilling (SPEC-ESR-AVR-001 Rev. 3.0)")
        self.resize(1160, 740)                   # Generoes skrivebordsstoerrelse uden klipning

        self.hw = AnalogHardwareModel()          # Opretter fysisk kredsloebsmodel
        self.fw = AvrFirmwareEmulator(self.hw)   # Opretter 1:1 ATmega328P firmware-emulator

        self._apply_dark_lab_theme()             # Anvender roligt, hoejkontrast instrument-tema
        self._build_ui()                         # Opbygger alle kontrolpaneler og grafiske widgets
        self._apply_preset(0)                    # Starter paa foerste preset ("Aabne prober (OL)")

        # Starter 100 ms timer svarende til hovedloopets opdateringstakt (SW-UI-002):
        self.sim_timer = QTimer(self)            # Qt-timer til realtidseksekvering
        self.sim_timer.timeout.connect(self._on_tick)  # Kalder _on_tick hvert 100 ms
        self.sim_timer.start(UI_REFRESH_MS)      # Starter 10 Hz simulering

    def _apply_dark_lab_theme(self) -> None:
        """Saetter et rent, dæmpet skifer-tema til hele PySide6-applikationen."""
        self.setStyleSheet("""
            QMainWindow, QWidget { background-color: #0B0E14; color: #E2E8F0; font-family: 'Segoe UI', sans-serif; }
            QGroupBox {
                border: 1px solid #1E293B; border-radius: 6px; margin-top: 10px;
                padding: 12px 10px 10px 10px; font-weight: 600; color: #CBD5E1;
            }
            QGroupBox::title { subcontrol-origin: margin; left: 10px; padding: 0 6px; }
            QPushButton {
                background-color: #162032; border: 1px solid #334155; border-radius: 5px;
                padding: 7px 12px; color: #F1F5F9; font-weight: 600;
            }
            QPushButton:hover { background-color: #1E293B; border-color: #06B6D4; }
            QPushButton:pressed { background-color: #0E7490; }
            QComboBox, QDoubleSpinBox {
                background-color: #111827; border: 1px solid #334155; border-radius: 4px;
                padding: 4px 8px; color: #F8FAFC;
            }
        """)

    def _build_ui(self) -> None:
        """Konstruerer venstre kontrolsoejle og hoejre visualiseringsomraade."""
        central = QWidget()                      # Central container-widget for QMainWindow
        self.setCentralWidget(central)           # Monterer containeren i hovedvinduet
        root = QHBoxLayout(central)              # Vandret 2-spaltet hovedlayout
        root.setSpacing(14)                      # Luft mellem kontrolpanel og instrumenter
        root.setContentsMargins(14, 14, 14, 14)  # Ensartet ydre margin

        # ================= VENSTRE SOEJLE: STYRING & TESTOBJEKT =================
        left_col = QVBoxLayout()                 # Lodret stak af kontrolbokse
        left_col.setSpacing(10)                  # Afstand mellem kontrolgrupper

        # --- Gruppe 1: Testobjekt (DUT) ---
        dut_group = QGroupBox("Testobjekt (DUT paa Probe + / -)")
        dut_layout = QVBoxLayout(dut_group)      # Lodret layout i DUT-boksen

        self.preset_combo = QComboBox()          # Hurtig-vaelger med alle kravspecifikationens scenarier
        self.presets = [                         # Liste over foruddefinerede fysiske testobjekter
            ("Aabne prober (OL)", True, 0.0, None),
            ("Kortsluttede prober (0,00 Ohm — Zero)", False, 0.0, None),
            ("Praecisionsmodstand 1,00 Ohm", False, 1.00, None),
            ("Kalibreringsmodstand 4,70 Ohm (R_CAL)", False, 4.70, None),
            ("Praecisionsmodstand 10,0 Ohm", False, 10.0, None),
            ("Lav-ESR Elektrolyt: 1000 uF / 0,08 Ohm", False, 0.08, 1000.0),
            ("Sund Elektrolyt: 100 uF / 0,50 Ohm", False, 0.50, 100.0),
            ("Slidt Elektrolyt: 47 uF / 4,20 Ohm", False, 4.20, 47.0),
            ("Lille Kondensator: 1 uF / 0,50 Ohm (dV_C effekt!)", False, 0.50, 1.0),
            ("Brugerdefineret Kondensator (C + ESR)", False, 1.20, 220.0),
        ]
        for label, *_ in self.presets:           # Indsaetter alle presets i dropdown-menuen
            self.preset_combo.addItem(label)     # Tilfoejer tekstlabel
        self.preset_combo.currentIndexChanged.connect(self._apply_preset)  # Kobler valg til fysikmodel
        dut_layout.addWidget(self.preset_combo)  # Tilfoejer valgboksen

        esr_row = QHBoxLayout()                  # Raekke til finjustering af ESR [0,00 .. 25,00 Ohm]
        esr_row.addWidget(QLabel("ESR (Ohm):"))  # Etiket
        self.esr_spin = QDoubleSpinBox()         # Praecis talindtastning for ESR
        self.esr_spin.setRange(0.0, 25.0)        # Omraade 0,00 til 25,00 Ohm iht. brugerkrav
        self.esr_spin.setSingleStep(0.05)        # Fine trin paa 0,05 Ohm
        self.esr_spin.setDecimals(2)             # 2 decimalers oploesning
        self.esr_spin.valueChanged.connect(self._on_custom_dut_changed)  # Live opdatering
        esr_row.addWidget(self.esr_spin)         # Tilfoejer spinbox
        dut_layout.addLayout(esr_row)            # Indsaetter raekken i DUT-boksen

        cap_row = QHBoxLayout()                  # Raekke til valg af kapacitans [1 .. 4700 uF]
        self.is_cap_check = QCheckBox("Kondensator (uF):")  # Skifter mellem modstand og kondensator
        self.is_cap_check.toggled.connect(self._on_custom_dut_changed)  # Live opdatering
        cap_row.addWidget(self.is_cap_check)     # Tilfoejer checkbox
        self.cap_spin = QDoubleSpinBox()         # Indtastning af kapacitans i mikrofarad
        self.cap_spin.setRange(1.0, 4700.0)      # Omraade 1 uF til 4700 uF iht. brugerkrav
        self.cap_spin.setSingleStep(10.0)        # Praktisk trinstoerrelse
        self.cap_spin.setDecimals(1)             # 1 decimal
        self.cap_spin.setValue(100.0)            # Standard 100 uF
        self.cap_spin.valueChanged.connect(self._on_custom_dut_changed)  # Live opdatering
        cap_row.addWidget(self.cap_spin)         # Tilfoejer kapacitans-spinbox
        dut_layout.addLayout(cap_row)            # Indsaetter raekken

        left_col.addWidget(dut_group)            # Tilfoejer DUT-gruppen til venstre soejle

        # --- Gruppe 2: Stroemforsyning (9 V Batteri / USB PWR) ---
        pwr_group = QGroupBox("Stroemforsyning (9 V Batteri / USB)")
        pwr_layout = QVBoxLayout(pwr_group)      # Lodret layout

        self.usb_check = QCheckBox("USB-stroem tilstand (VIN = 0 V -> 'USB PWR')")
        self.usb_check.toggled.connect(self._on_power_changed)  # Skifter til USB PWR
        pwr_layout.addWidget(self.usb_check)     # Tilfoejer checkbox

        self.batt_label = QLabel("Batterispaending (VIN): 9,0 V  |  +5V Rail: 5,00 V")
        pwr_layout.addWidget(self.batt_label)    # Live tekst med baade VIN og NCP1117 +5V rail

        self.batt_slider = QSlider(Qt.Orientation.Horizontal)  # Skyder fra 0,0 V til 9,6 V
        self.batt_slider.setRange(0, 96)         # Heltal i tiendedele Volt (0 -> 0,0 V, 96 -> 9,6 V)
        self.batt_slider.setValue(90)            # Starter paa et friskt 9,0 V batteri
        self.batt_slider.valueChanged.connect(self._on_power_changed)  # Live opdatering
        pwr_layout.addWidget(self.batt_slider)   # Tilfoejer skyderen
        left_col.addWidget(pwr_group)            # Tilfoejer stroemforsyningsgruppen

        # --- Gruppe 3: Interaktiv SW1 Knap & EEPROM ---
        sw_group = QGroupBox("Betjening (SW1 paa D4) & EEPROM")
        sw_layout = QVBoxLayout(sw_group)        # Lodret layout

        self.sw1_btn = QPushButton("SW1: Hold kort (<2,5s) = ZERO  |  Hold >=2,5s = KALIBRER")
        self.sw1_btn.pressed.connect(self.fw.sw1_press)     # Registrerer fysisk nedtryk (SW-CAL-001)
        self.sw1_btn.released.connect(self.fw.sw1_release)  # Skelner kort vs. langt tryk ved slip
        sw_layout.addWidget(self.sw1_btn)        # Primaer taktil knap

        sw_shortcuts = QHBoxLayout()             # Hjælpeknapper til hurtig test af kalibrering og EEPROM
        btn_cal_menu = QPushButton("Aabn Kalibreringsmenu (2,5s)")
        btn_cal_menu.clicked.connect(self.fw.trigger_enter_calibration_menu)  # Simulerer 2,5 s langt tryk
        btn_reset_ee = QPushButton("Nulstil EEPROM (0,045)")
        btn_reset_ee.clicked.connect(self.fw.reset_eeprom)  # Nulstiller esr_eeprom.json
        sw_shortcuts.addWidget(btn_cal_menu)     # Tilfoejer genvej til kalibreringsmenu
        sw_shortcuts.addWidget(btn_reset_ee)     # Tilfoejer EEPROM-nulstilling
        sw_layout.addLayout(sw_shortcuts)        # Tilfoejer genvejsraekken
        left_col.addWidget(sw_group)             # Tilfoejer betjeningsgruppen

        # --- Gruppe 4: Stoejinjektion (Demonstration af Trimmed Mean) ---
        noise_group = QGroupBox("Stoej- & Outlier-injektion (SW-DSP-001)")
        noise_layout = QVBoxLayout(noise_group)  # Lodret layout

        btn_spike = QPushButton("Injekter Elektrisk Stoej / Spikes (1,2 s byge)")
        btn_spike.clicked.connect(lambda: self.hw.trigger_spike_burst(12))  # Injicerer kraftige outliers
        noise_layout.addWidget(btn_spike)        # Tilfoejer stoej-knappen

        self.emi_check = QCheckBox("Vedvarende EMI-stoej (sammenlign Raa snit vs. Trimmed Mean)")
        self.emi_check.toggled.connect(lambda on: setattr(self.hw, "continuous_emi", on))  # Toggler EMI
        noise_layout.addWidget(self.emi_check)   # Tilfoejer EMI-afkrydsning
        left_col.addWidget(noise_group)          # Tilfoejer stoejgruppen

        left_col.addStretch(1)                   # Skubber kontrollerne paent op mod toppen

        left_wrapper = QWidget()                 # Fast-bredde beholder for venstre soejle
        left_wrapper.setFixedWidth(360)          # Optimeret bredde til kontrollerne
        left_wrapper.setLayout(left_col)         # Monterer kontrolsoejlen
        root.addWidget(left_wrapper)             # Tilfoejer til hovedlayoutet

        # ================= HOEJRE SOEJLE: OLED, BUZZER, DSP & OSCILLOSKOP =================
        right_col = QVBoxLayout()                # Lodret stak af visuelle instrumenter
        right_col.setSpacing(12)                 # Ensartet luft

        top_row = QHBoxLayout()                  # Oeverste raekke: OLED til venstre, Buzzer + DSP til hoejre
        self.oled_widget = VirtualOledWidget()   # 128x64 virtuelt SSD1306 display
        top_row.addWidget(self.oled_widget, 3)   # Giver OLED god visuel vaegt

        right_meta = QVBoxLayout()               # Hoejre panel ved siden af OLED
        self.buzzer_widget = BuzzerIndicatorWidget()  # Visuel frekvensindikator for BZ1
        right_meta.addWidget(self.buzzer_widget) # Tilfoejer buzzer-widget

        dsp_box = QGroupBox("Live DSP- & Register-telemetri")
        dsp_grid = QGridLayout(dsp_box)          # 2-spaltet noegletals-tabel
        self.lbl_raw_mean = QLabel("—")          # Simpelt raat gennemsnit (paavirkes af spikes!)
        self.lbl_trimmed = QLabel("—")           # Trimmed Mean 25%/25% (afviser spikes!)
        self.lbl_net_adc = QLabel("—")           # Netto ADC efter zeroOffset
        self.lbl_factor = QLabel("—")            # Aktiv ohmsPerStep fra EEPROM
        self.lbl_ema = QLabel("—")               # Instant ESR vs. EMA-filtreret ESR

        mono_bold = QFont("Monospace", 9, QFont.Weight.Bold)  # Tabular monospace til live tal
        for lbl in (self.lbl_raw_mean, self.lbl_trimmed, self.lbl_net_adc, self.lbl_factor, self.lbl_ema):
            lbl.setFont(mono_bold)               # Ensartet, flimmerfri tal-skrifttype

        rows = [                                 # Rækker i DSP-telemetrien
            ("Raa Snit (ufiltreret):", self.lbl_raw_mean),
            ("Trimmed Mean (50%):", self.lbl_trimmed),
            ("Netto ADC (efter Z):", self.lbl_net_adc),
            ("EEPROM Faktor:", self.lbl_factor),
            ("Instant / EMA ESR:", self.lbl_ema),
        ]
        for row_idx, (caption, value_lbl) in enumerate(rows):  # Placerer alle rækker i gitteret
            dsp_grid.addWidget(QLabel(caption), row_idx, 0)    # Venstre etiket
            dsp_grid.addWidget(value_lbl, row_idx, 1)          # Hoejre live vaerdi

        right_meta.addWidget(dsp_box)            # Tilfoejer DSP-boksen
        top_row.addLayout(right_meta, 2)         # Tilfoejer hoejre metadata-blok til oeverste raekke
        right_col.addLayout(top_row)             # Indsaetter oeverste raekke

        scope_group = QGroupBox("Tidsdomaene-Oscilloskop (1,0 ms Afladning -> 10 us -> 3,50 us Puls -> S&H)")
        scope_layout = QVBoxLayout(scope_group)  # Indrammer oscilloskopet
        self.scope_widget = OscilloscopeWidget() # 4-kanals QPainter oscilloskop
        scope_layout.addWidget(self.scope_widget)# Monterer oscilloskopet
        right_col.addWidget(scope_group, 1)      # Giver oscilloskopet resten af hoejden

        root.addLayout(right_col, 1)             # Tilfoejer hoejre soejle med fleksibel bredde

    def _apply_preset(self, index: int) -> None:
        """Opdaterer DUT-modellen og UI-felterne ud fra det valgte preset."""
        if index < 0 or index >= len(self.presets):  # Sikrer gyldigt indeks
            return                               # Ignorerer ugyldige valg
        name, is_open, esr, cap_uf = self.presets[index]  # Udpakker preset-tuple

        # Blokerer signaler midlertidigt saa spinbox-opdatering ikke udløser rekursion:
        self.esr_spin.blockSignals(True)         # Pauser ESR-signal
        self.cap_spin.blockSignals(True)         # Pauser kapacitans-signal
        self.is_cap_check.blockSignals(True)     # Pauser checkbox-signal

        self.esr_spin.setEnabled(not is_open)    # Deaktiverer ESR-felt ved aabne prober
        self.is_cap_check.setEnabled(not is_open)# Deaktiverer kondensator-valg ved OL
        self.esr_spin.setValue(esr)              # Viser preset'ets ESR-vaerdi
        self.is_cap_check.setChecked(cap_uf is not None)  # Afkrydser hvis kondensator
        self.cap_spin.setEnabled((not is_open) and (cap_uf is not None))  # Kun aktiv for kondensator
        if cap_uf is not None:                   # Opdaterer kapacitans-tallet naar relevant
            self.cap_spin.setValue(cap_uf)       # Saetter mikrofarad-vaerdien

        self.esr_spin.blockSignals(False)        # Genaktiverer ESR-signal
        self.cap_spin.blockSignals(False)        # Genaktiverer kapacitans-signal
        self.is_cap_check.blockSignals(False)    # Genaktiverer checkbox-signal

        self.hw.dut = DutConfiguration(name=name, is_open=is_open, esr_ohms=esr, capacitance_uf=cap_uf)

    def _on_custom_dut_changed(self) -> None:
        """Opdaterer DUT'en oejeblikkeligt naar brugeren justerer ESR eller kapacitans."""
        is_cap = self.is_cap_check.isChecked()   # Aflaeser om testobjektet har en kapacitans
        self.cap_spin.setEnabled(is_cap)         # Aktiverer/deaktiverer mikrofarad-feltet
        self.hw.dut = DutConfiguration(          # Skriver den brugerdefinerede komponent ind i fysikmodellen
            name="Brugerdefineret DUT",
            is_open=False,
            esr_ohms=self.esr_spin.value(),
            capacitance_uf=self.cap_spin.value() if is_cap else None,
        )

    def _on_power_changed(self) -> None:
        """Synkroniserer 9 V batteriskyder og USB-tilstand med AnalogHardwareModel."""
        self.hw.usb_power_mode = self.usb_check.isChecked()  # Saetter USB-tilstand
        self.hw.battery_volts = self.batt_slider.value() / 10.0  # Konverterer tiendedele til Volt
        self.batt_slider.setEnabled(not self.hw.usb_power_mode)  # Skyder inaktiv under ren USB-drift

    def _on_tick(self) -> None:
        """Kaldes hvert 100 ms: koerer én firmware-cyklus og opdaterer hele GUI'en."""
        frame = self.fw.step()                   # Koerer komplet 100 ms AVR-maaling og DSP-kaede
        self.oled_widget.update_frame(frame)     # Opdaterer 128x64 virtuelt OLED-display
        self.scope_widget.update_analog(frame.analog)  # Opdaterer 4-kanals oscilloskop
        self.buzzer_widget.set_frequency(frame.buzzer_hz)  # Opdaterer buzzer-indikator

        # Opdaterer stroemforsynings-etiketten med aktuel VIN og NCP1117 +5V rail:
        if self.hw.usb_power_mode:               # USB-tilstand tekst
            self.batt_label.setText("USB-drift (VIN: 0,0 V)  |  +5V Rail: 5,00 V")
        else:                                    # Batteridrift med synlig regulator-dropout
            dropout_note = " [DROPOUT!]" if frame.analog.v_cc_rail < 4.95 else ""
            self.batt_label.setText(
                f"Batteri (VIN): {frame.analog.v_batt_actual:.1f} V  |  "
                f"+5V Rail: {frame.analog.v_cc_rail:.2f} V{dropout_note}"
            )

        # Opdaterer live DSP-telemetri saa Trimmed Mean's stoejafvisning kan ses direkte:
        raw_samples = frame.analog.raw_samples   # Alle raa 10-bit samples fra denne blok
        naive_mean = sum(raw_samples) / float(max(1, len(raw_samples)))  # Simpelt snit (saarbart over for spikes)
        self.lbl_raw_mean.setText(f"{naive_mean:.1f} ADC")               # Viser raat gennemsnit
        self.lbl_trimmed.setText(f"{frame.raw_adc:.1f} ADC")             # Viser robust Trimmed Mean
        self.lbl_net_adc.setText(f"{frame.net_adc:.1f} trin")            # Viser netto udslag efter zeroOffset
        self.lbl_factor.setText(f"{frame.ohms_per_step:.4f} R/trin")     # Viser aktiv EEPROM-faktor
        self.lbl_ema.setText(f"{frame.instant_esr:.2f} / {frame.display_esr:.2f} R")  # Foer/efter EMA


def main() -> int:
    """
    Indgangspunkt for Python-applikationen: starter PySide6 event-loopet og
    viser den digitale tvilling.
    """
    app = QApplication(sys.argv)                 # Initialiserer Qt applikationsobjektet
    window = EsrDigitalTwinWindow()              # Opretter hovedvinduet med fysik- og firmwaremodel
    window.show()                                # Viser vinduet paa skaermen
    return app.exec()                            # Afvikler Qt event-loop indtil brugeren lukker vinduet


if __name__ == "__main__":                       # Koerer kun main() ved direkte eksekvering af scriptet
    sys.exit(main())                             # Returnerer applikationens afslutningskode til operativsystemet
