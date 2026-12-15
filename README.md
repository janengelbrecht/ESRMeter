# Arduino Uno / AVR Puls-ESR Meter (Bob Parker Klon - Revision 3.0)
# Design and Analysis of a Deterministic 3.50 us Time-Domain Pulse-ESR Meter on ATmega328P (SPEC-ESR-AVR-001, Rev. 3.0)

**Repository & Design Files:** https://github.com/janengelbrecht/ESRMeter

## Abstract
Measuring the Equivalent Series Resistance (ESR) of electrolytic capacitors in-circuit requires isolating a small resistive voltage drop without exceeding semiconductor junction forward thresholds or allowing capacitive charging to corrupt the reading. While many microcontroller-based DIY ESR meters attempt to sample raw millivolt signals directly during long software-timed pulses, such approaches typically suffer from analog noise-floor limitations, interrupt jitter, and capacitive voltage ramp errors. This article presents the physical theory, analog front-end architecture, cycle-exact AVR assembly timing, and multi-stage digital signal processing (DSP) of an open-source, through-hole Arduino Uno R3 shield (SPEC-ESR-AVR-001, Revision 3.0) inspired by the classic Bob Parker pulse topology, alongside an explicit analysis of its physical operating boundaries.

---

## 1. Physical Measurement Principle: Time-Domain Pulse Excitation

A real electrolytic capacitor can be modeled to first order as an ideal capacitance `C` in series with an Equivalent Series Resistance (`ESR`) and a small parasitic Equivalent Series Inductance (`ESL`). Traditional bench LCR meters determine `ESR` in the frequency domain by applying a continuous sinusoidal excitation (typically at `100 kHz`) and separating complex impedance `Z = R + j*X` via synchronous quadrature demodulation.

This instrument instead operates in the time domain by injecting a brief, constant-amplitude current pulse `I_pulse ~ 50 mA` into the Device Under Test (DUT) for an exact duration `dt = 3.50 us`. Assuming an initial capacitor voltage `V_C(0) = 0 V` and negligible inductive voltage drop once switching transients settle within the first few hundred nanoseconds, the instantaneous terminal voltage across the DUT at `t = dt` is governed by:

    V_DUT(dt) = I_pulse * ESR + (I_pulse * dt) / C

The second term, `dV_C = (I_pulse * dt) / C`, represents an apparent resistance error `dR_C = dt / C` caused by charge accumulation during the measurement window:

* **Large and Medium Electrolytics (`C >= 100 uF`):** For a `100 uF` capacitor pulsed at `50 mA` for `3.50 us`, `dV_C = (0.050 A * 3.50e-6 s) / 100e-6 F = 1.75 mV`, corresponding to an apparent `ESR` offset of only `0.035 Ohm`. For `470 uF` to `4700 uF` bulk capacitors, `dR_C` drops below `0.007 Ohm`, making the measurement virtually purely resistive.
* **In-Circuit Semiconductor Isolation:** Across a healthy or moderately degraded capacitor (`ESR` between `0 Ohm` and `3 Ohm`), the terminal probe voltage remains below approximately `150 mV`. Because silicon PN junctions require roughly `600-700 mV` and Schottky barrier diodes require roughly `250-350 mV` to conduct appreciably, surrounding semiconductors on a populated PCB generally remain in their non-conducting state during the pulse, enabling in-circuit troubleshooting without desoldering.

---

## 2. Analog Front-End, Protection, and Active Discharge Architecture

To achieve repeatability, high-voltage survivability, and single-supply rail-to-rail linearity on a `5.0 V` microcontroller platform, the analog hardware is partitioned into five coupled stages:

* **High-Side Current Pulse Generator (`Q1`, `R1`, `R2`, `R3`, `D4`):**
  Digital pin `D2` (`PD2`) drives the base of a PNP bipolar transistor (`Q1`, BC557B) via a `1.00 kOhm` current-limiting resistor (`R2`), while a `1.00 kOhm` pull-up (`R1`) to `+5 V` ensures rapid carrier sweep-out and turn-off when `PD2` returns `HIGH`. When `PD2` is pulled `LOW`, `Q1` saturates and sources current from the `+5.0 V` rail through an `82.0 Ohm` precision metal-film resistor (`R3`) and a `1 A / 1000 V` reverse-blocking diode (`D4`, 1N4007) into `Node_Beskyttelse`. Accounting for `V_CE(sat) ~ 0.2 V` and `V_F(D4) ~ 0.7 V`, the short-circuit pulse current is nominally `(5.0 V - 0.2 V - 0.7 V) / 82 Ohm ~ 50 mA`, while `D4` blocks charged capacitors from back-feeding into the `+5 V` logic rail.
* **High-Energy Input Clamping and Overcurrent Protection (`D1`, `D2`, `F1`):**
  Between `Node_Beskyttelse` and `GND`, two antiparallel `3 A / 1000 V` rectifier diodes (`D1`, `D2`, 1N5408) clamp positive and negative voltage transients to roughly `+/- 0.7-1.0 V`. A resettable polymeric PTC fuse (`F1`, Littelfuse TRF600-150, `600 V` interrupt rating, `150 mA` hold current, `6-10 Ohm` cold resistance) sits in series with `Probe (+)` to limit sustained fault current if the probes touch a live supply or a charged high-voltage capacitor (up to `400 V` on the heavy-duty protoboard/shield configuration).
* **Active Pre-Pulse DUT Discharge (`Q2`, `R7`, `R8`):**
  Because `V_DUT(dt)` assumes `V_C(0) = 0 V`, any residual charge on the capacitor would directly add to the measured peak voltage. Prior to every measurement pulse, `PD6` (`D6`) drives the gate of an N-channel enhancement MOSFET (`Q2`, 2N7000, stabilized by a `10.0 kOhm` gate pull-down `R8`) `HIGH` for `1000 us`, shunting `Node_Beskyttelse` to `GND` through a `100 Ohm / 1.0 W` power resistor (`R7`).
* **21x Rail-to-Rail Non-Inverting Amplification (`R9`, `U1A`, `R4`, `R5`):**
  A `5.0 mV` drop across a `0.10 Ohm` capacitor corresponds to roughly `1 LSB` on a `5.0 V` 10-bit ADC (`~ 4.88 mV/count`). The voltage at `Node_Beskyttelse` is therefore buffered through a `1.00 kOhm` ESD/transient input resistor (`R9`) into a dual CMOS rail-to-rail op-amp (`U1A`, MCP6002-I/P, locally decoupled with `100 nF` `C_dec`; unused half `U1B` wired as a unity-gain follower with `+IN B` grounded). With `R5 = 20.0 kOhm` and `R4 = 1.00 kOhm` (1% metal film), the closed-loop voltage gain is `A_v = 1 + (20000 / 1000) = 21.0`, lifting a `0.10 Ohm` signal to `~ 105 mV` (`~ 21.5 ADC counts`) and avoiding the lower-rail dead zone of older bipolar op-amps such as the LM358.
* **Analog Peak Detector / Sample & Hold (`D3`, `C1`, `R6`):**
  The ATmega328P successive-approximation (SAR) ADC requires `~ 104 us` per conversion at the standard `125 kHz` ADC clock -- nearly 30 times longer than the `3.50 us` excitation pulse. Rather than stretching the pulse to accommodate `analogRead()`, the op-amp output charges a low-loss `10 nF` C0G/NP0 capacitor (`C1`) through a high-speed switching diode (`D3`, 1N4148, `t_rr <= 4 ns`). When the `3.50 us` pulse terminates, `D3` reverse-biases and holds the peak voltage at `Node_SH` (`A0`) while the ADC digitizes it. Afterward, `PD3` (`D3`) switches from high-impedance `INPUT` to `OUTPUT LOW` to discharge `C1` through `R6` (`1.00 kOhm`).

---

## 3. Deterministic Firmware Timing and 3-Stage DSP

Standard Arduino abstractions introduce substantial timing uncertainty for sub-`10 us` pulse work: `digitalWrite()` consumes `~ 3.5-5.0 us` per call, `delayMicroseconds()` exhibits loop-entry jitter, and Timer0's `millis()` interrupt service routine can stretch an active pulse by `4-7 us`.

The firmware (`pulse_esr_meter.ino`) avoids these timing errors through bare-metal register control:

* **Glitch-Free Initialization:** During `setup()`, `PORTD` bits are written (`PD2 = HIGH`, `PD3 = LOW`, `PD6 = LOW`) before setting the corresponding `DDRD` data-direction bits to `OUTPUT`, preventing a spurious turn-on glitch on `Q1` during MCU reset.
* **Cycle-Exact Pulse Execution:** For each individual sample, the firmware asserts `PD6 = HIGH` and `PD3 = OUTPUT LOW` for `1000 us` (simultaneous DUT and S&H discharge), releases both (`PD6 = LOW`, `PD3 = INPUT` with pull-up disabled) for a `10 us` MOSFET turn-off settling window, disables global interrupts (`noInterrupts()`), pulls `PD2 LOW` via single-cycle port manipulation, executes 56 unrolled inline assembler `NOP` instructions (`56 * 62.5 ns = 3.50 us` at `16.000 MHz`), returns `PD2 HIGH`, re-enables interrupts (`interrupts()`), and reads `A0`.
* **Three-Stage Digital Signal Processing:**
  * **Stage 1 -- Trimmed Mean Outlier Rejection:** The firmware acquires a block of pulses (`N = 32` in normal run mode, `N = 64` during calibration, `N = 24` in live calibration preview), sorts the array in-place via Insertion Sort in static SRAM, discards the lowest 25% and highest 25% of samples to reject contact bounce and EMI spikes, and computes the floating-point mean of the central 50%.
  * **Stage 2 -- Offset Subtraction and Linear Scaling:** Because `Node_Beskyttelse` sits upstream of the PTC fuse (`F1`) and test leads, their combined resistance (typically `6-10 Ohm` cold for the TRF600-150 plus lead resistance) appears as a systematic pedestal (`zeroOffset`, typically `130-350 ADC counts`). Subtracting `zeroOffset` (clamped at `0.0`) and multiplying by `ohmsPerStep` yields `instantEsr`.
  * **Stage 3 -- Adaptive EMA and Zero Deadband:** An Exponential Moving Average (`alpha = 0.35`) stabilizes the display while automatically bypassing filter history whenever `rawAdc > 950` (open circuit), on the first reading after boot/zeroing, or when `abs(instantEsr - filteredEsr) > 2.0 Ohm` (immediate response upon probing a component). Readings below `0.015 Ohm` are locked to `0.00 R` to prevent display flicker.
* **Galvanic Isolation and Two-Point Calibration:** Powered by a `9 V` battery through `SW2` into `VIN` (monitored via a 1:2 `10.0 kOhm` divider on `A1`, warning below `6.8 V` before NCP1117 dropout) with the USB `+5 V` line isolated, the instrument avoids ground loops on mains-referenced equipment. A single tactile button (`SW1`) provides short-press Zeroing (`< 2.5 s`) and long-press slope calibration (`>= 2.5 s`) against a `4.70 Ohm` (1%) reference resistor stored in EEPROM (`0x42` magic byte at address `0`, float factor at address `4`).

---

## 4. Physical Limitations and Operating Boundaries

Understanding what a `3.50 us` pulse-ESR meter cannot do is essential for interpreting its readings accurately:

* **Lower Capacitance Boundary (`C < 10-22 uF`):**
  Because `dR_C = dt / C`, small capacitors accumulate non-negligible charge during the `3.50 us` pulse. A `10 uF` capacitor adds roughly `+0.35 Ohm` to the displayed value, a `1 uF` capacitor adds roughly `+3.5 Ohm`, and film or ceramic capacitors in the nanofarad range will drive the reading into `AABEN / OL` (`> 40 Ohm`). This is a fundamental physical property of fixed-width pulse excitation rather than a circuit defect.
* **No Capacitance or Inductive Reactance Separation (`C` and `ESL`):**
  Unlike a dual-parameter vector LCR bridge, this instrument measures scalar peak voltage across a single pulse width. It cannot measure capacitance in Farads, cannot detect an open-circuit failure mode if a parallel path exhibits low resistance, and cannot separate pure ohmic `ESR` from severe Equivalent Series Inductance (`ESL`) in high-inductance wound components.
* **PTC Thermal Drift and Dynamic Range Trade-Off:**
  The `600 V` telecom PTC (`TRF600-150`) contributes `6-10 Ohm` of series resistance in the measurement loop. While mathematically compensated by `zeroOffset`, PTC resistance has a positive temperature coefficient; allowing a 2-minute thermal stabilization period after power-on and re-zeroing (`SW1` short press) after ambient temperature changes is recommended for sub-`0.05 Ohm` accuracy. Furthermore, the `21x` front-end gain and 10-bit ADC constrain the upper measurement range to roughly `40 Ohm` (`rawAdc > 950`), which is well suited for electrolytic capacitor diagnostics (`0.01-30 Ohm`) but unsuitable for high-resistance measurements.
* **In-Circuit Parallel Impedance:**
  While the `< 150 mV` probe voltage keeps silicon and Schottky diodes off, low-value parallel resistors (`< 40 Ohm`), transformer windings, or multiple electrolytic capacitors wired in parallel on the same power rail will naturally appear in parallel with the DUT and lower the measured `ESR`.

---

## 5. Conclusion

By pairing a `21x` rail-to-rail analog front-end, fast diode-capacitor peak capture, `600 V` PTC / `3 A` diode protection, and `1.0 ms` active MOSFET pre-discharge with cycle-exact `3.50 us` AVR assembly timing and Trimmed-Mean/EMA DSP, the ATmega328P achieves fast, repeatable, and well-protected in-circuit `ESR` measurements from `0.00 Ohm` to `~ 40 Ohm` using standard through-hole components.
Et komplet open-source måleinstrument til hurtig og pålidelig **in-circuit** fejlfinding af elektrolytkondensatorer, 
baseret paa en **Arduino Uno R3 (ATmega328P @ 16 MHz)** og et **100 % hulmonteret (THT / DIL) Arduino Uno Shield**.

---
# Arduino Uno / AVR Puls-ESR Meter (Bob Parker Klon - Revision 3.0)

Instrumentet måler kondensatorens aekvivalente seriemodstand (**ESR**) ved hjaelp af præcise **3,50 us stræmpulser (~50 mA)** 
genereret via inline AVR assembler (`56 x NOP`), kombineret med aktiv MOSFET-afladning, rail-to-rail analog forstørkning, peak-detektor, 
3-trins digital signalbehandling (DSP), 0,96" I2C OLED-display, akustisk feedback og permanent EEPROM-kalibrering.

# ESR i kondensatorer: Teori, målemetoder og pulsmåling i praksis

Når man fejlsøger på elektronik – især switch-mode strømforsyninger – er elektrolytkondensatorer
ofte de første komponenter, man mistænker. En kondensator kan sagtens have sin fulde kapacitans
intakt, men stadig få et kredsløb til at svigte. Årsagen er næsten altid en for høj ESR.

## Hvad er ESR?

ESR står for Equivalent Series Resistance (ækvivalent seriemodstand). I en ideel verden er en
kondensator en ren kapacitans uden tab. I virkeligheden består den af metalplader, tilslutningsben,
svejsninger og en elektrolyt, som alle har en vis elektrisk modstand.

Man kan opfatte en rigtig kondensator som en ideel kondensator (C) i serie med en lille modstand
(ESR) og en lille spole (ESL - Equivalent Series Inductance):

    ---[ ESR ]---[ ESL ]---||---
                           C

Når der løber vekselstrøm eller rippelstrøm gennem kondensatoren, afsættes der effekt som varme i
denne indre modstand efter formlen:

    P = I^2 * ESR

Hvis ESR bliver for høj (for eksempel fordi elektrolytten tørrer ud over tid), stiger
spændingsfaldet over komponenten, og kondensatoren bliver varmere, hvilket accelererer udtørringen
yderligere.

## Impedans vs. ESR: Hvad måler vi i virkeligheden?

Det er en udbredt misforståelse, at et almindeligt ESR-meter måler den rene ohmske modstand direkte.
I virkeligheden måler instrumentet kondensatorens samlede impedans (Z).

Impedans består af en reel del (modstanden, R) og en imaginær del (reaktansen, X), som afhænger af
frekvensen:

    Z = R + jX

Her er den reelle del R lig med vores ESR, mens den imaginære del X er sammensat af den kapacitive
reaktans (Xc) og den induktive reaktans (Xl):

    X = Xl - Xc

Hvor den kapacitive reaktans er givet ved:

    Xc = 1 / (2 * pi * f * C)

Når man måler ESR, satser man på, at målefrekvensen (f) er høj nok – typisk omkring 100 kHz – til at
Xc bliver så lille, at den imaginære komponent er tæt på nul. Ved 100 kHz forsvinder den kapacitive
modstand næsten helt på større kondensatorer (over ca. 1 uF), og den samlede impedans Z bliver
dermed næsten identisk med ESR:

    Z ~= ESR (når Xc -> 0 og Xl -> 0)

På meget små kondensatorer (under 1 uF) vil Xc dog stadig være betydelig ved 100 kHz, og en simpel
impedansmåling vil derfor vise en kunstigt høj værdi.

## In-circuit måling og de klassiske fælder

En af de helt store fordele ved ESR-måling er, at man ofte kan måle komponenten direkte på
printpladen (in-circuit) uden at lodde den ud. Det kræver dog, at man kender målemetodens
begrænsninger og holder sig under ca. 100 mV i målespænding, så man ikke åbner halvledere i
kredsløbet.

Man skal dog være opmærksom på tre typiske fælder ved in-circuit måling:

* **Parallelkoblede kondensatorer:** I strømforsyninger sidder der ofte flere kondensatorer i
  parallel for at sænke den samlede ESR. Måler du på én, måler du i virkeligheden dem alle samtidig.
  Den samlede ESR vil være lavere end for en enkelt komponent, og én defekt kondensator kan skjule
  sig bag de raske.
* **Lavohmige belastninger i parallel:** Hvis der sidder en kortsluttet diode, en lavohmig modstand
  eller en processor med lav indre modstand parallelt med kondensatoren, vil måleren vise en lav
  værdi, selvom kondensatoren er helt tørret ud og har en ESR på flere megaohm.
* **Opladede kondensatorer:** Hvis der stadig er spænding på kondensatoren fra kredsløbet, kan det
  ødelægge måleinstrumentet øjeblikkeligt. Aflad altid kondensatorer før måling.

## Forskellige principper for ESR-måling

Der findes flere måder at bestemme ESR på, afhængigt af hvor præcist og dyrt udstyret er:

* **100 kHz sinus:** En ren sinusbølge på 100 kHz sendes gennem kondensatoren, og spændingsfaldet
  måles. Det er en standardiseret metode, som passer godt med de værdier, producenterne opgiver i
  datablade, men kredsløbet til at generere en ren sinus er relativt komplekst.
* **100 kHz firkant:** Et firkantsignal er meget nemmere at generere med simpel digital elektronik.
  Ulempen er, at et firkantsignal indeholder en masse overharmoniske frekvenser (300 kHz, 500 kHz
  osv.). Ved disse høje frekvenser begynder kondensatorens indre induktans (ESL) at spille ind og
  kan forvrænge målingen.
* **LCR-bridge (vekselstrømsbro):** Dette er den mest præcise laboratoriemetode. En LCR-måler
  måler både amplitude og faseforskydning mellem strøm og spænding. Dermed kan den adskille den reelle del
  (ESR) fra den imaginære del (kapacitans og induktans) matematisk. Det giver den sande ESR, selv på
  små kondensatorer.
* **Pulsmåling:** Her sender man en meget kort strømpuls ind i kondensatoren i stedet for et
  kontinuerligt vekselstrømssignal, og måler det øjeblikkelige spændingsspring.

## Hvorfor vi vælger pulsmåling – og hvorfor det er godt nok

Til fejlfinding og praktisk elektronikarbejde vælger vi ofte pulsmåling, fordi princippet er enkelt,
billigt at bygge og overraskende effektivt.

Når man sender en konstant strømpuls (I) ind i en kondensator, vil den samlede spænding over
komponenten (U_total) bestå af to dele: spændingsfaldet over ESR og den spænding, kondensatoren
lader op til (Uc):

    U_total = U_esr + Uc

Her er spændingsfaldet over den indre modstand bestemt af Ohms lov:

    U_esr = I * ESR

Mens spændingen over selve kapacitansen stiger over tid efter formlen:

    Uc = (I * t) / C

Tricket ved pulsmåling er, at vi gør pulstiden (t) ekstremt kort – typisk blot nogle få
mikrosekunder (f.eks. 2 til 10 us). Fordi tiden (t) er så lille, når kondensatoren simpelthen ikke
at lade op.

Hvis vi sætter værdier ind for en typisk kondensator på 100 uF med en teststrøm på 100 mA i 5
mikrosekunder, bliver opladningsspændingen:

    Uc = (0,1 A * 0,000005 s) / 0,0001 F = 0,005 V (5 mV)

Samtidig vil en ESR på 1 ohm give et øjeblikkeligt spændingsfald på:

    U_esr = 0,1 A * 1 ohm = 0,1 V (100 mV)

Da Uc er forsvindende lille i det øjeblik, pulsen rammer, kan vi se bort fra opladningen. Den
spænding, vi måler i starten af pulsen, er altså udelukkende spændingsfaldet over ESR.

Metoden har sin begrænsning på meget små kondensatorer (under 1 uF), hvor Uc vil stige hurtigt selv
på få mikrosekunder. Men til fejlfinding på elektrolytkondensatorer i strømforsyninger og almindelig
elektronik er pulsmåling mere end rigeligt præcist til straks at afsløre, om en kondensator er frisk
eller moden til udskiftning.

# ESR i elektronikservice: Fejlfinding, svage punkter og fysisk opbygning

Når et apparat opfører sig ustabilt, nægter at tænde eller genstarter i ring, er en ESR-måling ofte den hurtigste vej til at finde fejlen. I serviceværkstedet handler det om at vide, hvornår måleren skal findes frem, hvor i kredsløbet fejlene opstår, og hvad der rent fysisk sker inde i komponenten.

## Hvornår og hvor måler man ESR i servicearbejde?

I praksis bruger man sjældent tid på at måle alle kondensatorer på et print. I stedet bruger man ESR-måling målrettet i bestemte situationer:

* **Ved uforklarlige fejl og ustabilitet:** Hvis et apparat hakker, fryser, viser striber på en skærm eller kun vil tænde, når det er blevet varmt, er udtørrede kondensatorer hovedmistænkt.
* **Ved opstart af "døde" strømforsyninger:** Hvis sikringen er hel, men strømforsyningen ikke starter op, måler man typisk de små opstartskondensatorer omkring PWM-controlleren.
* **Når der ikke er synlige skader:** En elektrolytkondensator behøver ikke at bule ud i toppen eller lække væske for at være defekt. Mange fejler "usynligt" med en skyhøj ESR.
* **Som forebyggende service:** Når et apparat allerede er skilt ad for en anden reparation, tjekker man hurtigt kondensatorerne i de mest belastede sektioner for at undgå reklamationer.

## Typiske steder hvor kondensatorer får høj ESR

Elektrolytkondensatorer ældes med tiden, men visse placeringer i et kredsløb forkorter deres levetid markant:

* **Sekundærsiden i switch-mode strømforsyninger (SMPS):** Her udsættes kondensatorerne for kraftige rippelstrømme ved høje frekvenser (ofte 30 kHz til over 100 kHz). Den høje strøm skaber indre varme, som langsomt koger elektrolytten væk.
* **Tæt på varmekilder:** Kondensatorer placeret lige ved siden af køleplader, effekttransistorer, spændingsregulatorer eller store effektmodstande bliver bagt udefra. Som tommelfingerregel halveres en kondensators levetid, hver gang temperaturen stiger med 10 grader celsius.
* **Små opstartskondensatorer på primærsiden:** I switch-mode forsyninger sidder der ofte en lille kondensator (typisk 10 uF til 47 uF), der leverer strøm til styre-IC'en under opstart. Da den ofte har en lille fysisk størrelse og sidder varmt, tørrer den hurtigt ud.
* **Indkapslede og dårligt ventilerede kabinetter:** I kompakte vægadaptere, set-top bokse og fladskærme kan varmen ikke slippe væk, hvilket accelererer nedbrydningen i hele apparatet.
* **Kredsløb med høj rippelstrøm (f.eks. motorstyringer og klasse-D forstærkere):** Hurtige strømtræk tvinger kondensatoren til konstant at aflade og oplade, hvilket slider hårdt på den indre struktur.

## Hvad består ESR fysisk af i en elektrolytkondensator?

En elektrolytkondensator er bygget op som en rulle af to aluminiumsfolier (anode og katode) adskilt af et stykke porøst papir, der er gennemvædet med en flydende eller geléagtig elektrolyt. Den samlede ESR er summen af modstanden i alle de led, strømmen skal igennem:

    ESR_total = R_ben + R_folie + R_oxid + R_papir + R_elektrolyt

Her er de vigtigste fysiske bidragydere til modstanden:

* **Den flydende elektrolyt:** Dette er den absolut største synder, når ESR stiger. Elektrolytten fungerer som den egentlige katodeforbindelse ind mod det porøse oxidlag. Den består af et opløsningsmiddel og salte, som leder strøm via ioner. Når kondensatoren bliver varm, fordamper opløsningsmidlet langsomt gennem gummipakningen i bunden. Mindre væske betyder færre frie ioner og dårligere kontakt til folien – og dermed stiger modstanden dramatisk.
* **Separatorpapiret:** Papiret mellem folierne skal holde dem adskilt, men stadig lade ioner passere. Papirets tæthed og evne til at holde på elektrolytten påvirker modstanden direkte.
* **Aluminiumsfolierne og ætsningen:** For at få en høj kapacitans er anodefolien ætset mikroskopisk ru, så overfladearealet bliver enormt. Strømmen skal helt ned i de dybe, snævre porer i folien. Når elektrolytten tørrer ind, trækker den sig ud af de fineste porer først, hvilket øger modstanden.
* **Oxidlaget (dielektrikum):** På anodefolien sidder et ultratyndt lag aluminiumoxid, som udgør isolatoren. Hvis kondensatoren står spændingsløs i mange år, kan oxidlaget blive kemisk ustabilt og nedbrydes, hvilket øger tabet i komponenten.
* **Tilslutningsben og nitter:** Selve metalbenene og de indvendige nitter eller svejsninger, der forbinder benene med aluminiumsfolien, har en lille fast modstand. Ved mekanisk stress eller korrosion kan disse samlinger dog få dårlig forbindelse og sende ESR i vejret.

---

## Indholdsfortegnelse

1. [Repository-struktur](#1-repository-struktur)
2. [Komplet System- og Funktionsbeskrivelse paa Komponentniveau](#2-komplet-system--og-funktionsbeskrivelse-paa-komponentniveau)
3. [Alternative Komponentvalg og Tilpasningsmuligheder](#3-alternative-komponentvalg-og-tilpasningsmuligheder)
4. [Komplet Stykliste (BOM - 100 % THT / DIL)](#4-komplet-stykliste-bom---100--tht--dil)
5. [Komplet Netliste (Arduino Uno R3 Shield)](#5-komplet-netliste-arduino-uno-r3-shield)
6. [Beskrivelse af KiCad 10 Hardwarefiler & Produktion (JLCPCB / PCBWay)](#6-beskrivelse-af-kicad-10-hardwarefiler--produktion-jlcpcb--pcbway)
7. [Softwarearkitektur: Blokplan og Detaljeret Beskrivelse](#7-softwarearkitektur-blokplan-og-detaljeret-beskrivelse)
8. [Opbygning, USB-Modifikation og Kalibrering](#8-opbygning-usb-modifikation-og-kalibrering)
9. [Licens](#9-licens)

---

## 1. Repository-struktur

    Arduino-Uno-Puls-ESR-Meter/
    ├── README.md                                  # Komplet projektdokumentation i ren Markdown og ASCII
    ├── LICENSE                                    # MIT Open-Source licens
    ├── .gitignore                                 # Ignorerer midlertidige KiCad-, Python- og Arduino-filer
    ├── docs/
    │   └── kravspecifikation.md                   # System- og produktkravspecifikation (SPEC-ESR-AVR-001)
    ├── firmware/
    │   └── pulse_esr_meter/
    │       └── pulse_esr_meter.ino                # Fuld Arduino C++ / inline AVR assembler firmware
    ├── hardware/
    │   └── kicad10/
    │       ├── pulse_esr_meter.kicad_pro          # KiCad 10 projektfil med netklasser og designregler
    │       ├── pulse_esr_meter.kicad_sch          # Komplet elektrisk diagram (100 % THT / DIL Uno Shield)
    │       ├── pulse_esr_meter.kicad_pcb          # Klargjort 2-lags Arduino Uno R3 Shield PCB-udlaeg
    │       └── pulse_esr_meter.net                # Komplet KiCad 10 S-expression netliste
    └── simulator/
        ├── requirements.txt                       # Python-afhaengigheder (PySide6)
        └── digital_tvilling_esr.py                # Interaktiv digital tvilling og kredsloebssimulator

---

## 2. Komplet System- og Funktionsbeskrivelse paa Komponentniveau

### 2.1 Maaleprincip: 3,50 us Tidsdomaene-puls vs. 100 kHz Sinus
En reel elektrolytkondensator kan modelleres som en ideel kapacitans `C` i serie med en aekvivalent seriemodstand `ESR`. Naar instrumentet sender en kortvarig konstant stroempuls `I_puls ~ 50 mA` ind i maaleobjektet (**DUT** - *Device Under Test*) i `dt = 3,50 us`, er den totale spaending over kondensatoren ved pulsens ophoer:

    V_DUT(t) = (I_puls * ESR) + ((I_puls * dt) / C)

* **Undertrykkelse af kapacitansbidraget:** For en typisk `100 uF` kondensator bidrager opladningen i loebet af `3,50 us` kun med `dV_C = (50 mA * 3,5 us) / 100 uF = 1,75 mV` (svarende til `0,035 Ohm`). For stoerre kapaciteter (`470 - 4700 uF`) er bidraget under `0,007 Ohm`, saa spaendingsfaldet udelukkende repraesenterer `ESR`.
* **Smaa kapaciteter (< 10 uF):** Paa kondensatorer under `10 uF` naar `3,50 us` pulsen at opbygge en maalbar ladningsspaending `dV_C` (f.eks. `+3,5 Ohm` ved `1 uF`). Paa alt over `22 - 47 uF` stemmer maalingerne taet overens med et traditionelt 100 kHz sinus-ESR-meter.
* **Sikker in-circuit maaling:** Ved normale ESR-vaerdier (`0 - 3 Ohm`) forbliver spaendingen over proberne under ca. `150 mV`. Dette er lavere end taerskelspaendingen for siliciumdioder/transistorer (`~0,65 V`) og Schottky-dioder (`~0,30 V`), saa komponenter paa printkortet kan maales direkte uden udlodning.

### 2.2 Detaljeret Gennemgang af Alle Kredsloebsblokke

#### A. Stroemforsyning, Galvanisk Isolation og Batteriovervaagning (`J_BAT`, `SW2`, `R10`, `R11`)
* **`J_BAT` & `SW2`:** Et 9 V blokbatteri tilsluttes via taend/sluk-kontakten `SW2` til Arduino Uno shieldets `VIN`-ben (`J_POWER` pin 8), mens batteriets minuspol forbindes til `GND` (`J_POWER` pin 6 og 7).
* **Intern 5,0 V reference:** Arduino Unos lineaere regulator (NCP1117) omsaetter `VIN` (`7,0 - 9,6 V`) til en stoejsvag `+5,0 V` forsyning, der samtidig udgoer den analoge ADC-reference (`AVCC`).
* **`R10` (10 kOhm) & `R11` (10 kOhm):** Danner en 1:2 praecisionsspaendingsdeler mellem `VIN` (efter `SW2`) og `GND`. Midtpunktet foeres til `A1` (`J_ANALOG` pin 2) og nedskalerer batterispaendingen med praecis `0,50` (maks. `4,8 V` ved et helt friskt 9,6 V batteri). Under `6,8 V` advarer displayet med `LAV BAT!`.

#### B. Stroempuls-generator (`R1`, `R2`, `Q1`, `R3`, `D4`)
* **`Q1` (BC557B PNP-transistor):** Fungerer som hurtig *high-side* switch koblet til `+5 V`-skinnen (emitter til `+5 V`).
* **`R1` (1 kOhm) & `R2` (1 kOhm):** `R1` traekker basis op til `+5 V` for at sikre hurtig og komplet spaerring af `Q1` i hvile. `R2` sidder mellem Arduino pin `D2` (`J_DIG_LOW` pin 3) og `Q1` basis og begraenser basisstroemmen til ca. `4,3 mA`, naar `D2` traekkes `LOW` i `3,50 us`.
* **`R3` (82 Ohm):** Saetter pulsens spidsstroem til nominelt `I_puls = (5,0 V - 0,2 V - 0,7 V) / 82 Ohm = ~50 mA`.
* **`D4` (1N4005 / 1N4007):** Sidder i serie mellem `R3` og `Node_Beskyttelse` (katode mod `Node_Beskyttelse`) for at forhindre tilbageloeb af stroem fra en opladet kondensator baglaens gennem `Q1` ind i `+5 V`-skinnen.

#### C. Hoejspaendingsbeskyttelse og Testterminaler (`D1`, `D2`, `F1`, `J_DUT`)
* **`D1` & `D2` (1N4005 eller 1N5408):** To antiparallelle ensretterdioder mellem `Node_Beskyttelse` og `GND`. Hvis proberne saettes paa en opladet kondensator, klipper dioderne spaendingen ved `+/- 0,7 - 1,0 V` og beskytter forstaerkeren.
* **`F1` / `PTC` (50-100 mA Polyswitch):** En nulstillende PTC-sikring mellem `Node_Beskyttelse` og `Probe (+)` (`J_DUT` pin 1), som begraenser stroemmen ved vedvarende fejltilslutning til en spaendingskilde. PTC'ens egne ca. `1 - 3 Ohm` indre modstand nulstilles automatisk via Zero-funktionen.

#### D. Aktiv Automatisk Afladning (`R7`, `Q2`, `R8`)
* **`Q2` (2N7000 N-MOSFET), `R7` (100 Ohm / 1 W) & `R8` (10 kOhm):** Inden hver eneste `3,50 us` maelepuls saetter Arduino pin `D6` (`J_DIG_LOW` pin 7) gate paa `Q2` hoej i `1000 us` (`1,0 ms`). Dette aflader restladning fra DUT gennem effektmodstanden `R7` til `GND`. `R8` holder `Q2` sikkert spaerret under opstart/reset.

#### E. Analog Frontend & Peak-Detektor (`R9`, `U1`, `R4`, `R5`, `C2`, `D3`, `C1`, `R6`)
* **`R9` (1 kOhm):** Stroembegraensermodstand mellem `Node_Beskyttelse` og `U1A` ikke-inverterende indgang (pin 3), der beskytter op-ampens interne ESD-dioder.
* **`U1` (MCP6002-I/P Rail-to-Rail Op-Amp, DIL-8) & `C2` (100 nF):** Forstaerker maalesignalet `21,0x` via modstandsnetvaerket `R4` (`1 kOhm` til `GND`) og `R5` (`20 kOhm` til udgang pin 1): `Gain (A_v) = 1 + (R5 / R4) = 1 + (20000 / 1000) = 21,0`. `C2` (`C_dec`) afkober forsyningen helt taet paa ben 8 og ben 4. Den ubrugte op-amp-halvdel `U1B` (pin 5, 6, 7) er termineret som unity-gain spaendingsfoelger til `GND` for at hindre oscillation.
* **`D3` (1N4148), `C1` (10 nF) & `R6` (1 kOhm):** Danner en analog peak-detektor (Sample & Hold). Under den `3,50 us` lange puls oplader `U1A` kondensatoren `C1` gennem hurtigdioden `D3`. Naar pulsen slutter, spaerrer `D3`, saa spidsspaendingen fastholdes paa `Node_SH` (`A0`), mens Arduinoens 10-bit ADC digitaliserer den. Foer naeste puls saettes `D3` (`J_DIG_LOW` pin 4) som `OUTPUT LOW` og aflader `C1` gennem `R6`.

#### F. Brugerbraenseflade (`J_OLED`, `SW1`, `J_BZ`)
* **`J_OLED` (1x4 header):** Tilslutter 0,96" SSD1306 I2C OLED-display til `+5V`, `GND`, `A4` (`SDA`) og `A5` (`SCL`).
* **`SW1` (6x6 mm taktil trykknap):** Forbundet mellem `D4` (`J_DIG_LOW` pin 5) og `GND` (benytter intern pull-up). Kort tryk nulstiller proberne; langt tryk (`>= 2,5 s`) aabner EEPROM-kalibreringsmenuen.
* **`J_BZ` (2-pin header til passiv 5 V piezo-buzzer):** Forbundet mellem `D5` (`J_DIG_LOW` pin 6) og `GND` til akustisk ESR-indikation.

---

## 3. Alternative Komponentvalg og Tilpasningsmuligheder

Kredsloebet er robust og tolerant over for komponentvariationer, saa du kan bygge det med dele fra skuffen:

| Komponent | Standard i designet | Godkendte alternativer | Konsekvens og eventuel tilpasning |
| :--- | :--- | :--- | :--- |
| **`D1`, `D2`** (Indgangsbeskyttelse) | `1N5408` (3 A / 1000 V, DO-201AD) | **`1N4005` / `1N4007`** (1 A, DO-41) eller `1N5404` - `1N5407` | `1N4005` fungerer 100 % identisk under normal maaling, fylder mindre paa shieldet og fungerer som en billig "offer-sikring" ved ekstrem hoejspaending. |
| **`U1`** (Dual Op-Amp, DIL-8) | `MCP6002-I/P` (Rail-to-Rail) | `TLV2462IP`, `LMV358N` (DIL-8), `TLC272IP` *(noedloesning: `LM358P`)* | Skal vaere en single-supply rail-to-rail op-amp, der kan maale helt ned til `0,00 V`. En standard `LM358P` kan bruges til test, men giver et stoerre doedomraade naer `0,00 Ohm`. |
| **`Q1`** (High-side PNP) | `BC557B` (TO-92) | `BC556B`, `BC558B`, `BC327-25`, `2N3906` *(obs: omvendt benforbindelse!)* | Ved brug af `2N3906` skal transistoren drejes 180 grader, da Emitter og Collector er byttet om i forhold til `BC557B`. |
| **`Q2`** (Afladnings-MOSFET) | `2N7000` (TO-92) | `BS170` *(obs: omvendt benforbindelse!)*, `ZVN2106A` | Skal vaere en logic-level N-kanal MOSFET, der aabner fuldt ved `V_GS = 5,0 V`. |
| **`C1`** (Sample & Hold) | `10 nF` (C0G/NP0 eller film) | **`4,7 nF`** eller **`2,2 nF`** | Hvis du under kalibrering med `4,70 Ohm` oplever, at `Netto ADC` er lav (under 50) paa grund af den korte `3,50 us` puls, giver `4,7 nF` hurtigere opladning og hoejere oploesning. |
| **`R3`** (Pulsstroem) | `82 Ohm` (1/4 W eller 1/2 W) | `68 Ohm` til `100 Ohm` | `68 Ohm` giver ca. `60 mA` pulsstroem (hoejere foelsomhed ved lave ESR-vaerdier); `100 Ohm` giver ca. `41 mA`. Kalibreringen kompenserer automatisk. |
| **`J_BZ` / `BZ1`** (Buzzer) | 5 V passiv piezo-buzzer | Aktiv 5 V buzzer eller stor kabinetmonteret piezo-transducer | En passiv buzzer gengiver alle tre frekvenser (`2800 Hz`, `1800 Hz`, `800 Hz`). En aktiv buzzer giver fast tone ved alle godkendte niveauer. |

---

## 4. Komplet Stykliste (BOM - 100 % THT / DIL)

| Pos. | Antal | Reference | Vaerdi / Typebetegnelse | Tekniske Specifikationer | KiCad 10 THT Footprint |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | 1 stk. | `MCU` | Arduino Uno R3 | ATmega328P @ 16 MHz, 5V logik (bundkort under shield) | *(Eksternt bundkort)* |
| 2 | 1 stk. | `U1` | MCP6002-I/P | Dual CMOS Rail-to-Rail Op-Amp, **DIL-8 / DIP-8** hus | `Package_DIP:DIP-8_W7.62mm_Socket` |
| 3 | 1 stk. | `SOKKEL` | 8-bens DIL IC-sokkel | DIP-8, 2,54 mm pitch, 7,62 mm bredde (til `U1`) | *(Del af `U1` footprint)* |
| 4 | 1 stk. | `Q1` | BC557B | PNP bipolar transistor, 45 V / 100 mA, **TO-92** | `Package_TO_SOT_THT:TO-92_Inline` |
| 5 | 1 stk. | `Q2` | 2N7000 | N-kanal Enhancement MOSFET, 60 V / 200 mA, **TO-92** | `Package_TO_SOT_THT:TO-92_Inline` |
| 6 | 3 stk. | `D1, D2, D4` | 1N4005 (eller 1N5408) | Ensretterdiode, 600 V / 1,0 A, **DO-41** *(eller 1N5408 DO-201AD)* | `Diode_THT:D_DO-41_SOD81_P10.16mm_Horizontal` |
| 7 | 1 stk. | `D3` | 1N4148 | Hurtig koblingsdiode, 100 V / 200 mA, `t_rr <= 4 ns`, **DO-35** | `Diode_THT:D_DO-35_SOD27_P7.62mm_Horizontal` |
| 8 | 5 stk. | `R1, R2, R4, R6, R9` | 1,00 kOhm | 1/4 W (0,25 W), +/- 1 % tolerance, metalfilm (aksial) | `Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal` |
| 9 | 1 stk. | `R3` | 82,0 Ohm | 1/4 W eller 1/2 W, +/- 1 % tolerance, metalfilm (aksial) | `Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal` |
| 10 | 1 stk. | `R5` | 20,0 kOhm | 1/4 W (0,25 W), +/- 1 % tolerance, metalfilm (aksial) | `Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal` |
| 11 | 1 stk. | `R7` | 100 Ohm | **1,0 W** effektmodstand, +/- 5 % tolerance, ikke-induktiv (aksial) | `Resistor_THT:R_Axial_DIN0414_L11.9mm_D4.5mm_P15.24mm_Horizontal` |
| 12 | 3 stk. | `R8, R10, R11` | 10,0 kOhm | 1/4 W (0,25 W), +/- 1 % tolerance, metalfilm (aksial) | `Resistor_THT:R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal` |
| 13 | 1 stk. | `F1` (`PTC`) | 50-100 mA Polyswitch | Nulstillende PTC-sikring (Littelfuse RXEF005 / RXEF010, radial) | `Fuse:Fuse_Bourns_MF-R050` |
| 14 | 1 stk. | `C1` | 10 nF (103) | Lavtabs keramisk C0G/NP0 eller film (radial; evt. 4,7 nF) | `Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm` |
| 15 | 1 stk. | `C2` (`C_dec`) | 100 nF (104) | Keramisk X7R afkoblingskondensator, 50 V (radial) | `Capacitor_THT:C_Disc_D5.0mm_W2.5mm_P5.00mm` |
| 16 | 1 stk. | `J_OLED` | 0,96" I2C OLED + 4-pin header | 128 x 64 px, SSD1306 (`0x3C`), 1x4 THT pinheader (2,54 mm) | `Connector_PinHeader_2.54mm:PinHeader_1x04_P2.54mm_Vertical` |
| 17 | 1 stk. | `J_BZ` | 5 V Piezo Buzzer + 2-pin header | Passiv 5 V buzzer (kabinetmonteret) via 1x2 THT header | `Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical` |
| 18 | 1 stk. | `SW1` | Taktil trykknap | 6 x 6 mm PCB momentary push-button (SPST-NO, THT) | `Button_Switch_THT:SW_PUSH_6mm` |
| 19 | 1 stk. | `SW2` | Taend/sluk-kontakt | Mini skyde- eller vippekontakt (SPDT / SPST ON-OFF, THT) | `Button_Switch_THT:SW_CuK_OS102011MA1QN1_SPDT_Angled` |
| 20 | 1 stk. | `J_BAT` | 9 V Batteri-tilslutning | 9 V blokbatteri + clip til 1x2 THT pinheader (2,54 mm) | `Connector_PinHeader_2.54mm:PinHeader_1x02_P2.54mm_Vertical` |
| 21 | 1 stk. | `J_DUT` | 2-polet skrueterminal | 5,08 mm pitch THT klemraekke + korte prober / Kelvin-clips | `TerminalBlock_Phoenix:TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal` |
| 22 | 2 stk. | `J_POWER, J_DIG_LOW` | 1x8 Stackable Shield Header | 2,54 mm pitch, lange ben (til Arduino Uno Power og D0-D7) | `Connector_PinHeader_2.54mm:PinHeader_1x08_P2.54mm_Vertical` |
| 23 | 1 stk. | `J_ANALOG` | 1x6 Stackable Shield Header | 2,54 mm pitch, lange ben (til Arduino Uno A0-A5) | `Connector_PinHeader_2.54mm:PinHeader_1x06_P2.54mm_Vertical` |
| 24 | 1 stk. | `J_DIG_HIGH` | 1x10 Stackable Shield Header | 2,54 mm pitch, lange ben (til Arduino Uno D8-D13, GND, AREF, SDA, SCL) | `Connector_PinHeader_2.54mm:PinHeader_1x10_P2.54mm_Vertical` |
| 25 | 1 stk. | `R_CAL` | 4,70 Ohm referencemodstand | 1/4 W, +/- 1 % metalfilm (kun til kalibrering - ikke traadviklet) | *(Ekstern testmodstand)* |

---

## 5. Komplet Netliste (Arduino Uno R3 Shield)

| Netnavn | Forbundne Komponentben & Shield-Headers | Funktion |
| :--- | :--- | :--- |
| **`+5V`** | `J_POWER.5`, `R1.1`, `Q1.3` (E), `U1.8` (VDD), `C2.1`, `J_OLED.1` | Reguleret 5,0 V hovedforsyning |
| **`GND`** | `J_POWER.6`, `J_POWER.7`, `J_DIG_HIGH.7`, `J_BAT.2`, `R11.2`, `D1.1` (K), `D2.2` (A), `Q2.1` (S), `R8.2`, `R4.1`, `U1.4` (VSS), `U1.5` (+IN B), `C2.2`, `C1.2`, `SW1.2`, `J_BZ.2`, `J_OLED.2`, `J_DUT.2` | Faelles reference- og maale-stel (`Probe -`) |
| **`VIN`** | `SW2.2`, `J_POWER.8`, `R10.1` | Batterispaending efter taend/sluk-kontakt |
| **`Net_Bat_Raw`** | `J_BAT.1`, `SW2.1` | 9 V batteri (+) foer taend/sluk-kontakt |
| **`Net_Batt_Sense`** | `R10.2`, `R11.1`, `J_ANALOG.2` (`A1`) | Halveret batterispaending til ADC `A1` |
| **`Net_Pulse_Ctrl`** | `J_DIG_LOW.3` (`D2`), `R2.1` | Pulsstyring (`LOW` = 3,50 us puls) |
| **`Net_Q1_Base`** | `Q1.2` (B), `R1.2`, `R2.2` | Basis paa high-side PNP-switch `Q1` |
| **`Net_Q1_Coll`** | `Q1.1` (C), `R3.1` | Collector paa `Q1` til stroemmodstand |
| **`Net_R3_D4`** | `R3.2`, `D4.2` (A) | Stroembegraenset puls til tilbageloebsdiode |
| **`Node_Beskyttelse`** | `D4.1` (K), `D1.2` (A), `D2.1` (K), `F1.1`, `R7.1`, `R9.1` | Beskyttet hoejspaendingsknudepunkt |
| **`Probe_Pos`** | `F1.2`, `J_DUT.1` | Positiv maaleprobe (`Probe +`) efter PTC |
| **`Net_Q2_Drain`** | `R7.2`, `Q2.3` (D) | Afladningsvej gennem 100 Ohm 1 W modstand |
| **`Net_Q2_Gate`** | `J_DIG_LOW.7` (`D6`), `Q2.2` (G), `R8.1` | Styring af aktiv DUT-afladning (`Q2`) |
| **`Net_OpAmp_InP`** | `R9.2`, `U1.3` (+IN A) | Beskyttet indgang til forstaerker `U1A` |
| **`Net_OpAmp_InN`** | `R4.2`, `R5.1`, `U1.2` (-IN A) | Feedback-knudepunkt (Gain = 21x) |
| **`Net_OpAmp_Out`** | `U1.1` (OUT A), `R5.2`, `D3.2` (A) | Forstaerket pulssignal til peak-detektor |
| **`Net_U1B_Unused`** | `U1.6` (-IN B), `U1.7` (OUT B) | Terminering af ubrugt op-amp-halvdel |
| **`Node_SH`** | `D3.1` (K), `C1.1`, `R6.1`, `J_ANALOG.1` (`A0`) | Sample & Hold spidsspaending til `A0` |
| **`Net_SH_Disch`** | `R6.2`, `J_DIG_LOW.4` (`D3`) | Tri-state afladning af `C1` |
| **`Net_Zero_Btn`** | `SW1.1`, `J_DIG_LOW.5` (`D4`) | Zero & EEPROM-kalibreringsknap |
| **`Net_Buzzer`** | `J_BZ.1`, `J_DIG_LOW.6` (`D5`) | Akustisk PWM/tone-udgang |
| **`Net_I2C_SDA`** | `J_OLED.3`, `J_ANALOG.5` (`A4`) | I2C data til OLED-display |
| **`Net_I2C_SCL`** | `J_OLED.4`, `J_ANALOG.6` (`A5`) | I2C clock til OLED-display |

---

## 6. Beskrivelse af KiCad 10 Hardwarefiler & Produktion (JLCPCB / PCBWay)

Mappen `hardware/kicad10/` indeholder et komplet, synkroniseret KiCad 10 projekt:
* **`pulse_esr_meter.kicad_pro`:** Projektfil med foruddefinerede netklasser (`Default` med `0,25 mm` sporbredde til signaler og `Power_HighCurrent` med `0,60 mm` sporbredde til stroem- og ESR-maalevejen) samt designregler for 2-lags THT-print.
* **`pulse_esr_meter.kicad_sch`:** Komplet elektrisk diagram tegnet med venstre-mod-hoejre signalvej, aegte ortogonale ledningsfoeringer (`wire`), junctions, `PWR_FLAG` paa stroemskinner, korrekt termineret `U1B` og direkte tilslutning til Arduino Uno R3 shieldets fire pinraekker.
* **`pulse_esr_meter.kicad_pcb`:** Klargjort 2-lags PCB-udlaeg (`F.Cu` og `B.Cu` med bund-jordplan `GND`) formet efter Arduino Uno R3's noejagtige mekaniske kontur (`68,58 mm x 53,34 mm` paa `Edge.Cuts`), standard M3 monteringshuller og fastlaaste stackable headers (inkl. den karakteristiske `160 mil` forskydning mellem `D7` og `D8`). Alle resterende THT-komponenter er forplaceret inden for printets omrids, klar til direkte **Autoplace** og **Autoroute** (f.eks. via FreeRouting `.dsn`).
* **`pulse_esr_meter.net`:** Komplet KiCad S-expression netliste til direkte import eller verificering.

### Saadan bestiller du printkortet hos JLCPCB / OSHWLab eller PCBWay
1. **JLCPCB / OSHWLab (1-kliks deling til andre):** Aabn det gratis browser-vaerktoej **EasyEDA Pro**, vaelg *File -> Import -> KiCad*, indlaes `.kicad_sch` og `.kicad_pcb`, og tryk paa *Publish to OSHWLab*. Derefter kan enhver bestille printkortet direkte hos JLCPCB med eet klik.
2. **PCBWay Shared Projects:** Aabn `pulse_esr_meter.kicad_pcb` i KiCad 10, vaelg *File -> Fabrication Outputs -> Gerbers* + *Generate Drill Files*, pak filerne i en `.zip`, og upload den paa PCBWays *Shared Projects*-side.

---

## 7. Softwarearkitektur: Blokplan og Detaljeret Beskrivelse

### 7.1 Software-blokplan

    +-----------------------------------------------------------------------------+
    |                              setup() (Opstart)                              |
    |  1. Sikker port-init (PORTD/DDRD: D2=HIGH, D3=LOW, D6=LOW)                  |
    |  2. Indlaes kalibreringsfaktor fra EEPROM (Magic 0x42 @ addr 0, float @ 4)   |
    |  3. Initialiser I2C OLED (0x3C) & afspil 2000 Hz opstartstone               |
    +-----------------------------------------------------------------------------+
                                           |
                                           v
    +-----------------------------------------------------------------------------+
    |                          loop() (Hovedsloejfe ~10 Hz)                       |
    |                                                                             |
    |  [A] Knap-kontrol (D4 / SW1)                                                |
    |       ├── Kort tryk (< 2,5 s) --> performZeroCalibration() (64 samples)     |
    |       └── Langt tryk (>= 2,5 s) -> runCalibrationMenu() -> Gem i EEPROM     |
    |                                                                             |
    |  [B] Maele- og DSP-kaede: measureFilteredAdc(32)                            |
    |       └── 32x singlePulseMeasure():                                         |
    |            1. Aktiv afladning (1000 us): PD6=HIGH (DUT) & PD3=LOW (C1)      |
    |            2. Settling-tid (10 us): PD6=LOW & PD3=INPUT (hoejimpedant)      |
    |            3. Praecis puls (3,50 us): noInterrupts() -> PD2=LOW -> 56x NOP  |
    |               -> PD2=HIGH -> interrupts()                                   |
    |            4. ADC-aflaesning: analogRead(A0)                                |
    |       └── Trimmed Mean: Sorter 32 maalinger, fjern 25% lav + 25% hoej, snit |
    |       └── Nulpunkt & Skalering: instantEsr = max(0, rawAdc - Z) * scale     |
    |       └── EMA-filter (alpha=0.35, bypass ved >2.0R) + Deadband (<0.015R)    |
    |                                                                             |
    |  [C] Batteriovervaagning & Brugerbraenseflade                               |
    |       └── readBatteryVoltage() (A1 * 5.0 / 1023.0 * 2.0)                    |
    |       └── updateDisplay() (OLED 128x64) & handleBuzzer() (D5 frekvenser)    |
    +-----------------------------------------------------------------------------+

### 7.2 Detaljeret Beskrivelse af Softwaremodulerne
* **Deterministisk pulsgenerering (`singlePulseMeasure`):** Almindelige Arduino-funktioner som `digitalWrite()` og `delayMicroseconds()` har for stor overhead og interrupt-jitter til korte pulser. Derfor manipuleres portregisteret `PORTD` direkte med globale interrupts slået fra (`noInterrupts()`), mens praecis **56 inline assembler `NOP`-instruktioner** skaber en eksakt forsinkelse paa `56 x 62,5 ns = 3,50 us` ved `16,000 MHz`.
* **3-trins digital signalbehandling (`measureFilteredAdc` & `loop`):**
  1. *Trimmed Mean:* Sorterer 32 pulsmålinger med Insertion Sort og kasserer de 8 laveste og 8 hoejeste maalinger for at undertrykke pludselige støjspidser.
  2. *Eksponentielt glidende gennemsnit (EMA):* Udglatter udlæsningen med `alpha = 0,35`, men omgaar filteret ved spring over `2,0 Ohm`, saa visningen reagerer oejeblikkeligt ved kontakt med en komponent.
  3. *Nulpunkts-doedbaand:* Laaser vaerdier under `0,015 Ohm` til `0.00 R`, saa skaermen staar helt stille ved kortsluttede prober.
* **Digital Tvilling (`simulator/digital_tvilling_esr.py`):** En komplet Python/PySide6-applikation, der simulerer hele analogkaeden (inkl. opladningseffekten paa små kondensatorer `< 10 uF`, PTC-offset, ADC-støj og batterifald) samt kører en 1:1 port af firmwarens DSP-, EEPROM- og OLED-logik med live oscilloskopvisning.

---

## 8. Opbygning, USB-Modifikation og Kalibrering

### 8.1 USB-Modifikation (Galvanisk Isolation)
For at undgaa jordsløjfer gennem PC'ens stroemforsyning ved maaling paa nettilsluttede apparater - samt sikre en støjfri 5,0 V ADC-reference fra Arduinoens interne regulator - skal **+5 V-lederen (ben 1 / roed ledning)** i USB-kablet isoleres med et smalt stykke Kapton- eller isoleringstape inde i USB-A stikket (eller afbrydes i et dedikeret data-kabel). Taend altid instrumentet paa `SW2` (9 V batteri), foer du tilslutter det modificerede USB-kabel til PC'en.

### 8.2 Kalibreringsprocedure (2 Trin)
1. **Opvarmning:** Taend enheden paa `SW2`, og vent 1-2 minutter, saa PTC-sikringen og halvlederne stabiliserer sig.
2. **Nulpunkts-kalibrering (Zero):** Kortslut maaleproberne helt taet, og giv et **kort tryk (`< 2,5 s`)** paa `SW1`. Displayet viser `NULSTIL...`, opdaterer `Z:`-vaerdien (typisk 150-250 ADC-trin) og viser derefter `0.00 R`.
3. **Skalerings-kalibrering (EEPROM):** Hold `SW1` inde i **ca. 3 sekunder**, til skærmen skriver `SLIP KNAPPEN FOR KALIBRERING...`, og slip knappen. Tilslut en kendt **4,70 Ohm (+/- 1 %) metalfilm-modstand** mellem proberne (brug *ikke* traadviklede effektmodstande pga. selvinduktion), og giv et kort tryk paa `SW1` for at gemme skaleringsfaktoren permanent i EEPROM.

### 8.3 Forbedringer
I filen hardware tuning.txt er det nævnt hvorledes man med simple udskiftninger af komponenter kan forbedre ESR meterets funktion væsentligt.

---

## 9. Licens

Dette projekt er udgivet som fri open source under **MIT-licensen** - se filen [`LICENSE`](LICENSE) for detaljer.
