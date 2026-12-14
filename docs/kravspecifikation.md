# System- og Produktkravspecifikation (SRS / HRS)

**Projekt:** Arduino Uno / AVR Puls-ESR Meter (Bob Parker Klon - Revision 3.0)  
**Dokument-ID:** SPEC-ESR-AVR-001  
**Standardreference:** IEEE 830 / ISO/IEC/IEEE 29148 (System & Software Requirements Engineering)  
**Sprog & Ortografi:** Dansk (Dansk Sprognævn)  
**Formål:** Dette dokument udgør det eneste, selvstændige og fuldstændige konstruktions- og udviklingsgrundlag. Både hardware (elektroniske kredsløb, mekanisk opbygning, kabling og USB-modifikation) og den tilhørende firmware (som skal udvikles ud fra dette dokument) skal kunne konstrueres, verificeres, kalibreres og idriftsættes udelukkende ud fra specifikationerne i dette dokument uden ekstern dokumentation.

---

## 0. Nomenklatur og Kravklassificering

Alle krav i dette dokument er entydigt identificeret med en alfanumerisk sporbarhedskode på formen:  
`[DOMÆNE]-[KATEGORI]-[LØBENUMMER]`

### Domænekoder

* **HW:** Hardwarekrav (elektroniske kredsløb, komponenter, PCB/layout, strømforsyning og mekanik)
* **SW:** Softwarekrav (funktionelle og ikke-funktionelle krav til den firmware, der skal udvikles)

### Beskrivende Kategorikoder

* **PWR:** Strømforsyning, spændingsregulering, batteriovervågning og galvanisk isolation (*Power*)
* **PG:** Strømpuls-generator og high-side switching (*Pulse Generator*)
* **PRT:** Højspændings- og overstrømsbeskyttelse (*Protection*)
* **DIS:** Aktiv automatisk afladning af måleobjekt (*Discharge*)
* **AFE:** Analog frontend, forstærkning og peak-detektor / Sample & Hold (*Analog Front-End*)
* **UI:** Brugergrænseflade, OLED-display, trykknap og akustisk feedback (*User Interface*)
* **LAY:** Fysisk opbygning, komponentplacering og parasitisk kontrol (*Layout & Mechanics*)
* **HAL:** Hardware-abstraktionslag, pin-mapping og port-konfiguration (*Hardware Abstraction Layer*)
* **TIM:** Realtids-timing, interrupt-kontrol og clock-cyklus-præcision (*Timing*)
* **DSP:** Digital signalbehandling, Trimmed Mean, EMA-filter og dødbånd (*Digital Signal Processing*)
* **CAL:** Nulpunkts- og skaleringskalibrering samt EEPROM-persistens (*Calibration*)
* **VER:** Verifikations- og acceptkriterier (*Verification*)

---

## 1. Komplet Systembeskrivelse og Teknisk Arkitektur

### 1.1 Systemets Formål og Anvendelsesområde

Systemet er et håndholdt, batteridrevet måleinstrument udviklet til præcis bestemmelse af den ækvivalente seriemodstand (**ESR** - *Equivalent Series Resistance*) i elektrolytkondensatorer, både som løse komponenter og direkte monteret på printkort (*in-circuit*). Arkitekturen er en moderne AVR-baseret videreudvikling af det klassiske Bob Parker ESR-meter (oprindeligt kendt som Dick Smith / Altronics / AnaTek Blue ESR), hvor den oprindelige PIC-mikrokontroller og 7-segments LED-udlæsning er erstattet af en **ATmega328P** (Arduino Uno R3 @ 16,000 MHz), en rail-to-rail analog frontend (**MCP6002**), aktiv MOSFET-afladning (**2N7000**), digital signalbehandling (DSP) samt et grafisk **0,96" I2C OLED-display** (SSD1306) med akustisk feedback.

### 1.2 Fysisk Måleprincip: 3,50 us Puls-metoden vs. 100 kHz Sinus

Traditionelle LCR-metre måler ESR ved at påtrykke en kontinuerlig 100 kHz sinusbølge og opdele impedansen i en reel og en imaginær del. Dette instrument anvender derimod tidsdomæne-pulsmetoden:

* **Rent resistivt spændingsfald:** En ideel kondensator er kun en kapacitans C, mens en reel elektrolytkondensator opfører sig som en ideel kapacitans C i serie med en modstand ESR (samt en ubetydelig parasitisk serieinduktans ved disse pulstider). Når en konstant strømpuls I_puls ~ 50 mA sendes gennem måleobjektet (DUT - *Device Under Test*) i et ultrakort tidsinterval på dt = 3,50 us, er den totale spænding over kondensatoren ved pulsens afslutning givet ved:
  `V_DUT(t) = I_puls * ESR + (I_puls * dt) / C`
* **Kapacitansundertrykkelse:** For en typisk elektrolytkondensator (f.eks. C = 100 uF) bidrager selve opladningen i løbet af 3,50 us kun med `dV_C = (50 mA * 3,5 us) / 100 uF = 1,75 mV`, hvilket svarer til en tilsyneladende fejl på blot 0,035 Ohm. For større kondensatorer (470 uF - 4700 uF) er kapacitansbidraget under 0,007 Ohm og dermed negligerbart. Målingen afspejler derfor næsten udelukkende kondensatorens rene ESR.
* **Adfærd ved små kapaciteter (< 10 uF):** Ved kondensatorer under 10 uF når strømpulsen på 3,50 us at opbygge en mærkbar ladningsspænding dV_C (f.eks. bidrager 1 uF med 175 mV, svarende til +3,5 Ohm på udlæsningen). Dette er en iboende fysisk egenskab ved pulsmetoden og ikke en fejl; på komponenter over 22-47 uF stemmer pulsmetoden tæt overens med et 100 kHz sinus-ESR-meter.
* **Sikker In-Circuit Spændingsgrænse:** Instrumentets måleområde er dimensioneret fra 0,00 Ohm til ca. 40 Ohm (hvor systemet rapporterer åben kreds, `AABEN / OL`). Ved normal måling på sunde og slidte kondensatorer (0-3 Ohm) forbliver spændingen over proberne under ca. 150 mV. Da silicium-PN-overgange kræver ca. 600-700 mV og Schottky-dioder ca. 250-350 mV for at lede, forbliver omkringliggende halvledere på printkortet spærrede under målingen, så komponenten kan testes uden udlodning.

### 1.3 Systemblokdiagram og Signalvej gennem Systemet

Systemet er opdelt i seks funktionelle delsystemer, der arbejder sekventielt i en lukket realtidssløjfe:

```text
+-------------------+      +-----------------------+      +-------------------------+
| 9V Batteri + SW2  |----->| Arduino Uno 5V Reg.   |----->| +5.0V Rail & ADC Ref.   |
| + 10k/10k (A1)    |      | (Galvanisk adskilt)   |      | (AVCC = 5.00V)          |
+-------------------+      +-----------------------+      +-------------------------+
                                       |
         +-----------------------------+-----------------------------+
         | (D2: 3.50 us Puls)          | (D6: 1.0 ms Aflad)          | (D3: S&H Aflad)
         v                             v                             v
+-------------------+      +-----------------------+      +-------------------------+
| Strømpuls-gen.    |      | Aktiv DUT-Afladning   |      | Peak-Detektor (S&H)     |
| Q1 (BC557B) + 82R |      | Q2 (2N7000) + 100R 1W |      | D3 (1N4148) + C1 (10nF) |
| + D4 (1N4007)     |      | + R8 (10k pull-down)  |      | + R6 (1k)               |
+-------------------+      +-----------------------+      +-------------------------+
         |                             |                             ^
         +--------------+--------------+                             |
                        v                                            |
         +-----------------------------+      +----------------------+----+
         | Beskyttelse & Testpunkt     |----->| Analog Frontend (21x)     |
         | D1,D2 (1N5408) + PTC + DUT  |      | R9 (1k) + MCP6002 (20k/1k)|
         +-----------------------------+      +---------------------------+
                                                                     | (A0: 10-bit ADC)
                                                                     v
+-------------------+      +-----------------------+      +-------------------------+
| Brugergrænseflade |<-----| DSP & Kalibrering     |<-----| ATmega328P Core         |
| OLED + BZ1 + SW1  |      | Trimmed Mean + EMA    |      | 56x NOP Assembler       |
+-------------------+      +-----------------------+      +-------------------------+
```

1. **Strømpuls-generering (`D2` -> `Q1` -> `R3` -> `D4`):** Når ATmega328P trækker pin `D2` (`PD2`) lav i nøjagtigt 56 clock-cyklusser (3,50 us), åbner PNP-transistoren `Q1` (BC557B). 
   Strømmen løber fra +5 V gennem `R3` (82 Ohm) og tilbageløbsdioden `D4` (1N4007) frem til knudepunktet `Node_Beskyttelse`. `D4` blokerer for tilbageløb af spænding fra opladede kondensatorer ind i +5 V-skinnen.
2. **Højspændingsbeskyttelse og Prober (`D1`, `D2`, `PTC`):** Fra `Node_Beskyttelse` passerer målestrømmen gennem en nulstillende PTC-sikring (50-100 mA) ud til `Probe (+)`, gennem testobjektet (DUT) og tilbage via `Probe (-)` 
   (`GND`). Hvis brugeren tilslutter en opladet højspændingskondensator, klipper de to antiparallele 3 A ensretterdioder `D1` og `D2` (1N5408) spændingen i 
   `Node_Beskyttelse` til ca. +/- 0,7-1,0 V, mens PTC-sikringen begrænser strømmen. D1/D2 er 1N4005 (1 A) + RXEF005 på 100 V PCB-udgaven, og 1N5408 (3 A) + Littelfuse TRF600-150 (600 V telecom-PTC) på 400 V Protoboard-udgaven.
3. **Aktiv Automatisk Afladning (`D6` -> `Q2` -> `R7`):** Inden hver eneste 3,50 us målepuls åbner mikrokontrolleren N-MOSFET'en `Q2` (2N7000) via pin `D6` i 1000 us (1,0 ms). Dette forbinder `Node_Beskyttelse` til `GND` 
	gennem effektmodstanden `R7` (100 Ohm / 1 W) og dræner restladning fra DUT, så hver måling starter fra et veldefineret 0 V potentiale.
4. **Forstærkning og Peak-Detektor (`R9` -> `U1` -> `D3` -> `C1`):** Spændingen i `Node_Beskyttelse` (som er summen af DUT's ESR-spændingsfald og spændingsfaldet over PTC-sikringen samt måleledningerne) 
   føres gennem indgangsmodstanden `R9` (1 kOhm) til den ikke-inverterende indgang på rail-to-rail operationsforstærkeren `U1` (MCP6002). Forstærkeren løfter signalet med en faktor 21,0 (`1 + 20 kOhm / 1 kOhm`). 
   Da ATmega328P's indbyggede 10-bit ADC bruger ca. 100 us på en konvertering, lader op-ampens udgang kondensatoren `C1` (10 nF) op gennem hurtigdioden `D3` (1N4148) under selve 3,50 us pulsen. 
   Når pulsen slutter, spærrer `D3`, og spidsspændingen fastholdes på `Node_SH`, indtil `A0` har aflæst værdien. Herefter aflades `C1` gennem `R6` (1 kOhm) til pin `D3`.
5. **Digital Signalbehandling (DSP) og Kalibrering:** Firmwaren opsamler 32 pulsmålinger pr. udlæsning, bortfiltrerer de 25 % laveste og 25 % højeste støjspidser (*Trimmed Mean*), 
   fratrækker nulpunkts-offsettet `zeroOffset` (som rummer PTC-sikringens ca. 1-3 Ohm indre modstand, probernes modstand og diodens spændingsfald), skalerer med `ohmsPerStep` (lagret i EEPROM), 
   udglatter med et eksponentielt filter (EMA, alpha = 0,35) og låser værdier under 0,015 Ohm til `0.00 R`.
6. **Galvanisk Isolation og Batteriovervågning:** Systemet drives af et 9 V batteri via tænd/sluk-kontakten `SW2` til Arduino `VIN`. Ved brug af et USB-kabel med afbrudt 
   +5 V-leder er instrumentet galvanisk adskilt fra lysnettet, hvilket forhindrer jordsløjfer ved måling i nettilsluttet udstyr og sikrer en støjfri 5,0 V analog reference fra Arduinoens interne NCP1117-regulator. 
   En 10 kOhm / 10 kOhm spændingsdeler på `A1` overvåger batterispændingen og advarer på OLED-skærmen under 6,8 V.

---

## 2. Hardwarekrav (HW)

### 2.1 Strømforsyning, Galvanisk Isolation og Batteriovervågning (HW-PWR)

* **HW-PWR-001 (Hovedforsyning og galvanisk adskillelse):** Systemet skal forsynes fra et standard 9 V alkalisk eller litium blokbatteri tilsluttet Arduino Unos `VIN`- og `GND`-ben. 
   Ved drift på 9 V batteri uden tilsluttet USB-strøm skal målekredsløbet være galvanisk adskilt fra lysnettet (230 V AC) for at eliminere jordsløjfer (*ground loops*) ved in-circuit måling på nettilsluttede apparater.
* **HW-PWR-002 (Fysisk tænd/sluk-kontakt):** Mellem 9 V batteriets positive pol (`+`) og Arduino `VIN` skal der monteres en 1-polet mekanisk skyde- eller vippekontakt (`SW2`, SPDT/SPST ON-OFF). 
   Batteriets negative pol (`-`) skal forbindes direkte til systemets fælles `GND`.
* **HW-PWR-003 (Intern 5 V reference og regulering):** Systemets logik- og analogdel skal forsynes af Arduino Unos indbyggede lineære 5,0 V spændingsregulator (NCP1117), som omsætter batterispændingen fra `VIN` 
  (nominelt 7,0 V til 9,6 V) til en stabil +5,0 V rail, der samtidig fungerer som analog ADC-reference (`AVCC`).
* **HW-PWR-004 (Batterispændingsdeler):** Til kontinuerlig måling af batterispændingen skal der monteres en ohmsk spændingsdeler efter tænd/sluk-kontakten `SW2`, bestående af modstand `R10` (10,0 kOhm, 1/4 W, 1 % metalfilm) 
   mellem `VIN` og analog indgang `A1`, samt modstand `R11` (10,0 kOhm, 1/4 W, 1 % metalfilm) mellem `A1` og `GND`. Spændingsdeleren skal nedskalere `VIN` med en faktor på præcis 0,50 (maks. 4,8 V ved 9,6 V batterispænding), 
   så den maksimalt tilladte spænding på 5,0 V på ben `A1` ikke overskrides.
* **HW-PWR-005 (USB-strømisolation ved programmering):** For at tillade seriel kommunikation og firmware-upload uden at tilføre PC'ens jordpotentiale eller +5 V USB-rail til kredsløbet, 
   skal USB-kablets +5 V-leder (ben 1 i USB-A stikket, normalt rød ledning) være fysisk afbrudt eller isoleret med Kapton-/isoleringstape, mens `D+` (grøn), `D-` (hvid) og `GND` (sort) er intakte. 
   *(Bemærk: Arduinoen skal være tændt via `SW2` på 9 V batteriet under programmering med dette kabel).*

### 2.2 Strømpuls-generator (HW-PG)

* **HW-PG-001 (High-side switching-transistor):** Strømpulsen skal switches på den positive forsyningslinje (+5 V) ved hjælp af en PNP bipolar transistor `Q1` af typen **BC557B** (TO-92 hus). 
  `Q1` emitter skal forbindes direkte til +5 V-skinnen.
* **HW-PG-002 (Basis-forspænding og strømbegrænsning):** Mellem +5 V og `Q1` basis skal der monteres en pull-up modstand `R1` (1,00 kOhm, 1/4 W, 1 % metalfilm) for at sikre hurtig og fuldstændig slukning af `Q1`, 
   når styresignalet er højt. Mellem Arduino digital pin `D2` (`PD2`) og `Q1` basis skal der monteres en basismodstand `R2` (1,00 kOhm, 1/4 W, 1 % metalfilm), som begrænser basisstrømmen til ca. 4,3 mA, når `D2` 
   trækkes `LOW` (0 V).
* **HW-PG-003 (Pulsstrømsbegrænsning):** Mellem `Q1` collector og anoden på tilbageløbsdioden `D4` skal der monteres en strømbegrænsermodstand `R3` på **82,0 Ohm** (1/4 W eller 1/2 W, 1 % metalfilm). 
   Ved +5,0 V forsyning, V_CE(sat) ~ 0,2 V over `Q1` og V_F ~ 0,7 V over `D4` skal `R3` begrænse spidsstrømmen gennem et kortsluttet testpunkt til nominelt:
  `I_puls = (5,0 V - 0,2 V - 0,7 V) / 82 Ohm ~ 50 mA`
* **HW-PG-004 (Tilbageløbsbeskyttelse):** Mellem `R3` og knudepunktet `Node_Beskyttelse` skal der monteres en ensretterdiode `D4` af typen **1N4007** (1 A / 1000 V) med anode mod `R3` 
    og katode mod `Node_Beskyttelse`. `D4` skal forhindre, at en ekstern spænding eller opladet kondensator på testproberne kan sende strøm baglæns gennem `Q1` ind i +5 V-skinnen.

### 2.3 Højspændings- og Overstrømsbeskyttelse (HW-PRT)

* **HW-PRT-001 (Antiparallel spændingsbegrænsning):** Mellem `Node_Beskyttelse` og `GND` skal der monteres to kraftige ensretterdioder `D1` og `D2` af typen **1N5408** (3 A / 1000 V) i antiparallel kobling:
  * `D1`: Anode til `Node_Beskyttelse`, katode til `GND`.
  * `D2`: Anode til `GND`, katode til `Node_Beskyttelse`.
  * Dioderne skal begrænse spændingen i `Node_Beskyttelse` til maks. +/- 0,7-1,0 V ved tilslutning til en opladet elektrolytkondensator.
   1N4005 (1 A / 600 V) for 100 V-udgaven og 1N5408 (3 A / 1000 V) for 400 V-udgaven.
* **HW-PRT-002 (Nulstillende overstrømssikring):** Mellem `Node_Beskyttelse` og den positive måleprobe `Probe (+)` skal der monteres en nulstillende PTC-sikring (Polyswitch, f.eks. Littelfuse RXEF005 eller RXEF010) 
  • Littelfuse TRF600-150 (600 V afbrydelse, 150 mA holdestrøm, 6–10 Ω kold modstand) for 400 V-udgaven.
  med en holdestrøm på **50 mA til 100 mA**. PTC-sikringen skal beskytte `D1`, `D2` og måleobjektet mod vedvarende overstrøm, hvis proberne forbindes til en ekstern spændingskilde.
* **HW-PRT-003 (Måleprober og testterminaler):** Testobjektet (DUT) tilsluttes mellem `Probe (+)` (efter PTC-sikringen) og `Probe (-)` (direkte forbundet til `GND`). 
  Instrumentet skal forsynes med 2-polet skrueterminal (5,08 mm) eller 4 mm bananbøsninger samt korte, kraftige måleledninger med krokodillenæb eller Kelvin-clips.
  

### 2.4 Aktiv Automatisk Afladning (HW-DIS)

* **HW-DIS-001 (Afladnings-MOSFET):** Til aktiv afladning af restladning i DUT mellem hver målepuls skal der anvendes en N-kanal Enhancement MOSFET `Q2` af typen **2N7000** (TO-92 hus). `Q2` source skal forbindes direkte 
   til `GND`, og `Q2` gate skal forbindes til Arduino digital pin `D6` (`PD6`).
* **HW-DIS-002 (Afladnings-effektmodstand):** Mellem `Node_Beskyttelse` og `Q2` drain skal der monteres en effektmodstand `R7` på **100 Ohm med en mærkeeffekt på minimum 1,0 W**. `R7` 
  skal begrænse afladningsstrømmen gennem `Q2` og afsætte energien fra opladede kondensatorer uden termisk overbelastning.
* **HW-DIS-003 (Gate pull-down modstand):** Mellem `Q2` gate (`D6`) og `GND` skal der monteres en pull-down modstand `R8` på **10,0 kOhm** (1/4 W, 1 % metalfilm), som garanterer, at `Q2` holdes sikkert lukket 
  under mikrokontrollerens reset- og opstartsfase, hvor `D6` er højimpedant.

### 2.5 Analog Frontend, Forstærker og Peak-Detektor (HW-AFE)

* **HW-AFE-001 (Rail-to-Rail Operationsforstærker):** Til forstærkning af spændingsfaldet over DUT skal der anvendes en dual CMOS rail-to-rail input/output operationsforstærker `U1` af typen **MCP6002-I/P** (DIP-8 hus), monteret i en 8-bens DIP IC-sokkel. `U1` ben 8 (`VDD`) forbindes til +5 V, og `U1` ben 4 (`VSS`) forbindes til `GND`. *(En gammel LM358 må ikke benyttes, da den ikke kan svinge helt ned til 0,00 V).*
* **HW-AFE-002 (Lokal forsyningsafkobling):** Mellem `U1` ben 8 (+5 V) og `U1` ben 4 (`GND`) skal der monteres en keramisk afkoblingskondensator `C_dec` på **100 nF (kode 104)** med en fysisk benlængde under 5 mm fra IC-soklen for at undertrykke højfrekvent digital støj fra ATmega328P.
* **HW-AFE-003 (Indgangsbeskyttelse til forstærker):** Mellem `Node_Beskyttelse` og op-ampens ikke-inverterende indgang (`U1` ben 3, `+IN A`) skal der monteres en strømbegrænsermodstand `R9` på **1,00 kOhm** (1/4 W, 1 % metalfilm) for at beskytte op-ampens indgangs-ESD-dioder under højspændingstransienter.
* **HW-AFE-004 (Ikke-inverterende forstærkning på 21x):** Op-ampens inverterende indgang (`U1` ben 2, `-IN A`) skal forbindes til `GND` via modstand `R4` (**1,00 kOhm**, 1/4 W, 1 % metalfilm) og til op-ampens udgang (`U1` ben 1, `OUT A`) via modstand `R5` (**20,0 kOhm**, 1/4 W, 1 % metalfilm). Dette fastlægger den lukkede spændingsforstærkning til:
  `A_v = 1 + (R5 / R4) = 1 + (20000 Ohm / 1000 Ohm) = 21,0`
* **HW-AFE-005 (Analog peak-detektor / Sample & Hold):** Mellem op-ampens udgang (`U1` ben 1) og knudepunktet `Node_SH` skal der monteres en hurtig koblingsdiode `D3` af typen **1N4148** (DO-35) med anode mod `U1` ben 1 og katode mod `Node_SH`. Mellem `Node_SH` og `GND` skal der monteres en lavtabs-kondensator `C1` på **10 nF (kode 103)** (keramisk NP0/C0G eller polyester/film) til at fastholde pulsens spidsspænding. *(Note: Hvis Netto-ADC ved kalibrering med 4,70 Ohm måles til under 50 på grund af den korte 3,50 us ladetid, må `C1` reduceres til 2,2 nF eller 4,7 nF).*
* **HW-AFE-006 (ADC-aflæsning og S&H-afladningsvej):** Knudepunktet `Node_SH` skal forbindes direkte til Arduino analog indgang `A0`. Desuden skal `Node_SH` forbindes til Arduino digital pin `D3` (`PD3`) gennem en afladningsmodstand `R6` på **1,00 kOhm** (1/4 W, 1 % metalfilm), som begrænser afladningsstrømmen fra `C1` ind i `PD3` til maks. 5 mA.

### 2.6 Brugergrænseflade: Display, Betjening og Lyd (HW-UI)

* **HW-UI-001 (OLED-display):** Systemet skal udstyres med et monokromt 0,96" I2C OLED-display (128 x 64 pixels, SSD1306 controller, I2C-adresse `0x3C`), forbundet via en 4-bens pinheader til Arduino `+5V` (`VCC`), `GND` (`GND`), analog pin `A4` (`SDA`) og analog pin `A5` (`SCL`).
* **HW-UI-002 (Multifunktions trykknap):** Mellem Arduino digital pin `D4` (`PD4`) og `GND` skal der monteres en taktil 6 x 6 mm PCB-trykknap `SW1` (NO - Normally Open) til nulpunkts- og skaleringskalibrering. Kredsløbet benytter ATmega328P's interne pull-up modstand og kræver ingen ekstern pull-up.
* **HW-UI-003 (Akustisk indikator):** Mellem Arduino digital pin `D5` (`PD5`) og `GND` skal der monteres en 5 V passiv piezo-buzzer `BZ1` (`+` til `D5`, `-` til `GND`), som kan gengive variable frekvenser (400 Hz til 3000 Hz).

### 2.7 Mekanisk Opbygning og Layout-krav (HW-LAY)

* **HW-LAY-001 (Shield-opbygning):** Alle eksterne komponenter skal monteres på et standard Arduino Uno Proto-Shield med stackable headers og central IC-sokkelakse (kolonne E og F, række 7-10).
* **HW-LAY-002 (Minimering af parasitisk modstand og induktans):** Beskyttelsesdioderne `D1`/`D2`, PTC-sikringen og testterminalerne for `Probe (+)` og `Probe (-)` skal placeres umiddelbart ved siden af hinanden med kortest mulige kobberbaner/loddebroer for at minimere seriemodstand og selvinduktion ved målinger under 0,10 Ohm.

---

## 3. Softwarekrav (SW - Krav til Firmwareudvikling)

*Bemærk: Dette afsnit specificerer udelukkende kravene til adfærd, datastrukturer, algoritmer, registermanipulation og grænseflader, som udvikleren skal implementere i den endelige firmware.*

### 3.1 Hardware-Abstraktion, Port-Konfiguration og Miljø (SW-HAL)

* **SW-HAL-001 (Målplatform og biblioteker):** Firmwaren skal udvikles i C++ / inline AVR assembler til ATmega328P @ 16,000 MHz (Arduino Uno R3) og kompilere fejlfrit med følgende standardbiblioteker:
  * `Wire.h` (I2C-kommunikation)
  * `EEPROM.h` (Ikke-flygtig lagring af kalibreringsfaktor)
  * `Adafruit_GFX.h` og `Adafruit_SSD1306.h` (Grafik- og displaydriver til 128 x 64 OLED)
* **SW-HAL-002 (Fysisk I/O- og pin-mapping):** Firmwaren skal allokere og styre følgende ben på ATmega328P:
  * **Digital Pin `D2` (`PD2`):** Udgang for strømpuls-generator (Aktiv `LOW` = puls tændt, `HIGH` = puls slukket).
  * **Digital Pin `D3` (`PD3`):** Tri-state styring af Sample & Hold afladning (`OUTPUT LOW` = aflad `C1`, `INPUT` = højimpedant under måling).
  * **Digital Pin `D4` (`PD4`):** Indgang for trykknap `SW1` konfigureret som `INPUT_PULLUP` (Aktiv `LOW` ved tryk).
  * **Digital Pin `D5` (`PD5`):** Frekvensgenererende udgang (`tone()` / `noTone()`) til piezo-buzzer `BZ1`.
  * **Digital Pin `D6` (`PD6`):** Udgang for aktiv DUT-afladning via `Q2` (Aktiv `HIGH` = afladning tændt, `LOW` = slukket).
  * **Analog Pin `A0` (`PC0`):** 10-bit ADC-indgang (`[0, 1023]`) til aflæsning af spidsspænding på `Node_SH`.
  * **Analog Pin `A1` (`PC1`):** 10-bit ADC-indgang (`[0, 1023]`) til aflæsning af halveret batterispænding.
  * **Analog Pins `A4` (`PC4`) / `A5` (`PC5`):** Hardware I2C (`SDA` / `SCL`) til OLED-display på adresse `0x3C`.
* **SW-HAL-003 (Sikker opstartskonfiguration):** Under systeminitialisering (`setup()`) skal port-registrene for `PD2`, `PD3` og `PD6` konfigureres via direkte registeradgang (`PORTD` og `DDRD`) i en rækkefølge, der udelukker utilsigtede strømpulser ved boot:
  1. `PD2` skal sættes til logisk `HIGH` i `PORTD`, før retningsregisteret `DDRD` sættes til `OUTPUT` (så PNP-transistor `Q1` forbliver spærret).
  2. `PD3` skal sættes til logisk `LOW` i `PORTD` og konfigureres som `OUTPUT` i `DDRD` (så `C1` holdes afladet).
  3. `PD6` skal sættes til logisk `LOW` i `PORTD` og konfigureres som `OUTPUT` i `DDRD` (så N-MOSFET `Q2` holdes spærret).

### 3.2 Målesekvens og Realtids-Timing (SW-TIM)

* **SW-TIM-001 (Præ-måling aktiv afladningsfase):** Forud for hver enkelt strømpuls skal firmwaren udføre en samtidig afladning af både måleobjektet (DUT) og Sample & Hold-kondensatoren (`C1`) i **1000 us (1,0 ms)**:
  * `PD6` sættes `HIGH` (tænder `Q2` og aflader DUT gennem `R7`).
  * `PD3` sættes til `OUTPUT` og `LOW` (aflader `C1` gennem `R6`).
  * Tilstanden fastholdes i præcis `1000 us`.
* **SW-TIM-002 (Afladningsophør og settling-tid):** Umiddelbart efter de 1000 us afladning skal firmwaren deaktivere begge afladningskredsløb og afvente en fast settling-tid på **10 us**, inden målepulsen startes:
  * `PD6` sættes `LOW` (slukker `Q2`).
  * `PD3` skiftes til `INPUT` i `DDRD` (gør benet højimpedant, så `C1` kan oplades uforstyrret).
  * Der ventes i `10 us`, så `Q2` lukker fuldstændigt.
* **SW-TIM-003 (Deterministisk 3,50 us strømpuls via inline assembler):** Genereringen af selve målepulsen skal være fuldstændig deterministisk og fri for timer-interrupt-jitter:
  * Global interrupts skal deaktiveres (`noInterrupts()`) umiddelbart før pulsstart.
  * `PD2` skal trækkes `LOW` via direkte portmanipulation (`PORTD &= ~(1 << PD2)`).
  * Pulsbredden skal fastholdes i nøjagtigt **56 clock-cyklusser** ved hjælp af 56 sekventielle inline assembler `NOP`-instruktioner (`__asm__ __volatile__ ("nop\n\t")`), hvilket ved 16,000 MHz (62,5 ns pr. cyklus) giver en eksakt pulslængde på **3,50 us**. (Brug af `delayMicroseconds()` er ikke tilladt til pulsbredden).
  * `PD2` skal derefter straks sættes `HIGH` (`PORTD |= (1 << PD2)`), og global interrupts skal genaktiveres (`interrupts()`).
* **SW-TIM-004 (Spidsspændingsdigitalisering):** Umiddelbart efter genaktivering af interrupts skal firmwaren foretage en 10-bit analog-til-digital konvertering af indgang `A0` (`analogRead(A0)`) og returnere resultatet som et heltal i området `0` til `1023`.

### 3.3 Digital Signalbehandling og Beregningsmodel (SW-DSP)

* **SW-DSP-001 (Trimmed Mean outlier-filtrering):** Firmwaren skal implementere en filtreringsfunktion `measureFilteredAdc(samples)` (understøttende op til 64 samples), der udfører følgende algoritme:
  1. Opsamler `samples` individuelle pulsmålinger (32 samples under normal måling, 64 samples under nulpunkts- og skaleringskalibrering, 24 samples under live-visning i kalibreringsmenuen).
  2. Sorterer de opsamlede målinger i stigende rækkefølge (f.eks. via Insertion Sort).
  3. Bortkaster de nederste 25 % (`samples / 4`) og de øverste 25 % (`samples / 4`) af målingerne for at eliminere transiente støjspidser.
  4. Returnerer det aritmetiske gennemsnit af de midterste 50 % som et flydende kommatal (`float`).
* **SW-DSP-002 (Nulpunktskorrektion og lineær skalering):** Ud fra den filtrerede rå ADC-værdi (`rawAdc`) skal firmwaren beregne den netto ADC-værdi og den øjeblikkelige ESR-værdi (`instantEsr`) således:
  * `netAdc = max(0.0, rawAdc - zeroOffset)` (negative værdier under nulpunktet afskæres til `0.0`).
  * `instantEsr = netAdc * ohmsPerStep`
* **SW-DSP-003 (Eksponentielt glidende gennemsnit - EMA):** For at give en rolig taludlæsning uden at ofre responstiden skal firmwaren filtrere `instantEsr` gennem et førsteordens eksponentielt glidende gennemsnit med udglatningskoefficienten **alpha = 0,35**:
  * `filteredEsr = 0.35 * instantEsr + 0.65 * filteredEsr`
  * Filterets historik skal dog omgås (`filteredEsr = instantEsr`), hvis én af følgende betingelser indtræffer:
    1. `rawAdc > 950` (proberne er åbne / ude af måleområdet).
    2. Det er første måling efter opstart eller gennemført kalibrering (`firstReading == true`).
    3. Ændringen mellem ny og gammel værdi overstiger 2,0 Ohm (`abs(instantEsr - filteredEsr) > 2.0`), så instrumentet reagerer øjeblikkeligt, når proberne sættes på en komponent.
* **SW-DSP-004 (Nulpunkts-dødbånd):** For at forhindre flimmer omkring `0.00 R` ved kortsluttede prober skal enhver filtreret ESR-værdi under **0,015 Ohm** (`ZERO_DEADBAND = 0.015`) låses til præcis `0.00` Ohm før visning og lydgenerering.
* **SW-DSP-005 (Batterispændingsberegning):** Firmwaren skal aflæse analog indgang `A1` og beregne den aktuelle forsyningsspænding på `VIN` ud fra 5,0 V ADC-referencen og 1:2 spændingsdeleren:
  * `battVolts = (analogRead(A1) * 5.0 / 1023.0) * 2.0`

### 3.4 Kalibrering og Ikke-Flygtig EEPROM-Persistens (SW-CAL)

* **SW-CAL-001 (Knap-multiplexing - kort vs. langt tryk):** Når trykknappen `SW1` (`D4`) aktiveres (`LOW`), skal firmwaren måle varigheden af knaptrykket:
  * **Kort tryk (< 2500 ms):** Ved slip udføres nulpunkts-kalibrering (`performZeroCalibration()`).
  * **Langt tryk (>= 2500 ms):** Så snart 2500 ms er passeret, skal buzzeren udsende en 1500 Hz kvitteringstone i 150 ms, og skærmen skal vise `"SLIP KNAPPEN FOR KALIBRERING..."`. Når knappen slippes, startes den interaktive skaleringskalibrering (`runCalibrationMenu()`).
* **SW-CAL-002 (Nulpunkts-kalibrering):** Ved kort tryk på `SW1` skal firmwaren:
  1. Vise `"NULSTIL..."` på OLED-skærmen og afvente 150 ms til kontaktprel er ophørt.
  2. Opdatere `zeroOffset` som gennemsnittet af 64 filtrerede målinger (`measureFilteredAdc(64)`).
  3. Nulstille `filteredEsr = 0.0` og sætte `firstReading = true`.
  4. Afspille en dobbelt kvitteringstone (2500 Hz i 80 ms, pause 100 ms, 3000 Hz i 80 ms).
* **SW-CAL-003 (Interaktiv skaleringskalibrering):** I kalibreringsmenuen skal firmwaren afvente et nyt tryk på `SW1`, mens OLED-skærmen løbende opdaterer (hvert 100. ms) med overskriften `"KALIBRERING (EEPROM)"`, instruktionen `"1. Saet 4.70 R paa"`, den aktuelle `Netto ADC` værdi (målt over 24 samples) samt teksten `"2. Tryk knap = GEM"`.
* **SW-CAL-004 (Beregning, validering og EEPROM-lagring):** Når `SW1` trykkes ned for at bekræfte kalibreringen, skal firmwaren vise `"GEMMER..."`, afvente 200 ms og måle `calRaw = measureFilteredAdc(64)` samt beregne `calNet = calRaw - zeroOffset`:
  * **Gyldig kalibrering (`calNet > 10.0`):** Beregn `ohmsPerStep = 4.70 / calNet`. Skriv kontrol-byten `0x42` til EEPROM-adresse `0` og gem den nye 4-byte `float`-værdi `ohmsPerStep` på EEPROM-adresse `4`. Vis `"KALIBRERING GEMT!"` og den nye faktor med 4 decimaler i 1500 ms, og afspil to stigende toner (2000 Hz i 100 ms + 3000 Hz i 200 ms).
  * **Ugyldig kalibrering (`calNet <= 10.0`):** Afvis lagring (for at beskytte mod division med nul eller manglende referencemodstand), afspil en 400 Hz fejltone i 500 ms, og vis `"FEJL: Lavt signal! Intet blev gemt."` i 1500 ms.
  * Firmwaren skal afvente, at `SW1` slippes, før den vender tilbage til normal måling.
* **SW-CAL-005 (Indlæsning af kalibreringsdata ved opstart):** Under `setup()` skal firmwaren aflæse EEPROM-adresse `0`. Hvis værdien er lig med magic-byte `0x42`, skal `ohmsPerStep` indlæses fra EEPROM-adresse `4`. Hvis adresse `0` ikke indeholder `0x42`, skal firmwaren falde tilbage til standardværdien `ohmsPerStep = 0.045`.

### 3.5 Brugergrænseflade, Skærmlayout og Akustisk Feedback (SW-UI)

* **SW-UI-001 (Opstartsbillede og I2C-fejlhåndtering):** Ved opstart skal firmwaren initialisere SSD1306-displayet på adresse `0x3C`:
  * **Ved displayfejl:** Buzzeren skal afgive en 400 Hz fejltone i 1000 ms, og eksekveringen skal standse.
  * **Ved succes:** Skærmen skal i 1000 ms vise teksten `"PULSE ESR (3.5 us)"` samt den indlæste skaleringsfaktor `"Faktor: <X.XXXX>"`, ledsaget af en 2000 Hz opstartstone i 100 ms.
* **SW-UI-002 (Hovedskærmens opdateringsfrekvens og layout - 128 x 64 pixels):** Hovedloopet skal opdatere skærmen med et interval på ca. 100 ms med følgende grafiske elementer:
  * **Topbjælke (`Y = 0..10`):** Venstre side (`X = 0, Y = 0`) viser `Z:<heltal>` (den aktive `zeroOffset`). Højre side (`X = 62, Y = 0`) viser strømkildens status:
    * `battVolts < 2.0` V: `"USB PWR"`
    * `2.0 <= battVolts < 6.8` V: `"LAV BAT!"` (advarsel før 5 V regulatoren falder ud)
    * `battVolts >= 6.8` V: `"BAT:<X.X>V"` (med 1 decimal)
    * En vandret hvid skillelinje tegnes fra `(0, 10)` til `(128, 10)`.
  * **Hovedvisning ved åbne prober (`rawAdc > 950`):** Viser `"AABEN / OL"` i tekststørrelse 2 samt `"Ingen kontakt (>40R)"` i tekststørrelse 1.
  * **Hovedvisning ved aktiv måling (`rawAdc <= 950`):** Viser `displayEsr` med 2 decimaler i tekststørrelse 3 efterfulgt af enheden `" R"` i tekststørrelse 2.
  * **Statuslinje i bunden (`X = 0, Y = 52`, tekststørrelse 1):**
    * `esr < 0.20` Ohm: `"Status: KORT / LAV ESR"`
    * `0.20 <= esr < 3.0` Ohm: `"Status: GOD KONDENS."`
    * `esr >= 3.0` Ohm: `"Status: HOEJ ESR!"`
* **SW-UI-003 (Akustisk ESR-indikation):** Buzzeren på pin `D5` skal aktiveres i hver målecyklus med en varighed på 40 ms ud fra følgende frekvensbånd:
  * `rawAdc > 950` eller `esr >= 10.0` Ohm: Lydløs (`noTone(D5)`).
  * `esr < 0.15` Ohm: **2800 Hz** (kortslutning eller ultra-lav ESR).
  * `0.15 <= esr < 2.0` Ohm: **1800 Hz** (god kondensator).
  * `2.0 <= esr < 10.0` Ohm: **800 Hz** (forhøjet / slidt ESR).

---

## 4. Komplet Hardware-Konstruktionsgrundlag (Diagram, Netliste & BOM)

### 4.1 Komplet Kredsløbsdiagram (ASCII)

```text
====================================================================================================
  ARDUINO UNO / AVR PULS-ESR METER - KOMPLET KREDSLØBSDIAGRAM (REVISION 3.0)
====================================================================================================

  [STRØMFORSYNING & BATTERI-OVERVÅGNING]
  9V Batteri (+) ---[ SW2: Tænd/Sluk ]---+---> Arduino VIN
  9V Batteri (-) ------------------------+---> Arduino GND
                                         |
                                    [R10: 10k]
                                         +---> Arduino A1 (Batterispænding / 2)
                                    [R11: 10k]
                                         |
                                        GND

  [STRØMPULS-GENERATOR, BESKYTTELSE & AKTIV AFLADNING]
  +5V (Arduino)
   |
  [R1: 1k]
   |
   +-------> Arduino D2 (Puls-udgang: LOW = Start 3,5 us puls, HIGH = Sluk)
   |
  [R2: 1k]
   |
   |   +--- +5V
   |   |
   | |/  Q1: BC557B (PNP Transistor)
   +-|
   | |   |   |
   |  [R3: 82R] (Sætter pulsstrøm til ~50 mA)
   |   |
   |  [D4: 1N4007] (Anode mod R3, Katode mod Node_Beskyttelse)
   |   |
   |   +---( NODE_BESKYTTELSE )---+---[ PTC: 50-100mA ]---> PROBE (+)
   |   |                          |                          |
   |   |                         [D1]  [D2]                 === DUT (Kondensator)
   |   |                          |     |                    |
   |   |                         GND   GND                  GND (PROBE -)
   |   |                     (D1, D2 = 1N5408 3A/1000V)
   |   |
   |   +---[R7: 100R 1W]---+
   |   |                   |
   |   |                 |/  Q2: 2N7000 (N-MOSFET)
   |   |            +----|   (Gate til Arduino D6)
   |   |            |    |   |   |         [R8: 10k] |
   |   |            |     GND
   |   |           GND
   |   |
   |   +---> [R9: 1k] ---> U1A Pin 3 (+)  [MCP6002 Rail-to-Rail Op-Amp, Gain = 21x]
   |                        |\            (Pin 8 = +5V med 100nF C_dec til GND, Pin 4 = GND)
   |                        |    |                        |  >---+--[D3: 1N4148]----+( NODE_SH )---> Arduino A0
   |                    +---|-/    |                  |
   |                    |   |/     |                 === C1: 10 nF (Sample & Hold)
   |                    |          |                  |
   |                    +-[R5: 20k]+                 GND
   |                    |                             |
   |                   [R4: 1k]                      [R6: 1k]
   |                    |                             |
   |                   GND                            +---> Arduino D3 (Aflad S&H)

  [BETJENING, LYD & DISPLAY]
  Arduino D4 <---[ SW1: Zero / Kalibrerings-knap ]---> GND (Bruger intern INPUT_PULLUP)
  Arduino D5 <---[ BZ1: 5V Piezo Buzzer (+) ]--------> (-) til GND
  OLED (I2C) <--- VCC = +5V | GND = GND | SDA = Arduino A4 | SCL = Arduino A5
====================================================================================================
```

### 4.2 Hul-for-hul Layout (Arduino Uno Proto-Shield, Set Oppefra)

```text
================================================================================
      ARDUINO UNO PROTO-SHIELD - KOMPONENTPLACERING (SET OPPEFRA)
================================================================================
  [+5V]  [GND]   A    B    C    D    E  |  F    G    H    I    J   [+5V]  [GND]
--------------------------------------------------------------------------------
Række 01: [OLED 4-pin Header: VCC | GND | SDA(->A4) | SCL(->A5)]
Række 02:  o      o    .    .    .    .  |  .    .    .    .    .    o      o
--------------------------------------------------------------------------------
Række 03:  o      o   [R1:1k]--->[B]     |                          o      o
Række 04:  o      o   [R2:1k]--->[B] Q1  | (Q1 = BC557B PNP: E=5V, B=R1/R2, C=R3)
Række 05:  o      o    .    .    [C]---->|--[R3: 82R]--->[D4 Anode] o      o
Række 06:  o      o    .    .    .    .  |  .    .    [D4 Katode]-->[NODE_PROT]
--------------------------------------------------------------------------------
Række 07:  o      o    .    .   [U1-1]---|-[R5:20k]-+  [D3 Anode]   o      o
Række 08:  o      o    .   [GND]-[U1-2]--+          |  [D3 Katode]-->[NODE_SH]
Række 09:  o      o   [NODE_PROT]-[R9:1k]-[U1-3]    |  [C1: 10nF]--->[GND]
Række 10:  o      o   [GND]------[U1-4]  |  [U1-8]--+->[+5V] + [C_dec: 100nF]
          (U1 = MCP6002 i 8-bens sokkel på Række 07-10, Kolonne E & F)
--------------------------------------------------------------------------------
Række 11:  o      o    .    .    .    .  |  [NODE_SH]-->[R6: 1k]---->[Pin D3]
Række 12:  o      o    .    .    .    .  |  [NODE_SH]--------------->[Pin A0]
--------------------------------------------------------------------------------
Række 13:  o      o   [NODE_PROT]--[R7: 100R 1W]--->[Q2 Drain]      o      o
Række 14:  o      o    .    .    .   [Pin D6]------>[Q2 Gate] + [R8: 10k->GND]
Række 15:  o      o    .    .    .   [GND]--------->[Q2 Source]     o      o
          (Q2 = 2N7000 N-MOSFET på Række 13-15)
--------------------------------------------------------------------------------
Række 16:  o      o   [NODE_PROT]--[D1: 1N5408 Katode]   [D1 Anode]-->[GND]
Række 17:  o      o   [NODE_PROT]--[D2: 1N5408 Anode]    [D2 Katode]->[GND]
Række 18:  o      o   [NODE_PROT]--[PTC Sikring]-------->[PROBE (+)]
Række 19:  o      o   [GND]----------------------------->[PROBE (-)]
--------------------------------------------------------------------------------
Række 20:  o      o   [SW1 Zero-knap: Ben 1->Pin D4 | Ben 2->GND]
Række 21:  o      o   [BZ1 Buzzer:    (+) ->Pin D5 | (-)  ->GND]
Række 22:  o      o   [VIN]---[R10: 10k]--->[Pin A1]---[R11: 10k]--->[GND]
================================================================================
```
## Note: • 400V Protoboard: D1/D2 = 1N5408, PTC = TRF600-150 | 100V PCB: D1/D2 = 1N4005, PTC = RXEF005/MF-R050".


### 4.3 Komplet Forbindelses- og Netliste

| Netnavn / Funktion | Komponent 1 (Ben) | Komponent 2 (Ben) | Komponent 3 / Arduino Pin |
| :--- | :--- | :--- | :--- |
| **`+5V` (Forsyning)** | `R1` (Ben 1), `Q1` (Emitter) | `U1` (Ben 8), `C_dec` (Ben 1) | `OLED` (`VCC`), Arduino `+5V` |
| **`GND` (Fælles stel)** | `D1` (Katode), `D2` (Anode), `Q2` (Source) | `R4` (Ben 1), `R8` (Ben 2), `R11` (Ben 2), `C1` (Ben 2), `C_dec` (Ben 2), `U1` (Ben 4) | `SW1` (Ben 2), `BZ1` (`-`), `OLED` (`GND`), 9V Batteri (`-`), Arduino `GND` |
| **`VIN` (Batteri +)** | 9V Batteri (`+`) via `SW2` | `R10` (Ben 1) | Arduino `VIN` |
| **`Net_Pulse_Ctrl`** | `R2` (Ben 1) | - | Arduino `D2` (`PD2`) |
| **`Net_Q1_Base`** | `Q1` (Basis) | `R1` (Ben 2), `R2` (Ben 2) | - |
| **`Net_Q1_Coll`** | `Q1` (Collector) | `R3` (Ben 1) | - |
| **`Net_R3_D4`** | `R3` (Ben 2) | `D4` (Anode) | - |
| **`Node_Beskyttelse`** | `D4` (Katode), `D1` (Anode), `D2` (Katode) | `PTC` (Ben 1), `R7` (Ben 1), `R9` (Ben 1) | - |
| **`Probe_Pos`** | `PTC` (Ben 2) | Testterminal `Probe (+)` | - |
| **`Net_Q2_Drain`** | `R7` (Ben 2) | `Q2` (Drain) | - |
| **`Net_Q2_Gate`** | `Q2` (Gate) | `R8` (Ben 1) | Arduino `D6` (`PD6`) |
| **`Net_OpAmp_InP`** | `R9` (Ben 2) | `U1` (Ben 3, `+IN A`) | - |
| **`Net_OpAmp_InN`** | `R4` (Ben 2), `R5` (Ben 1) | `U1` (Ben 2, `-IN A`) | - |
| **`Net_OpAmp_Out`** | `R5` (Ben 2), `D3` (Anode) | `U1` (Ben 1, `OUT A`) | - |
| **`Node_SH`** | `D3` (Katode), `C1` (Ben 1) | `R6` (Ben 1) | Arduino `A0` (`PC0`) |
| **`Net_SH_Disch`** | `R6` (Ben 2) | - | Arduino `D3` (`PD3`) |
| **`Net_Batt_Sense`** | `R10` (Ben 2), `R11` (Ben 1) | - | Arduino `A1` (`PC1`) |
| **`Net_Zero_Btn`** | `SW1` (Ben 1) | - | Arduino `D4` (`PD4`) |
| **`Net_Buzzer`** | `BZ1` (`+`) | - | Arduino `D5` (`PD5`) |
| **`Net_I2C_SDA`** | `OLED` (`SDA`) | - | Arduino `A4` (`PC4`) |
| **`Net_I2C_SCL`** | `OLED` (`SCL`) | - | Arduino `A5` (`PC5`) |

### 4.4 Komplet Stykliste (BOM)

| Pos. | Antal | Reference | Værdi / Typebetegnelse | Tekniske Specifikationer |
| :--- | :--- | :--- | :--- | :--- |
| 1 | 1 stk. | `MCU` | Arduino Uno R3 | ATmega328P @ 16 MHz, 5V logik |
| 2 | 1 stk. | `SHIELD` | Arduino Uno Proto-Shield | Standard prototype-shield med stackable headers |
| 3 | 1 stk. | `U1` | MCP6002-I/P | Dual CMOS Rail-to-Rail Op-Amp, DIP-8 hus |
| 4 | 1 stk. | `SOKKEL` | 8-bens IC-sokkel | DIP-8, 2,54 mm pitch (til `U1`) |
| 5 | 1 stk. | `Q1` | BC557B | PNP bipolar transistor, 45 V / 100 mA, TO-92 hus |
| 6 | 1 stk. | `Q2` | 2N7000 | N-kanal Enhancement MOSFET, 60 V / 200 mA, TO-92 hus |
| 7 | 2 stk. | `D1, D2` | 1N5408 | Ensretterdiode, 1000 V / 3,0 A, DO-201AD hus 
• 100 V PCB: 1N4005 (600 V / 1,0 A, DO-41 hus)
• 400 V Protoboard: 1N5408 (1000 V / 3,0 A, DO-201AD hus)| 
| 8 | 1 stk. | `D3` | 1N4148 | Hurtig koblingsdiode, 100 V / 200 mA, t_rr <= 4 ns, DO-35 hus |
| 9 | 1 stk. | `D4` | 1N4007 | Ensretterdiode, 1000 V / 1,0 A, DO-41 hus |
| 10 | 5 stk. | `R1, R2, R4, R6, R9` | 1,00 kOhm | 1/4 W (0,25 W), +/- 1 % tolerance, metalfilm |
| 11 | 1 stk. | `R3` | 82,0 Ohm | 1/4 W eller 1/2 W, +/- 1 % tolerance, metalfilm |
| 12 | 1 stk. | `R5` | 20,0 kOhm | 1/4 W (0,25 W), +/- 1 % tolerance, metalfilm |
| 13 | 1 stk. | `R7` | 100 Ohm | **1,0 W** effektmodstand, +/- 5 % tolerance (ikke-induktiv/metaloxid) |
| 14 | 3 stk. | `R8, R10, R11` | 10,0 kOhm | 1/4 W (0,25 W), +/- 1 % tolerance, metalfilm |
| 15 | 1 stk. | `PTC` | • Littelfuse TRF600-150 (600 V telecom-PTC, 150 mA holdestrøm, 6–10 Ω, radial THT 5,0 mm pitch)|
| 16 | 1 stk. | `C1` | 10 nF (103) | Lavtabs keramisk (C0G/NP0) eller polyester/film (evt. 2,2-4,7 nF ved lav ADC-gain) |
| 17 | 1 stk. | `C_dec` | 100 nF (104) | Keramisk X7R afkoblingskondensator, 50 V |
| 18 | 1 stk. | `OLED` | 0,96" I2C OLED-modul | 128 x 64 pixels, SSD1306 driver, I2C adresse `0x3C`, 3,3-5 V kompatibel |
| 19 | 1 stk. | `BZ1` | 5 V Piezo Buzzer | Passiv elektromagnetisk/piezo transducer (uden indbygget oscillator) |
| 20 | 1 stk. | `SW1` | Taktil trykknap | 6 x 6 mm PCB momentary push-button (SPST-NO) |
| 21 | 1 stk. | `SW2` | Tænd/sluk-kontakt | Mini skyde- eller vippekontakt (SPDT / SPST ON-OFF) |
| 22 | 1 stk. | `BAT` | 9 V Batteri + Snap-clip | 9 V blokbatteri samt batteri-clip med rød/sort tilledning |
| 23 | 1 sæt | `PROBER` | Terminaler + måleledninger | 2-polet skrueterminal (5,08 mm) + korte, kraftige måleledninger med krokodillenæb/Kelvin-clips |
| 24 | 1 stk. | `R_CAL` | 4,70 Ohm referencemodstand | 1/4 W, +/- 1 % metalfilm (må *ikke* være trådviklet pga. selvinduktion) |

---

## 5. Idriftsættelse, Kalibrering og Verifikation (VER)

### 5.1 USB-Modifikation (Før tilslutning til PC)

Inden Arduino Uno forbindes til en PC for upload af den færdigudviklede firmware, skal +5 V-lederen i USB-forbindelsen blokeres på én af følgende tre måder:

1. **Isoleringstape i USB-A stik:** Placer en smal strimmel Kapton- eller isoleringstape over ben 1 (+5 V, yderste ben til højre når plasttungen i USB-A stikket vender nedad), mens de to midterste databen (`D+`, `D-`) og det venstre yderben (`GND`) holdes frie.
2. **Dedikeret "Data-only" kabel:** Skær et snit i USB-kablets yderkappe, klip **kun** den røde ledning (+5 V) over, og isoler enderne. Sort (`GND`), grøn (`D+`) og hvid (`D-`) forbliver forbundne.
3. **USB Power Blocker adapter:** Indsæt en kommerciel USB Power Blocker mellem PC og USB-kabel.

### 5.2 Kalibrerings- og Accepttest-sekvens

1. **HW-VER-001 (Strømisolation & Batterispænding):** Tilslut et nyt 9,0 V batteri, tænd `SW2`, og verificér med multimeter på `A1`, at spændingen er 4,50 V +/- 0,05 V, samt at OLED-displayet viser `BAT:9.0V`. Verificér ved gennemgangstest, at der er uendelig modstand mellem USB-A stik ben 1 (+5 V) og Arduino `+5V`.
2. **HW-VER-002 (Pulsbredde & Amplitude):** Med et oscilloskop tilsluttet over en 10 Ohm metalfilm-modstand mellem `Probe (+)` og `Probe (-)` skal der måles en rektangulær spændingspuls på ca. 450-500 mV (svarende til 45-50 mA) med en varighed på 3,50 us +/- 0,15 us efterfulgt af 0 V afladningsniveau.
3. **SW-VER-001 (Nulpunkts-kalibrering):** Efter 2 minutters opvarmning (så PTC-sikringen og halvlederne opnår termisk ligevægt) kortsluttes `Probe (+)` og `Probe (-)` direkte mod hinanden, og der gives et kort tryk (< 2,5 s) på `SW1`. OLED-displayet skal vise `0.00 R` uden flimmer, `Z:` skal stabilisere sig (typisk mellem 150 og 350 ADC-trin), og buzzeren skal afgive en 2800 Hz tone.
4. **SW-VER-002 (Skalerings- og EEPROM-kalibrering):** Hold `SW1` inde i >= 2,5 s til kalibreringsmenuen åbner (`SLIP KNAPPEN FOR KALIBRERING...`), tilslut en kendt 4,70 Ohm (+/- 1 %) metalfilm-modstand mellem proberne, og gem med et kort tryk på `SW1`. Sluk strømmen på `SW2` i 10 sekunder, tænd igen, og verificér, at opstartsbilledet viser den nyberegnede `Faktor:` samt at 4,70 Ohm modstanden udlæses som `4.70 R` +/- 0,10 Ohm.

---

## Bilag A: Komponent- og Erstatningsspecifikationer (Aktive Halvledere)

### A.1 BJT (Bipolar Junction Transistor): Q1 - BC557B

* **Type:** PNP bipolar transistor (45 V, 100 mA, TO-92 hus).
* **Funktion i kredsløbet:** Fungerer som en high-side strømswitch på +5 V-linjen, der genererer selve 3,50 us målepulsen på ca. 50 mA.
* **Pinout (TO-92, set på den flade side):** `1: Collector` | `2: Base` | `3: Emitter` (Matcher netlisten i KiCad-filen, hvor ben 3 er på +5V, ben 2 er på basismodstandene og ben 1 går til `R3`).
* **Direkte 1:1 erstatninger (samme C-B-E pinout i TO-92):**
  * **BC556B / BC558B:** Identisk transistorfamilie (kun spændingsgrænsen varierer: 65 V / 30 V, begge rigeligt til 5 V).
  * **BC327-25 / BC327-40:** Kraftigere PNP-transistor (800 mA) med nøjagtig samme pinout og lavere mætningsspænding (`V_CE(sat)`), hvilket er en fordel ved 50 mA pulser.
  * *(Bemærk: Amerikanske typer som 2N3906 eller 2N2907 virker elektrisk fint, men har omvendt pinout (E-B-C) og skal derfor vendes 180 grader ved montering).*

### A.2 MOSFET: Q2 - 2N7000

* **Type:** N-kanal Enhancement MOSFET (60 V, 200 mA, TO-92 hus).
* **Funktion i kredsløbet:** Fungerer som en aktiv afladnings-switch, der kortslutter måleobjektet (DUT) gennem effektmodstanden `R7` (100 Ohm) i 1,0 ms før hver målepuls for at fjerne restladning.
* **Pinout (TO-92, set på den flade side):** `1: Source` | `2: Gate` | `3: Drain` (Matcher netlisten i KiCad-filen, hvor ben 1 er på `GND`, ben 2 går til `D6` og ben 3 går til `R7`).
* **Direkte 1:1 erstatninger (samme S-G-D pinout i TO-92):**
  * **BS170:** Næsten identisk småsignal N-MOSFET (60 V, 500 mA) med præcis samme pinout (S-G-D) og lav gate-tærskelspænding (`V_GS(th)`), så den åbner fuldt ud ved 5 V fra Arduinoen.
  * **2N7002:** SMD-udgaven (SOT-23), hvis der senere designes et printkort til overflademontering.
  * *(Vigtigt ved erstatning: Der må ikke anvendes en standard højstrøms-MOSFET som f.eks. IRF540, da dens gate-tærskelspænding er for høj til at åbne ordentligt ved 5 V logikniveau).*

---

## Bilag B: Sporbarhedsmatrix for Softwarekrav og Implementering

| Krav-ID | Område | Specifikation | Implementering |
| :--- | :--- | :--- | :--- |
| **SW-HAL-001** | Platform | ATmega328P @ 16,000 MHz med `Wire.h`, `EEPROM.h`, `Adafruit_GFX.h` og `Adafruit_SSD1306.h` | Standard C++11 Arduino sketch uden eksterne afhængigheder; fuld AVR-kompileringsgaranti. |
| **SW-HAL-002** | Pin-mapping | `D2` (`PD2`) Puls, `D3` (`PD3`) S&H, `D4` `SW1`, `D5` `BZ1`, `D6` (`PD6`) DUT-aflad, `A0` S&H, `A1` Batt, `A4`/`A5` I2C | Alle 8 fysiske signalben allokeret 1:1 som konstanter og direkte port-bitmasker. |
| **SW-HAL-003** | Sikker boot | `PD2` `HIGH` før `DDRD=OUTPUT`; `PD3` `LOW+OUTPUT`; `PD6` `LOW+OUTPUT` via direkte `PORTD`/`DDRD` | `setup()` sætter `PORTD` før `DDRD`, så `Q1` (BC557B) aldrig kan give boot-glitch. |
| **SW-TIM-001** | Afladning | `PD6` `HIGH` og `PD3` `OUTPUT LOW` fastholdes i 1000 us (1,0 ms) før hver målepuls | `measureSinglePulseAdc()` aktiverer både `Q2` (2N7000) og `R6`-afladning i præcis 1000 us. |
| **SW-TIM-002** | Settling | `PD6` `LOW`, `PD3` skiftes til `INPUT` (Hi-Z), 10 us hviletid før strømpulsen | `DDRD &= ~(1<<PD3)` + `PORTD &= ~(1<<PD3)` + `delayMicroseconds(10)`. |
| **SW-TIM-003** | 3,50 us puls | `noInterrupts()`, `PD2` `LOW`, 56x inline `NOP` = 3,50 us @ 16 MHz, `PD2` `HIGH`, `interrupts()` | `7 * AVR_NOP_8()` = 56 deterministiske clock-cyklusser (`56 * 62,5 ns = 3,50 us`). |
| **SW-TIM-004** | ADC | Umiddelbar 10-bit `analogRead(A0)` efter `interrupts()` | Returnerer heltal `[0..1023]` direkte fra spidsspændingen på `C1` (10 nF). |
| **SW-DSP-001** | Trimmed Mean | `measureFilteredAdc(32/64/24)`, sortering, 25 % trim i hver ende, snit af midterste 50 % | Insertion Sort på fast 64-elements stack-buffer (ingen heap), 32-bit sum. |
| **SW-DSP-002** | Skalering | `netAdc = max(0, rawAdc - zeroOffset)`, `instantEsr = netAdc * ohmsPerStep` | Fjernelse af PTC (~ 1,8 Ohm) og probe-offset samt lineær Ohm/trin skalering. |
| **SW-DSP-003** | EMA-filter | alpha = 0,35; bypass ved `rawAdc > 950`, `firstReading == true` eller `|delta| > 2,0 Ohm` | Glat udlæsning uden træghed ved pludselig kontakt med ny komponent. |
| **SW-DSP-004** | Dødbånd | `ZERO_DEADBAND = 0,015` Ohm låses til 0,00 Ohm før visning og lyd | Eliminerer flimmer mellem `0.00 R` og `0.01 R` ved kortsluttede prober. |
| **SW-DSP-005** | Batteri A1 | `battVolts = (analogRead(A1) * 5.0 / 1023.0) * 2.0` | Kompenserer 10 kOhm / 10 kOhm spændingsdeler og opdager dropout (< 6,8 V) og USB (< 2,0 V). |
| **SW-CAL-001..005** | SW1 & EEPROM | < 2,5 s = Zero (64 samples); >= 2,5 s = 4,70 Ohm kalibrering; magic `0x42` @ `0`, `float` @ `4` (default `0.045`) | Fuld validering (`calNet > 10.0`), `EEPROM.update`/`put` i `.ino` og lokal JSON-fil i Python. |
| **SW-UI-001..003** | OLED & Buzzer | Boot-billede 1000 ms, 128 x 64 layout (ren ASCII), 100 ms takt, 2800/1800/800 Hz (40 ms) | 1:1 gengivelse i både SSD1306-firmware, PySide6 `QPainter` og browser-tvillingen. |


## Bilag C: BOM

====================================================================================================
  KOMPLET STYKLISTE (BOM) - ARDUINO UNO / AVR PULS-ESR METER (REV 3.0)
  Dokument-ID: SPEC-ESR-AVR-001 | Montering: 100% THT / DIL (2,54 mm raster)
====================================================================================================
POS | ANT | REFERENCE        | VÆRDI / TYPE         | TEKNISKE SPECIFIKATIONER & FOOTPRINT
----+-----+------------------+----------------------+-----------------------------------------------
 1  |  1  | MCU              | Arduino Uno R3       | ATmega328P @ 16 MHz, 5V logik
 2  |  1  | SHIELD           | Uno Proto-Shield     | Standard prototype-shield m. stackable headers
 3  |  1  | U1               | MCP6002-I/P          | Dual CMOS Rail-to-Rail Op-Amp, DIP-8
 4  |  1  | SOKKEL (til U1)  | 8-bens IC-sokkel     | DIP-8, 2,54 mm pitch (W7.62mm_Socket)
 5  |  1  | Q1               | BC557B               | PNP BJT, 45V/100mA, TO-92 (Pin: 1=C, 2=B, 3=E)
 6  |  1  | Q2               | 2N7000               | N-MOSFET, 60V/200mA, TO-92 (Pin: 1=S, 2=G, 3=D)
 7  |  2  | D1, D2           | 1N5408 (400V)        | 1000V/3A DO-201AD (100V PCB: 1N4005 600V/1A)
 8  |  1  | D3               | 1N4148               | Hurtig koblingsdiode, 100V/200mA, <=4ns, DO-35
 9  |  1  | D4               | 1N4007               | Tilbageløbsdiode, 1000V/1A, DO-41
10  |  5  | R1,R2,R4,R6,R9   | 1,00 kOhm            | 1/4 W, +/- 1% metalfilm, aksial DIN0207
11  |  1  | R3               | 82,0 Ohm             | 1/4 W el. 1/2 W, +/- 1% metalfilm, aksial
12  |  1  | R5               | 20,0 kOhm            | 1/4 W, +/- 1% metalfilm, aksial DIN0207
13  |  1  | R7               | 100 Ohm              | 1,0 W effektmodstand, +/- 5% metaloxid DIN0414
14  |  3  | R8, R10, R11     | 10,0 kOhm            | 1/4 W, +/- 1% metalfilm, aksial DIN0207
15  |  1  | F1 (PTC)         | TRF600-150 / RXEF005 | 400V: TRF600-150 (150mA) | 100V: RXEF005 (50mA)
16  |  1  | C1               | 10 nF (103)          | Lavtabs keramisk C0G/NP0 el. film (evt. 2.2-4.7nF)
17  |  1  | C_dec            | 100 nF (104)         | Keramisk X7R afkobling, 50V, RM 5,0 mm
18  |  1  | J_OLED (OLED)    | 0,96" I2C OLED       | 128x64 px, SSD1306, adr. 0x3C (VCC-GND-SDA-SCL)
19  |  1  | BZ1              | 5 V Piezo Buzzer     | Passiv transducer u. oscillator (12x9.5mm RM7.6)
20  |  1  | SW1              | Taktil trykknap      | 6x6 mm PCB momentary push-button (SPST-NO)
21  |  1  | SW2              | Tænd/sluk-kontakt    | Mini skyde-/vippekontakt SPST/SPDT ON-OFF
22  |  1  | J_BAT (BAT)      | 9 V Batteri + Clip   | 9 V blokbatteri + snap-clip m. rød/sort ledning
23  |  1  | J_DUT (PROBER)   | Klemme + Prober      | 2-polet skrueterminal 5,08mm + Kelvin/krokodille
24  |  1  | R_CAL            | 4,70 Ohm (Ekstern)   | 1/4 W, +/- 1% metalfilm (ikke trådviklet!)
----+-----+------------------+----------------------+-----------------------------------------------
  SUPPLERENDE STIFTLISTER TIL PCB / SHIELD-OPBYGNING (JF. KICAD-DIAGRAM & NETLISTE):
  - 2 stk. 1x8 Stackable PinHeader 2,54 mm (J_POWER, J_DIG_LOW)
  - 1 stk. 1x10 Stackable PinHeader 2,54 mm (J_DIG_HIGH)
  - 1 stk. 1x6 Stackable PinHeader 2,54 mm (J_ANALOG)
  - 1 stk. 1x4 PinHeader 2,54 mm (J_OLED) + 2 stk. 1x2 PinHeader 2,54 mm (J_BAT, SW2)
  - 1 stk. USB-A til USB-B kabel (med afbrudt/isoleret +5V rød leder til galvanisk isolation)
====================================================================================================
```[cite: 1, 2, 3]