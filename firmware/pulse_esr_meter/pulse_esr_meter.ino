/**
 * ============================================================================
 * @file    pulse_esr_meter.ino
 * @brief   Arduino Uno / ATmega328P Puls-ESR Meter Firmware (Bob Parker Klon)
 * @version Revision 3.0 (SPEC-ESR-AVR-001 — 100 % kravsporbar implementering)
 * @target  Arduino Uno R3 (ATmega328P @ 16,000 MHz, 5,0 V logik / AVCC)
 *
 * ============================================================================
 * ARKITEKTUR- OG DESIGNGENNEMGANG ("FORSTAA ALT")
 * ============================================================================
 *
 * 1. FYSISK MAALEPRINCIP (3,50 us PULS-METODEN):
 *    En reel elektrolytkondensator opfoerer sig elektrisk som en ideel
 *    kapacitans C i serie med en oenskvaerdig lav, men fysisk uundgaaelig
 *    modstand kaldet ESR (Equivalent Series Resistance). Naar vi sender en
 *    kort, konstant stroempuls I_puls (~50 mA) gennem maaleobjektet (DUT) i
 *    tidsrummet delta_t = 3,50 us, er spaendingen over DUT ved pulsens slut:
 *
 *        V_DUT(3,50 us) = I_puls * ESR + (I_puls * 3,50 us) / C
 *
 *    For en typisk elektrolyt paa 100 uF bidrager selve opladningen kun med
 *    (50 mA * 3,50 us) / 100 uF = 1,75 mV (~0,035 Ohm). Derfor isolerer den
 *    ultrakorte 3,50 us puls kondensatorens rene ESR, samtidig med at
 *    probespaendingen for sunde kondensatorer forbliver under ~150 mV, saa
 *    omkringliggende silicium-halvledere paa et printkort (V_f ~ 600 mV)
 *    ikke aabner ved "in-circuit" fejlsoegning.
 *
 * 2. SAMSPIL MELLEM ANALOG HARDWARE-KAEDE OG FIRMWARE:
 *    - Q1 (BC557B PNP) + R1/R2 (1k) + R3 (82 Ohm) + D4 (1N4007):
 *      High-side stroempulsgenerator styret aktiv-LAV fra PD2 (D2). Naar PD2
 *      traekkes LAV, aabner Q1 og sender ~50 mA fra +5V gennem R3 og D4 til
 *      Node_Beskyttelse. D4 spaerrer mod tilbageloeb fra opladede kondensatorer.
 *    - D1, D2 (1N5408, 3A/1000V antiparallel) + PTC (50-100 mA Polyswitch):
 *      Klipper hoejspaendingstransienter i Node_Beskyttelse til ca. +/-0,8 V
 *      og begraenser fejlstroem. PTC-sikringens indre modstand (~1,8 Ohm)
 *      indgaar i den raa maaling og fjernes matematisk via zeroOffset.
 *    - Q2 (2N7000 N-MOSFET) + R7 (100 Ohm / 1 W) + R8 (10k pull-down):
 *      Aktiv afladning styret fra PD6 (D6). Aabnes i 1000 us foer hver eneste
 *      maaling, saa restladning i DUT draenes sikkert til GND.
 *    - R9 (1k) + U1 (MCP6002 Rail-to-Rail Op-Amp, Gain = 1 + 20k/1k = 21x):
 *      Forstaerker den lille ESR-spaending i Node_Beskyttelse uden at blive
 *      begranset taet paa 0 V (modsat en gammel LM358).
 *    - D3 (1N4148) + C1 (10 nF) + R6 (1k til PD3):
 *      Analog peak-detektor / Sample & Hold. Da ATmega328P's 10-bit ADC bruger
 *      ca. 100 us paa en konvertering, oplades C1 under den 3,50 us lange puls
 *      og fastholder spidsspaendingen paa A0 efter pulsens ophoer. Efter
 *      ADC-aflaesning skiftes PD3 fra hoejimpedant INPUT til OUTPUT LOW for at
 *      aflade C1 gennem R6 inden naeste puls.
 *
 * 3. HVORFOR DIREKTE PORTD/DDRD-REGISTRE, noInterrupts() OG 56x NOP?
 *    - Arduinos digitalWrite() bruger typisk 3,5-5,0 us i software-overhead
 *      (pin-opslag i PROGMEM-tabeller og timer-deaktivering). Det er laengere
 *      end hele den oenskede 3,50 us puls! Direkte bitmanipulation paa PORTD
 *      og DDRD kompileres derimod til enkelte AVR SBI/CBI-instruktioner paa
 *      blot 2 clock-cyklusser (125 ns) (SW-HAL-003, SW-TIM-003).
 *    - delayMicroseconds() bruger loekke-overhead og kan ikke levere praecis
 *      sub-mikrosekund oploesning uden jitter. 56 inline assembler NOP-
 *      instruktioner ved exakt 16,000 MHz (62,5 ns pr. cyklus) giver exakt
 *      56 * 62,5 ns = 3,50 us pulsbredde, helt deterministisk (SW-TIM-003).
 *    - noInterrupts() blokerer Timer0's 1 ms millis()-afbrydelse under selve
 *      pulsen. Hvis en ISR (Interrupt Service Routine) ramte midt i pulsen,
 *      ville pulsbredden blive forlaenget med 4-7 us og oedelaegge ESR-skalaen.
 *
 * 4. HVORFOR 3-TRINS DSP-KAEDE (TRIMMED MEAN + EMA + DOEDBAAND)?
 *    - Trin 1 (Trimmed Mean, SW-DSP-001): Ved opsamling af 32/64/24 pulser,
 *      sortering og bortkastning af de 25 % laveste og 25 % hoejeste maalinger
 *      elimineres tilfaeldige kontaktprel-udfald og elektromagnetiske spikes
 *      fuldstaendigt, foer gennemsnittet beregnes.
 *    - Trin 2 (EMA med alpha = 0,35 og spring-bypass, SW-DSP-003): Daemper
 *      reststoej paa sidste decimal, mens bypass ved aendring > 2,0 Ohm sikrer
 *      oejeblikkelig respons, naar proberne saettes paa en komponent.
 *    - Trin 3 (Doedbaand ved 0,015 Ohm, SW-DSP-004): Forhindrer irriterende
 *      flimmer mellem 0,00 R og 0,01 R ved kortsluttede prober.
 *
 * 5. KRAVSPORBARHED (SPEC-ESR-AVR-001):
 *    SW-HAL-001..003 | SW-TIM-001..004 | SW-DSP-001..005 |
 *    SW-CAL-001..005 | SW-UI-001..003
 * ============================================================================
 */

#include <Wire.h>              // Hardware I2C-kommunikation paa A4 (SDA) og A5 (SCL) til OLED (SW-HAL-001)
#include <EEPROM.h>            // Ikke-flygtig lagring af skaleringsfaktor i ATmega328P EEPROM (SW-HAL-001)
#include <Adafruit_GFX.h>      // Grafisk tegnebibliotek med standard 5x7 ASCII-font (SW-HAL-001)
#include <Adafruit_SSD1306.h>  // Displaydriver til 128x64 monokromt SSD1306 OLED-display (SW-HAL-001)
#include <math.h>              // Giver fabsf() og isnan() til sikker floating-point haandtering

// ============================================================================
// HARDWARE- OG PIN-KONSTANTER (SW-HAL-002)
// ============================================================================
static const uint8_t PIN_PULSE_OUT     = 2;   // Digital D2 (PD2): Aktiv-LAV styring af PNP-transistor Q1 (BC557B)
static const uint8_t PIN_SH_DISCHARGE  = 3;   // Digital D3 (PD3): Tri-state afladning af S&H kondensator C1 via R6
static const uint8_t PIN_SW1_BUTTON    = 4;   // Digital D4 (PD4): Taktil knap SW1 (INPUT_PULLUP, aktiv LAV ved tryk)
static const uint8_t PIN_BUZZER_OUT    = 5;   // Digital D5 (PD5): Passiv 5 V piezo-buzzer BZ1 (400 Hz - 3000 Hz)
static const uint8_t PIN_DUT_DISCHARGE = 6;   // Digital D6 (PD6): Aktiv-HOEJ styring af afladnings-MOSFET Q2 (2N7000)
static const uint8_t PIN_ADC_SH        = A0;  // Analog A0 (PC0): 10-bit ADC-aflaesning af spidsspaending paa Node_SH
static const uint8_t PIN_ADC_BATTERY   = A1;  // Analog A1 (PC1): 10-bit ADC-aflaesning af 1:2 batterispaendingsdeler

// ============================================================================
// OLED-DISPLAY KONFIGURATION (HW-UI-001, SW-UI-001, SW-UI-002)
// ============================================================================
static const uint8_t SCREEN_WIDTH      = 128;  // Vandret pixeloploesning paa 0,96" SSD1306 OLED
static const uint8_t SCREEN_HEIGHT     = 64;   // Lodret pixeloploesning paa 0,96" SSD1306 OLED
static const int8_t  OLED_RESET_PIN    = -1;   // Ingen separat hardware reset-pin (deler MCU-reset)
static const uint8_t OLED_I2C_ADDRESS  = 0x3C; // Standard 7-bit I2C-adresse for 0,96" SSD1306 moduler

// ============================================================================
// DSP-, TIMING- OG KALIBRERINGSKONSTANTER (SW-TIM, SW-DSP, SW-CAL, SW-UI)
// ============================================================================
static const uint16_t DISCHARGE_TIME_US    = 1000;   // 1000 us (1,0 ms) samtidig afladning af DUT og C1 (SW-TIM-001)
static const uint16_t SETTLING_TIME_US     = 10;     // 10 us hviletid efter Q2 lukkes foer maaling (SW-TIM-002)

static const uint8_t  MAX_SAMPLES          = 64;     // Maksimal bufferstoerrelse i SRAM til Trimmed Mean (SW-DSP-001)
static const uint8_t  SAMPLES_NORMAL       = 32;     // Antal pulser pr. normal maaleudlaesning (SW-DSP-001)
static const uint8_t  SAMPLES_CALIBRATION  = 64;     // Antal pulser ved zero- og EEPROM-kalibrering (SW-DSP-001)
static const uint8_t  SAMPLES_MENU_LIVE    = 24;     // Antal pulser ved live Netto-ADC i kalibreringsmenu (SW-CAL-003)

static const float    EMA_ALPHA            = 0.35f;  // Udglatningsfaktor alpha = 0,35 i EMA-filter (SW-DSP-003)
static const float    EMA_BYPASS_JUMP_OHMS = 2.0f;   // Spring > 2,0 Ohm omgaar EMA for hurtig respons (SW-DSP-003)
static const float    ZERO_DEADBAND        = 0.015f; // Vaerdier under 0,015 Ohm laases til 0,00 R (SW-DSP-004)
static const float    OPEN_CIRCUIT_ADC     = 950.0f; // Raa ADC > 950 indikerer aabne prober / OL (>40 R) (SW-UI-002)

static const float    ADC_REF_VOLTS        = 5.0f;   // Nominel 5,0 V analog reference fra NCP1117 regulator (HW-PWR-003)
static const float    ADC_MAX_COUNTS       = 1023.0f;// Hoejeste heltal fra ATmega328P 10-bit ADC (2^10 - 1) (SW-DSP-005)
static const float    BATT_DIVIDER_RATIO   = 2.0f;   // 10k/10k deler halverer VIN, saa vi ganger med 2,0 (HW-PWR-004)
static const float    BATT_USB_THRESHOLD   = 2.0f;   // Under 2,0 V paa VIN indikerer drift uden batteri / USB (SW-UI-002)
static const float    BATT_LOW_THRESHOLD   = 6.8f;   // Under 6,8 V advares bruger foer 5V regulator dropout (SW-UI-002)

static const int      EEPROM_ADDR_MAGIC    = 0;      // EEPROM-adresse 0 holder kontrol-byte (SW-CAL-004, SW-CAL-005)
static const int      EEPROM_ADDR_FACTOR   = 4;      // EEPROM-adresse 4 holder 4-byte float ohmsPerStep (SW-CAL-004)
static const uint8_t  EEPROM_MAGIC_BYTE    = 0x42;   // Signatur-byte der bekraefter gyldige EEPROM-data (SW-CAL-005)
static const float    DEFAULT_OHMS_PER_STEP= 0.045f; // Standard skaleringsfaktor foer foerste kalibrering (SW-CAL-005)
static const float    CAL_RESISTOR_OHMS    = 4.70f;  // Praecisions-referencemodstand (4,70 Ohm +/-1 %) (SW-CAL-003)
static const float    CAL_MIN_NET_ADC      = 10.0f;  // Mindste tilladte Netto-ADC for gyldig kalibrering (SW-CAL-004)

static const uint32_t LONG_PRESS_MS        = 2500UL; // 2500 ms holdetid paa SW1 aabner kalibreringsmenu (SW-CAL-001)
static const uint32_t UI_REFRESH_MS        = 100UL;  // Hovedskaerm opdateres hvert ~100 ms (SW-UI-002)

// ============================================================================
// INLINE ASSEMBLER MAKROER TIL EKSAKT 56 CLOCK-CYKLUSSER = 3,50 us (SW-TIM-003)
// ============================================================================
// En enkelt NOP-instruktion paa ATmega328P bruger noejagtigt 1 clock-cyklus
// (1 / 16.000.000 Hz = 62,5 ns). Ved at udrulle 8 NOP'er pr. makro og kalde
// den 7 gange (7 * 8 = 56 NOP'er) undgaar vi helt loekke-instruktioner (DEC/BRNE),
// som ellers ville variere cyklusantallet og skabe compiler-afhaengig timing.
#define AVR_NOP_1() __asm__ __volatile__ ("nop\n\t") // Bruger praecis 1 clock-cyklus = 62,5 ns ved 16 MHz
#define AVR_NOP_8() do { \
  AVR_NOP_1(); AVR_NOP_1(); AVR_NOP_1(); AVR_NOP_1(); \
  AVR_NOP_1(); AVR_NOP_1(); AVR_NOP_1(); AVR_NOP_1(); \
} while (0) // Udrullet blok af 8 deterministiske NOP-instruktioner = 500,0 ns

// ============================================================================
// GLOBALE OBJEKTER OG TILSTANDSVARIABLE
// ============================================================================
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET_PIN); // Opretter SSD1306 display-instans paa I2C

static float    zeroOffset      = 0.0f;                  // Raa ADC-nulpunkt (PTC + prober + diode) fratrukket i DSP (SW-DSP-002)
static float    ohmsPerStep     = DEFAULT_OHMS_PER_STEP; // Lineaer kalibreringsfaktor i Ohm pr. ADC-trin (SW-CAL-005)
static float    filteredEsr     = 0.0f;                  // Udglattet EMA-tilstand for ESR i Ohm (SW-DSP-003)
static bool     firstReading    = true;                  // Flag der omgaar EMA-historik ved opstart/nulstilling (SW-DSP-003)
static uint32_t lastUiUpdateMs  = 0UL;                   // Tidsstempel i ms for seneste OLED-opdatering (SW-UI-002)

// ============================================================================
// FUNKTIONSPROTOTYPER (Fremad-deklarationer for klar struktur i C++11)
// ============================================================================
int   measureSinglePulseAdc();                     // Udfoerer 1 komplet afladning + 3,50 us puls + ADC-aflaesning
float measureFilteredAdc(uint8_t samples);         // Opsamler 'samples' pulser og beregner 25%/25% Trimmed Mean
float readBatteryVoltage();                        // Aflaeser A1 og omregner til aktuel batterispaending i Volt
void  loadCalibrationFromEeprom();                 // Indlaeser ohmsPerStep fra EEPROM hvis magic-byte 0x42 er sat
void  performZeroCalibration();                    // Nulstiller zeroOffset med 64 samples og dobbelt lydkvittering
void  runCalibrationMenu();                        // Interaktiv EEPROM-skaleringskalibrering med 4,70 Ohm reference
void  handleButtonInput();                         // Maaler kort (<2,5 s) vs. langt (>=2,5 s) tryk paa SW1
void  updateBuzzerFeedback(float rawAdc, float esr); // Styrer piezo-buzzer BZ1 i 40 ms ud fra ESR-frekvensbaand
void  renderMainDisplay(float rawAdc, float displayEsr, float battVolts); // Tegner 128x64 hovedskaerm

// ============================================================================
// FUNKTION: measureSinglePulseAdc()
// ============================================================================
/**
 * @brief   Udfoerer én komplet maalesekvens: afladning, settling, 3,50 us
 *          stroempuls og 10-bit ADC-digitalisering af spidsspaendingen.
 *
 * @details HVAD:
 *          Aflader DUT og S&H-kondensatoren C1 i 1000 us, venter 10 us,
 *          udsender en noejagtig 3,50 us stroempuls (~50 mA) via Q1, og
 *          digitaliserer spidsspaendingen paa A0.
 *
 *          HVORFOR:
 *          1. En opladet kondensator eller restladning paa C1 ville give en
 *             falsk hoej spidsspaending. Derfor tvinger vi baade DUT (via Q2)
 *             og C1 (via PD3/R6) til 0 V i 1000 us foer hver puls (SW-TIM-001).
 *          2. De 10 us settling-tid garanterer, at N-MOSFET'en Q2 (2N7000) er
 *             helt spaerret, foer maale-stroempulsen starter (SW-TIM-002).
 *          3. Under selve 3,50 us pulsen slukkes alle interrupts, saa Timer0
 *             ikke kan forlaenge pulsen og aendre kondensatorens opladning
 *             delta_V_C = (I * dt) / C (SW-TIM-003).
 *
 *          HVORDAN:
 *          Anvender direkte PORTD- og DDRD-registermanipulation paa PD6, PD3
 *          og PD2 samt 7 x 8 = 56 inline assembler NOP'er. Returnerer et
 *          10-bit heltal [0..1023] fra analogRead(A0) (SW-TIM-004).
 *
 * @return  int  Raa 10-bit ADC-maaling [0..1023] fra Node_SH (pin A0).
 */
int measureSinglePulseAdc() {
  // --- TRIN 1: Aktiv afladning af DUT og Sample & Hold (SW-TIM-001) ---
  PORTD |=  (1 << PD6);              // Saet PD6 HOEJ -> aabner MOSFET Q2 (2N7000) og aflader DUT gennem R7 (100R 1W)
  PORTD &= ~(1 << PD3);              // Sikrer at PD3 udgangsniveau er LAV (0 V), foer benet goeres til udgang
  DDRD  |=  (1 << PD3);              // Skift PD3 til OUTPUT -> forbinder Node_SH til GND via R6 (1k) for at toemme C1
  delayMicroseconds(DISCHARGE_TIME_US); // Fasthold samtidig afladning af DUT og C1 i noejagtigt 1000 us (1,0 ms)

  // --- TRIN 2: Afladningsophoer og settling-tid (SW-TIM-002) ---
  PORTD &= ~(1 << PD6);              // Saet PD6 LAV -> slukker MOSFET Q2, saa DUT er isoleret fra afladningsvejen
  DDRD  &= ~(1 << PD3);              // Skift PD3 til INPUT -> goer benet hoejimpedant (Hi-Z), saa C1 frit kan oplades
  PORTD &= ~(1 << PD3);              // Deaktiverer eksplicit intern pull-up paa PD3, saa ingen laekstroem forstyrrer C1
  delayMicroseconds(SETTLING_TIME_US); // Vent 10 us, saa Q2's gate-kapacitans aflades via R8 og Q2 lukker fuldstaendigt

  // --- TRIN 3: Deterministisk 3,50 us stroempuls via inline AVR assembler (SW-TIM-003) ---
  noInterrupts();                    // Sluk globale interrupts (CLI) for at forhindre Timer0-jitter midt i pulsen
  PORTD &= ~(1 << PD2);              // Traek PD2 LAV -> aabner PNP-transistor Q1 (BC557B) og sender ~50 mA gennem DUT

  AVR_NOP_8();                       // Clock-cyklus  1.. 8 (0,50 us forloebet ved 16,000 MHz)
  AVR_NOP_8();                       // Clock-cyklus  9..16 (1,00 us forloebet ved 16,000 MHz)
  AVR_NOP_8();                       // Clock-cyklus 17..24 (1,50 us forloebet ved 16,000 MHz)
  AVR_NOP_8();                       // Clock-cyklus 25..32 (2,00 us forloebet ved 16,000 MHz)
  AVR_NOP_8();                       // Clock-cyklus 33..40 (2,50 us forloebet ved 16,000 MHz)
  AVR_NOP_8();                       // Clock-cyklus 41..48 (3,00 us forloebet ved 16,000 MHz)
  AVR_NOP_8();                       // Clock-cyklus 49..56 (3,50 us eksakt pulsbredde opnaaet)

  PORTD |=  (1 << PD2);              // Saet PD2 HOEJ -> spaerrer Q1 oejeblikkeligt; diode D3 fastholder spidsen paa C1
  interrupts();                      // Genaktiver globale interrupts (SEI), saa millis() og I2C virker normalt igen

  // --- TRIN 4: Digitalisering af fastholdt spidsspaending (SW-TIM-004) ---
  int adcValue = analogRead(PIN_ADC_SH); // Starter 10-bit SAR ADC-konvertering (~104 us) paa A0 og aflaeser C1's spids

  return adcValue;                   // Returner den raa 10-bit maalevaerdi [0..1023] til DSP-filteret
}

// ============================================================================
// FUNKTION: measureFilteredAdc()
// ============================================================================
/**
 * @brief   Opsamler en blok af pulser og anvender 25 % / 25 % Trimmed Mean
 *          outlier-filtrering for at fjerne transiente stoejspidser.
 *
 * @details HVAD:
 *          Indsamler 'samples' individuelle pulser (op til 64), sorterer dem
 *          i stigende raekkefoelge med Insertion Sort, kasserer den nederste
 *          fjerdedel og den oeverste fjerdedel, og beregner middelvaerdien af
 *          de midterste 50 %.
 *
 *          HVORFOR:
 *          Et simpelt aritmetisk gennemsnit forstyrres voldsomt, hvis blot én
 *          enkelt maaling rammes af kontaktprel paa proberne eller skiftestoej
 *          fra et omkringliggende kredsloeb. Trimmed Mean kombinerer medianens
 *          robusthed mod ekstreme outliers med gennemsnittets lave varians og
 *          hoejere effektive bit-oploesning (oversampling) (SW-DSP-001).
 *
 *          HVORDAN:
 *          Benytter en statisk stack-buffer paa 64 x 16-bit heltal (128 bytes
 *          SRAM, ingen heap-fragmentering). Tidskompleksitet O(N^2) i vaerste
 *          fald med N <= 64, hvilket tager < 0,4 ms paa 16 MHz AVR.
 *
 * @param   samples  Antal pulser der skal opsamles (typisk 24, 32 eller 64).
 * @return  float    Filtreret gennemsnitlig ADC-vaerdi af de midterste 50 %.
 */
float measureFilteredAdc(uint8_t samples) {
  if (samples < 4) {                 // Sikrer at mindst 4 maalinger tages, saa 25%-trim ikke giver 0 elementer
    samples = 4;                     // Tvinger nedre graense til 4 samples for sikker division
  }
  if (samples > MAX_SAMPLES) {       // Beskytter den faste SRAM-buffer mod buffer-overloeb
    samples = MAX_SAMPLES;           // Begraenser antal samples til maksimalt 64 (SW-DSP-001)
  }

  int readings[MAX_SAMPLES];         // Lokal stack-buffer (128 bytes) til opbevaring af raa ADC-maalinger

  for (uint8_t i = 0; i < samples; i++) { // Gennemloeber alle oenskede maalingscyklusser
    readings[i] = measureSinglePulseAdc(); // Udfoerer én komplet afladning + 3,50 us puls + ADC-aflaesning
  }

  // --- Insertion Sort i stigende raekkefoelge (SW-DSP-001) ---
  for (uint8_t i = 1; i < samples; i++) { // Starter fra element 1 og indsaetter i den allerede sorterede venstredel
    int key = readings[i];           // Gemmer vaerdien der skal placeres paa sin korrekte sorterede position
    int8_t j = (int8_t)i - 1;        // Indeks til sammenligning baglaens gennem den sorterede del-liste
    while (j >= 0 && readings[j] > key) { // Forskyd stoerre elementer én plads til hoejre
      readings[j + 1] = readings[j]; // Kopierer stoerre maaling ét trin op i arrayet
      j--;                           // Fortsaetter sammenligningen med det foregaaende element
    }
    readings[j + 1] = key;           // Placerer noeglevaerdien paa den korrekte sorterede plads
  }

  // --- 25 % bund-trim og 25 % top-trim (SW-DSP-001) ---
  uint8_t trimCount = samples / 4;   // Beregner antal elementer der bortkastes i hver ende (25 % af samples)
  uint8_t startIdx  = trimCount;     // Foerste indeks der indgaar i de midterste 50 %
  uint8_t endIdx    = samples - trimCount; // Eksklusivt slutindeks for de midterste 50 %
  uint32_t sum      = 0UL;           // 32-bit akkumulator der eliminerer risiko for 16-bit heltals-overloeb

  for (uint8_t i = startIdx; i < endIdx; i++) { // Summerer udelukkende de robuste midterste 50 % maalinger
    sum += (uint32_t)readings[i];    // Laegger hver godkendt 10-bit ADC-maaling til den samlede sum
  }

  uint8_t keptCount = endIdx - startIdx; // Antal bevarede maalinger i gennemsnittet (50 % af samples)
  return (float)sum / (float)keptCount;  // Returnerer det flydende kommatals-gennemsnit med sub-LSB oploesning
}

// ============================================================================
// FUNKTION: readBatteryVoltage()
// ============================================================================
/**
 * @brief   Maaler den aktuelle forsyningsspaending paa Arduino VIN via A1.
 *
 * @details HVAD:
 *          Aflaeser spændingsdeleren R10/R11 (10 kOhm / 10 kOhm) paa analog
 *          indgang A1 og omregner ADC-tallet til reel batterispaending i Volt.
 *
 *          HVORFOR:
 *          Arduino Unos lineære 5,0 V regulator (NCP1117) falder ud af
 *          regulering, naar VIN falder under ca. 6,5 V, hvilket faar baade
 *          pulsstroemmen og den analoge reference til at drive. Kontinuerlig
 *          overvaagning gør det muligt at advare brugeren ved < 6,8 V samt at
 *          detektere ren USB-drift ved < 2,0 V (HW-PWR-004, SW-DSP-005).
 *
 *          HVORDAN:
 *          Implementerer exakt formlen fra SW-DSP-005:
 *          battVolts = (analogRead(A1) * 5.0 / 1023.0) * 2.0.
 *
 * @return  float  Beregnet forsyningsspaending paa VIN i Volt (0,0 - 10,0 V).
 */
float readBatteryVoltage() {
  int rawBattAdc = analogRead(PIN_ADC_BATTERY); // Aflaeser den halverede batterispaending paa analog pin A1
  float battVolts = ((float)rawBattAdc * ADC_REF_VOLTS / ADC_MAX_COUNTS) * BATT_DIVIDER_RATIO; // Skalerer til VIN (SW-DSP-005)
  return battVolts;                             // Returnerer den beregnede forsyningsspaending i Volt
}

// ============================================================================
// FUNKTION: loadCalibrationFromEeprom()
// ============================================================================
/**
 * @brief   Indlaeser brugerens gemte skaleringsfaktor (ohmsPerStep) fra
 *          ATmega328P's ikke-flygtige EEPROM ved opstart.
 *
 * @details HVAD:
 *          Tjekker om magic-byten 0x42 ligger paa EEPROM-adresse 0. Hvis ja,
 *          indlaeses 4-byte float-vaerdien fra adresse 4; ellers anvendes
 *          fabriks-standardvaerdien 0,045 Ohm/ADC-trin.
 *
 *          HVORFOR:
 *          En fabriksny ATmega328P har alle EEPROM-celler sat til 0xFF, som
 *          fortolket som IEEE-754 float svarer til NaN (Not-a-Number). En
 *          signatur-byte (0x42) plus gyldighedstjek sikrer, at firmwaren altid
 *          starter op med en fornuftig kalibreringsfaktor (SW-CAL-005).
 *
 *          HVORDAN:
 *          Bruger EEPROM.read() paa adresse 0 og EEPROM.get() paa adresse 4.
 */
void loadCalibrationFromEeprom() {
  uint8_t magic = EEPROM.read(EEPROM_ADDR_MAGIC); // Aflaeser kontrol-byten fra ikke-flygtig EEPROM-adresse 0 (SW-CAL-005)

  if (magic == EEPROM_MAGIC_BYTE) {               // Kontrollerer om tidligere kalibrering er gemt korrekt (0x42)
    float storedFactor = DEFAULT_OHMS_PER_STEP;   // Midlertidig variabel til modtagelse af 4-byte IEEE-754 float
    EEPROM.get(EEPROM_ADDR_FACTOR, storedFactor); // Indlaeser den gemte skaleringsfaktor fra EEPROM-adresse 4

    if (!isnan(storedFactor) && storedFactor > 0.0005f && storedFactor < 2.0f) { // Validerer mod korrupt flash-data
      ohmsPerStep = storedFactor;                 // Aktiverer den validerede kalibreringsfaktor fra EEPROM
    } else {
      ohmsPerStep = DEFAULT_OHMS_PER_STEP;        // Falder tilbage til standard 0,045 ved ugyldig float-vaerdi
    }
  } else {
    ohmsPerStep = DEFAULT_OHMS_PER_STEP;          // Ingen magic-byte fundet -> bruger standard 0,045 (SW-CAL-005)
  }
}

// ============================================================================
// FUNKTION: performZeroCalibration()
// ============================================================================
/**
 * @brief   Udfoerer nulpunktskalibrering (Zeroing) ved kort tryk paa SW1.
 *
 * @details HVAD:
 *          Viser "NULSTIL..." paa OLED-skaermen, venter 150 ms til kontaktprel
 *          er faldet til ro, maaler 64 Trimmed-Mean samples som ny zeroOffset,
 *          nulstiller EMA-filteret og kvitterer med en dobbelt lydtone.
 *
 *          HVORFOR:
 *          PTC-sikringen (~1,8 Ohm), maaleledningerne, krokodillenaeb og
 *          temperaturdrift i dioden D3 skaber en fast grundmodstand (typisk
 *          150-250 ADC-trin). Ved at kortslutte proberne og trykke kort paa
 *          SW1 subtraheres hele dette kredsloebsoffset praecist (SW-CAL-002).
 *
 *          HVORDAN:
 *          Beregner zeroOffset = measureFilteredAdc(64), nulstiller
 *          filteredEsr/firstReading og afspiller 2500 Hz + 3000 Hz toner.
 */
void performZeroCalibration() {
  noTone(PIN_BUZZER_OUT);             // Slukker eventuel igangvaerende maaletone foer nulpunktsmaaling
  display.clearDisplay();             // Rydder hele 128x64 OLED-framebufferen
  display.setTextColor(SSD1306_WHITE);// Saetter tegnefarve til taendte pixels (monokrom hvid/blaa)
  display.setTextSize(2);             // Stoerrelse 2 (12x16 px pr. tegn) for tydelig brugerfeedback
  display.setCursor(4, 24);           // Centrerer statusbeskeden lodret paa skaermen
  display.println(F("NULSTIL..."));   // Viser paakraevet tekst under nulstilling (SW-CAL-002)
  display.display();                  // Overfoerer framebufferen til SSD1306 over I2C

  delay(150);                         // Afventer 150 ms saa mekanisk kontaktprel paa SW1 og prober falder til ro

  zeroOffset   = measureFilteredAdc(SAMPLES_CALIBRATION); // Maaler ny zeroOffset med 64 filtrerede pulser (SW-CAL-002)
  filteredEsr  = 0.0f;                // Nulstiller EMA-filterets historik til 0,00 Ohm (SW-CAL-002)
  firstReading = true;                // Tvinger naeste maaling til at omgaa EMA-traeghed (SW-DSP-003, SW-CAL-002)

  tone(PIN_BUZZER_OUT, 2500, 80);     // Foerste kvitteringstone: 2500 Hz i 80 ms (SW-CAL-002)
  delay(100);                         // Pause paa 100 ms mellem foerste og anden tone (SW-CAL-002)
  tone(PIN_BUZZER_OUT, 3000, 80);     // Anden kvitteringstone: 3000 Hz i 80 ms (SW-CAL-002)
  delay(80);                          // Lader anden tone spille faerdig foer hovedloopet overtager buzzeren
}

// ============================================================================
// FUNKTION: runCalibrationMenu()
// ============================================================================
/**
 * @brief   Koerer den interaktive EEPROM-skaleringskalibrering med en kendt
 *          4,70 Ohm (+/-1 %) praecisions-referencemodstand.
 *
 * @details HVAD:
 *          Viser instruktioner og live Netto-ADC (24 samples, hvert 100 ms)
 *          indtil brugeren trykker paa SW1 for at gemme. Ved tryk maales 64
 *          samples, ohmsPerStep = 4.70 / calNet beregnes og gemmes i EEPROM,
 *          hvis calNet > 10,0. Ellers afvises lagringen med en fejltone.
 *
 *          HVORFOR:
 *          Komponenttolerancer i R3 (82R), R4/R5 (21x gain), Q1's V_CE(sat) og
 *          C1's praecise ladetid varierer let fra print til print. En 1-punkts
 *          skaleringskalibrering mod 4,70 Ohm eliminerer alle systematiske
 *          forstaerkningsfejl og lagres permanent i EEPROM (SW-CAL-003/004).
 *
 *          HVORDAN:
 *          Blokerende menuloekke med 100 ms live-opdatering, sikkerheds-tjek
 *          mod division med lavt signal (calNet <= 10,0), EEPROM.update() for
 *          at skaane flash-slitage samt afventning af knapslip foer retur.
 */
void runCalibrationMenu() {
  noTone(PIN_BUZZER_OUT);             // Sikrer ro paa buzzeren mens brugeren monterer 4,70 Ohm modstanden

  // --- LIVE-VISNING I KALIBRERINGSMENUEN INDTIL SW1 TRYKKES (SW-CAL-003) ---
  while (digitalRead(PIN_SW1_BUTTON) == HIGH) { // Loekken koerer saa laenge brugeren ikke har trykket GEM
    float liveRaw = measureFilteredAdc(SAMPLES_MENU_LIVE); // Maaler hurtigt over 24 samples til live visning (SW-CAL-003)
    float liveNet = liveRaw - zeroOffset;                  // Beregner aktuel Netto-ADC relativt til nulpunktet
    if (liveNet < 0.0f) {                                  // Undgaar negative tal paa skaermen ved let stoej
      liveNet = 0.0f;                                      // Afskaerer negative netto-vaerdier til 0,0
    }

    display.clearDisplay();           // Rydder OLED-bufferen foer genoptegning
    display.setTextColor(SSD1306_WHITE); // Saetter monokrom tekstfarve
    display.setTextSize(1);           // Tekststoerrelse 1 (6x8 px) saa al menu-info kan vaere paa 128x64 px

    display.setCursor(0, 0);          // Top-overskrift i venstre hjoerne
    display.println(F("KALIBRERING (EEPROM)")); // Paakraevet menu-overskrift (SW-CAL-003)
    display.drawLine(0, 10, 128, 10, SSD1306_WHITE); // Vandret skillelinje under overskriften

    display.setCursor(0, 16);         // Foerste instruktionslinje
    display.print(F("1. Saet "));     // Ren ASCII uden danske specialtegn til Adafruit_GFX font
    display.print(CAL_RESISTOR_OHMS, 2); // Udskriver 4.70 med 2 decimaler
    display.println(F(" R paa"));     // Afslutter instruktionen "1. Saet 4.70 R paa" (SW-CAL-003)

    display.setCursor(0, 32);         // Live diagnose-linje med maalt ADC-udslag
    display.print(F("Netto ADC: "));  // Viser brugeren om modstanden har god kontakt og signalstyrke
    display.println(liveNet, 1);      // Udskriver Netto-ADC med 1 decimal for rolig aflaesning

    display.setCursor(0, 52);         // Bundlinje med handlingsinstruktion
    display.println(F("2. Tryk knap = GEM")); // Fortaeller brugeren hvordan kalibreringen gemmes (SW-CAL-003)
    display.display();                // Sender billedet til SSD1306 over I2C

    // Opdeler de 100 ms ventetid i smaa trin paa 10 ms for oejeblikkelig knaprespons
    for (uint8_t step = 0; step < 10; step++) { // 10 * 10 ms = 100 ms samlet opdateringsinterval (SW-CAL-003)
      if (digitalRead(PIN_SW1_BUTTON) == LOW) { // Afbryder straks hvis brugeren trykker SW1 ned
        break;                                  // Hop ud af venteloekken til gemmesekvensen
      }
      delay(10);                                // Kort 10 ms pause mellem knapaflaesninger
    }
  }

  // --- BEKRAEFTELSE, MAALING OG EEPROM-LAGRING (SW-CAL-004) ---
  display.clearDisplay();             // Rydder skaermen for at vise lagringsstatus
  display.setTextSize(2);             // Stoerrelse 2 for klar besked under 64-sample maalingen
  display.setCursor(8, 24);           // Centrerer beskeden paa displayet
  display.println(F("GEMMER..."));    // Viser paakraevet statusbesked (SW-CAL-004)
  display.display();                  // Opdaterer OLED straks

  delay(200);                         // Afventer 200 ms saa haandbevaegelse/prel ved knaptryk forsvinder (SW-CAL-004)

  float calRaw = measureFilteredAdc(SAMPLES_CALIBRATION); // Praecisionsmaaling over 64 filtrerede pulser (SW-CAL-004)
  float calNet = calRaw - zeroOffset; // Beregner netto ADC-udslag frembragt af 4,70 Ohm modstanden

  display.clearDisplay();             // Rydder skaermen til resultatbesked (succes eller fejl)
  display.setTextSize(1);             // Tekststoerrelse 1 til flerliniet tilbagemelding

  if (calNet > CAL_MIN_NET_ADC) {     // Validerer at signalet er > 10,0 ADC-trin mod division med nul (SW-CAL-004)
    ohmsPerStep = CAL_RESISTOR_OHMS / calNet; // Beregner ny skaleringsfaktor: 4,70 Ohm / calNet (SW-CAL-004)

    EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC_BYTE); // Skriver magic-byte 0x42 paa adresse 0 (kun hvis aendret)
    EEPROM.put(EEPROM_ADDR_FACTOR, ohmsPerStep);         // Gemmer ny 4-byte float paa adresse 4 (SW-CAL-004)

    display.setCursor(0, 12);         // Placerer bekraeftelsesoverskrift
    display.println(F("KALIBRERING GEMT!")); // Paakraevet succesbesked (SW-CAL-004)
    display.setCursor(0, 30);         // Placerer den nye beregnede faktor
    display.print(F("Faktor: "));     // Label til ny skaleringsfaktor
    display.println(ohmsPerStep, 4);  // Viser den nye faktor med noejagtigt 4 decimaler (SW-CAL-004)
    display.setCursor(0, 46);         // Ekstra teknisk kvittering med maalt Netto-ADC
    display.print(F("Netto ADC: "));  // Hjaelper teknikeren med at vurdere hardware-gain (jf. HW-AFE-005)
    display.println(calNet, 1);       // Udskriver den anvendte Netto-ADC vaerdi
    display.display();                // Viser succesbilledet paa OLED

    tone(PIN_BUZZER_OUT, 2000, 100);  // Foerste stigende succestone: 2000 Hz i 100 ms (SW-CAL-004)
    delay(120);                       // Kort adskillelse foer naeste tone
    tone(PIN_BUZZER_OUT, 3000, 200);  // Anden stigende succestone: 3000 Hz i 200 ms (SW-CAL-004)
    delay(1380);                      // Resterende visningstid saa samlet visning er 1500 ms (SW-CAL-004)

    firstReading = true;              // Omgaar gammel EMA-historik ved tilbagevenden til normal maaling
  } else {                            // Signalet er <= 10,0 (kortsluttede prober eller ingen referencemodstand)
    display.setCursor(0, 16);         // Foerste fejllinje
    display.println(F("FEJL: Lavt signal!")); // Advarsel mod ugyldig kalibrering (SW-CAL-004)
    display.setCursor(0, 32);         // Anden fejllinje
    display.println(F("Intet blev gemt."));   // Bekraefter at EEPROM ikke blev overskrevet (SW-CAL-004)
    display.display();                // Viser fejlmeddelelsen paa OLED

    tone(PIN_BUZZER_OUT, 400, 500);   // 400 Hz fejltone i 500 ms (SW-CAL-004)
    delay(1500);                      // Holder fejlbeskeden synlig i 1500 ms (SW-CAL-004)
  }

  // Afventer at brugeren slipper SW1, saa knappen ikke genudloeser en nulstilling (SW-CAL-004)
  while (digitalRead(PIN_SW1_BUTTON) == LOW) { // Blokerer saa laenge SW1 stadig holdes nede
    delay(10);                        // 10 ms debounce-ventetid indtil knappen er sluppet
  }
  delay(50);                          // Ekstra 50 ms slip-debounce foer retur til normal maaling
}

// ============================================================================
// FUNKTION: handleButtonInput()
// ============================================================================
/**
 * @brief   Haandterer trykknappen SW1 (D4) og skelner mellem kort tryk
 *          (< 2500 ms = Zero) og langt tryk (>= 2500 ms = EEPROM Kalibrering).
 *
 * @details HVAD:
 *          Poller SW1 (aktiv LAV via INPUT_PULLUP). Ved tryk maales
 *          varigheden med millis(). Hvis brugeren holder knappen inde i mindst
 *          2500 ms, gives straks 1500 Hz lydkvittering og besked paa skaermen
 *          om at slippe knappen, hvorefter kalibreringsmenuen aabnes. Slippes
 *          knappen foer 2500 ms, udfoeres nulpunktskalibrering.
 *
 *          HVORFOR:
 *          Multiplexing af én enkelt taktil knap sparer baade printplads og
 *          I/O-ben, mens en tydelig 2,5 sekunders graense forhindrer, at
 *          brugeren ved et uheld kommer ind i EEPROM-kalibrering under
 *          almindelig nulstilling (SW-CAL-001).
 *
 *          HVORDAN:
 *          Anvender 25 ms pre-debounce og en tilstandsflag-styret holdeloekke
 *          baseret paa millis() (unsigned subtraktion er rollover-sikker).
 */
void handleButtonInput() {
  if (digitalRead(PIN_SW1_BUTTON) == HIGH) { // Ingen aktivering af SW1 (intern pull-up holder D4 HOEJ)
    return;                                  // Returnerer straks uden at forsinke maalesloejfen
  }

  delay(25);                                 // 25 ms hardware-debounce mod mekanisk kontaktprel paa trykknappen
  if (digitalRead(PIN_SW1_BUTTON) == HIGH) { // Hvis signalet blot var en kort stoejpuls, ignoreres den
    return;                                  // Afviser falsk knaptryk
  }

  uint32_t pressStartMs     = millis();      // Gemmer starttidspunktet for knaptrykket i millisekunder
  bool     longPressReached = false;         // Flag der sikrer at 1500 Hz tonen og beskeden kun trigges én gang

  while (digitalRead(PIN_SW1_BUTTON) == LOW) { // Maaler varigheden mens brugeren holder SW1 nede
    uint32_t heldMs = millis() - pressStartMs; // Beregner forloebet holdetid (rollover-sikker 32-bit subtraktion)

    if (!longPressReached && heldMs >= LONG_PRESS_MS) { // Har brugeren holdt knappen >= 2500 ms? (SW-CAL-001)
      longPressReached = true;               // Marker at langt tryk nu er opnaaet

      tone(PIN_BUZZER_OUT, 1500, 150);       // Afspiller 1500 Hz kvitteringstone i 150 ms (SW-CAL-001)

      display.clearDisplay();                // Rydder OLED for at instruere brugeren i at slippe knappen
      display.setTextColor(SSD1306_WHITE);   // Monokrom tekstfarve
      display.setTextSize(1);                // Stoerrelse 1 saa hele sætningen vises laeseligt
      display.setCursor(0, 18);              // Placerer beskedens foerste linje
      display.println(F("SLIP KNAPPEN FOR")); // Foerste del af paakraevet besked (SW-CAL-001)
      display.setCursor(0, 34);              // Placerer beskedens anden linje
      display.println(F("KALIBRERING..."));  // Anden del af paakraevet besked (SW-CAL-001)
      display.display();                     // Opdaterer displayet med det samme
    }
    delay(10);                               // Lav-belastnings polling hver 10 ms mens knappen holdes
  }

  delay(30);                                 // Kort debounce-pause efter knappen er sluppet

  if (longPressReached) {                    // Langt tryk (>= 2500 ms) afsluttet -> start skaleringskalibrering
    runCalibrationMenu();                    // Aabner interaktiv EEPROM-kalibreringsmenu (SW-CAL-001, SW-CAL-003)
  } else {                                   // Kort tryk (< 2500 ms) afsluttet -> start nulpunktskalibrering
    performZeroCalibration();                // Udfoerer 64-sample zeroOffset kalibrering (SW-CAL-001, SW-CAL-002)
  }
}

// ============================================================================
// FUNKTION: updateBuzzerFeedback()
// ============================================================================
/**
 * @brief   Styrer piezo-buzzeren BZ1 (D5) med frekvenskodet lyd-feedback ud
 *          fra kondensatorens maalte ESR-tilstand.
 *
 * @details HVAD:
 *          Genererer en 40 ms firkantboelge paa D5 med én af tre karakteristiske
 *          toner (2800 Hz, 1800 Hz eller 800 Hz), eller slukker lyden helt ved
 *          aabne prober eller meget hoej ESR (>= 10,0 Ohm).
 *
 *          HVORFOR:
 *          Ved fejlsoegning paa tætpakkede printkort skal teknikeren holde
 *          oejnene paa maaleproberne for ikke at kortslutte ben. Akustisk
 *          pitch-kodning goer det muligt straks at hoere forskel paa en
 *          kortslutning/ultra-lav ESR (hoej tone), en sund kondensator
 *          (mellemtone) og en slidt kondensator (dyb tone) (SW-UI-003).
 *
 *          HVORDAN:
 *          Anvender Arduinos Timer2-baserede tone(PIN_BUZZER_OUT, freq, 40)
 *          og noTone(PIN_BUZZER_OUT) efter praecise graenser fra SW-UI-003.
 *
 * @param   rawAdc  Filtreret raa ADC-vaerdi (til detektion af aabne prober).
 * @param   esr     Faerdigbehandlet ESR-vaerdi efter EMA og doedbaand (Ohm).
 */
void updateBuzzerFeedback(float rawAdc, float esr) {
  if (rawAdc > OPEN_CIRCUIT_ADC || esr >= 10.0f) { // Aabne prober (>950) eller ESR >= 10,0 Ohm -> stilhed (SW-UI-003)
    noTone(PIN_BUZZER_OUT);                        // Stopper lydgenerering paa D5
  } else if (esr < 0.15f) {                        // Kortslutning eller ultra-lav ESR (< 0,15 Ohm) (SW-UI-003)
    tone(PIN_BUZZER_OUT, 2800, 40);                // Hoej 2800 Hz tone i 40 ms
  } else if (esr < 2.0f) {                         // Sund elektrolytkondensator (0,15 <= ESR < 2,0 Ohm) (SW-UI-003)
    tone(PIN_BUZZER_OUT, 1800, 40);                // Mellem 1800 Hz tone i 40 ms
  } else {                                         // Forhoejet / slidt ESR (2,0 <= ESR < 10,0 Ohm) (SW-UI-003)
    tone(PIN_BUZZER_OUT, 800, 40);                 // Dyb 800 Hz advarselstone i 40 ms
  }
}

// ============================================================================
// FUNKTION: renderMainDisplay()
// ============================================================================
/**
 * @brief   Tegner hele 128 x 64 OLED-hovedskaermen efter layoutet i SW-UI-002.
 *
 * @details HVAD:
 *          Opdaterer topbjaelken (aktiv zeroOffset + batteri/USB-status +
 *          skillelinje paa Y=10), midterfeltet (enten "AABEN / OL" eller stor
 *          ESR-udlaesning med 2 decimaler + " R") samt bundens statuslinje paa
 *          Y=52 ("KORT / LAV ESR", "GOD KONDENS." eller "HOEJ ESR!").
 *
 *          HVORFOR:
 *          Alle strenger holdes i ren 7-bit ASCII (f.eks. "AABEN", "HOEJ"),
 *          fordi Adafruit_GFX's indbyggede 5x7 font ikke indeholder danske
 *          UTF-8 tegn (ae/oe/aa). Brug af F()-makroen placerer faste tekst-
 *          strenge i Flash-hukommelse (PROGMEM) for at spare ATmega328P's
 *          begraensede 2 KB SRAM.
 *
 *          HVORDAN:
 *          Skriver hele billedet til SSD1306's 1 KB framebuffer og udfoerer
 *          én samlet display.display() I2C-overfoersel for flimmerfri visning.
 *
 * @param   rawAdc      Filtreret raa ADC-vaerdi til OL-afgoerelse (> 950).
 * @param   displayEsr  Udglattet og doedbaands-korrigeret ESR i Ohm.
 * @param   battVolts   Aktuel maalt batterispaending paa VIN i Volt.
 */
void renderMainDisplay(float rawAdc, float displayEsr, float battVolts) {
  display.clearDisplay();                  // Nulstiller hele 128x64 pixel-bufferen foer ny frame
  display.setTextColor(SSD1306_WHITE);     // Monokrom hvid/blaa forgrundsfarve

  // --- TOPBJAELKE: Y = 0..10 (SW-UI-002) ---
  display.setTextSize(1);                  // Tekststoerrelse 1 (6x8 px pr. tegn) i topbjaelken
  display.setCursor(0, 0);                 // Venstre side (X=0, Y=0) viser aktiv nulpunkts-offset
  display.print(F("Z:"));                  // Praefiks for nulpunkts-offset
  display.print((int)(zeroOffset + 0.5f)); // Afrunder zeroOffset til naermeste heltal (SW-UI-002)

  display.setCursor(62, 0);                // Hoejre side (X=62, Y=0) viser stroemkildens status (SW-UI-002)
  if (battVolts < BATT_USB_THRESHOLD) {    // Under 2,0 V paa VIN -> ingen batterispaending (SW-UI-002)
    display.print(F("USB PWR"));           // Indikerer USB-forsyning (eller slukket batteristi)
  } else if (battVolts < BATT_LOW_THRESHOLD) { // 2,0 V <= battVolts < 6,8 V -> taet paa regulator-dropout
    display.print(F("LAV BAT!"));          // Advarer brugeren om at skifte 9 V batteri (SW-UI-002)
  } else {                                 // battVolts >= 6,8 V -> sund batteridrift (SW-UI-002)
    display.print(F("BAT:"));              // Batteri-label
    display.print(battVolts, 1);           // Viser batterispaending med praecis 1 decimal
    display.print(F("V"));                 // Spaendingsenhed Volt
  }

  display.drawLine(0, 10, 128, 10, SSD1306_WHITE); // Vandret skillelinje fra (0,10) til (128,10) (SW-UI-002)

  // --- HOVEDVISNING: AABNE PROBER ELLER AKTIV ESR-MAALING (SW-UI-002) ---
  if (rawAdc > OPEN_CIRCUIT_ADC) {         // Raa ADC > 950 -> ingen forbindelse / > 40 Ohm (SW-UI-002)
    display.setTextSize(2);                // Stor og tydelig advarsel i tekststoerrelse 2
    display.setCursor(4, 20);              // Placerer hovedteksten i midterfeltet
    display.println(F("AABEN / OL"));      // Paakraevet ren ASCII tekst ved aabne prober (SW-UI-002)

    display.setTextSize(1);                // Mindre forklarende undertekst i tekststoerrelse 1
    display.setCursor(2, 40);              // Placerer underteksten under hovedoverskriften
    display.println(F("Ingen kontakt (>40R)")); // Paakraevet hjaelpetekst (SW-UI-002)
  } else {                                 // Aktiv maaling inden for omraadet (rawAdc <= 950)
    display.setTextSize(3);                // Meget stor taludlaesning (18x24 px pr. ciffer) (SW-UI-002)
    display.setCursor(0, 20);              // Venstrestillet i hovedfeltet for plads op til 99.99 R
    display.print(displayEsr, 2);          // Udskriver filtreret ESR med praecis 2 decimaler (SW-UI-002)

    display.setTextSize(2);                // Enheden " R" i tekststoerrelse 2 (SW-UI-002)
    display.print(F(" R"));                // Ohm-enhed i ren ASCII (R = modstand/Ohm)

    // --- STATUSLINJE I BUNDEN: X = 0, Y = 52 (SW-UI-002) ---
    display.setTextSize(1);                // Tekststoerrelse 1 til kvalitative statusvurderinger
    display.setCursor(0, 52);              // Fast bundposition (X=0, Y=52) iht. SW-UI-002
    if (displayEsr < 0.20f) {              // Under 0,20 Ohm: kortslutning eller lav-ESR kondensator
      display.print(F("Status: KORT / LAV ESR")); // Paakraevet bundtekst (SW-UI-002)
    } else if (displayEsr < 3.0f) {        // 0,20 Ohm til 2,99 Ohm: normal sund elektrolytkondensator
      display.print(F("Status: GOD KONDENS."));   // Paakraevet bundtekst (SW-UI-002)
    } else {                               // >= 3,00 Ohm: slidt/udtoerret kondensator eller fejl
      display.print(F("Status: HOEJ ESR!"));      // Paakraevet bundtekst (SW-UI-002)
    }
  }

  display.display();                       // Overfoerer hele billedet til OLED over 100/400 kHz I2C
}

// ============================================================================
// FUNKTION: setup()
// ============================================================================
/**
 * @brief   Systeminitialisering ved stroemtilslutning eller reset.
 *
 * @details HVAD:
 *          1. Konfigurerer PD2, PD3 og PD6 sikkert via direkte PORTD/DDRD-
 *             adgang foer alt andet (SW-HAL-003).
 *          2. Konfigurerer SW1 (D4) som INPUT_PULLUP og BZ1 (D5) som OUTPUT.
 *          3. Indlaeser EEPROM-kalibrering (SW-CAL-005).
 *          4. Initialiserer SSD1306 OLED paa 0x3C med fejlhaandtering og
 *             1000 ms opstartsbillede samt 2000 Hz opstartstone (SW-UI-001).
 *
 *          HVORFOR:
 *          Hvis DDRD blev sat til OUTPUT foer PORTD for PD2, ville benet kort
 *          gaa LAV i ~125 ns og affyre en utilsigtet stroempuls gennem Q1 ved
 *          boot. Derfor skrives PORTD-tilstanden altid FOER DDRD (SW-HAL-003).
 */
void setup() {
  // --- 1. SIKKER OPSTARTSKONFIGURATION VIA PORTD/DDRD (SW-HAL-003) ---
  PORTD |=  (1 << PD2);              // Saetter PD2 HOEJ FOER DDRD -> PNP-transistor Q1 forbliver 100 % spaerret
  DDRD  |=  (1 << PD2);              // Goer PD2 til udgang nu hvor det sikre HOEJ-niveau allerede er aktivt

  PORTD &= ~(1 << PD3);              // Saetter PD3 LAV -> forbereder aktiv afladning af S&H kondensator C1
  DDRD  |=  (1 << PD3);              // Goer PD3 til udgang saa C1 holdes afladet ved opstart

  PORTD &= ~(1 << PD6);              // Saetter PD6 LAV -> holder N-MOSFET Q2 sikkert spaerret ved opstart
  DDRD  |=  (1 << PD6);              // Goer PD6 til udgang nu hvor det sikre LAV-niveau er lagt paa porten

  // --- 2. KONFIGURATION AF KNAP OG BUZZER (SW-HAL-002) ---
  pinMode(PIN_SW1_BUTTON, INPUT_PULLUP); // Aktiverer intern ~35 kOhm pull-up paa D4 til knappen SW1
  pinMode(PIN_BUZZER_OUT, OUTPUT);       // Konfigurerer D5 som udgang til den passive piezo-buzzer BZ1
  digitalWrite(PIN_BUZZER_OUT, LOW);     // Sikrer at buzzeren starter stille uden DC-stroem

  // --- 3. INDLAESNING AF KALIBRERINGSDATA FRA EEPROM (SW-CAL-005) ---
  loadCalibrationFromEeprom();       // Henter ohmsPerStep fra adresse 4 hvis adresse 0 == 0x42 (ellers 0,045)

  // --- 4. INITIALISERING AF SSD1306 OLED-DISPLAY (SW-UI-001) ---
  Wire.begin();                      // Starter hardware I2C-bussen paa A4 (SDA) og A5 (SCL)
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS)) { // Initialiserer OLED paa I2C-adresse 0x3C
    tone(PIN_BUZZER_OUT, 400, 1000); // Afspiller 400 Hz fejltone i 1000 ms ved I2C/display-fejl (SW-UI-001)
    while (true) {                   // Standser eksekveringen sikkert, da instrumentet ikke kan vise maalinger
      delay(100);                    // Inaktiv venteloekke indtil brugeren afhjaelper I2C-forbindelsen og resetter
    }
  }

  // --- 5. OPSTARTSBILLEDE OG OPSTARTSTONE (SW-UI-001) ---
  display.clearDisplay();            // Rydder eventuel tilfaeldig SRAM-stoej i SSD1306's display-RAM
  display.setTextColor(SSD1306_WHITE); // Saetter monokrom tekstfarve
  display.setTextSize(1);            // Tekststoerrelse 1 saa hele titlen passer paa én linje
  display.setCursor(4, 16);          // Placerer titellinjen centreret i oeverste halvdel
  display.println(F("PULSE ESR (3.5 us)")); // Paakraevet opstartstitel (SW-UI-001)

  display.setCursor(14, 38);         // Placerer kalibreringsfaktoren tydeligt under titlen
  display.print(F("Faktor: "));      // Paakraevet label til aktiv skaleringsfaktor (SW-UI-001)
  display.println(ohmsPerStep, 4);   // Udskriver indlaest faktor med 4 decimaler (SW-UI-001)
  display.display();                 // Viser opstartsbilledet paa OLED-skaermen

  tone(PIN_BUZZER_OUT, 2000, 100);   // Afspiller 2000 Hz opstartstone i 100 ms (SW-UI-001)
  delay(1000);                       // Holder opstartsbilledet synligt i praecis 1000 ms (SW-UI-001)

  lastUiUpdateMs = millis();         // Initialiserer tidsstempel for hovedloopets 100 ms opdateringstakt
}

// ============================================================================
// FUNKTION: loop()
// ============================================================================
/**
 * @brief   Hoved-realtidssloejfe: poller knap, koerer 3-trins DSP-kaede,
 *          maaler batterispaending og opdaterer OLED + buzzer hvert ~100 ms.
 *
 * @details HVAD:
 *          1. Kontrollerer SW1 for kort/langt tryk (SW-CAL-001).
 *          2. Hvert ~100 ms udføres:
 *             - 32-sample Trimmed Mean maaling (SW-DSP-001)
 *             - Nulpunktskorrektion og skalering (SW-DSP-002)
 *             - EMA-udglatning (alpha = 0,35) med spring-bypass (SW-DSP-003)
 *             - Nulpunkts-doedbaand ved 0,015 Ohm (SW-DSP-004)
 *             - Batterispaendingsmaaling paa A1 (SW-DSP-005)
 *             - OLED-optegning (SW-UI-002) og buzzer-toner (SW-UI-003).
 *
 *          HVORFOR:
 *          En 32-sample maaling tager ca. 36 ms (32 x ~1,12 ms inkl. afladning
 *          og ADC). Ved at styre opdateringen med en 100 ms ikke-blokerende
 *          millis()-timer faar brugeren en rolig ~10 Hz skærmopdatering, mens
 *          SW1-knappen stadig reagerer oejeblikkeligt mellem maalingerne.
 */
void loop() {
  handleButtonInput();               // Tjekker loebende SW1 for kort tryk (Zero) eller langt tryk (Kalibrering)

  uint32_t nowMs = millis();         // Aflaeser systemets millisekund-taeller
  if ((nowMs - lastUiUpdateMs) < UI_REFRESH_MS) { // Vent indtil 100 ms intervallet er forloebet (SW-UI-002)
    return;                          // Giver øjeblikkelig knap-polling i mellemtiden
  }
  lastUiUpdateMs = nowMs;            // Opdaterer tidsstemplet for denne maale- og opdateringscyklus

  // --- TRIN 1: 32-sample Trimmed Mean filtrering (SW-DSP-001) ---
  float rawAdc = measureFilteredAdc(SAMPLES_NORMAL); // Opsamler 32 pulser, sorterer, trimmer 25%/25% og tager snit

  // --- TRIN 2: Nulpunktskorrektion og lineaer skalering (SW-DSP-002) ---
  float netAdc = rawAdc - zeroOffset; // Fratraekker kredsloebets grundmodstand (PTC + prober + diode)
  if (netAdc < 0.0f) {                // Forhindrer fysisk umulige negative Ohm-vaerdier ved svag termisk drift
    netAdc = 0.0f;                    // Afskaerer negative netto-vaerdier til noejagtigt 0,0 (SW-DSP-002)
  }
  float instantEsr = netAdc * ohmsPerStep; // Omregner netto ADC-trin til oejeblikkelig ESR i Ohm (SW-DSP-002)

  // --- TRIN 3: Eksponentielt glidende gennemsnit (EMA) + spring-bypass (SW-DSP-003) ---
  bool bypassEma = (rawAdc > OPEN_CIRCUIT_ADC) ||                 // Betingelse 1: Aabne prober (> 950)
                   firstReading ||                                // Betingelse 2: Foerste maaling efter boot/cal
                   (fabsf(instantEsr - filteredEsr) > EMA_BYPASS_JUMP_OHMS); // Betingelse 3: Spring > 2,0 Ohm

  if (bypassEma) {                   // Hvis en bypass-betingelse er opfyldt, springer vi filter-traegheden over
    filteredEsr = instantEsr;        // Oejeblikkelig opdatering til den nye ESR-vaerdi (SW-DSP-003)
    if (rawAdc <= OPEN_CIRCUIT_ADC) {// Nulstiller kun firstReading-flaget naar der er reel kontakt paa proberne
      firstReading = false;          // Efterfoelgende stabile maalinger benytter nu glat EMA-filtrering
    }
  } else {                           // Stabil maaling inden for +/- 2,0 Ohm -> anvend foersteordens EMA (SW-DSP-003)
    filteredEsr = (EMA_ALPHA * instantEsr) + ((1.0f - EMA_ALPHA) * filteredEsr); // 0,35 * ny + 0,65 * gammel
  }

  // --- TRIN 4: Nulpunkts-doedbaand (SW-DSP-004) ---
  float displayEsr = filteredEsr;    // Arbejdskopi til visning og lyd uden at forstyrre den indre EMA-tilstand
  if (displayEsr < ZERO_DEADBAND) {  // Enhver vaerdi under 0,015 Ohm undertrykkes (SW-DSP-004)
    displayEsr = 0.0f;               // Laaser udlæsningen rent til 0,00 R uden flimmer ved kortsluttede prober
  }

  // --- TRIN 5: Batteriovervaagning paa A1 (SW-DSP-005) ---
  float battVolts = readBatteryVoltage(); // Maaler VIN via 10k/10k spændingsdeler for topbjaelkens batteristatus

  // --- TRIN 6: Brugergrænseflade — OLED og Buzzer (SW-UI-002, SW-UI-003) ---
  renderMainDisplay(rawAdc, displayEsr, battVolts); // Opdaterer 128x64 OLED med Z:, BAT:, ESR og statuslinje
  updateBuzzerFeedback(rawAdc, displayEsr);         // Udsender 40 ms akustisk ESR-indikation paa D5 (BZ1)
}
