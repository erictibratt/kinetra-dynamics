# Geometribaserad akustisk vågledare

## Status

En separat, kausal och realtidsberäknad akustisk nätverksmodell finns
nu i `include/kinetra/acoustic_waveguide.hpp` och
`src/acoustic_waveguide.cpp`. Den väljs med `--source waveguide
--exhaust-ir dry`. Standardens runner/IR/AGC-kedja används fortsatt som
godkänt standardljud. Tidigare `volume-monopole` finns kvar.

Arbetet följer diagnosen i AUDIO_SOURCE_DIAGNOSIS.md. Produktions-CFD:s
bandbreddstest gav 32,14 dB numerisk förlust över 1,6 m redan vid 2,4 kHz
och 20 mm mesh. Den nya akustiska beräkningen går parallellt med CFD och
drivs av dess accepterade avgasventilfluxer. Gasintegration och
vridmoment påverkas inte av det akustiska experimentet.

## Modell

- Varje cylinder har ett eget primärrör med längd och diameter från
  EngineConfig, kopplat till motsvarande bank. Collectorvolymer,
  slutrörens mjuka expansion, stängda sidogrenar, katalysator och bägge
  befintliga crossover-topologier följer motorkonfigurationen.
- Tryckvågor i Pa fördröjs framåt och tillbaka med L/c. Fraktionella
  sampel realiseras med ett kausalt allpassfilter. Karakteristisk
  impedans för volymhastighet är Z = rho*c/A. Vid en förgrening gäller
  ett gemensamt tryck och konserverad akustisk volymhastighet.
  Summan av infallande och reflekterad tryckvåg ger porttrycket.
  En collector med volym V får akustisk compliance C = V/(gamma*P),
  integrerad med trapezoidmetoden. Alla junction-flöden beräknas från
  samma portvågor varje akustiskt steg.
- Ventilens accepterade signerade CFD-massflöde omvandlas till
  volymflöde med primärrörets referensdensitet. En Norton-approximation
  tillför ett passivt shuntadmittansbidrag från aktuellt ventillyft,
  effektiv stryparea och rho*c. Det innebär partiell absorption av
  återvändande vågor när ventilen är öppen och förlustfri reflektion
  när den är stängd. Det är en reducerad källmodell; variation i
  cylinderimpedans, strypt/choked flöde och återkopplad reservoirtryck-
  dynamik är ännu inte exakt identifierade.
- Friktion linjäriseras kring en 150 ms lågpassad faktisk medelmassflux.
  Darcy-förlusten längs rören ger amplituddämpningen
  exp(-f L |u|/(2 D c)). Katalysatorn utgör ett passivt seriemotstånd,
  R = K |mdot| / A², linjäriserat kring medelströmmen.
  Sidogrenar och crossover har termoviskös väggförlust men inget
  skattat konvektivt medelflöde.
- För varje rör beräknas Kirchhoff-approximationens termoviskösa
  komplexa propagation vid 2 kHz. Kausala passiva enpoliga
  shelf-filter matchar både amplitud och fas vid ankaret. Under
  utvecklingen visade ett rent enpoligt lågpass för stor samlad
  fasvridning i segmenterade rör; detta ersattes därför med
  shelf-realiseringen och validerades mot det komplexa referensvärdet.
  Dämpningen mellan frekvenser är fortfarande en approximation.
- Vid utloppet används samma typ av passiv reflektionsmodell som
  CFD använder vid låga frekvenser, R(s) = -1/(1+s*tau),
  tau = 2*0,6133*a/c. Q_out = (p_infallande - p_reflekterad)/Z.
  Efter sampling och bandbegränsning används rho_air/(4*pi*r) dQ/dt,
  direkta och markreflekterade vägar i befintlig akustikkod. Det är
  en kompakt strålningsapproximation; högre moder, utloppsjet,
  temperaturgränsens strålningsimpedans och frekvensriktig
  direktivitet återstår.
- Nätets referenstemperatur är fryst under hela klippet.
  Primärrör och sidogren använder `--waveguide-hot-k`, medan
  slutrörets temperatur interpoleras mot `--waveguide-outlet-k`.
  Standardvärden för experimentet är 700/500 K. Temperaturskiftet
  följer alltså explicit vald fysikalisk parameter. Modellens
  faslöptider använder stationär c(T); konvektion c±u, lokalt
  uppmätt temperaturfält och kontinuerlig stabil uppdatering under
  snabb last-/temperaturförändring är kvarvarande utveckling.
- Rören använder positiv heltalsfördröjning plus ett allpass vid
  den interna 2×-audiosamplingsfrekvensen. Nästa audiosampel
  fås genom befintlig decimering. Ingångslågpasset begränsas till
  min(vald frekvens, 0,85 gånger lägsta planvågsgräns i nätet).
  Det reducerar övertonsenergin över det reducerade modellbandet.
  Extremt korta rörsektioner som inte kan representeras med minst
  en intern sampelfördröjning och nödvändiga katalysatorsegment
  ger explicit konfigurationsfel.

Referenser till fysikmodellen:

- [Digital Waveguide Theory, Julius O. Smith](https://www.dsprelated.com/freebooks/pasp/Digital_Waveguide_Theory.html)
  för tryck-/volymhastighetsvågor, impedanser och förgreningsspridning.
- [Levine och Schwinger, strålning från oflänsat cirkulärt rör](https://journals.aps.org/pr/abstract/10.1103/PhysRev.73.383)
  för lågfrekvent ändkorrektion. Den enkla enpoliga
  reflektionsapproximationen är inte en full återgivning av deras lösning.
- [KTH-avhandling, dämpning av planvågor i rör](https://www.diva-portal.org/smash/get/diva2%3A10549/FULLTEXT01.pdf)
  för den termoviskösa vågtalsapproximationen med viskositet och
  Prandtl-tal.

## Analytisk verifiering

`kinetra_tests configs/v8.json --waveguide`, även registrerad som
CTest `acoustic_waveguide`. 96 kHz intern samplerate (48 kHz ut).

| Prov | Krav | Uppmätt |
|---|---|---|
| Matchat förlustfritt 0,34 och 1,24 m rör, 300–4000 Hz | <0,05 dB, <1° | <1e-10 dB, ≤0,0032° |
| Termoviskös komplex överföring vid 300/1200/2000/4000 Hz, samma längder | <1 dB, <10° | ≤0,275 dB, ≤3,24° |
| Termovisköst 2 kHz ankare | <0,01 dB, <0,1° | <1e-10 dB, ≤0,0004° |
| Förgreningsspridning och total energibalans | ≤1e-5 residual | 2,66e-15 |
| Seriebelastning R=Z mellan två lika impedanser | 4/9 transmitterat, 1/9 reflekterat | residual inom 1e-5, 4/9 absorberat |
| Collectorcompliance, 500 Hz | komplex relativavvikelse <0,001 | 8,72e-5 |
| Kvartsvågsfrekvens inklusive 0,6133*a ändkorrektion | <2 % | <0,11 % |
| Noll excitation, kausal puls och finita signaler i full V8-topologi | godkänd | godkänd |

Kvartsvågstest för 71 mm diameter:

| Längd m | Temperatur K | Teori Hz | Mätt Hz |
|---:|---:|---:|---:|
| 1,0 | 293,15 | 83,980 | 83,941 |
| 1,2 | 293,15 | 70,232 | 70,268 |
| 1,0 | 586,30 | 118,765 | 118,889 |
| 1,2 | 586,30 | 99,324 | 99,364 |

Detta verifierar den valda reducerade modellen under kontrollvillkoren.
En verklig avgasanläggning behöver mätdata för sina komplexa
överföringsfunktioner, komponentförluster och varma flöden.

## Mätning av faktisk motor

CPU, 3 arbetare, 48 kHz stereo float, standard 20 mm CFD, standardens
mastering och notch, dry IR för båda fysiska kandidaterna. V8 varm
tomgång 6 s, hållning 4000 RPM (3,5 s, pedal 0,55), snabb varvning
4 s, boxer6/inline4-hållning 4000 RPM 3,5 s (pedal 0,5). Effektband
med Welch/Hann 0,25 s, 50 % överlapp, kanalmedelvärde av effektspektra,
sista sekunden. Dominerande ton avser energi inom ±12 Hz kring
starkaste frekvensbin. 'Thermal' använder frysta K-värden från
tidigare stegs uppmätta collector-/outlettemperaturer, avrundade
524/320 på tomgång och 1093/845 vid 4000. 'Offset' använder samma
modell med lyssnaren 0,8 m åt sidan vid oförändrat längdavstånd.

| Fall | Crest dB | Dominerande frekvens Hz / andel % | 1–4 kHz dB | 4–8 kHz dB |
|---|---:|---:|---:|---:|
| V8 tomgång, standard | 5,33 | 56 / 84,65 | −28,75 | −31,66 |
| V8 tomgång, direkt CFD | 4,14 | 56 / 96,45 | −41,44 | −54,30 |
| V8 tomgång, guide 700/500 | 4,54 | 56 / 87,54 | −29,46 | −52,36 |
| V8 tomgång, guide thermal | 4,55 | 56 / 74,86 | −34,23 | −59,37 |
| V8 tomgång, guide offset | 5,55 | 56 / 63,68 | −33,51 | −58,33 |
| V8 4000, standard | 6,78 | 432 / 71,81 | −23,78 | −31,85 |
| V8 4000, direkt CFD | 7,09 | 268 / 82,54 | −21,14 | −38,24 |
| V8 4000, guide 700/500 | 7,20 | 532 / 41,49 | −18,46 | −51,71 |
| V8 4000, guide thermal | 5,00 | 268 / 94,70 | −28,07 | −54,55 |
| V8 4000, guide offset | 5,56 | 268 / 78,96 | −24,82 | −55,09 |
| V8 rapid rev, standard | 8,08 | 432 / 27,34 | −15,79 | −26,83 |
| V8 rapid rev, direkt CFD | 7,75 | 184 / 16,89 | −18,59 | −42,74 |
| V8 rapid rev, guide | 7,35 | 384 / 31,03 | −9,26 | −47,93 |
| Boxer6 4000, standard | 7,48 | 200 / 55,09 | −15,72 | −27,64 |
| Boxer6 4000, guide | 6,05 | 200 / 70,03 | −25,31 | −52,86 |
| Inline4 4000, standard | 5,46 | 400 / 72,39 | −20,66 | −25,73 |
| Inline4 4000, guide | 5,42 | 132 / 86,20 | −22,56 | −62,92 |

Bandenergin i 1–4 kHz vid tomgång återfås delvis jämfört med direkt
CFD. Vid 4000 är fast referenstemperatur 700/500 K betydligt mindre
tondominerad, men denna temperatur är avsiktligt en kontroll och
motsvarar dåligt verkligt termiskt tillstånd i simuleringen. Med
524/320 K vid tomgång blir tondominansen mindre än standardens; vid
1093/845 K och 4000 blir den starkare än direkt CFD. Förbättringen är
alltså driftpunktsberoende. Det är en viktig konsekvens av de fysiska
resonanslägena och det ännu okalibrerade temperaturfältet.

Vid tomgång ger thermal-guiden 100–250 Hz −6,29 dB av total energi,
mot −14,93 i direkt CFD och −9,19 i standard (R8-referensens tidigare
värde −2,7 dB, olika okända drift-/mikrofonvillkor).
Förflyttning av lyssnaren försvagar koherent dominans av en enskild
ton hos V8 utan ändring i fysik eller konstgjord bankfas.
Alla vågledarfall har svagare 4–8 kHz än standarden. Det är
förväntat med planvågscutoff omkring 1,8–2,8 kHz i de V8-fallen.
Höga frekvenser från turbulent jet, högre rörmoder, mekanik och
insug behöver andra fysikbaserade källor. Referensen är fortfarande
otillräcklig för exakt ljudtryckskalibrering.

Dynamik vid rapid rev (gas 1,5–1,8 s minus lyft 2–2,5 s):

| Variant | Pre-mastering RMS-skillnad | Slutmix |
|---|---:|---:|
| Standard | +7,14 dB | −0,51 dB |
| Direkt CFD | +14,70 dB | −1,67 dB |
| Guide 700/500 | +1,99 dB | −1,06 dB |

Temperaturfryst vågledare återger inte gaspådragets verkliga
frekvens- och nivåförändring genom hela förloppet. Mastering med
standard-AGC komprimerar skillnaden ytterligare. Aktuell uppgift
är i första hand överföringsverifiering, därför bibehölls samma
mastering för samtliga ljudpar.

### Övergång mellan CFD och guide

Testade prospektiva 500–800 Hz-bandet genom Welch-korsspektrum från
bank 0, rå Q före ljudfilter, vid de två temperaturvalda hållpunkterna.
Valde de fem starkaste CFD-binnen och anpassade fördröjning och
konstant nivå i de bin som hade koherens ≥0,8. Bästa minmax-resultat
med ±5 ms sökområde och 5 µs steg:

| Hållpunkt | Koherenta bin | Bästa max fasresidual | Bästa max nivåresidual |
|---|---:|---:|---:|
| Tomgång | 3 av 5 | 7,58° | 7,09 dB |
| 4000 | 5 av 5 | 15,45° | 4,71 dB |

Även med separata korrektioner för driftpunkterna uppnås därför
inte målet ≤1 dB / ≤10°. Det finns dessutom verkliga CFD-fel i
det övre överlappet. Ingen blind realtidskorsning valdes.
För nästa fysikiteration behövs källimpedans som funktion av
ventiltryck och strömning, lokala rörtemperaturer, konvektiva
löptider samt en verifierad strålningsimpedans. Givet den analytiska
vågledarverifieringen kan de mätas och provas individuellt.

## Användning och reproduktion

Från repo-roten, bygg CPU i separat katalog:

```powershell
& scripts/build.ps1 -ToolchainRoot 'C:/Users/Eric Tibratt/Documents/ChatGPT/Fluid Sim 3D/.tools' -BuildDirectory 'build/physical-audio'
& build/physical-audio/kinetra_tests.exe configs/v8.json --waveguide
python scripts/audio_waveguide_experiment.py
```

Enskild fil och lyssnarposition (m, K):

```powershell
& build/physical-audio/kinetra_cli.exe --engine v8 --scenario dyno-hold --target-rpm 4000 --pedal 0.55 --seconds 3.5 --threads 3 --source waveguide --exhaust-ir dry --exhaust-input-hz 4500 --waveguide-hot-k 1093 --waveguide-outlet-k 845 --listener-offset 0.8 --wav captures/guide.wav --audio-diagnostics
```

3D-körappen i det separata bygget accepterar också
`--source waveguide --exhaust-ir dry --exhaust-input-hz 4500`
och båda temperaturflaggorna. Installerade standardbinärer i
`out/` har inte ersatts. Diagnostik loggar vald temperatur,
planvågsgräns och verkligt filtercutoff.

Skriptet skapar `captures/audio-waveguide/metrics.json` och
stereo 48 kHz PCM16-filer, nivåmatchade i float före deterministisk
TPDF-dither. V8 tomgång och 4000 sekvensordning: standard,
direkt CFD, guide 700/500, guide thermal, guide offset. Rapid rev:
standard, direkt CFD, guide. Övriga motorer: standard, guide.
Enskilda hela scenarier finns bredvid sekvensen. Ingen direkt
hörselbedömning har gjorts av modellen under denna session.

Kontroller: CPU-build inklusive CLI/desktop godkänd, nya
analytiska tester godkända, tidigare physical-audio-test godkänt.
Samtliga experiment i mätmatrisen har identiska ordinarie
fysiktraces jämfört med sin standard och 0 klippta samples.
Standard PCM16 varm tomgång matchar tidigare godkänt ljud
byte för byte (SHA-256 8AF83634E27E04E49578BD209053912C9A657427A68B8E468862D86380AADA16).
Headless drive från stillastående, 3 s, vågledare ger 1,19×
realtid och 0 klippta ljudsamples, 143999 ljudframes (avvikelse
1 från 144000 vid slutgränsen). Mätta hela CLI-körningar inklusive
trace/stem-export gav V8 guide 1,05× vid tomgång, 0,78× vid
4000 och 0,75× vid snabb varvning. Audioarbetet vid 4000 är
0,512 s/3,5 s simulerad tid jämfört med standard 0,214 s.
Den riktade realtidssmoken är ingen full belastnings- eller
underrunverifiering. Full CUDA-, 96 kHz-ut- och 12-scenariomatris
har inte körts. Crossover-varianterna är implementerade men har
inte provats med fullständig motorkörning i denna matris.
Användarens godkännande före standardbyte krävs.

## Overrun low-RPM waveguide detail conditioning (2026-12-19)

The original geometry waveguide remains the default opt-in experiment and its high-RPM/steady behaviour is unchanged. During closed-throttle deceleration below ~2500 RPM (particularly through ~1800-2200 RPM) the passive pipe network exposed excess 1-4 kHz detail after the low-frequency exhaust pulses weakened, producing a scratchy/aliased residual in the rendered sound. A narrow waveguide-only conditioning stage in `src/audio.cpp` now trims that high band smoothly (first-order 350 Hz split, 120 ms gain smoothing, HF gain reduced toward 8%) **only** when all three conditions hold: source is waveguide, RPM is below 2500 (fully active at <=2000), engine speed is decreasing (150-600 RPM/s ramp) and throttle/load is closed (<0.25). Acceleration, high RPM, steady idle/cruise and all non-waveguide sources are bit-identically untouched; no AcousticNetwork or default audio parameters changed.

Measured on V8 `rapid-rev` 8 s render: high-RPM segment (6714 RPM) unchanged; at 1780 RPM after lift-off 1-4 kHz share is -18.1 dB vs -9.1 dB unmodified (standard -24.9 dB) and spectral centroid 186 vs 381 (standard 164); idle 7.5 s remains within ~0.3 dB / 2 Hz centroid of the original waveguide. The existing `kinetra_tests configs/v8.json --waveguide` analytical suite passes; default audio/hash regression is unchanged.
