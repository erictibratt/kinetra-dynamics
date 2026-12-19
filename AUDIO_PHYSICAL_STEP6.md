# Physical exhaust experiment – step 6

## Status

Implementerade, opt-in komponenter: direkt lågfrekvent volymmonopol, oberoende ingångslågpass och fysisk källdiagnostik. Den godkända standardens preset lämnas oförändrad. Det här är ett första verifierat experiment och en mätbar utgångspunkt för nästa iteration. En full realtidsvågledare och kalibrerade mekaniska/insugskällor är öppna arbeten.

- `--source volume-monopole` samplar CFD-utloppets volymflöde Q i m³/s, interpolerar och bandbegränsar det före differentiering vid audiofrekvensen. Med dry IR ger strålningsmodellen tryck i Pa approximativt enligt rho_air/(4*pi*r) dQ/dt. Denna väg använder geometriska direkt- och markreflektionsvägar, utan runner-modellens extra bankförskjutningar eller slumpmodulerade derivat. Den är en kompakt, linjär monopolsapproximation och dess högfrekvensgräns är avsiktligt inte en kalibrerad mynning/jetmodell. För ett 71 mm utlopp vid 343 m/s är ka cirka 1 vid 1,54 kHz. Vid flera kHz behövs riktverkan och aperturmodell. 
- `--exhaust-input-hz 100..10000` är en separat kontroll för fjärde ordningens ingångslågpass; default 1900 Hz. Ett bredare filter ökar inte CFD:ns upplösning.
- `--acoustic-trace FILE.csv` (stationära engine CLI-scenarier) skriver en rad per accepterat CFD-steg med fysisk tid, rpm, utgående massflöde, volymflöde och lokalt representativt utlopps-p/rho/T samt per-cylinder tryck före väggvärmebidraget, lyft och konservativt massflöde vid avgasventilen. Detta är diagnostik, inte ändrad gasintegration. De gamla tracekolumnerna är intakta.
- `--stem-dir DIR --wav-f32` exporterar även input-filtered, outlet-volume-flow, outlet-mass-flow och pre-mastering. Bankstem har bank 0/1 i vänster/höger. Mastering-stem är lyssnarstereo. I volume-monopole med dry är raw/input-filtered m³/s, pre-IR m³/s² och pre-mastering approximerad Pa. Floatfilerna för källstorheter kan överstiga full skala och är inte nivåkalibrerade ljudklipp.

## Mätresultat

Korta reproducerbara 48 kHz-runs på 3 CPU-arbetare, V8 varm tomgång (6 s), 4000 RPM / pedal 0,55 (3,5 s) och rapid-rev (4 s). Sista 1 s används för stationära mått. Welch 0,25 s, 50 % överlapp, kanalmedelvärde, relativa bandenergier. Stereo RMS/peak för nivå.

| Scenario | Standard crest dB | Monopole 1,9 kHz crest dB | Monopole 4,5 kHz crest dB | Standard/monopole 4,5 kHz, 420–445 Hz relativt total dB | 1–4 kHz standard/monopole 4,5 kHz dB |
|---|---:|---:|---:|---:|---:|
| Varm tomgång | 5,29 | 3,76 | 4,04 | -26,6 / -50,8 | -30,7 / -44,2 |
| 4000 RPM | 6,76 | 6,77 | 6,95 | -1,4 / -57,5 | -24,5 / -22,0 |
| Rapid rev, sista sekunden | 8,1 | 7,7 | 7,8 | -5,5 / -29,3 | -16,7 / -19,7 |

Monopolen tar bort den dominerande artificiella 430 Hz-resonansen vid 4000 RPM men är ännu för fattig på övertoner vid tomgång. Crest factor ökar inte mot den verkliga motorns värden 9,85–12 dB. Vid tomgång har den 21,5 dB mindre energi än standarden i det relativa 4000–8000 Hz-bandet även vid det högre ingångsfiltret. Att lämna den gamla procedur-IR:n på i den nya källan testades vid 4000 RPM separat. Den ökar betydligt den råa nivån; detta är en kontroll, inte en kalibrerad fysisk överföring.

Cellstorlek 20→10 mm, samma V8-scenariot och filter: utloppsflödets relativa energi i 1–4 kHz var -65,8→-64,3 dB vid tomgång, -39,2→-39,3 dB vid 4000 RPM. 4–8 kHz -87,0→-85,5 och -60,8→-61,2 dB. Det betyder att endast den hållna driftpunktens bandenergi i detta test uppfyller den föreslagna 1 dB-indikatorn, medan fas och 5 mm-konvergens fortfarande är öppna. Högfrekvensinnehållet i ventilflödet, jämfört med bankutloppet, är betydligt rikare: exempelvis cylinder 0 vid tomgång har 1–4 kHz -30,3 dB av total energi, mot bank 0 utloppsmassflöde -66,6 dB. Olikheterna omfattar verklig transmissionsdämpning och numeriska fel; de kan inte skiljas helt med två mesh.

Varm tomgång och 4000 RPM standard-PCM är byte-identiska med tidigare standard-WAV. Fysiktrace SHA-256 för experimenten vid 20 mm matchar respektive standard för alla tre scenarier. Vid 10 mm förändras fysiken vilket förväntas. V8/boxer6/inline4 kan exportera den nya källan utan klippning i den begränsade matrisen.

### Gemensam nivåkalibrering

Fast 0,013 PCM/Pa är här vald efter mätning av maximalt ungefär 49,6 Pa internt signalvärde i provmatrisen (0,65 digital peak). Det är visningskalibrering och approximativ strålning, inte kalibrerat SPL. Alternativt AGC-korrigeringsvikt 0,5 med samma basgain och limiterstabilisering. För de två kalibreringsfallen används dry, 4500 Hz och notches none. Det sista väljs för att den fysiska källan inte ska förlora godtyckliga grundordrar.

| Mått | Standard | Monopole fast | Monopole vikt 0,5 |
|---|---:|---:|---:|
| Varm tomgång sista sekund RMS dBFS | -14,7 | -37,11 | -25,36 |
| Full last sista sekund RMS dBFS | -17,53 | -17,50 | -18,71 |
| Full last minus tomgång dB | -2,83 | +19,61 | +6,65 |
| Rapid rev gaspådrag minus post-lift RMS dB (1,5–1,8 / 2–2,5 s) | -0,51 | +14,67 | +5,08 |
| Limiter 10 ms RMS P95–P5 dB, 1,5–5 s | 2,523 | 10,909 | 5,111 |

Vikt 0,5 ger en mer gradvis kompromiss men uppfyller inte preliminärt limiterkrav ≤3,5 dB. Fast gain bevarar stora nivåskillnader men har mycket svagare tomgång. Inget av fallen motiverar standardbyte. Peak för fast sju-scenariomatris som mest -3,74 dBFS, viktad fyr-scenariomatris -3,75 dBFS. Ingen klippning.

## Alternativ akustisk nätverksprototyp (offline)

`scripts/audio_waveguide_reference.py` tar faktisk per-cylinder ventil-massflux och löser ett temperaturfryst linjärt 1D-akustiskt nät med seriekopplade tvåportar, collector-compliance, termoviskös rördämpning, expansion och sidogren. Den använder separat utloppsöverföring, inte samma rörnät i serie med CFD:s utloppssignal. Katalysatorförlust, medelflöde, högre rörmoder, flänsad/mycket komplex mynning, varierande temperatur inom primärrör och crossover är inte modellerade. Högfrekvenser utanför en konservativ planvågsgräns tonas bort. Offline-modellen använder FFT och skyddspadding men dess kausalitet, passivitet och realtidsrealisering är inte verifierade.

Ett analytiskt isolerat kvartsvågstest ger 83,98 Hz för 1,0 m och 70,23 Hz för 1,2 m vid 293,15 K och mynning a=35,5 mm inklusive ändkorrektion. I V8-nätets temperaturfrysta tomgångsmodell flyttar sig tydliga responsmaxima 49,8→42,3, 160,8→134,9 och 316,8→264,2 Hz när rörlängder skalas upp 20 %. Vid 4000 RPM har nätet ett annat mönster pga temperatur/last. Prototypens tomgång har dock 1–4 kHz -7,9 dB relativt total energi, betydligt starkare än referensens -19 till -24 dB. Den måste därför dämpas med fysiskt motiverade komponentförluster och valideras. Först därefter är realtidsrealisering och fusion i ett verifierat frekvensband motiverade. Mekaniska och insugsljud behöver fortfarande egna kalibrerade excitationer. 

## Reproducerbara kommandon

Bygg CPU från repo-roten med projektets build.ps1 (ingen installation över befintlig out). Kört särskild analytisk C++-testmod:

```powershell
build/physical-audio/kinetra_tests.exe configs/v8.json --physical-audio
build/physical-audio/kinetra_cli.exe --engine v8 --scenario warm-idle --seconds 6 --threads 3 --source volume-monopole --exhaust-ir dry --exhaust-input-hz 4500 --mastering fixed --exhaust-gain 0.013 --notches none --wav-f32 --wav captures/monopole-idle.wav
```

Analytiskt test: 100 Hz, 0,005 m³/s amplitud, 1,65 och 3,3 m, direkt + mark, konstantflödessignal och amplitudhalvering. Derivata relativt fel 1,78e-5, tryckets relativa fel 3,4–3,5e-5. Alla riktade tester godkända inom 1 %. CPU-build inklusive CLI och desktop godkänd. Ingen CUDA- eller fullmatrisvalidering ännu.

Artefakter finns under ignored captures/audio-physical-step6. Se run.py (första matrisen), extra.py (acoustic trace och övriga driftfall), fixed.py/weighted.py (kalibrering), metrics.json och waveguide-offline/report.json. Offlineprototypen kan reproduceras med python scripts/audio_waveguide_reference.py efter samma mätinsamling. Listening/monopole4500 innehåller nivåmatchade A/B-klipp efter float-dither; listening/common-gain och listening/weighted-common-gain använder en gemensam global gain inom respektive matris. Waveguide-offline har separat korta nivåmatchade hållutdrag. Ingen hörselbedömning av den nya kandidatens realism är genomförd här.

