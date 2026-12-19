# Akustisk realism – analys och förbättringsförslag

Datum: 2026-12-18
Underlag: read-only analys av `master` (`4378b1d`), Agent 12. Inga kildekoder, byggen eller mätningar ändrades under analysen.

## Implementationsstatus (2026-12-19, Agent 13)

P0-1/P0-2/P0-3/P1-1/P1-2/P1-3/P2-1 Fas A/P2-4/P3-1-grund är implementerade **bakom explicita flaggor**; nuvarande standardljud (legacy AGC/notchar/gate/runner/343.2 m/s/procedur-IR) och zero-load-motor trace är oförändrade och bit-identiska. Efter Agent 14-diagnos är `--audio-candidate` en konservativ legacy-förankrad kandidat (legacy AGC/runner/procedur-IR/flow noise + state-gate och path/temperature-propagation); den avvisade fas-1-kompositen (fixed gain, state gate, path propagation, state-driven flow noise/load mix, outlet radiation, dry modal IR, directivity) finns kvar explicit som `--audio-candidate-full`. Detaljer, flaggor, kalibreringsvärden, A/B- och 48/96-mätresultat, begränsningar och kvarvarande lyssnar-/P3-1-gap finns i [AUDIO_CANDIDATE_DIAGNOSIS.md](AUDIO_CANDIDATE_DIAGNOSIS.md) och [AUDIO_REALISM_PHASE1.md](AUDIO_REALISM_PHASE1.md). Ny harness: `scripts/audio_regression.py`, `scripts/audio_isolation.py`, `scripts/audio_ab_report.py`, golden `tests/audio_baseline_v1.json`/`tests/audio_baseline_candidate_v1.json`/`tests/audio_baseline_candidate_full_v1.json`.

## Sammanfattning

Nuvarande ljudkedja gör flera saker bra: 1D-CFD-nätverket ger per-cylinder avgastryck, cross-plane V8-tändföljd bevaras till utgången, inline6/boxer6-halvordningsundertryckning har regressionsskydd, och den nya procedurmässiga avgaskedjan matchar GM LS hållload-oktavband vid 4 000 RPM. Tomgångsresonansfixen är en fysikalisk rörgeometrikorrigering, inte en ljudworkaround.

De största realismbegränsningarna är strukturella:

1. **CFD-ljudkällan filtreras delvis bort/dubbelfiltreras.** Motorn löser redan heta, variabla, olinjära 1D-rör och utloppsstrålningsimpedans, men standardvägen tar runner-ändtryck, godtycklig förstärkning, fast 1 900 Hz lågpass, syntetisk jitter/luftbrus, fast 343,2 m/s-fördröjning och en identisk 23-läges procedur-IR på båda bankarna.
2. **Mastering döljer fysikalisk dynamik.** Exhaust-AGC (peak leveler) ligger efter den fysikaliska källan; 0,5/1,0-ordningnotchar tar bort lågordningsinnehåll; startup-gaten släpper igenom först efter 750 RPM i 0,18 s och återaktiveras aldrig.
3. **Ingen fordons-/omgivningsmodell.** Lyssnaren är alltid en fix ko-roterande frifältsmikrofon på 1,65 m med direkt + en konstant golvreflektion. Saknar binaural HRTF, luftabsorption, riktverkan, Doppler, kaross-/kupongöverföring, tunnel/reverb, väg-/vind- och aktivt däckljud (syntetisk squeal är avstängd).
4. **Flödesbrus och lastmix är syntetiska och svagt kopplade till motortillståndet.** Jitter/luftbrus och insugsturbulens använder fasta konstanter/filter, och alla lager är på med separata fasta skalor plus AGC.
5. **Validering är ofullständig för den nya kedjan.** Gamla 48/96 kHz- och 12-scenariomatriser föregår den nya avgaskedjan; enda hållload-referensen är en annan GM LS-motor; ingen dokumenterad synkron Audi R8-inspelning eller lyssnarstudie finns.

## Arkitektur- och genomförandebegränsningar

- **DSP ska ligga i `kinetra_core`.** Nya moduler i `include/kinetra/` och `src/` utan Win32/OpenGL/tråd/tidbereoende. WaveOut/ring/device probing stannar i `src/win_audio.cpp`/`src/drive_desktop.cpp`.
- **CLI, desktop och bench duplicerar `Acoustics`/`TireAudio`-uppsättning och mixning.** En gemensam core-fasad (`AcousticPipeline`) bör införas så att offline/CLI/desktop inte divergerar.
- **Driv allt från accepterad fysik-tidsstämpel.** Använd inte renderer-frame-tid eller väggklocka för källa, lyssnarrörelse eller utjämning. Listener/fordonspose ska komma från tidsstämplad fysik eller deterministisk bana.
- **Åtgärda desktop-backpressure/drop först.** Fysiktråden ger upp när state-ringen är full och ljudtråden hoppar tyst över genererade frames när `audio_` är full. Det kan ge värdlastberoende diskontinuiteter olikt offline-CLI. Lägg till explicit overflow/underrun-räkning och testa offline vs desktop-paritet med alltid redo konsument.
- **Prestandabudget:** nuvarande avgassystem kostar ca 0,066 s CPU per simulerad sekund; twin-inlet full-load-fysik ligger redan under realtid. Nytt arbete ska vara förallokerat och block/FFT-baserat; föreslagen budget ≤ ~0,10 s per simulerad sekund för offline-syntes och inga nya CFD-celler för akustik utan profilering.

## Prioriterad roadmap

| Prio | ID | Förslag | Insats | Datagate |
|---|---|---|---|---|
| P0 | P0-1 | Regressionsharness och golden-baseline för nya kedjan | S | Inga; nuvarande captures |
| P0 | P0-2 | Deterministisk fast-förstärkningsväg; ersätt/valbar AGC och ordningsnotchar | S–M | Kontinuerliga källnivåer + lyssning |
| P0 | P0-3 | Start/stopp/cranking-gate som tillståndsmaskin + händelseflaggor | S–M | Startspår + lyssning |
| P1 | P1-1 | Temperatur-/vägupplöst löptid och konfigurationsstyrd motortopologi | M | Befintlig CFD + senare asymmetridata |
| P1 | P1-2 | Fysikalisk utloppsstrålningskälla och rörriktverkan | M–L | Analytiskt nu; mikrofongeometri senare |
| P1 | P1-3 | Tillståndsdrivet flödesbrus och lastberoende insug/avgas/mekaniskt mix | M | Laststegs-/transientinspelningar |
| P1 | P1-4 | Explicit lyssnarram, binaurala ledtrådar och Doppler för världsfix lyssnare | M–L | Analytiskt nu; HRIR/fordons-IR senare |
| P1 | P1-5 | Väg-/vind-/däckbaseline NVH och fysikaliskt omkalibrerad squeal | M–L | Hastighets-/ytinspelningar |
| P2 | P2-1 | Per-cylinder motorevenemang, cranking/limiter/overrun/misfire | M–L | Målmotorns händelseinspelningar/ECU-data |
| P2 | P2-2 | Junction/collector/crossover/routing-förfining och olinjär källvalidering | L | In-duct-/geometri-/källdata |
| P2 | P2-3 | Kaross/chassi/kupéöverföring samt tunnel/reverb/miljö | L | Struktur-/kupé-/miljömätningar |
| P2 | P2-4 | 48/96 kHz alias-, bandbredds- och oversampling-härdning för nya kedjan | M | Baseline-aliasmätningar |
| P3 | P3-1 | Mätt Audi R8-referenskampanj, psykoakustiska mått och lyssnarpanel | L | Externa inspelningar/hårdvara/panel |

### P0-1 – Regressionsharness och golden-baseline

- **Gap:** Nya tester täcker partitionerad faltning, IR-laddning, 48/96-frameantal och källval, men saknar start/stopp-återaktivering, laststegs-gainspårning, limiter-transienthölje, stereo-ILD/ITD och full 48/96-scenariomatris för nya kedjan.
- **Åtgärd:** Utöka `scripts/audio_analysis.py`/nytt `scripts/audio_regression.py`, `scripts/record_scenarios.py`, `tests/validation.cpp`, dokumentation. Mät transient rise/decay/AGC-pumping, stereo/tidsdifferens, per-lager-fingerprint och 48/96-residual.
- **Verifiering:** Bit-identisk PCM vid upprepad identisk körning; frameantal inom ≤2 samples; inga klippta frames; band/ordningsbaseline med föreslagen gräns ≤0,5 dB oavsiktlig försämring; aliasresidual sätts efter första mätningen (förslag ≥6 dB under baseline eller ≤−60 dBFS relativ RMS).

### P0-2 – Fast förstärkning, AGC och ordningsnotchar

- **Gap:** Exhaust-AGC (decay 0,999, target 0,30, gain 1e-9..8) ligger efter faltningen; 0,5/1,0-ordningsnotchar med 2 Hz bandbredd körs efter levelern; `clamp(|rpm|/40)^3` är mättad för allt över ~40 RPM så det är ingen fysikalisk last-/varvtalslag.
- **Åtgärd:** Explicit mastering-konfiguration med kalibrerad statisk gain (eller långsam tillståndsstyrd gain, inte peak-historik), behåll deterministisk soft-limiter, gör notchar valbara/motorspecifika och exponera rå vs masterad diagnostik.
- **Verifiering:** Syntetiskt amplitudsteg: för-limiter-gain konstant inom ±0,1 dB; limiterfall utan AGC-återhämtningshölje; noll klippta frames och peak <0,97; orderanalys före/efter; A/B nivåmatchad band/ordningsrapport.
- **Risk:** Medel (nivåkalibrering/klippning); kräver lyssning.

### P0-3 – Start/stopp/cranking-gate

- **Gap:** `runGate_` låser efter 750 RPM i 0,18 s, fadar in 0,28 s, bypassar om första tillståndet är >750 RPM och återställs aldrig. Gaten påverkar bara avgashöjden, inte insug/mekaniskt/turbulens. Cranking/starter/kompression finns inte som ljudkälla. Den gamla inline6-startartefakten ("prutt") får inte återinföras.
- **Åtgärd:** Tillståndsmaskin off/cranking/running/stopped med re-arm på ignition-off/stall/reset; forma bara den problematiska transienten; lägg till read-only `starterActive`/per-cylinder combustion/fueling-flaggor i `EngineState` (ingen CFD-/fysikändring).
- **Verifiering:** Enhetstester för kallstart, varm start, stall+omstart, ignition-off, reset; ingen gaindiskontinuitet >0,01 per sample; shutdown under −60 dBFS inom definierat fönster; bit-identisk repeat; zero-load-trace oförändrad.

### P1-1 – Temperatur-/vägupplöst löptid och topologi

- **Gap:** Fast `soundSpeed=343.2`; CFD-rören har redan lokal temperatur/variabel våghastighet men `EngineState` exponerar bara medelcollectortemperatur/utlopp. V8-bankfördröjning 0,45 ms/gain 0,86 är hårdkodad; inline6/boxer6 tvingar bankarna till 0/1; inline4 återanvänder V8:s ±0,42 m-positioner trots en aktiv bank; alla cylindrar delar runner/tail-längd och båda bankarna får identisk procedur-IR.
- **Åtgärd:** Read-only akustisk topologisnapshot (per-bank/path löptid eller effektiv våghastighet, aktiva bankar, källpositioner/ruttgain) härledd från `EngineConfig`/CFD eller separat akustikkonfig (undvik att ändra engine config-fingerprint/dyno-cache). Ersätt hårdkodade layoutbranches gradvis; behåll legacy V8 valbart under kalibrering.
- **Verifiering:** Uniform-temperatur löptid matchar \(L/c(T)\) inom 1 %; inline6/boxer6 halvordningsregression bevaras; inline4 saknar spökbank; monoton förskjutning med längd/temperatur; inga bandförsämringar utöver P0-1-baseline.
- **Risk:** Låg för read-only fält; CPU/CUDA-paritet krävs.

### P1-2 – Fysikalisk utloppsstrålning och rörriktverkan

- **Gap:** Standardkällan är bank-summerat runner-tryck + 0,1× dynamiskt tryck med godtycklig skalning och mättad RPM-faktor, följt av 1 900 Hz-lågpass, fast fördröjning, jitter/luftbrus och identisk 23-läges IR. `tailpipe`-källan är bara differentierat utloppsflöde med fast 6,8 kHz-lågpass/0,02 gain, inte utloppsstrålning. CFD:n har redan positiv-real oändlig utloppsreflektion och exponerar utloppsvolymflöde/hastighet/tryck/temperatur.
- **Åtgärd:** Ny `ExhaustSource::outletRadiation` (behåll runner/legacy/`--ir` för A/B): volymflödes-/utloppsaccelerationsskalning, per-cylinder löptid, utloppsriktverkan vs vinkel mellan avgastipp och lyssnare, eventuell varmflödeskorrektion, separat kalibrerad kropp-/mikrofonöverföring från intern rörfiltrering.
- **Verifiering:** Sinusformigt utloppsvolymflöde ger förväntad monopol-/golvreflektionsamplitud/fas; befintliga analytiska rörresonans-/strålningstester behålls; riktverkan mot analytisk formel inom dokumenterad tolerans (förslag ≤1 dB on-axis, ≤2 dB över mätta vinklar); determinism/48-96; mesh-konvergens 20 vs 10 mm rapporteras (nuvarande 250–1000 Hz −0,74 dB, 1–4 kHz −2,27 dB).
- **Risk:** Medel–hög (kalibrerad timbre ändras; kräver A/B/lyssning).

### P1-3 – Tillståndsdrivet flödesbrus och lastmix

- **Gap:** Avgassidans jitter/luftbrus är slumpmässig 10 kHz-jitter ×0,6 med delayklamp 9 samples, 1 % derivatamix och multiplikativ 2 kHz-modulering med fasta konstanter. Insugsturbulens är `0,0025*velocity^2` med cutoff `120+21*velocity` (max 5 500 Hz), utan spjälltryckfall/ventiljet. Alla lager på med fasta skalor och AGC påverkar relativ nivå.
- **Åtgärd:** Byt mot deterministiskt tillståndsdrivna bandbegränsade bruskällor (exhaust jet/luftbrus, insugsorifice/ventiljet, mekaniskt) med fysikaliskt skalningslag och kalibrerbar lastmix; exponera solo/nivådiagnostik.
- **Verifiering:** Noll flöde/last ger noll brus; stationär nivå och hastighetsexponent matchar valt lag inom deklarerad tolerans; laststeg utan klipp; bit-identisk repeat; 48/96; jämförelse mot baseline/referens.

### P1-4 – Lyssnarram, binaurala ledtrådar och Doppler

- **Gap:** `Acoustics` saknar lyssnarpose/riktning; källpositioner är hårdkodade; öron är bara ±0,0875 m med `1/r` och konstant 0,23-golvreflektion; desktop fixerar lyssnaren på 1,65 m offset 0; ingen huvudskugga, luftabsorption eller Doppler; bara `TireAudio` får hastighet.
- **Åtgärd:** Explicit `ListenerFrame`/`SpatialState` i core: ko-roterande fordons-/lyssnarpose vs världsfix lyssnare, deterministisk fysiktidsbunden posehistorik, retarded-time-fraktionell interpolering med oversampling, analytisk sfärhuvud-ITD/head-shadow, frekvensberoende luft-/golvreflektion, tidiga reflektioner. Rendererkameror förblir oberoende.
- **Verifiering:** Syntetisk rörlig sinus Doppler matchar analytisk formel inom 0,1 %; aliasresidual ≤−60 dBFS relativ RMS (förslag); Woodworth-ITD ±90° ~0,65 ms för 0,0875 m huvud inom 5 %; ILD ökar med frekvens/azimut; ko-roterande/statiskt läge ger noll Doppler och kan bevara legacy-vägen.

### P1-5 – Väg-/vind-/däckljud och squeal

- **Gap:** Inga väg-/vind-/rullnings-/broms-/växelvinnoväggar i `AudioMix`. `tireSquealMixEnabled=false`; `TireAudio` är 760–1 350 Hz toner/brus från slip endast, utan rullningsbrus, last-/hastighets-/ytberoende eller per-hjul-position. Desktop skickar bara skalär excitation + hastighet.
- **Åtgärd:** Ny rendereroberoende `VehicleNoise`/`TireRoadAudio` (default av till kalibrerad): deterministiskt rollningsbrus från hastighet, per-hjul last, yt-/grovhetsdeskriptor och stereoposition; vindbrus från relativ vind/hastighet/yaw; omkalibrerad slip-/squealkälla från däckkrafter och kontaktflatsresonans; utöka `AudioMix`/audio-paket med nödvändig state.
- **Verifiering:** Tyst vid nollhastighet; monoton hastighetsskalning matchar vald lag (förslag ±1,5 dB per fördubbling mot mätning); squeal inaktiv under normal autopilot/grepp; avklingning efter slip; bit-identisk repeat; inga klipp; ytbyte ändrar spektrum/nivå.
- **Risk:** Medel–hög; kräver fordonsinspelningar för slutlig nivå.

### P2-1 – Per-cylinder motorevenemang

- **Gap:** Motorn sprutar bränsle när tändning är på, inte limiter och RPM >110; ingen overrun-fuel-cut/DFCO, misfire eller per-cylinder fuel/burn/starter-status; limiter skär alla cylindrar med 180 RPM-hysteres. `EngineState` har bara global `limiter`.
- **Åtgärd:** Fas A (låg risk): read-only per-cylinder combustion/fueling/starter/event-flaggor i `EngineState` för ljud-gating/tester. Fas B (opt-in fysik/ECU, hög risk): konfigurerbar limiterstrategi (hård vs mjuk/per-cylinder), overrun-cut, misfire-testkrok, ev. per-cylinder asymmetri – kräver separat opt-in/rebaseline av zero-load/dyno/autopilot.

### P2-2 – Junction/collector/crossover/routing

- **Gap:** Alla presets använder `crossover=0`; H/X testas bara i tester. Collectorer är 0-momentum lumped tanks; X-crossover använder hårdkodad `area*0.065`-merge-tank och halvlängdsducts. Resonator/crossover har geometri efter idle-fixen, men ljudet summerar cylindrar per bank och applicerar bankväg utan att spatialt lösa crossover/tail-routing. En runner-längd per motor; Audi cross-routing är overifierad; port/blowdown/overlap saknar mätt porttrycksdata.
- **Åtgärd:** Per-runner/per-bank path lengths/areas och validerad crossover/resonator-routing i config; kompakt konservativ junction/1D-gren där CFL/kostnad tillåter; använd P1-2-källa; lägg bara till H/X/Audi-routingpresets efter kalibrering. Behåll defaultbeteende valbart.
- **Risk:** Hög; ändrar fysik/zero-load/torque/dyno-cache; kräver full validering och profilering.

### P2-3 – Kaross/chassi/kupé och miljö

- **Gap:** Endast fix extern lyssnare med direktväg + konstant golvreflektion; mekaniskt ljud är fem fasta strukturlägen 410–3 850 Hz med små vikter och ventilsätesimpulser, inte chassi-/kupéöverföring från motor-/avgaskrafter; båda bankarna delar samma IR; ingen kupé/tunnel/reverb.
- **Åtgärd:** Lyssnarprofiler (extern nära/långt, förare/kupé, trackside); kalibrerade modala/FIR luftburna och strukturburna vägar per källgrupp; ev. avgasyt-/hängarstrålning; enkel miljö-reflektion/reverb från bana/zon/tunnel; deterministiska procedurdefaultar och valfri extern WAV-överföring enligt befintliga IR-regler. Inga tredjepartsassets i repot.

### P2-4 – 48/96 kHz alias och bandbredd

- **Gap:** Endast 2× oversampling och linjär interpolering före 47-tap FIR-decimator; all avgaskonditionering (1 900 Hz-lågpass, fraktionell delay, jitter, derivata/luftbrus, faltning, 0,45 fs-lågpass, notchar, limiter) körs vid utmatningsrat efter decimering. Fasta brus-/strålningsfilter 1 900/2 000/4 700/6 800 Hz. Desktop är låst till 48 kHz; nya 48/96-tester kollar bara frameantal/finithet.
- **Åtgärd:** Nya 48/96-matriser för idle, 2 500/4 000/7 800 RPM-hold, svep, limiter, start/stopp, lager; om residual är materiell flytta olinjära/brus-/faltningssteg till oversamplad grid eller 4×, förbättra anti-alias-FIR och gör cutoffs kalibrerbara. 48 kHz kvar som WaveOut-default; 96 kHz offline-analys valfritt. Mät mot 0,066 s/s-budget.

### P3-1 – Mätt Audi R8-referens, psykoakustik och lyssnarpanel

- **Gap:** Endast GM LS-referens vid 2 500/4 000 RPM; Audi-klipp saknar synkron RPM/torque och mikrofongeometri; ingen mänsklig lyssning av nya kedjan; saknar transienthöljes-, stereo-ILD/ITD-, psykoakustiska (loudness/sharpness/roughness/tonality) och statistiska panelmått.
- **Åtgärd:** Dokumenterad mätprotokoll och externt dataarkiv (utanför git): synkron RPM/torque/CAN, varm idle, steady holds vid flera varv/laster, gas-/laststeg, limiter, start/stopp, ev. coast/flyby; nära/fjärrfältsmikrofoner med position/avstånd/gain, insug och vänster/höger avgassond; binaural förare/passagerare; in-duct tryck/temperatur och strukturaccelerometer/hammar-/högtalaröverföring. Utöka analysskript med transienthölje, stereo ITD/ILD, orderspårning över svep, modulation/roughness, loudness/sharpness/tonality, THD/alias och parad jämförelsestatistik. Blind nivåmatchad A/B/MUSHRA-panel för naturalness, sportiness, comfort, start/limiter/overrun; dokumentera deltagare/statistik.
- **Verifiering:** Reproducerbara kommandon/checksummor; hållvarv ±1 RPM/±3 N·m som tillämpligt; föreslagna mål (t.ex. ≤±2 dB oktavband 80 Hz–10 kHz och ≤±2 dB nyckelordningar efter kalibrering) är förslag tills pilotdata sätter toleranser; panelresultat med konfidensintervall/signifikans.

## Quick wins kontra större satsningar

**Quick wins (små, testbara nu, inga nya målinspelningar):**
- P0-1 regressionsharness + golden baseline.
- P0-2 fast-gain avgaskedja + AGC/notch-kontroll.
- P0-3 start/stopp-gate som tillståndsmaskin + read-only händelseflaggor.
- P1-1 temperatur-/vägupplöst löptid och topologistädning (analytiska tester).
- P1-3 första reducerade ersättning av syntetisk jitter/luftbrus med tillståndsdrivet brus, samt P2-4 mätning först; implementera bara om residual motiverar.

**Större satsningar/forskning:**
- P1-2 full fysikalisk utloppsstrålning/riktverkan och borttagning av dubbel modalfiltrering.
- P1-4 binauralt lyssnar-/Doppler-system, särskilt världsfix flyby.
- P1-5 väg-/vind-/däck-NVH och fysikalisk squeal.
- P2-1 per-cylinder ECU-beteenden (limiterstrategi, overrun-cut, misfire).
- P2-2 junction/collector/crossover/olinjärt nätverk över layouter.
- P2-3 kupé/kaross/chassi-överföring och tunnel/reverb/miljö.
- P3-1 mätt Audi R8-kampanj, struktur-/IR-mätningar och lyssnarpanel.

## Rekommenderad ordning

1. **P0-1** harness/baseline.
2. **P0-2** och **P0-3** (mastering och start/stopp).
3. **P1-1**, **P2-4-mätning** och **P1-3** som nästa reducerade steg.
4. **P1-2** (fysikalisk utloppskälla) med A/B och befintliga analytiska tester.
5. **P3-1** inspelning/panel parallellt från start på grund av lång anskaffningstid; därefter P1-4/P1-5/P2-3 kalibrering.
6. **P2-1/P2-2** som opt-in fysik-/nätverksutveckling med full zero-load/dyno/autopilot-rebaseline.

## Utvalda referenser

- NASA, method-of-characteristics exhaust wave action/nonlinear shock and tailpipe radiation: https://ntrs.nasa.gov/api/citations/19820005954/downloads/19820005954.pdf
- SAE 2005-01-2358, linear acoustic exhaust simulation using nonlinear-simulation source data: https://doi.org/10.4271/2005-01-2358
- SAE 2014-01-2061, IC-engine exhaust/intake acoustic source characterization: https://doi.org/10.4271/2014-01-2061
- SAE 2007-01-2209, intake acoustic source data from nonlinear simulations: https://legacy.sae.org/publications/technical-papers/content/2007-01-2209
- Honda Technical Review, exhaust-pulse/shock and radiation simulation: https://global.honda/en/technical-review/PDF/014-2/014-2_195e.pdf
- DAGA 2017, far-field directivity of an open circular pipe with hot flow: https://pub.dega-akustik.de/DAGA_2017/data/articles/000142.pdf
- Exhaust gas temperature/pipeline resonance examples: https://www.akustinenseura.fi/wp-content/uploads/2023/11/akustiikkapaivat_2023_s358.pdf ; https://digitalcommons.mtu.edu/michigantech-p/11944
- Lighthill jet noise scaling: https://royalsocietypublishing.org/rspa/article/222/1148/1/9213
- Brown & Duda, structural model for binaural sound synthesis: https://www.ee.columbia.edu/~dpwe/papers/BrownD98-binsynth.pdf
- Spagnol & Avanzini, real-time near-field binaural rendering with rigid-sphere HRTF: https://avanzini.di.unimi.it/downloads/publications/spagnol_smc09.pdf
- ICA 2019, moving-source/receiver binaural simulation with retarded time/Doppler: https://pub.dega-akustik.de/ICA2019/data/articles/000238.pdf
- CCRMA Doppler/time-varying delay notes: https://ccrma.stanford.edu/~jos/doppler/doppler.pdf
- Exhaust surface/structure-borne radiation and hanger/structural transfer contexte: https://pub.dega-akustik.de/DAGA_1999-2008/data/articles/001583.pdf ; https://doi.org/10.4271/2011-01-1523
- Tire-road and wind noise speed scaling: https://pub.dega-akustik.de/DAGA_1999-2008/data/articles/001520.pdf ; https://publications.sto.nato.int/publications/STO%20Educational%20Notes/STO-EN-AVT-287/EN-AVT-287-11.pdf
- Exhaust sound-level speed sweep practice and automotive jury evaluation guidance: https://www.sae.org/standards/j1492_202311-measurement-light-vehicle-stationary-exhaust-system-sound-level-engine-speed-sweep-method ; http://www.sandv.com/downloads/0104otto.pdf
