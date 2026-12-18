# Optimerings- och arkitekturaudit

Datum: 2026-12-18
Underlag: read-only statisk analys av `master` (Agent 7 integrerad som `4378b1d`; `master` uppdaterade till `c1d0b60` under analysen). Inga filer ändrades, inga byggen/tester/mätningar kördes och inga aktiva Agent 9/10-worktrees rördes.

## Prioriterad åtgärdslista

| Ordning | Prio | Kategori | Åtgärd | Mätt vs hypotes | Paritetsrisk |
|---:|---|---|---|---|---|
| 1 | P1 | docs/verktyg | En kanonisk baseline-hash/mätningstabell; rätta gamla paritetsutlåtanden; sluta spåra `out/kinetra_drive.exe` | Mätt (motstridiga hash:värden/docs) | Ingen; förutsättning för säkra paritetskontroller |
| 2 | P1 | prestanda | Renderer/HUD CPU-snabba vinster: återanvända `Builder`s, cacha dynograf/HUD-statiska lager, stack-`fixed()`, ta bort döda kopior, en `carOpaque`-uppladdning | Mätt (`profile_build_ms` 1,4–1,8 ms, HUD 0,12–0,48 ms, render CPU 2,4–3,4 ms) | Endast presentation; verifiera captures/loggnycklar |
| 3 | P1 | prestanda/verktyg | Buffra CLI-trace och WAV-skrivning; rapportera I/O/ljudtid separat; ta bort död tire-squeal-excitation per steg | Mätt (trace+WAV förskjuter körning ~8 %; död kod vid inspektion) | Trace/WAV byte-identisk kontroll |
| 4 | P1 | verktyg | Dela/filtrera långa `validation`-sviten, lägg till tider per test; kör oberoende grupper parallellt utan att överboka workers | Mätt (43–188 s för ett enda test) | Låg; behåll assertions/mätvärden identiska |
| 5 | P1/P2 | prestanda | Stäng twin-inlet full-load-gapet: först `--profile` + trådsvep, sedan coupling/pipe-optimering, sedan SoA/multirate-prototyp | Mätt gap 0,87–0,90×; optimeringar är hypoteser tills mätta | Hög för matte/SoA; bevara zero-load/worker/CUDA-paritet |
| 6 | P2 | prestanda/verktyg | Desktop-tråd-/ljudschemaläggning: P-core SMT-överbokning, spinnande dispatch/ljudtrådar, queue-drop; tråd-svep | Hypotes; mätt input: 10 workers på 6 P-cores, starvade ljudblock | Worker-antal output-exakt i fixed-step-tester; desktop-pacing ändras |
| 7 | P2 | prestanda/snabbvinst | Engine optional-work cleanup: audio-only-sensorer, dubbel cylinder-phase, CUDA event-timing per steg | Mätt kodevidens; liten effekt tills mätt | Låg om defaults bevarar utdata |
| 8 | P2 | prestanda | Startup/track-switch-hitch: instrumentera statisk världs-/motor-mesh-rebuild, värm/flytta från UI-tråd, överlappa startup | Rimlig hypotes; startup ~1,3 s; GP-switch-hitch observerad under last | Endast presentation; verifiera switch-FPS/pose/GL-livstid |
| 9 | P2 | underhållbarhet | Refaktorera `drive_desktop.cpp` selector/meny/hit-test-duplicering (särskilt efter Agent 10) och dela monolitiska TU:er; dedupera preset-sektioner/sweep-formel/JSON-parsing | Mätt kodduplicering | Endast refaktor; capture/input-regressioner |
| 10 | P2 | verktyg | Skärp smoke/view-check-trösklar och benchmarktäckning; lägg till forcerat `post_fallback`-test; strukturerad värdlastmetadata | Mätt skriptluckor | Ingen |
| 11 | P2 | ljud | Behåll syntesoptimering konservativ; åtgärda desktop ljudtråds-spinn/queue-drops; lämna avgaskedje-kvalitet till Agent 12 | Mätt synteskostnad ~0,066 s/sim s | Varje FIR-/partitionomordning ändrar PCM |
| 12 | P3 | feature-gap | Däcktermik/slitage/tryck, aero/fordons-/0–100-kalibrering, ljudmätning/lyssning, grafikfeatures, GP-lutning/kerbs, XInput, CUDA small-network/sanitizer | Uttryckliga öppna gap | Fysik-/ljudtrace ändras; ny kalibrering krävs |

## Detaljerade fynd

### P1-1 – Kanoniska paritetsbaselines och motstridig dokumentation

- Flera oförenliga ”aktuella” baselines finns i dokumentationen: `VALIDATION.md` (`3 305 464` byte, SHA `29BC1ACB…D9940F2`), `HANDOFF.md` (`3 307 739` byte, SHA `61DF01EF…698C8CA`) och `PROGRESS.md`/`HANDOFF.md` (`3 963 205` byte, SHA `782E729B…D372F`). Testtider blandar ren och lastbelastad värd (43,42 s vs 187,58 s).
- `PROGRESS.md` påstår att `Engine::stage` cachar varje cylinders wrapped phase, men `src/engine.cpp` räknar `wrap(...)` två gånger per cylinder/steg och `stagePhase_` i `include/kinetra/engine.hpp` är oanvänd.
- `HANDOFF.md` innehåller äldre checkpointlista; `CAR_SIM_PLAN.md`/`ARCHITECTURE.md` blandar äldre single-shadow/1,5×-text med nyare grafikavsnitt.
- Endast `out/kinetra_drive.exe` spåras i `out/`; den är modifierad i huvudkatalogen och `HANDOFF.md` instruerar manuell återställning efter install – lätt att glömma. **Åtgärd:** lägg en ”Current baselines”-tabell överst i `VALIDATION.md` (trace-SHA/bytantal per preset, replay-trace-hash, dyno-cache-fingerprint, rena kommandon/tider med trådantal och lastförbehåll), länka från README/PROGRESS/HANDOFF, datummarkera historiska avsnitt, rätta/implementera phase-cachen, överväg att sluta spåra `out/`-binärer (separat beslut; tidigare användarönskemål om uppdaterad exe finns). **Insats:** låg. **Risk:** ingen. **Verifiering:** regenerera hashar från ren build med dokumenterade kommandon; `git status` ren.

### P1-2 – Renderer/HUD per-frame CPU-spill

- `Renderer::draw` skapar nya `Builder`-vektorer varje frame och reserverar bara `hud`; `Builder::clear()` finns men används inte. `buildCarDynamic` bygger om alla rörliga motor-/upphängningsprimitiv varje frame.
- `animate()` kopierar hela `FrameState` till `visualFrame_` varje frame; medlemmen läses aldrig (död kopia).
- `pollDyno()` låser `dynoMutex_` och kopierar `DynoView`-strängar/vektor varje frame; `tick()` anropar `renderer_->setDynoView(dynoView_)` varje frame och kopierar igen även när kurvan är oförändrad. `drawDynoChart` bygger om statiska axlar/grid/labels/kurvpolylinjer och allokerar strängar varje frame.
- `fixed()` skapar `std::ostringstream` + locale för varje label (~30–40 per frame); ersätt med stackbuffer/`std::to_chars`/`snprintf` och verifiera textavrundning.
- `carOpaque` laddas upp med `glBufferData` tre gånger per frame (närskugga, fjärrskugga, huvudscen); ladda upp en gång och återanvänd VBO:n mellan passen.
- `tireSquealExcitation(...)` räknas varje motortsteg i worker-callback och CLI-ljudcallback trots att `tireSquealMixEnabled` är `constexpr false`; resultatet används inte. Skydda med `if constexpr`/ta bort ur hot callback.

**Påverkan/insats:** snabba vinster kan ta bort en betydande del av ~1,5–2 ms render-CPU/frame (build 1,4–1,8 ms, HUD ~0,2 ms), vilket ger mer CPU-utrymme för fysik/ljud vid full last. **Paritet:** endast presentation; vertexordning måste vara identisk om pixelidentiska captures önskas. **Verifiering:** rena 30 s synliga/dolda V8-captures, fyra-kamera-smoke, PNG-/capture-diff, alla loggnycklar, `profile_build_ms`/`profile_hud_ms`/`render_cpu_ms_avg`/FPS/fysik/underruns.

### P1-3 – CLI trace/WAV-överhead snedvrider benchmarks

- Twin-inlet 8 s headless: WAV-only 8,33 s (0,961×) mot WAV+CSV trace 9,52 s (0,840×) – ~14 % skillnad för 1600 trace-rader.
- `driveTraceRow` formaterar 53 kolumner med `std::ostream <<` varje 5 ms; `WavWriter::append` gör två `word()` med per-byte `out_.put()` (fyra virtuella/sentry-anrop per stereoframe).
- CLI `wall_s` inkluderar trace/WAV-format och ljudcallback; `--profile` visar bara engine-faser, så benchmark med `--trace`/`--wav` blandar fysik med I/O.
- **Åtgärd:** ackumulera varje trace-rad i en återanvänd buffer och skriv en gång (företrädesvis `std::to_chars` efter bevisad byte-likhet mot sparad CSV); buffra WAV-frames i chunkar (t.ex. 4k frames) och skriv en gång med bevarad RIFF-exakthet; lägg till `trace_s`/`wav_s`-tider i CLI-loggning.
- **Paritet:** trace-CSV-hashar används för replay-paritet – behåll byte-identisk formatering; WAV måste matcha tidigare export byte-för-byte. **Verifiering:** kort deterministisk `--drive --record-replay/--play-replay`, jämför trace-SHA; `--scenario full-load --seconds 8 --threads 4` med/utan `--trace`/`--wav`, jämför `rtf`/`wall_s` och tracehash; jämför WAV byte-för-byte.

### P1-4 – `validation`-sviten är ett långt CTest-fall utan tids-/filterkontroller

- `tests/validation.cpp` är ~3 327 rader; `main` kör alla checkar sekventiellt i en executable/CTest-post. Tider: CPU 187,58 s, CUDA 146,60 s (belastad värd), ren CPU 43,42 s.
- Dominerande loopar: `idleGovernorPresets` (5 motorer × drive idle/rev-release/standalone start), `shiftSchedule` (5 motorer × 2 växellådor fullgaslaunch), `driveSession`, keyboard-integration/manual launch och en riktig inline4-dynosvep. Varje `DriveSession` skapar spinnande worker-pooler; inga per-test-tider eller testnamnsfilter skrivs ut.
- **Åtgärd:** lägg till `--only NAME`/`--fast`/`--list` och elapsed-tider per test; dela oberoende tester i separata CTest-fall (eller gruppera snabba/långsamma) så `ctest -j` kan köra dem samtidigt med begränsade worker-antal; behåll fullsviten som release-gate. **Koordinera med Agent 9/10** eftersom båda redigerar `tests/validation.cpp`.

### P1/P2-1 – Twin-inlet full-load realtidsgap

- Headless twin-inlet full load når 0,890–0,904× realtid på 4 workers; desktop 60/120 s når 0,872–0,873× och starvar 4 065/7 913 256-frame-block trots ~60 FPS. 120 s desktop-profil: 77,36 s CFD / 22,61 s coupling / 10,35 s termodynamik – ~92 % av väggtiden i engine-worker.
- **Coupling-spill (~25 % av engine-profilen):** `Engine::stage` kopierar all state/vektorer varje försök, räknar cylinder-`phase` två gånger (`stagePhase_` oanvänd), anropar `valveLift`/`restriction` per cylinder och räknar audio-only `exhaustRunnerDynamic` med `std::pow`/`soundSpeed` per cylinder varje steg (används bara av `src/audio.cpp`). Dubbel fas och audio-sensor-gating är lågrisk och bör göras först; djupare algebraändringar i `restriction`/`orifice`/`valveLift` måste bevara operationsordning eller acceptera trace-ändring.
- **Pipe-kernel/layout:** `Pipe` lagrar fyra `Gas`/`Primitive`-arrayer + 6-fälts `PipeCell` i AoS; AVX2 använder gather/scatter via 4×256-bit-loads/transposes inkl. skalära `_mm256_setr_pd`-gathers för varje cellfält i RK, plus per-pipe scalar boundary flux. Twin V8 har 22 korta rör (~400 celler), så per-pipe setup/ände och transposes är kandidat-hotspots. SoA eller vektorisering över rör/sammanslagna korta pipelines är vägen men en stor omskrivning.
- **Tråd/bindning:** se P1/P2-2. Multirate-koppling är forskning och kräver konvergensbevis mot nuvarande 20 mm/10 mm-resultat.

### P1/P2-2 – Desktop P-core-överbokning, spinn och queue-drops

- `defaultWorkerCount` räknar `performanceLogical` (SMT-logiska trådar = 12 på i5-12600K) och returnerar `capped - 2` = 10; desktop använder detta när `--threads` utelämnas. `Dispatch` pinnar caller/workers till hela performance-masken och workers spinnar upp till 4800 `_mm_pause` mellan stages.
- Desktop ljudtråd busy-yieldar på tom `AudioPacketRing`; `push` yieldar när full; ljudframes släpps tyst när `audio_.size() >= 16384`; worker ahead-gren låser/låser upp mutex och `Sleep(1)`.
- **Hypotes att mäta:** färre default-workers / pinna ljud+UI bort från P-cores / ersätta audio-yield med blockande väntan (eller begränsad adaptiv spin) kan förbättra desktop full-load-fysik och undvika starvation/slöseri utan att sänka throughput under optimum (solver kan redan mättas kring 4–6 workers; äldre single-inlet: 4/5/6 = 0,871/0,909/0,925×).
- **Verifiering:** desktop 30/60/120 s twin-inlet-captures vid `--threads 4/6/8/10` (logga `physics_factor`, `audio_underrun_blocks`, `audio_device_queue_drains`, FPS, `render_cpu_ms_avg`), CLI 8 s headless-svep per trådantal, `drive3d_smoke.ps1`; ändra inte CLI-default utan dokumentation.

### P2-1 – Startup- och motor-/banbytes-hitch

- `layout()` skapar renderer på UI-tråden och kör warmup + `glFinish()`, men `chooseTrack()` anropar `Renderer::rebuildTrack()` på UI-tråden (GP ~130k statiska vertices) och regenererar hela statiska världen/minimapen. `chooseEngine()` rensar cachade bilmeshar; nästa frame bygger om dem utan warmup. `startEngineSession()` blockerar före fönstret visas medan ljudringen primas (upp till 1,5 s timeout).
- **Åtgärd:** logga tider för track-world-build/upload, statisk bil-rebuild och sessionspriming; överlappa renderer/font/shader-warmup med worker-/ljudpriming; cacha per-bana statisk värld/minimap eller bygg asynkront; värm om efter motorbyte; verifiera inga GL-läckor/handles vid upprepade byten. **Paritet:** endast presentation; pose-checks (`validate_vehicle_views.py`) säkerställer att geometrin matchar fysiken.

### P2-2 – Engine optional-work och CUDA-timing

- Audio-only-fält (`exhaustRunnerPressure/Dynamic`, `mechanicalForce`, `valveSeatVelocity`) räknas varje accepterat steg men används bara av `src/audio.cpp`; CLI/headless utan `--audio` och många tester betalar ändå för per-cylinder `pow`/`sqrt`-dynamic pressure. Lägg till opt-out sensorflagga med default på (desktop/ljud behåller exakt beteende; CLI/bench/tester utan ljud kan hoppa över) och cacha cylinderfasen via `stagePhase_`.
- CUDA registrerar alltid events och anropar tre `cudaEventElapsedTime` per kopplat steg trots att `Engine` bara läser timing när `detailedProfiling_` är sant. Gata event-recording/mätning på profileringsflagga (aktivera i `--profile`).
- `computeDynoCurve` kopierar `engine.state()` två gånger per steg; använd `const auto&` där livstiden tillåter (mindre).
- **Paritet:** verifiera default full trace-SHA identisk, ljud-PCM identisk med sensor på, `cuda_parity`/`cuda_engine_conservation`, `--profile`-fält fortsatt ifyllda.

### P2-3 – Underhållbarhet: monolitisk desktop-TU, selectorduplicering, preset-/config-drift

- `src/drive_desktop.cpp` är ~5 070 rader/~270 kB i en TU: GL-loader/math/Builder, HUD-primitiv, worker/ljud, renderer, Win32-app/HUD-läge, med stora implementation-headers inkluderade i anonym namespace. Dela i renderer/HUD/track-viz/app/worker-TU:er för snabbare kompilering och testbarhet; undvik include-hpp-i-anonym-namespace-mönstret.
- Selector-UI är upprepad fem gånger: knappkonstanter, WM_LBUTTONDOWN-hit-tests, WM_LBUTTONUP-dispatch, popup-menyer (`openTrackMenu`/`openGearboxMenu`/`openEngineMenu`) och HUD-knappritning. **Agent 10 lägger till ytterligare en selector i samma fil; faktorisera till en datadriven selector-tabell/menuhjälpare efter integration.**
- Två JSON-parsers samexisterar (`src/config.cpp` engineschema vs `src/presets.cpp` full parser); konsolidering önskvärd men riskabel för felmeddelandetester – skjut upp.
- `configs/r8-oval.json`, `r8-gp.json`, `r8-drag.json` duplicerar identiska vehicle/tire/suspension/driveline-block (~första 74 raderna); ändringar måste replikeras tre gånger och Agent 9/10-förändringar förstärker problemet. Föredra track-only-deltan eller generera fulla presets från en kanonisk bas + test att gemensamma sektioner matchar.
- Full-load-sweep-konstanter/ramp dupliceras mellan `include/kinetra/scenario.hpp` och `src/dyno_curve.cpp`; faktorisera med bevarad exakt aritmetikordning så dyno-cachevärden inte ändras.
- `evaluateKeyboardShiftGate` speglar `DriveSession`-kandidatregler; Agent 9/10-ändringar måste hållas i synk (tester täcker bara nuvarande regler).

### P2-4 – Verktygsrobusthet och saknad instrumentation

- `scripts/drive3d_smoke.ps1` godkänner exit 0 + icke-tom logg + BMP och trycker FPS/fysik/underruns men failar inte på låg FPS, starvade block eller `post_fallback=1`. `scripts/validate_vehicle_views.py` kräver FPS>=55, pose/resolution och error men ignorerar `audio_underrun_blocks`, `physics_factor`, `post_fallback`, `post_hdr` och starved counts.
- `scripts/benchmark.ps1` täcker bara bench-desktop `kinetra.exe`/`configs/v8.json`; ingen twin-inlet-, drive-läge- eller per-run last-/trådmetadata; `build.ps1` kör `ctest` sekventiellt utan timeout/filter.
- Saknad instrumentation: inga fass-timers i `DriveSession::advance` eller desktop worker publish/advance; inga startup-/switch-tider; `--profile` täcker bara `Engine`-faser; CLI `wall_s` inkluderar trace/WAV (P1-3); validation saknar per-test-tider; `post_fallback`-vägen är implementerad/loggad men aldrig körtestad.
- **Åtgärd:** valfria tröskel/JSON-sammanfattning i smoke/view-check-skript, tvinga noll underruns och `post_fallback=0` i rena acceptanskörningar, lägg till drive-/desktop-benchmarkdrivrutin med tråd/config/bana-metadata, `--force-post-fallback`-körtest, per-test-/fass-tider. **Verifiering:** kör skript mot befintliga captures/loggar med förväntade pass/fail-trösklar.

### P2-5 – Ljudoptimeringsomfång och risker (koordinera med Agent 12)

- Avgaskedje-syntesen är bara ~0,066 s per simulerad sekund i hållload-CLI-körningar – syntesen är inte huvudflaskhalsen. Desktop `AudioPacketRing` (8192 poster) busy-waitar med yield, audio-thread yieldar och släpper frames vid `audio_.size() >= 16384`. `PartitionedConvolver::process` kör 128-tap direkt FIR i double per sample; WAV skrivs per byte. Full-load twin CPU starvar uppspelning när fysiken <1×, så huvudfixen är P1/P2-1/P1/P2-2, inte mikrosyntes.
- Åtgärda desktop ljudtråds-spin/queue och WAV-buffring efter mätning av CPU-andel; undvik att ändra FIR-tapordning/partitionsstorlekar utan att rerräkna/rerendera baselines (PCM-avrundning ändras). Akustiska kvalitetsgap ligger i Agent 12-spåret.

## Snabba vinster

1. Sluta spåra/återställ `out/kinetra_drive.exe`; lägg till kanonisk baseline-hash/testtidstabell (P1-1). (Separate beslut kring tidigare exe-önskemål.)
2. Ta bort döda `visualFrame_ = frame`-kopior; persistera/reservera `Builder`s; cacha `DynoView` per revision och hoppa över `setDynoView` per frame; cacha statiskt dynograf-lager; ersätt `fixed()`-ostringstream med stackformatering.
3. Skydda `tireSquealExcitation` med `if constexpr (tireSquealMixEnabled)`; hoppa över att konstruera `TireAudio` när den är avstängd.
4. Cacha cylinder-wrapped-phase i `Engine::stage` via befintliga `stagePhase_`; hoppa över audio-sensor-`pow` när ingen ljudkonsument finns (flagga default på).
5. Buffra WAV-skrivningar och trace-rader under bevisad byte-likhet; lägg till separata tidfält.
6. Gata CUDA `cudaEvent`/`cudaEventElapsedTime` bakom profilering; verifiera att CUDA-program/resultat är oförändrade.
7. `const auto& state = engine.state()` i `computeDynoCurve`; beräkna `dynoConfigFingerprint` en gång i `parseDynoCurveCache`.
8. Lägg till per-test-elapsed/filter i `validation`-main; tröskelkontroller i smoke/view-check-skript.

## Uppskjutna feature-gap (inte ren optimering)

- **Däcktermik/slitage/tryck:** ingen temperatur-/tryck-/slitagestate i `src/tire.cpp`/`vehicle.cpp`; kräver per-hjul termisk state från slip-/rullenergi, kylning, tryck-/last-/friktionskoppling, energibalansvalidering och kalibreringsmätningar. Ändrar alla drive-traces/varv.
- **Fordons-/aero-/upphängnings-/drivline-/0–100-kalibrering:** parametrar är fortfarande provisoriska; `downforce_area_m2: 0`; endast analytisk downforce-validering. Kräver coast-down/skidpad-/accelerationsdata och reproducerbar kalibreringsharness.
- **GP-höjd/lutning och kerb-fysik:** `Track::surface`-slope kommer bara från banking; GP-höjd bär väghöjd/banking utan longitudinell lutningskraft; kerbs/run-off visuella utom grepp/barriärgränser. Ändrar GP-varv/traces.
- **Ljudmätning/kvalitet:** mänsklig lyssning, uppmätt R8-inspelning, 2 500 RPM 1–4 kHz-överskott/svag 6.5-ordning, reviderad 48/96 kHz-matris, valfria däck-/väg-/vind-/transmissionslager; överlappar Agent 12.
- **Grafikfeatures:** fast dagsljus/himmel, inga tid-på-dygnet, två bilföljande kaskader utan temporal stabilisering, halvupplöst SSAO, ingen temporal AA/reflektion-sprobe/RT/dynamisk värme/partiklar, lågpolyprocedurscen; `post_fallback` aldrig körtestad – lägg till forcerat fallback-test först.
- **Hårdvara/robusthet:** fysisk XInput-test, ghost hot-reload, Compute Sanitizer blockerad av WDDM-värdgränssnitt, small-network CUDA-synk/throughput, utökade GPU-sanitizer-/renderer-portabilitets-/läckkörningar, 120 s minnessteg nära 27 s oförklarat.

## Överlapp och schemaläggning

- **Agent 7** är redan integrerad (`4378b1d`); `drive_desktop.cpp` innehåller nu `KeyboardInputFilter`/shift gate/loggfält. Selector-refaktor och HUD-/build-snabba vinster rör samma fil; koordinera efter eventuella keyboard-uppföljningar. `evaluateKeyboardShiftGate` duplicerar `DriveSession`-regler och bör kontrolleras mot Agent 9/10.
- **Agent 9** ändrar aktivt shift-logik/tester i `src/drive_session.cpp`, `tests/validation.cpp`, docs. Gör validation-harness-split/timing och doc-baseline-tabell före eller efter merge, inte samtidigt med deras testredigering; verifiera shift-tester efter integration.
- **Agent 10** lägger aktivt till HUD-selector/F4/CLI `--driveline` i `drive_desktop.cpp`, `cli.cpp`, presets/docs. Selectorn kommer att duplicera befintliga selector-/meny-/hit-test-block; gör generisk selector-refaktor som uppföljning efter integration, håll CLI trace-buffring merge-vänlig.
- **Agent 12:** undvik att duplicera dess feature-roadmap; ljudrelaterade optimeringsfynd här är begränsade till WAV-buffring, desktop tråd-spin/queue-drops och optional audio-sensor-compute, inte akustisk kvalitet/features.

## Rekommenderad ordning

1. Frys kanoniska baselines/docs och överväg att sluta spåra binärer.
2. Presentation/CLI/output-snabba vinster (låg paritetsrisk).
3. Validation-harness timing/filter-split (efter att Agent 9/10-redigeringar landat).
4. Engine-profil + trådsvep + lågrisk coupling/audio-sensor/CUDA-timing-cleanup.
5. Desktop tråd-/ljudschemaläggning och startup-/switch-arbete.
6. Selector-/arkitektur-/config-dedupe-refaktorer.
7. Medvetna SoA-/multirate-solverexperiment gated av paritet och mesh-studier.
8. Feature-/kalibreringsbacklog.
