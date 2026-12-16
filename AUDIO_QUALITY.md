# Audio quality

## Sources and processing

Primary intake and exhaust sources are CFD boundary volume velocities. A time derivative produces compact monopole radiation. Each open duct uses a frequency-dependent acoustic impedance, and a separate diffraction low-pass approximates the finite radiator. Independent path delays and gains model each outlet and each active inlet at both ears. The two intake sources are positioned on opposite sides in twin mode. Their signed flows stay separate through radiation, resampling, turbulence and stereo propagation. The short acoustic impulse response contains direct and floor-reflected arrivals. Its sparse convolution keeps primary pipe resonances in the CFD. The stochastic flow layer is seeded and follows local flow velocity. Five damped modes use cylinder force changes and actual valve seating events to approximate structural sound.

Adaptive source points are interpolated on a 2× output clock and passed through a 47-tap Blackman-windowed sinc filter before decimation. DC removal, fractional delays and a smooth output nonlinearity manage the recording signal. The WAV exporter supports 48 and 96 kHz stereo. The desktop uses 48 kHz PCM with selectable buffer sizes and a lock-free producer-consumer ring. The Win32 playback thread uses preallocated buffers and an event-driven device interface. On source starvation it fades and counts the affected blocks.

## Automated evaluation

`scripts/record_scenarios.py` generates twelve operating scenarios with a synchronized engine trace, stereo PCM, spectral statistics and a plot. `scripts/audio_analysis.py` supports windowed spectral and order analysis, cycle-level variation, quiet-window RMS, clipping counts and high-band energy. Its reference mode reports level-matched band differences. The oversampled comparison uses an offline low-pass before decimation and reports the aligned residual. That residual combines resampling, source-model and spectrum differences. The transfer mode estimates magnitude, phase and coherence from a synchronized excitation and output pair.

The crossplane V8 produces a strong fourth crank order when both banks are heard together, with uneven pulses on individual banks. This verifies the central firing cadence. Absolute reproduction of the cabin or near-field sound requires calibrated microphone positions, outlet radiation transfer functions, structural measurements and comparable recordings.

The 48 kHz single-intake matrix with the active cam map contains 12 recordings totaling 64.4 seconds. It had zero clipped frames. The loaded sweep measured −18.5 dBFS stereo RMS and −5.1 dBFS peak. The limiter clip reached approximately 8,265 RPM, measured −22.1 dBFS RMS and peaked at −4.2 dBFS. The shutdown scenario ended at 0 RPM. The full matrix, traces and diagnostics were generated into `captures/vvt-audio`.

The single-intake temperature-dependent option completed its own 12-scenario, 64.4-second matrix at 48 kHz. All clips were stereo PCM with zero clipped frames. The full-load sweep measured −18.3 dBFS stereo RMS and −5.1 dBFS peak. Fourth crank order remained the strongest measured harmonic during the 6.8–7.6 s hold. The limiter reached 8,262 RPM and the shutdown reached zero RPM. These runs completed 5,077,224 coupled steps with zero numerical fallbacks or retries. The recordings and traces are in `captures/thermo/release/audio`.

The twin-inlet reference preset completed all 12 scenarios at 48 kHz stereo. The clips total 64.4 s, with zero clipped frames, first-order fallbacks or timestep retries across 5,147,504 accepted steps. The full-load sweep measured −18.2 dBFS stereo RMS and −4.9 dBFS peak. Its WAV and the starter clip are checked into [examples](examples/README.md). The full matrix is in `captures/intake-layout/release/audio`.

In the 6.8–7.6 s hold the intake-only stereo RMS was −41.4 dBFS for the single inlet, −37.0 dBFS for the shared 69 mm layout and −33.7 dBFS for the split 69 mm layout. These are simulator measurements with the same listener settings. The twin shared 48 and 96 kHz runs produced byte-identical engine traces. After alignment and offline low-pass decimation, the 48/96 kHz residual was −70.7 dBFS against a −37.0 dBFS reference. This residual includes filter and interpolation differences along with any aliasing.

The exhaust-only 48/96 kHz startup comparison used the 0.2–0.8 s window with the same simulated states. After offline low-pass decimation and a five-sample alignment, the RMS residual was −78.0 dBFS against a −34.2 dBFS reference. This check covers the exhaust chain and describes the combined resampling residual in that run. It provides limited evidence about loaded high-frequency aliasing.

The corresponding active-map exhaust-only comparison used the 6.8–7.6 s full-load hold near 8,110 RPM. The 48 and 96 kHz runs produced byte-identical engine traces. With the same offline filter and alignment, the RMS residual was −49.1 dBFS against a −17.1 dBFS reference, approximately 32 dB below the reference. The residual includes differences in filter response and interpolation as well as any aliased energy. Neither recording clipped.

The 20 mm and 10 mm full-load mesh study used the same exhaust-only microphone model at 48 kHz. With active phasing, the finer mesh changed window RMS from −16.57 to −17.42 dBFS near 8,110 RPM. Energy in the 250–1,000 Hz and 1–4 kHz bands decreased by 0.74 and 2.27 dB. The fixed-cam run near 8,037 RPM gave corresponding decreases of 0.86 and 2.06 dB. All four windows had zero clipped frames. Perceptual quality still needs a measured reference at comparable speed and load.

## Comparative listening and limitations

Ange Yaghi's reference uses delay, filtering, convolution and externally supplied impulse responses. Audi documentation supplies the mechanical and rated performance targets. A Car and Driver clip and a Revo chassis dyno video provide qualitative 4.2-litre V8 examples. The available clips lack the synchronized torque, RPM series and microphone geometry needed for equivalent measurements. Audi documents a separate acoustic roller-dynamometer recording of the early R8 for Gran Turismo 5, with the recording and operating traces still unavailable to this project. [Engine Simulator source](https://github.com/ange-yaghi/engine-sim), [Car and Driver R8 clip](https://www.youtube.com/watch?v=xGpoiimS9yc), [Revo dyno video](https://www.youtube.com/watch?v=FoTSTH9fM1Q), [Audi annual report, page 18](https://www.audi.com/content/dam/gbp2/downloads/report/annual-reports/2008/en/2008_audi_annual_report.pdf#page=20).

The Procedural Engine Sounds Dataset provides labelled speed and torque tracks for testing analysis tools on resynthesized audio. A separate public garage dataset contains measured idle and light-acceleration audio across vehicles. Physical validation still needs recordings of the stock 4.2-litre R8 with comparable speed, torque and microphone geometry. [Procedural Engine Sounds Dataset](https://rdoerfler.github.io/procedural-engine-sounds-page/), [measured garage recordings](https://zenodo.org/records/18777405).

The four-worker CPU reported zero software underruns during the earlier 60-second single-inlet full-load desktop capture with the active cam map. The corresponding queue estimate was 56.5 ms at capture. The current twin-inlet reference runs below the real-time output rate under the same scenario and does report starved blocks; see [throughput and software underruns](AUDIO_QUALITY.md#throughput-and-software-underruns). The coupled CUDA path still underruns on this small engine.

Remaining acoustic work includes measured structural modes and impulse responses, outlet directivity beyond a compact radiator, a tighter source-domain aliasing validation and human listening to the matched pairs. At low simulation speeds playback is muted while recording retains the engine's physical timebase. Recording playback remains independent of workbench frame rates.

## Playback latency

`kinetra_latency` sends quiet 36 ms chirps through the same PCM ring and WaveOut player used by the desktop. It timestamps each marker at queue insertion using the Windows performance counter. The capture code identifies the exact render endpoint from the WaveOut device ID and reads the native WASAPI mix format. It matches each chirp at the capture sample rate and computes latency from the first matching sample's packet timestamp plus its offset in that packet. The search covers 0–600 ms after each marker and requires a normalized correlation of at least 0.70. Unreliable timestamps and discontinuous packets split the search into separate spans. The report retains individual marker delays, correlation, ring depth and capture and playback error counters. [Endpoint ID mapping](https://learn.microsoft.com/en-us/windows/win32/coreaudio/endpoint-id-strings), [WASAPI loopback](https://learn.microsoft.com/en-us/windows/win32/coreaudio/loopback-recording), [capture clock](https://learn.microsoft.com/en-us/windows/win32/api/audioclient/nf-audioclient-iaudiocaptureclient-getbuffer).

```powershell
./out/kinetra_latency.exe --devices
./out/kinetra_latency.exe --block 512 --queue 1920 --trials 12
```

The default test measures from Kinetra's playback ring to the Windows render loopback point. On a virtual endpoint the measured path can end before a downstream mixer or transducer. For a wired measurement, connect the selected output to a line input, identify both device numbers with `--devices`, and pass `--device` and `--input`. This mode uses the timestamped input stream, including its capture delay. Measuring the acoustic route requires a microphone placed at a known distance and the same explicit input option. The command retains the signal in memory during the measurement and saves no recording. The device test measures playback transport using injected chirps. Engine integration, acoustic rendering and the simulated source-to-listener propagation run upstream of the measurement point.

Measured on the target host through the default output (WaveOut device 0) and its WASAPI render loopback at 96 kHz, eight channels, with 48 kHz stereo playback. Each row used 12 trials. Latency runs from ring insertion to the loopback point and therefore includes the ring frames ahead of the marker as well as the device queue. `buffers` is `playbackBufferCount(block)`. The ring is kept topped up by a 1 ms helper thread, not by the engine, so the shallow-ring row isolates buffer starvation.

| Block frames | Buffers | Target ring frames | Detected | Median ms (min–max) | Starved blocks | Device queue drains |
|---:|---:|---:|---:|---:|---:|---:|
| 256 | 6 | 1,920 | 12/12 | 62.0 (53.3–67.2) | 0 | 0 |
| 512 | 3 | 960 | 11/12 | 38.9 (31.2–54.5) | 300 | 0 |
| 512 | 3 | 1,920 | 12/12 | 63.2 (56.7–77.6) | 0 | 0 |
| 512 | 3 | 2,880 | 12/12 | 85.8 (75.4–95.9) | 0 | 0 |
| 1,024 | 3 | 1,920 | 12/12 | 88.7 (80.5–106.8) | 0 | 0 |

A 32 ms device queue (three 512-frame buffers) plus a 40 ms ring measured about 63 ms median in this configuration; the 960-frame ring lost frames because its refill thread cannot keep a 32 ms device queue fed, and the 1,024-frame block buys a 64 ms device queue at a cost of about 25 ms. Matching correlation was 1.000 for most trials; the starved 960-frame ring produced lower correlations and one missed marker. The 60 ms median agrees with the desktop queue estimate (about 56 ms with a full 40 ms ring), and the difference is the pre-roll and loopback timestamp path.

### Throughput and software underruns

The player reports starved blocks separately from device-queue drains. At constant properties the earlier single-inlet reference advanced 8 simulated seconds in 8.20 wall seconds in the headless CLI (0.976×) and reported zero underruns in the 60-second single-inlet desktop capture at 0.997×. On the current build, three headless 8-second twin-inlet runs took 8.85, 8.99 and 8.85 wall seconds (0.890–0.904×), while three single-inlet runs took 8.32, 8.43 and 8.22 seconds (0.949–0.973×); adding WAV or CSV output shifts individual runs by several percent. Desktop full-load captures with the twin-inlet reference advanced 52.606 simulated seconds in 60.35 wall seconds (0.872×) and 105.376 in 120.71 (0.873×). Those two desktop runs reported 4,065 and 7,913 starved blocks of 256 frames, with zero device-queue drains. A 30-second warm-idle capture advanced 30.02 simulated seconds in 31.3 wall seconds including startup and reported zero starved blocks. The zero-underrun acceptance condition therefore holds only while steady-state simulated time keeps pace with the 48 kHz output clock; the twin-inlet full-load operating point currently does not. The playback path correctly exposes the deficit instead of hiding it, and the performance gap remains an M6/M9 open item.

## Held-load comparison with Engine Simulator

The headless CLI holds the V8 with a passive brake and a fixed pedal command. The first 0.9 s uses the starter. The pedal ramps from 1.05 to 1.35 s and the controller regulates the filtered crank speed with up to 650 N·m of brake torque. Settle before measuring. A low pedal command may fail to reach the requested speed, and the engine can overshoot during startup. The CSV records realized speed and applied brake torque in physical time. Use mean brake torque over the same samples as the audio to match load across simulators. Pedal position and absorber settings describe different quantities.

The comparison uses Kinetra's default twin-inlet Audi preset, exhaust-only, 1.65 m nominal virtual microphone distance, and Ange Yaghi's stock GM LS V8 preset. Both model crossplane V8s. The GM preset has a 96.0 mm bore and 92.0 mm stroke, about 5.33 L from its source dimensions, and its own exhaust transfer function. Kinetra uses 4.16 L and its modeled duct radiation and reflection. Absolute crank torque is matched, so the two engines still operate at different mean effective pressures. The difference in geometry and microphone transfer limits what the comparison can establish. [GM LS source preset](https://github.com/ange-yaghi/engine-sim/blob/85f7c3b959a908ed5232ede4f1a4ac7eafe6b630/assets/engines/atg-video-2/07_gm_ls.mr), [headless recorder](https://github.com/Vangardo/engine-sim-unity-audio).

| Target RPM | Mean RPM Kinetra / GM LS | Mean brake N·m Kinetra / GM LS | Strongest crank order Kinetra / GM LS | Kinetra minus GM LS at 4–10 kHz |
| ---: | ---: | ---: | ---: | ---: |
| 2,500 | 2,500.082 / 2,500.000 | 271.50 / 270.09 | 4 / 4 | −11.9 dB |
| 4,000 | 4,000.144 / 4,000.000 | 455.12 / 452.63 | 4 / 6.5 | −6.0 dB |

Each row covers two seconds. The absolute mean differences were below 1 RPM and 3 N·m at both conditions. Kinetra's instantaneous speed ranged from about 2,491 to 2,508 RPM and from 3,991 to 4,008 RPM. The GM LS reference constrains speed and can briefly motor the shaft within a cycle. The compared mean torque was positive in both. The table uses bands from Hann spectra after mono RMS matching. Engine orders use complete angle-synchronized 720° cycles with a rectangular window so adjacent half orders remain independent. Kinetra also measured 21.1 dB higher in the 20–80 Hz band at 4,000 RPM. These differences describe the two configured exhaust outputs. They provide targets for isolating bank balance and transfer response once measurements of the Audi are available.

The headless reference reader initially saturated at unity playback gain. The patch sets a fixed 0.125 output gain before 16-bit quantization and records raw PCM before looping and bank normalization. Gain control remains fixed. In the final comparison windows all four source clips had zero clipped frames. The exported mono pairs have 10 ms fades, attenuation only and a −1 dBFS peak ceiling. Their levels measured −29.32 dBFS and −23.74 dBFS RMS, with each pair matching to within 0.001 dB after quantization. Compare firing cadence, bass weight, treble and cyclic variation in these clips. Starts, changes in load, and limiter transitions require separate listening passes.

A repeat of the 4,000 RPM GM LS run reproduced the telemetry byte for byte. Its PCM differed by up to five 16-bit counts and the measured band differences changed by at most 0.0011 dB.

### Reproduce the two pairs

Run the following from the Kinetra root in a Visual Studio developer PowerShell with CMake and Ninja. Source and generated audio stay in ignored directories. The Engine Simulator impulse response in this preset was sampled at 44.1 kHz. Kinetra runs at its native 48 kHz. The analysis uses each recording's actual sample rate.

```powershell
$capture = (New-Item -ItemType Directory -Force captures/dyno-compare).FullName
$source = Join-Path $PWD.Path 'build/ange-source'
git clone https://github.com/Vangardo/engine-sim-unity-audio.git $source
git -C $source checkout --detach 77080ca72765e72123038b916af9950e29793728
git -C $source apply --unidiff-zero (Join-Path $PWD.Path 'scripts/ange-raw-dyno.patch')
cmake -S $source -B "$source/build/release" -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_DEFAULT_CMP0141=NEW -DCMAKE_MSVC_DEBUG_INFORMATION_FORMAT=Embedded
cmake --build "$source/build/release"

$runtime = "$source/ThirdParty/engine-sim-runtime"
$preset = "$runtime/assets/engines/atg-video-2/07_gm_ls.mr"
foreach ($point in @(@('2500','0.18','0.24','024'), @('4000','0.55','0.35','035'))) {
    $rpm, $pedal, $referencePedal, $loadCode = $point
    $ours = "$capture/kinetra-$rpm"
    $reference = "$capture/ange-$rpm"
    & ./out/kinetra_cli.exe --threads 4 --scenario dyno-hold --target-rpm $rpm --pedal $pedal --seconds 8 --layer exhaust --wav "$ours.wav" --trace "$ours.csv"
    & "$source/bin/EngineAudioGenerator.exe" --preset $preset --runtime-root $runtime --output $reference --module-id gm-ls --sample-rate 44100 --rpms $rpm --loads $referencePedal --stabilize 4 --capture 2.4
    $raw = "$reference/raw/rpm_$rpm/load_$loadCode"
    python scripts/audio_analysis.py "$ours.wav" --trace "$ours.csv" --begin 5.75 --end 7.75 --reference "$raw.wav" --reference-trace "$raw.csv" --reference-begin 0.2 --reference-end 2.2 --matched-audio "$capture/matched-$rpm" --json "$capture/comparison-$rpm.json"
}
```
