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

The four-worker CPU reported zero software underruns during a 60-second full-load desktop capture with the active cam map. The corresponding queue estimate was 56.5 ms at capture. Measuring acoustic latency through the Windows mixer, device and speakers requires loopback instrumentation. The coupled CUDA path still underruns on this small engine.

Remaining acoustic work includes measured structural modes and impulse responses, outlet directivity beyond a compact radiator, a tighter source-domain aliasing validation and human listening to the matched pairs. At low simulation speeds playback is muted while recording retains the engine's physical timebase. Recording playback remains independent of workbench frame rates.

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
