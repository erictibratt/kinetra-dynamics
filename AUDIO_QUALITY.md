# Audio quality

## Sources and processing

Primary intake and exhaust sources are CFD boundary volume velocities. A time derivative produces compact monopole radiation. The outlet uses a frequency-dependent acoustic impedance, and a separate diffraction low-pass approximates the finite radiator. Independent path delays and gains model the two outlets and the inlet at both ears. The short acoustic impulse response contains direct and floor-reflected arrivals. Its sparse convolution keeps primary pipe resonances in the CFD. The stochastic flow layer is seeded and follows local flow velocity. Five damped modes use cylinder force changes and actual valve seating events to approximate structural sound.

Adaptive source points are interpolated on a 2× output clock and passed through a 47-tap Blackman-windowed sinc filter before decimation. DC removal, fractional delays and a smooth output nonlinearity manage the recording signal. The WAV exporter supports 48 and 96 kHz stereo. The desktop uses 48 kHz PCM with selectable buffer sizes and a lock-free producer-consumer ring. The Win32 playback thread uses preallocated buffers and an event-driven device interface. On source starvation it fades and counts the affected blocks.

## Automated evaluation

`scripts/record_scenarios.py` generates twelve operating scenarios with a synchronized engine trace, stereo PCM, spectral statistics and a plot. `scripts/audio_analysis.py` supports windowed spectral and order analysis, cycle-level variation, quiet-window RMS, clipping counts and high-band energy. Its reference mode reports level-matched band differences. The oversampled comparison uses an offline low-pass before decimation and reports the aligned residual. That residual combines resampling, source-model and spectrum differences. The transfer mode estimates magnitude, phase and coherence from a synchronized excitation and output pair.

The crossplane V8 produces a strong fourth crank order when both banks are heard together, with uneven pulses on individual banks. This verifies the central firing cadence. Absolute reproduction of the cabin or near-field sound requires calibrated microphone positions, outlet radiation transfer functions, structural measurements and comparable recordings.

The final 48 kHz matrix contains 12 recordings totaling 64.4 seconds. It had zero clipped frames. The loaded sweep measured −19.3 dBFS stereo RMS and −6.4 dBFS peak. The limiter clip reached approximately 8,263 RPM, measured −22.2 dBFS RMS and peaked at −4.4 dBFS. The shutdown scenario ended at 0 RPM. Two WAV files are checked into [examples](examples/README.md). The full matrix, traces and diagnostics were generated into `captures/audio`.

The exhaust-only 48/96 kHz startup comparison used the 0.2–0.8 s window with the same simulated states. After offline low-pass decimation and a five-sample alignment, the RMS residual was −78.0 dBFS against a −34.2 dBFS reference. This check covers the exhaust chain and describes the combined resampling residual in that run. It provides limited evidence about loaded high-frequency aliasing.

The 20 mm and 10 mm full-load mesh study used the same exhaust-only microphone model at 48 kHz. At a mean engine speed near 8,037 RPM, the finer mesh changed window RMS from −17.41 to −18.31 dBFS. Its 250–1,000 Hz and 1–4 kHz levels were respectively 0.86 and 2.06 dB below the coarse result. Both windows had zero clipped frames. The compared geometry and signal chain were identical across meshes, and the result quantifies spectral sensitivity. Perceptual quality still needs a measured reference at comparable speed and load.

## Comparative listening and limitations

Ange Yaghi's source and demo expose how the reference uses delay, filtering, convolution and externally supplied impulse responses. Audi documentation provides the mechanical and rated performance targets. Public demonstrations provide qualitative examples, while microphone distance, gain, RPM, load and exhaust modifications make those clips unsuitable for controlled quantitative matching. A level-matched reference recording under known conditions is still needed for a perceptual comparison. [Engine Simulator source](https://github.com/ange-yaghi/engine-sim), [Engine Simulator demo](https://www.youtube.com/watch?v=RKT-sKtR970), [modified Audi R8 4.2 exhaust demonstration](https://www.youtube.com/watch?v=fLHk29AYiCU).

The four-worker CPU reported zero software underruns during a 60-second full-load desktop capture. The corresponding queue estimate was 57.7 ms at capture. Measuring acoustic latency through the Windows mixer, device and speakers requires loopback instrumentation. The coupled CUDA path still underruns on this small engine.

Remaining acoustic work includes measured structural modes and impulse responses, outlet directivity beyond a compact radiator, a tighter source-domain aliasing validation and level-matched reference listening. At low simulation speeds playback is muted while recording retains the engine's physical timebase. Recording playback remains independent of workbench frame rates.
