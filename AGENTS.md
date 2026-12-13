# Kinetra Dynamics development

- Read PROJECT_PLAN.md, PROGRESS.md, NEXT_STEPS.md and the relevant technical reports before changing subsystems.
- Use SI units in physics, physical time in sensors and recordings, and deterministic scenario controls. Integration and audio must work without the renderer.
- Measure with reproducible commands. Record test tolerances, operating conditions, fallbacks and unresolved failures explicitly.
- Verify physical changes against analytical, published or measured targets. Maintain conservative shared fluxes at interfaces. Surface failed numerical steps and reject invalid configuration.
- Keep independent platform, physics, audio and presentation modules. Add targeted validation for each scientific regression. Document reduced-order models and the measurements needed for calibration.
- Commit stable checkpoints. Keep unrelated work and third-party assets out of the repository.
