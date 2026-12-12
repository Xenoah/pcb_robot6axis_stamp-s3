# Rev E port status

12 independent MCPWM signals are implemented as a build/host-test study. Read `../docs/RevE-12出力.md` for the GPIO and synchronization plan. The production power stage and Basic-only current monitor are unqualified; the application always rejects ARM and reports unknown supply readings. No ADC/current limits from the old 6-port build are reused. The old Rev D status remains in `../firmware/PORT-STATUS.md`.
