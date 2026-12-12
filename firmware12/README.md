# Rev E 12-port firmware study

Read `../docs/RevE-12出力.md` and the root README before use. Build with `bash tools/build-12.sh` from the repository root after exporting ESP-IDF v5.5.3. This profile uses both MCPWM groups, has no PSRAM, keeps OLED disabled, and deliberately refuses ARM because 24 V / 12 A Basic-only hardware is unqualified. Do not flash or energize hardware. The historical six-output/LEDC build is preserved separately in `../firmware/`.
