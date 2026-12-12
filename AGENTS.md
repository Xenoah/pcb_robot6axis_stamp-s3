# Repository working rules

- Keep `docs/最新要件.md` and README manufacturing holds current. Save changes to this user-designated repository as work progresses; do not force-push or overwrite historical revisions.
- Stamp-S3A S007-V033 is the only permitted post-mount exception. All other populated parts must be verified JLCPCB Basic; Preferred/Promotional Extended is not Basic.
- SSD1306 hardware is on hold by explicit user choice; keep its normal firmware setting disabled.
- External ammeter uses a series insertion in the servo 5.5 V power path. Preserve independent hardware STOP and internal current protection. Meter model is unspecified.
- Do not publish manufacturing Gerber/CPL for unqualified hardware or describe old Rev B as the new 24 V board. Do not upload design/BOM to JLCPCB or external routers, quote/order/buy, or flash/power hardware.
- Use isolated build/cache directories; do not change the shared ESP-IDF installation or other projects.
- Test applicable source changes and distinguish host mocks, build/link checks and physical measurements. Never claim actual angles from commanded values.
