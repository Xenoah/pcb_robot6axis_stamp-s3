# Stamp-S3A S007-V033 / Rev D — NOT FOR FLASHING

ESP-IDF v5.5.3、ESP32-S3FN8、8 MB Flash、PSRAMなし。MCPWM/LEDC両版をビルド検証。対応する24 VキャリアとBasic安全電源は未成立、実機書込・通電不可。

GPIO4–9 PWM、15 STOP_OK、10 SERVO_REQ、11 SERVO_PG、12 SDA、13 SCL、14外部STATUS。内蔵USB19/20とRGB21を流用しない。旧WROOM/旧S007の基板へそのまま適用しない。

SSD1306はユーザー指定でハード保留・標準無効。INA226の旧ドライバは検証用に残り、同ICはExtended。現在の4.4–5.6 V/5 A監視閾値を、未検証の6 A/8 A電源に合わせて緩めていない。新しい電源/監視が成立するまで定格対応済みとは扱わない。サーボは現行Parallaxに合わせた実機校正が必要。
