# MicroRobot-6 — Stamp-S3A / Rev D

**開発途中。新しい24 Vキャリアの製造・書込・通電は不可。**

6軸ロボット向けのESP-IDFファームウェアとオフライン操作画面。M5Stamp S3A S007-V033、Parallax Standard Servo #900-00005×6、24 V入力の電源設計を検討中。基板は2層・100×100 mm以下、Stamp以外はJLCPCB Basic限定を維持する。

実装したもの：6軸MCPWMバックエンド、LEDC互換、停止/再ARM回帰試験、PSRAMなしビルド、SSD1306の保留中ソフト、24 V電力予算、外部電流計用のサーボ5.5 V経路の取り出し/戻り案。

- [最新要件](docs/最新要件.md)、[GPIOとPWM](docs/GPIOとPWM.md)、[検証結果](docs/検証結果.md)
- [24 V電源と部品制約](power/README.md)、[回路ブロック図](power/architecture.svg)、[計算可能な電力予算](power/budget.json)
- [外付け電圧・電流計の接続案](docs/外部メーター.md)
- [SSD1306の保留判断とソフト](docs/SSD1306.md)
- `firmware/`：ESP-IDF v5.5.3、8 MB Flash、PSRAMなし。標準はSSD1306無効。
- `web/dist/index.html`：サーバー不要のブラウザ単体シミュレーター。Three.jsを同梱。
- `catalog/`：JLCPCB公開情報、Basic/Extended区分、実装方式、取得日時とURL。
- `archive/RevB-5V-WROOM/`：旧5 V/WROOM基板の編集可能なKiCad保全コピー。**現在の24 V/Stamp/Basic基板ではない**。

## 再現

ESP-IDF v5.5.3を有効化してルートで実行する。書き込み操作は含まない。

```sh
bash tools/run-host-tests.sh
bash tools/build-firmware.sh mcpwm
bash tools/build-firmware.sh ledc
python3 tools/power_budget.py
```

表示コードだけをビルド試験するときは `bash tools/build-firmware.sh oled-study`。SSD1306本体は、ユーザー指定によりBasic条件が成立するまで実装保留。

ブラウザは `web/dist/index.html` を直接開く。開発試験は `web/README.md`。数値と3Dは指令・計算値で、実角度のフィードバックではない。

## 製造までの残件

Basicだけで定格を証明できる24→5.5 V 6 A/8 A変換、インダクタ、入力コネクタ、過電流/過電圧/逆流保護、監視、メーター挿入端子/短絡リンクが未成立。TPS5430はBasicだが1個3 A、INA226と旧eFuseはExtended。StampのUSB逆給電対策も未解決。新しい回路図/PCB/ERC/DRC/Gerber/CPLと新基板3Dは未生成。旧版の検査結果を流用していない。

6 A連続/8 A短時間は設計仮目標。実サーボ電流、温度、波形、遮断、USB/Wi-Fi/BLE/OTA、実機のPSRAMなし同時動作は未検証。既存ファームの5 A監視を無断で緩めていない。本機は産業用安全規格適合品ではない。
