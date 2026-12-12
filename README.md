# MicroRobot-6 Rev E — Stamp-S3A / 12出力・24 V電源検討

**製造・実機書込・通電は保留です。12出力の信号処理は実装・ビルド済みですが、Basic限定の24 V入力・12 A電源・独立遮断・監視・USB逆送対策が未成立です。新しい基板が完成したという成果物ではありません。**

- `firmware12/`: Stamp-S3A S007-V033、PSRAMなし。MCPWM両グループで12出力。J1–J6の運動学は6軸のまま、PORT7–12は個別校正・明示操作。補助は起動／停止後OFF。電源未成立のためアプリのARMは常時拒否します。
- `web12/dist/index.html`: 展開して直接開く、外部通信不要の6軸シミュレーターと12ポート実機用操作画面。新しい補助操作は実機用で、オフライン3Dは6軸です。
- [12出力の仕様・GPIO・API](docs/RevE-12出力.md)、[電源検討の結果](docs/RevE-電源検証.md)、[検証記録](docs/RevE-検証.md)。[最新要件](docs/最新要件.md)を優先してください。
- `power-revE/catalog/official-audit.csv`: 25品の公式JLCPCB区分・実装方式・在庫・取得日時。候補調査であり、発注BOMではありません。
- `power-revE/checks/`: 再現可能な電力予算とUSB接続モデル。**ERC/DRC合格の代用にはしません。**
- `firmware/`, `web/`, `power/`, `checks/` は従来Rev Dの6出力記録を保存。`archive/RevB-5V-WROOM/KiCad/` は旧5 V/WROOM基板です。24 Vや12出力に使用しないでください。

検証入口:
```sh
bash tools/run-12-tests.sh
python3 power-revE/tools/evaluate.py
npm ci --prefix web12
npm run check --prefix web12
npm test --prefix web12
npm run build --prefix web12
# ESP-IDF v5.5.3をexportしたシェル:
bash tools/build-12.sh
```

生成された `.bin` はビルド確認用です。本版を実機へ書き込まないでください。Flash容量確認は実行時RAM余裕や無線同時負荷の保証ではありません。Basic制約を緩和する、別モジュールを採用する、保護を省く変更はしていません。SSD1306は標準無効・実装保留です。
