# Rev E 検証記録

2026-12-12 UTC。対象`firmware12/`, `web12/`, `power-revE/`。

|確認|結果|証拠|
|---|---|---|
|12出力ドライバ実コードのホストモック|507チェック合格|`checks12/host-tests.log`|
|補助校正・範囲・速度・OFF・再始動／ARM保留|合格|同ログ、`firmware12/test/aux_servo_test.cpp`|
|6軸運動学・PTP/LIN・加減速回帰|14246 assertions合格|同ログ。機械実測ではない|
|独立停止状態のポータブルポリシー|20 assertions合格|同ログ。回路の遮断時間ではない|
|ESP-IDF v5.5.3、ESP32-S3、PSRAMなし|実ビルド成功|`checks12/build-12-final.log`|
|Flashとパーティション|最終bin 1,622,800 B / OTA slot 3,670,016 B、8 MB内|`checks12/build-verification.json`|
|ISR配置|関連8シンボルがIRAM領域|`checks12/iram-symbols.txt`|
|リンク時RAM|DIRAM127607 B使用、214153 B未使用表示|`checks12/size-12.log`。実行時heap/stackではない|
|新UI|TypeScript検査・Node7テスト合格、598355 Bの単一HTML|`checks12/web-check.log`, `web-test.log`, `web-build.log`|
|ブラウザ実入口|起動不能・未検証|`npm run test:browser`実行、`/usr/lib/chromium/chromium`が存在しない。`browser-attempt.log`。旧画面の画像を新UI実測として転用しない|
|新UIのFlash組込|HTMLのバイト一致|`build-verification.json`|
|旧6出力source/旧web/Rev B保存|対象全ファイルが前版と一致|`checks12/preserved-files.json`|
|電源予算・USB接続モデル|仮定上の計算・経路検査合格|`power-revE/checks/`。回路実測ではない|
|JLCPCB部品|25品公式GET照合|`power-revE/catalog/official-audit.csv`|
|新基板ERC・DRC・未配線・回路照合|**未実施／未確定**|電源と部品が未成立。0違反と報告しない|

全12出力の波形・同期スキュー・起動グリッチ、無線同時動作、USB、BLE、OTA、通信途絶、実機の遮断／PG／ARMエッジ／復帰、電流・温度・突入・短絡・電圧、実サーボの版／最大電流／実角度は未検証。部品のメーカーPDF取得が403になったものは`datasheet-manifest.json`に未確認と記録しています。

JLCPCB公開検索APIへのPOSTは自動承認レビューにより「既存のGET限定監査ルールに反する」として実行前に拒否されました。同じPOSTを再試行せず、GETの公式個別ページで調査を継続しました。BOM／設計の外部送信・見積・発注は行っていません。

GitHubコミット`1da9abd6c7a17967fb08aa2462a7676144aef1e2`を新規ZIPで読み戻し、配布入口`bash tools/run-12-tests.sh`から507チェック・補助状態・14246運動学assertions・20停止ポリシーassertionsを再実行して合格しました（`checks12/github-host-tests.log`）。CSVのCRLF/LF差はLFへ統一し、再生成スクリプトにも反映しました。
