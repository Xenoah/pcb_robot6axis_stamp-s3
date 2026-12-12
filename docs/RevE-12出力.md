# 12ポート実装（実機未検証）

対象はM5Stamp S3A **S007-V033**。旧S007とは区別する。公式v0.3.3回路図のM1端子、ESP32-S3のGPIO/ストラップ表、ESP-IDF5.5.3 MCPWMドライバを照合した。技適の受領現物との一致・完成機認証は別問題。無線回路や認証設定・eFuseは変更していない。

|用途|GPIO|S3A M1端子|MCPWM|
|---|---:|---:|---|
|J1–J6|4,5,6,7,8,9|4,5,6,7,8,9|group0, operator0–2のA/B|
|PORT7,8|1,2|1,2|group1, operator0のA/B|
|PORT9,10|39,40|19,21|group1, operator1のA/B|
|PORT11,12|41,42|23,25|group1, operator2のA/B|
|共通同期ループバック|44|24|両グループのGPIO同期入力|
|外部STOP_OK|15|17|NC開放でLOW、ハード遮断はCPU非依存|
|電源要求REQ|10|10|起動LOW、独立物理ARMラッチへの許可|
|実レールPG|11|12|実レールを監視する回路は新設計待ち|
|監視I2C SDA/SCL|12/13|14/15|旧INA226は12 A版に未採用|
|状態LED|14|16|部品Basic照合・実基板待ち|
|USB D−/D＋|19/20|内蔵USB-C|再利用しない|
|予備UART TX|43|26|G44は同期に使用するためUART0 RXには使わない|

GPIO1/2/39–42はストラップ0/3/45/46とは別。39–42はMTCK/MTDO/MTDI/MTMSを兼ねるため外部4線JTAGと併用不可。起動時のJTAG既定機能（特にMTDO）をソフトだけで安全にできないので、全12本に外部のデフォルト無効化ゲート／プルダウンが必要。USB Serial/JTAGをコンソールに設定済み。GPIO44はUART0 RXとの併用不可で、内部GPIOマトリクスのループバックに使う。外付けジャンパは不要。回路図のLCD系はGPIO33–38等、RGBはGPIO21で、本案の12出力とは重ならない。ストラップや内蔵ボタンGPIO0は使わない。

## タイマーと更新

1 MHz、UP_DOWNのperiod_ticks=20000。IDF5.5.3では折返し10000、ゼロから次のゼロまで20000 µs（50 Hz）。各groupに共通タイマー1個、operator3個、独立comparator/generator各6個。LEDCはS3で8chなので12版では選択肢にせず、旧版を`firmware/`へ保全した。

初期GPIOラッチLOW→12出力を強制LOW→両タイマー開始→GPIO44の同じ立上りを2個のgroup-local同期源で受け、count=0/upに同期する。IDFのソフト同期／タイマー同期は他グループに直接共有できない。GPIO loopback方式はIDF5.5.3 APIでビルド確認した。同期の物理スキューは未測定。

両groupのon_full（パルス終了後の約10 ms）を揃えてから12値を一括ステージする。両イベントの間隔500 µs以内・カウント9000–10000、書込み500 µs以内、解放を含め1000 µs以内を監視。shadow comparatorは次のTEZに適用。初回はone-shot LOWで次TEZまで立上りを抑える。補助の0指定は強制LOWを維持。J1–J6の0や500–2500 µs外は全体停止。

片groupの重複／欠落・時間超過・比較値更新失敗・STOP／PG喪失では両groupを無効化してREQをLOW。両割込み欠落は10 ms監視から`healthy()`を呼び、最終ペアから30 ms超過で停止する。停止／再ARMは予約フレームを消す。比較APIやforce API故障はハードREQ遮断で補う必要があり、出力ピンのLOWをソフトだけで保証しない。ISR8シンボルは実リンクでIRAM配置を確認。

## 補助APIと操作画面

`web12/dist/index.html`の設定タブ「補助サーボ PORT 7–12」。個別校正JSON、指令角度、始動姿勢確認、出力開始／移動／PWM OFFを用意。オンライン本体の既存認証セッションを使う。新UIに実角度は表示せず、未有効時の指令角もnull。補助は6軸プログラム命令や運動学へ混ぜない。

- `aux_config`: `{port:7..12,config:{configured:true,min:-45,max:45,deg_s:15,low_us:1100,high_us:1900,pwm_direction:1}}`。例は未校正の仮値。電源OFF／PG LOW／アイドルでのみ変更。
- `aux_enable`: `{port,angle,pose_confirmed:true}`。校正済み／TEACH／ARM／姿勢既知／アイドルが必要。既に有効なポートへの再enableは拒否。
- `aux_move`: `{port,angle}`。有効ポートの範囲内指令を校正済みdeg_sで移動。
- `aux_disable`: `{port}`。そのPWMをLOWにする。個別の電源遮断ではない。最大次フレームの更新待ちがある。
- `state`に`servo_ports:12`, `aux[6]`, `power_profile_ready:false`, `power_hold`を追加。

校正のみ既存Flash保存／JSON往復に含める。enable状態は保存しない。起動・import/load・モード変更・全体STOP・通信途絶で補助OFF。旧6軸JSONの読込は補助未設定に戻す。通常起動に補助を自動センタリングしない。

**本版のアプリは電源未成立のためARMを常時拒否し、監視値はnullを返す。旧5 A閾値・10 mΩ INA226値を12 A用として使わない。** ホスト試験は低レベルドライバと補助状態をモックで動かすが、これを実機運転可能と解釈しない。電源成立後は新しい監視／閾値／WaitButton遷移を別途実装・審査する必要がある。qualified定数を変えるだけで通電可能にはならない。

一次資料: [S3A公式](https://docs.m5stack.com/ja/core/Stamp-S3A)、[v0.3.3回路図](https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/1150/Sch_StampS3_v0.3.3.pdf)、[ESP32-S3データシート](https://documentation.espressif.com/esp32-s3_datasheet_en.pdf)、[IDF MCPWM](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32s3/api-reference/peripherals/mcpwm.html)。
