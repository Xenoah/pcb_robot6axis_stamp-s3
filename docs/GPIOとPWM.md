# Stamp-S3Aと6軸PWM

推奨候補は **M5Stack Stamp-S3A S007-V033**。旧S007をそのまま採用したものではない。公式v0.3.3回路図でGPIO、USBと電源を照合した。[M5公式](https://docs.m5stack.com/ja/core/Stamp-S3A) / [公式回路図](https://m5stack-doc.oss-cn-shenzhen.aliyuncs.com/1150/Sch_StampS3_v0.3.3.pdf)。

2026-12-11/12 UTC確認では[秋月](https://akizukidenshi.com/catalog/g/g131758/)は税込1,980円・通販在庫あり、[スイッチサイエンス](https://www.switch-science.com/products/10377)は1,782円・100以上。価格/在庫は固定ではない。秋月の該当型番には技適219-249504の記載がある。受領現物のマーク・認証対象型番・アンテナ/使用条件の照合は未実施。完成機の認証を意味しない。旧S007の証明書番号219-229318をS3Aへ流用しない。

|信号|GPIO|公式M1のパッド番号|備考|
|---|---:|---:|---|
|J1–J6|4–9|4–9|6独立PWM幅、共通50 Hzフレーム|
|SERVO_REQ|10|10|起動LOW。単独で通電成立しない|
|SERVO_PG|11|12|実サーボ電源の確認入力|
|I2C SDA|12|14|監視、保留中のOLED候補|
|I2C SCL|13|15|外部3.3 Vプルアップ|
|STATUS|14|16|外部LED。内蔵RGBとは別|
|STOP_OK|15|17|NCループ正常時HIGH、断線/押下LOW|
|5V|—|13|ロジック用5 Vのみ。24 V/5.5 Vサーボ直結不可|
|3V3|—|28|モジュール電源予算の確認が必要|
|GND|—|11/18|大電流サーボ帰路をモジュール経由にしない|
|USB D−/D+|19/20|内蔵USB-C|PWMとして再利用しない|
|内蔵RGB|21|基板内|PGに使わない|

旧S007との違いとしてS3AはJW5712降圧ICとアンテナ周辺が変更されている。回路図の0–0.6 A表記は外部へ丸ごと使える余剰電流ではない。USB VBUS→F1→5V入力経路には逆流遮断を確認できない。外部5V側へダイオードを1個足すだけでは外部→USBの逆給電を防げない。USB電源選択/切離しの回路方式が製造保留事項。旧S007フットプリント/アンテナキープアウトをS3Aへ無検証で流用していない。

## MCPWM実装

`main/pwm_driver.cpp` に公開ESP-IDF APIで実装。group0にoperator3個、各operatorにcomparator2個とgenerator2個、共通timer1個。1 MHz分解能、50 Hz。ESP-IDF 5.5.3のUP_DOWNタイマーは `period_ticks=20000` を内部で2分割するため、0→10000→0の1周が20000 µsとなる。UP EMPTYでHIGH、各軸のUP compareでLOW。出力幅は500–2500 µsで検査する。[公式FAQ](https://docs.espressif.com/projects/esp-faq/en/latest/software-framework/peripherals/mcpwm.html) / [MCPWM API](https://docs.espressif.com/projects/esp-idf/en/v5.5/esp32s3/api-reference/peripherals/mcpwm.html)。

制御タスクは6値全体をメールボックスへ書き、最終の完全な配列を採用。全パルス終了後の10 msピーク割り込みで6つのshadow比較値を更新し、次の同一TEZで反映する。初回と更新時はLOWに保持してから解除し、次のTEZまでone-shot LOWを掛ける。起動だけでは出力しない。比較設定失敗、遅すぎるイベント、処理時間超過、STOP/PG不成立ではREQとPWMを落とす。ソフトARMだけでPGを捏造しない。物理ARM待ちのPG LOWを許し、前回の実行回数が再ARMを誤って禁止しない回帰を追加した。

IRAM安全設定だけではIDF 5.5.3の `mcpwm_generator_set_force_level` はFlashに残った。プロジェクトの `pwm_iram.lf` でその公開APIをRAMへ配置し、最終ELFのシンボル表でISR、比較更新、強制出力、GPIO、時刻取得が `.iram0.text` であることを確認した。共有SDKを改変していない。これは正常API引数のコード配置確認であり、全故障条件・割込最大遅延の実測保証ではない。

LEDC版も維持。S3の8チャンネルのうち6を50 Hz/14 bitで使い、旧式のduty丸めに一致する。LEDC版には6軸同一フレームへの原子的反映保証はない。ソフト停止/外部停止をどちらの版でも確認する。

## 残る実測

6出力の周期/個別幅/同じフレーム境界、最初のパルス、STOP/PG落下中の波形、Wi-Fi/BLE・Flash処理との同時実行、ISR時間上限、6軸負荷は未測定。ハード遮断はこのPWM処理と独立して必要。MCUのリセット中/故障中のGPIOを停止手段にしない。

Parallaxの新デジタル版は概ね620/1520/2420 µsで0/90/180°、旧アナログ版は750/1500/2250 µsという差がある。新機体は軸ごとの原点/方向/機械限界を再校正する。既存ソースの保守的な1100–1900 µs初期校正と500–2500 µs検査範囲は自動拡大していない。公称500–2530 µsを全機体で機械的に安全な範囲とは扱わない。
