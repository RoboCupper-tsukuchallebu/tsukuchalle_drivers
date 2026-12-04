# PC ⇔ RP2350-CAN ⇔ DDT M1502A 中継 設計書

## 1. 目的

PCからUSB経由で2台のDDTモーターへ速度指令を送り、状態を受け取る。
異常時にマイコン側で確実に停止する。

## 2. システム構成

新規構築のため、現状構成は無い。

```mermaid
flowchart LR
    PC["PC<br>host/ddt_bridge.py<br>速度指令 50Hz"] -->|"USB CDC<br>バイナリ + CRC16"| FW
    FW["RP2350-CAN<br>BridgeController<br>tick 1kHz"] -->|"SPI1 10MHz"| CAN["XL2515<br>水晶 16MHz"]
    CAN -->|"CAN 500kbps<br>0x32 / 0x105 / 0x106"| M1["M1502A ID1"]
    CAN -->|"同上"| M2["M1502A ID2"]
    M1 -->|"0x97 100Hz"| CAN
    M2 -->|"0x98 100Hz"| CAN
```

## 3. 追加部分

全体が新規なので2章と同じ。24Vはモーターのみに供給し、基板はUSB給電とする。

## 4. メッセージ仕様

### 4.1 USBフレーム

| オフセット | サイズ | 内容 |
|---|---|---|
| 0 | 2 | ヘッダ `AA 55` |
| 2 | 1 | 種別 |
| 3 | 1 | ペイロード長（最大16） |
| 4 | N | ペイロード（リトルエンディアン） |
| 4+N | 2 | CRC16-CCITT-FALSE（種別〜ペイロード、リトルエンディアン） |

| 種別 | 向き | 名前 | ペイロード | 周期 |
|---|---|---|---|---|
| `0x01` | PC→基板 | ENABLE | なし | 必要時 |
| `0x02` | PC→基板 | DISABLE | なし | 必要時 |
| `0x03` | PC→基板 | SET_VELOCITY | `int16 rpm_id1`, `int16 rpm_id2` | 50Hz推奨、200ms以内必須 |
| `0x81` | 基板→PC | FEEDBACK | `u8 id`, `i16 rpm`, `i16 current_raw`, `u16 angle_raw`, `u8 fault`, `u8 mode` | 各100Hz |
| `0x82` | 基板→PC | STATUS | `u8 state`, `u8 stop_reason` | 10Hz |
| `0x83` | 基板→PC | ERROR | `u8 error_code` | 発生時 |

`state`: 0=DISABLED, 1=ARMING, 2=ACTIVE, 3=STOPPING

`stop_reason`: 0=なし, 1=DISABLE要求, 2=指令タイムアウト, 3=フィードバック断, 4=モーター故障, 5=起動確認タイムアウト, 6=CAN送信失敗, 7=速度モード離脱

`error_code`: 1=CRC不一致, 2=不正な長さ, 3=速度範囲外, 4=未知の種別, 5=状態不正, 6=CAN送信タイムアウト

### 4.2 CAN（500kbps、標準フレーム、DLC 8、ビッグエンディアン）

| ID | 向き | 内容 | 周期 |
|---|---|---|---|
| `0x32` | 基板→モーター | ID1〜4の目標速度 `i16`×4。ID3、4は0 | 50Hz（ARMING、ACTIVE、STOPPING時）、10Hz（DISABLED時は0） |
| `0x105` | 基板→モーター | モード。`0x0A`有効、`0x02`速度、`0x09`無効 | 状態遷移時、10Hz（DISABLED時は`0x09`） |
| `0x106` | 基板→モーター | 報告方式。`0x0A`=能動報告10ms | 10Hz（DISABLED時） |
| `0x97`, `0x98` | モーター→基板 | 速度、電流、角度、故障、モード | 100Hz |
| `0x201`, `0x202` | モーター→基板 | `0x105`の応答 | 受信のみ、未使用 |
| `0x265`, `0x266` | モーター→基板 | `0x106`の応答 | 受信のみ、未使用 |

## 5. シーケンス

```mermaid
sequenceDiagram
    participant PC
    participant FW as RP2350-CAN
    participant M as モーター2台
    FW->>M: DISABLED中は100ms周期で 0x32=0, 0x105=0x09, 0x106=0x0A
    M-->>FW: 0x97/0x98 100Hz
    PC->>FW: ENABLE
    FW->>M: 0x32=0, 0x105=0x0A, 0x105=0x02
    alt 500ms以内に両方mode=2
        FW-->>PC: STATUS ACTIVE
        loop 50Hz
            PC->>FW: SET_VELOCITY
            FW->>M: 0x32
        end
    else 確認できない
        FW->>M: 0x105=0x09
        FW-->>PC: STATUS DISABLED / 起動確認タイムアウト
    end
    alt 指令200ms途絶、フィードバック100ms断、故障、モード離脱、CAN送信失敗
        FW->>M: 0x32=0 を500ms継続
        FW->>M: 0x105=0x09
        FW-->>PC: STATUS DISABLED / 停止理由
    end
```

## 6. 状態遷移

```mermaid
stateDiagram-v2
    [*] --> DISABLED: 100ms周期で0指令と0x09を送信し続ける
    DISABLED --> ARMING: ENABLE
    ARMING --> ACTIVE: 両方mode=2、故障なし
    ARMING --> DISABLED: 500ms経過または故障
    ARMING --> STOPPING: DISABLE / CAN送信失敗
    ACTIVE --> STOPPING: DISABLE / 指令200ms断 / FB100ms断 / 故障 / モード離脱 / CAN送信失敗
    STOPPING --> DISABLED: 速度0を500ms送信後、0x105=0x09
```

ファーム自身は停止後に自動復帰しない。再開にはENABLEが必要で、ACTIVEへの遷移時の目標速度は0とする。電源・通信の途絶とモーター故障からの再開は、ROS 2ノードが条件つきで行う（8章、Issue #44・#48）。
ファームのハングは100msのハードウェアウォッチドッグでリセットし、起動直後から周期送信で無効化する。
速度指令は最新値のみ保持して古い指令の遅延送信を防ぐ。`0x09`は未送信の設定フレームより優先する。
回転中のBOOTSEL遷移を防ぐため、USB経由のリセットは無効で、書き込みにはBOOTボタンが必要。

## 7. 実装タスク

1. `pc_protocol`: USBフレームのエンコードとストリームパーサ（単体テスト）
2. `motor_protocol`: CANフレームの生成と解析（単体テスト）
3. `bridge_controller`: 状態機械（単体テスト）
4. `xl2515`: SPIドライバ。Waveshareのデモは受信ID固定のため流用せず、16MHz/500kbpsの`CNF1..3 = 00 9E 03`のみ採用値として確認
5. `main`: USB、CAN、制御の非ブロッキングループ
6. `host/ddt_bridge.py`: 標準ライブラリのみのPCクライアント

## 8. ROS 2ノード

`ros2/ddt_diff_drive` の `diff_drive_node` は既定で `/cmd_vel` を受け、50Hzで `SET_VELOCITY` を送る。compose では入力を `/cmd_vel_mux` にリマップし、手動とナビゲーションの指令を mux で選択する。

```mermaid
flowchart LR
    T["/cmd_vel（compose: /cmd_vel_mux）<br>Twist"] --> K["twist_to_wheels<br>寸法から換算、左右比を保って飽和"]
    K --> R["limit_rate<br>加減速制限 50Hz"]
    R --> M["to_motor_rpm<br>左右割り当て、符号"]
    M -->|"SET_VELOCITY"| F["RP2350-CAN"]
    S["~/enable<br>SetBool"] -->|"ENABLE / DISABLE"| F
```

- 起動時は無効で、`~/enable` を呼ぶまで指令を送らない。
- `/joy` のボタンでも `~/enable` 相当を行う（立ち上がり検出、デッドマンと中立の条件つき、有効化の待ちは制御タイマで行いブロックしない）。無効化は条件なし。
- 基板の USB 切断は再接続し、有効だった場合は中立（デッドマンを離しスティックが中立）を待って再有効化する（上限なし、毎回ログ）。この再有効化が ACTIVE に届かないときは次の項の経路に引き継ぎ、以後はパッドを確かめない。ファーム側の停止のうち、電源・通信の途絶に由来するもの（`feedback lost`、`CAN transmit failed`、`arming timeout`、`motor left velocity mode`）と `motor fault` は、次の項で自動に戻す。それ以外（`command timeout`、`disable requested`）は手動。
- 入力指令が `command_timeout_s` 途絶えると、加減速制限に従って0へ下げる。
- ファームが停止したら出力を0に戻す。再開には `~/enable` が必要で、0から加速する。ただし次の項の自動再有効化を除く。
- ファームの停止からの自動再有効化（Issue #44・#48）: ノードが ACTIVE を見たあと（失敗した有効化は含まない）、ファームが DISABLED で、停止の理由が許されていて、**両モーターの新しいフィードバックが故障なし（fault 0）**なら、出力と指令を0にして ENABLE を送る（`_begin_arming`、Start と同じ手順、デッドマンと中立の確認なし）。許すかは停止の理由ごとに、その理由のパラメータだけで決める: `feedback lost`・`arming timeout`・`CAN transmit failed`・`motor left velocity mode` は `auto_reenable_after_power_loss`、`motor fault` は `auto_reenable_after_motor_fault`（ともに既定 true）。フィードバックの途切れ（以前の「24V が落ちた証拠」の条件）は見ない。`command timeout`・`disable requested` は戻さない。
  - 諦めず、間隔も延ばさない（ユーザー決定 2026-12-04）。試行の失敗は、ENABLE から `AUTOMATIC_ENABLE_STATUS_MARGIN_S`（0.05 s）以上あとに読んだ STATUS が DISABLED であること（ファームが拒んだ、または arming が終わった）か、arming の待ち（1.5 s）の時間切れで判断し、次の制御周期（20 ms）で次の ENABLE を送る。ノードが DISABLED を見てから 0.1 s 以内。ファームの STATUS は 10 Hz で、状態が変わってもすぐには送らないため、ファームが DISABLED に入ってからは最大約 0.12 s ＋送受の遅れ。故障が消えなければ待ち続ける（諦めではない）。
  - 試行を止めるのは人の無効化（Back、`~/enable` の `data: false`）だけ。人の有効化で「続けて失敗した回数」を数え直す。ほかに有効化の記録を消すのは、人がパラメータを false から true に変えたとき（その理由で止まっている場合と、基板が無く理由が分からない場合だけ。ほかの理由の試行は続く）と、USB 切断の時点の停止をどちらの経路も戻さないとき（`command timeout`、パラメータが false）。再接続のあとのパッドの中立待ち（Issue #6）は、`auto_reenable_wait_s` を過ぎても諦めずに待ち続け、throttle つきの ERROR を出す（中立の確認は外さない）。
  - USB 切断をまたいでも続ける。切断の時点で、新しい STATUS が DISABLED で、停止の理由が許されていれば（`_is_stop_reenable_pending_by_last_status`）、記録を残し、`_was_enabled` は false のままにする。再接続した基板が同じ理由を出していれば、上の経路が fault 0 を待って戻す。再接続の経路の ENABLE（パッドの中立を確かめたもの）が ACTIVE に届かないときも、上と同じ早い判定（`_has_automatic_enable_failed`、ENABLE の送信時刻は `_begin_arming` が記録）で CONNECTED に戻し、記録を残して上の経路に引き継ぐ。引き継いだあとはパッドを確かめない。
  - 基板は USB 給電なので、抜くとリセットし（`bridge_controller.cpp` は起動時に `stopReason_ = none`）、DISABLED・`none` で戻る。そのため切断の時点で、保留中の許された理由を `_carried_stop_reason` に覚え、戻った基板が DISABLED・`none` の間はその理由で判定する（`_pending_stop_reason`）。基板が理由を出さないので、この場合だけ上の経路は fault 0 に加えて `_is_pad_neutral` も待つ（USB 再接続と同じ確認。待ち続け、諦めない）。覚えた理由は、基板が DISABLED 以外（ARMING・ACTIVE など）になったとき、基板が 0 以外の理由を出したとき、人の無効化、その理由のパラメータを true にしたときに消す。`/diagnostics` の停止理由もこの理由を出す。
  - 回数はログ（試行ごとに WARN、失敗ごとに ERROR、motor fault の停止ごとに故障コードつきの ERROR）と `/diagnostics`（`reenable_diagnostics.py`、`diagnostic_msgs/DiagnosticArray`、1 秒ごとと試行・復帰のたび）に出す。
  - モーターの電源（24V）が戻ったときや故障が消えたときにトルクが入り、`/cmd_vel` に指令があれば走り出す。本当の故障でも、消えるたびに電流を流し直す（ユーザー決定）。
- 自動再有効化のあとの速度（Issue #48）: 停止中も `/cmd_vel` を時刻つきで別に保持し、上の自動再有効化で ACTIVE になった時点で `min(0.5 s, command_timeout_s)` より新しければ、それを目標にする（出力は 0 から `limit_rate`）。自動の経路では settle の窓（`ENABLE_SETTLE_S`）を置かない（サービスで止まっていた間に溜まった指令が無いため）。人の有効化は従来どおり、無効中の指令を捨てる。
- モーター内部に速度ループがあるので、ROS側に速度PIDは持たない。
- ノードが落ちた場合はファームの指令タイムアウト（200ms）で止まる。
- このMacではDocker DesktopがUDP 7400（ドメイン0）を占有しているため、`ROS_DOMAIN_ID=42` とする。

### 8.1 車輪オドメトリ

```mermaid
flowchart LR
    F["FEEDBACK 0x81<br>モーターごと 100Hz"] --> P["Bridge.poll → LoggingBridge.on_feedback"]
    P --> T["BridgeTelemetry<br>最新値を保持"]
    P --> I["OdometryPublisher.on_feedback<br>左右の最新 rpm を中点法で積分"]
    I -->|"制御タイマ 50Hz publish()"| O["/wheel/odom<br>TF odom→base_footprint"]
```

- 計算元はモーターのフィードバック rpm（指令値は使わない）。積分は受信（`poll`）ごと、出版は制御タイマ。`~/enable` のブロック中も `wait_for_state` の `poll` で積分が進む。
- 左右どちらかが 0.1 秒（`FEEDBACK_STALE_S`）来ない、または前回のフレームから 0.1 秒超のときは積分せず、最後の積分から 0.1 秒超で出版も止める（沈黙 = 安全側）。全体が止まった後の最初のフレームは積分せず（基準時刻だけ更新）、失った秒数を WARN に出す。片輪だけが途絶して戻った場合は、動いていた側のフレームで基準時刻が進んでいるので、戻った最初のフレームから積分する。
- 姿勢は車体より 20〜30 ms 古い。共分散は nav-stack が読まない名目値。

## 9. 懸念事項

- **型番の差:** プロトコルはM15シリーズ（M1502D）資料に基づく。M1502Aでの実機確認が必要。
- **モーターID:** ID1、ID2に設定済みである前提。インジケーターの緑点滅回数で確認する。出荷時に同じIDの2台を同一バスに繋ぐとIDが衝突する。ID変更手順は資料の未読部分も含めて未確認。
- **モーター側の指令途絶保護:** 確認できていない。マイコン側の停止で担保し、基板リセット時の挙動は実機で確認する。
- **`0x09`後は惰行の可能性:** 無効化後の保持力は未確認。傾斜面では動き得る。
- **ACK不在:** モーター未接続だとTXREQが解除されない。100msで送信を中止してエラーを報告する。
- **バス負荷（概算、1フレーム125bit）:** フィードバック 200フレーム/s + 指令 50フレーム/s = 31kbps、約6%。既定の1kHz報告のままだと2台で約50%になるため起動時に変更する。
- **故障の扱い:** 警告相当の低電圧1（`0x01`）や過熱1（`0x1E`）でも停止する。走行時に電圧降下で止まる場合は閾値を見直す。ノードが自動で戻す（8章）が、故障が `0x09` の後に消えるかは未確認で、消えなければ戻らない。
- **非絶縁CAN:** GNDを共通化する。PC保護のためUSBアイソレータを推奨。
- **終端抵抗:** モーター内蔵の有無は未確認。電源オフでCANH-CANL間を測定し、約60Ωになるよう基板のSW1を設定する。
- **USB切断（重大）:** 基板はUSB給電なので、ケーブルが抜けると基板ごと落ちて停止処理を実行できない。モーターが指令を保持する場合は回り続けるため、**24Vを遮断する物理的な非常停止が必須**。指令途絶として止められるのは、基板に給電が続く場合（PCプログラムの異常終了など）に限る。USB出力タイムアウトは制御を遅らせないよう2msに短縮している。
- **パーサの再同期:** 長さが壊れたフレームは後続を巻き込むことがある。DISABLEが失われても指令タイムアウトで止まるため許容している。
- **速度上限:** `MAX_VELOCITY_RPM`は指令範囲いっぱいの210rpm。定格115rpmを超え、無負荷回転速度（210±10rpm）に近いので、過速度故障（`0x14`）や電圧不足で届かない可能性がある。
- **反転:** 左右で回転方向が逆になる場合の符号補正はPC側で行う。
