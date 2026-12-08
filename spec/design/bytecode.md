# design/bytecode — HAL 命令ストリーム (encoder + runner)

> **読者**: 実装者・レビュー向け（設計仕様）。

**bytecode** は v2 HAL の操作 (バス転送・GPIO・遅延) を表す、コンパクトで自己記述的な命令列。namespace は `m5::hal::v2::bytecode` (`src/m5_hal/hal/v2/bytecode/`)。

第一級ユースケースは **ローカルの byte 配列からの直接実行** — デバイス初期化シーケンス等を const テーブルとして持ち、`runner.run(ConstDataSpan{table, len})` で再生する。同じスクリプトはそのまま [remote.md](remote.md) の制御チャネルに載せてリモート実行へ運べる。

由来: LovyanAPI lxyz `extensions/bytecode` (HAL 形 dispatch) と lapi `extensions/bytecode` (自己記述命令・store スロット・対称パイプライン) のハイブリッド移植。wire はいずれとも非互換の新規定義で、本フォーマットを **M5HAL bytecode v1** と呼ぶ。

## ワイヤフォーマット (M5HAL bytecode v1)

```
命令     : [LenVar size][opcode:1][payload:size-1]    (size は opcode を含む)
終端     : LenVar 0 (1 byte の 0x00)。入力の終わりも正常な終端
```

- マルチバイト整数は **little endian** 統一
- **LenVar (LE)**: `0x00-0xFC` = その値 1 byte / `0xFD` + u16 LE / `0xFE` + u32 LE / `0xFF` 予約 (出現したら `PROTOCOL_ERROR`)
- **長さ上限**: LenVarへ入る公開APIの長さ・offsetはu32以下を契約とする。超過はdebug assert、release `INVALID_ARGUMENT`であり、切り捨て・飽和はしない。raw encoderはinternalな`uint32_t`入力だけを受け、公開入口の検査後に使う
- **前方互換**: すべての命令が長さ前置なので、未知 opcode は size 分スキップして続行できる
- **critical フラグ (opcode bit7)**: 「黙って無視されては困る」将来命令のための区分。未知 opcode は bit7=0 ならスキップ (件数は `unknownSkipped()` で観測可)、bit7=1 なら `PROTOCOL_ERROR` で停止

### opcode 一覧

| opcode | 値 | payload | 意味 |
|---|---|---|---|
| `DelayMs` | 0x01 | `[ms:u32]` | ミリ秒遅延 |
| `BusConfigure` | 0x10 | `[kind:1][bus_id:1][cfg...]` | 登録済み accessor の AccessConfig を更新 |
| `BusTransfer` | 0x11 | `[kind:1][bus_id:1][store_id:1][rx_len:LenVar][meta_size:1][meta][tx...]` | バス転送。tx 長は命令 size から自己記述 |
| `BusStreamTransfer` | 0x12 | `[kind:1][bus_id:1][stream_id:1][meta_size:1][tx_len:4LE][rx_len:4LE][meta]` | stream_id に紐付いた Data frame stream でバスデータを直接転送 |
| `BusCreate` | 0x92 (critical) | `[kind:1][bus_id:1][store_id:1][pin_config...]` | バスの動的生成。server のハンドラが物理バスを構築して登録する。非対応サーバは critical により `PROTOCOL_ERROR` で拒否 |
| `BusRelease` | 0x93 (critical) | `[kind:1][bus_id:1]` | 動的に生成したバスの解放。存在しない bus_id の release は no-op 成功 (冪等) |
| `GpioSetMode` | 0x20 | `[mode:1]([gpio_num:u16])*` | ピン列のモード設定 |
| `GpioWriteHigh` | 0x21 | `([gpio_num:u16])*` | ピン列を High |
| `GpioWriteLow` | 0x22 | `([gpio_num:u16])*` | ピン列を Low |
| `GpioRead` | 0x23 | `[store_id:1]([gpio_num:u16])*` | ピン列を読み、LSB 詰めのビット列をスロットへ |
| `GpioSubscribe` | 0x24 | `([gpio_num:u16])*` | ピン列を変化通知の購読に追加 (実行環境が購読機構を持たない場合 UNSUPPORTED。意味論は [remote.md](remote.md) §push イベント) |
| `GpioUnsubscribe` | 0x25 | `([gpio_num:u16])*` (空 = 全解除) | 購読解除 |
| `GpioAllowlist` | 0x26 | `([pin:u8])*` | runner埋込み側が指定ピンのallowlistを反映するためのoptional hook。標準`Server`は物理GPIO providerを所有しないため`UNSUPPORTED`。空リストは対応実装でGPIO無効化。非criticalなのでhandler未登録のrunnerはskip |
| `GpioPortRead` | 0x27 | `[store_id:1][slot:1][port_index:1]` | ポート一括読み出し。32-bit LE をスロットへ。deny_mask 対象ビットは 0 |
| `GpioPortWrite` | 0x28 | `[slot:1][port_index:1][set_mask:u32 LE][clear_mask:u32 LE]` | ポート一括書き込み (W1TS/W1TC 方式)。deny_mask 対象ビットはマスクされて書き込まれない |
| `StoreData` | 0x40 | `[store_id:1][data...]` | (応答) データをスロットへ |
| `ReportError` | 0x41 | `[error:i8][offset:LenVar]` | (応答) エラーと発生位置 |
| `ReportComplete` | 0x42 | `[status:i8]` | (応答) 完了通知 |
| `EvtGpioState` | 0x60 | `([gpio_num:u16][level:u8])*` | (イベント) 変化したピンと新レベル。受信側 runner はハンドラ未登録なら黙って無視 |
| `BusBeginTransaction` | 0xB4 (critical) | `[kind:1][bus_id:1]` | legacy wire名。現在SPI Access開始へadapterし、CS windowを開く |
| `BusEndTransaction` | 0xB5 (critical) | `[kind:1][bus_id:1]` | legacy wire名。SPI Access終了へadapterする |
| `BusWait` | 0xB6 (critical) | `[kind:u8][bus_id:u8][forever:u8][remaining_us:u64 LE]` | 次の転送 / 開始用の区間。受理時から計時 |
| `ReportOutcome` | 0xC3 (critical) | `[operation:i8][ending:u8][ending_error:i8][stage:u8]` | 二軸の実行結果 |

- `kind` は `types::bus_kind_t` の値 (I2C/SPI/UART/I2S/PDM)。`gpio_num` は統合 `gpio_number_t` 空間 (スロット込み) の u16 表現
- 0xB4-0xB5 が critical (bit7) なのは、これらを知らない実行環境による黙殺 = 「CS 制御漏れ」を `PROTOCOL_ERROR` で即検出するため
- B4/B5のopcode名と値はwire互換のため維持する。Runnerはbinding内だけでlegacy depthを吸収し、
  concrete `spi::MasterAccessor`には最外一回の`beginAccess` / `endAccess`しか呼ばない。Accessor自体は
  non-nestableである
- `store_id` は応答データのラベル (任意値)。`0xFF` は「読み捨て」
- GPIO はピン列操作 (0x20-0x26) とポート一括操作 (0x27-0x28) の 2 形式を持つ。ピン列は GPIOGroup → 個別 Pin モデルに対応し、ポート一括は IPort の 32-bit レジスタ操作 (W1TS/W1TC) に対応する。両者の deny_mask は GPIOGroup が管理し、個別pinからport ordinal / bitへの対応には`IGPIO::locatePin()`を使う

### BusCreate の pin_config payload

pin は全て **little-endian signed 16-bit** (`int16_t` の LE 表現、-1 = 未使用)。

| kind | layout (LE) | 計 |
|---|---|---|
| I2C (1) | `[scl:i16][sda:i16]` | 4 B |
| SPI (2) | `[clk:i16][mosi:i16][miso:i16]` | 6 B |
| UART (4) | `[tx:i16][rx:i16][port_num:u8][rx_buf_256:u8][tx_buf_256:u8]` | 7 B |
| I2S (3) | `[bclk:i16][ws:i16][dout:i16][din:i16][role:u8][tx_buf_kb:u8][rx_buf_kb:u8]` | 11 B |
| PDM (9) | `[clk:i16][din:i16][rx_buf_kb:u8]` | 5 B |

- buf サイズ: I2S は KB 単位 (0x08 = 8192)、UART は 256B 単位 (0x08 = 2048)
- `store_id = kDiscardStoreId` (0xFF) は旧host互換の読み捨て要求で、応答は
  `ReportComplete` / `ReportError`のみ。その他のstore IDでは、bindingされた新serverは成功応答に
  `StoreData(store_id, BusCapabilities record)`を加える。recordは
  [bus_capabilities.md](bus_capabilities.md)のschemaである
- 能力recordのないstatusだけの応答では、Bus作成は成功のまま、instance feature/limitは
  保守的な空snapshotとする。discard store IDは追加storeを要求しない。remote接続では別途protocol v2のHelloが必須である
- Hello (新接続) 時に全動的バスを自動 release (server 側)

### BusConfigure の cfg payload

accessor の現在の config に、既知のフィールドを上書きする。I2C は SCL 停止有無フラグを含む
16 byte が必須で、短い payload は `PROTOCOL_ERROR`。SPI、UART、I2S、PDM は短い payload のうち
完全に含まれる先頭フィールドを適用する。長い payload の余剰は読み飛ばす。

| kind | layout (LE) | 計 |
|---|---|---|
| I2C | `freq:u32, stall_us:u64, address:u16, flags:u8 (bit0=10bit, bit1=use_restart, bit2=stall_present), register_address_bytes:u8` | 16 B |
| SPI | `pin_cs:i16, pin_dc:i16, freq:u32, data_mode:u8, mode:u8 (bit0-1=spi_mode, bit2=order), cmd_len:u8, addr_len:u8, read_dummy:u8, write_dummy:u8` | 14 B |
| UART | `baud:u32, first_byte:u32, inter_byte:u32, write_timeout:u32, data_bits:u8, stop_bits:u8, parity:u8, invert:u8` | 20 B |
| I2S stream | `sample_rate:u32, write_timeout:u32, bits_per_sample:u8, channels:u8, read_timeout:u32` | 14 B |
| PDM PCM RX | `sample_rate:u32, read_timeout:u32, bits_per_sample:u8, channels:u8` | 10 B |

I2C の停止値は省略 / 0 / 明示 microsecond を区別する。remote は既存の `BusWait` にサーバ側の受付上限を載せる。ローカルの `lock_wait` は送らない。
remote server では BusWait が必須。欠落や残り 0 は実行前に拒否し、終端は NotRun とする。
旧clientの期限やforeverはserver上限で切り詰める。ローカルのbytecode実行で `BusWait` が省略された場合は登録済みAccessorの `lock_wait` を使う。

ReportOutcome は既存の ReportComplete / ReportError に加えて返す。ending は
`NotRun=0, Released=1, Unknown=2, Stuck=3`。operation / ending_error は error_t の既知値だけを受理し、
stage も定義域を検査する。未知値・不正長は PROTOCOL_ERROR。

### BusTransfer の meta

| kind | layout | 計 |
|---|---|---|
| I2C | `prefix_len:u8, prefix bytes (≤8)` → `i2c::TransferDesc` の prefix | 1-9 B |
| SPI | `flags:u8 (bit0=dc_valid, bit1=dc_level), cmd_dc:i8, addr_dc:i8, data_dc:i8, command:u32, address:u32, command_bytes:u8, address_bytes:u8, dummy_cycles:u8` | 15 B |
| UART | なし (`meta_size=0`)。tx を write し、`rx_len` byte を read | 0 B |

## BytecodeRunner

```cpp
m5::hal::v2::bytecode::BytecodeRunner runner;       // allocator は省略時 defaultAllocator()
runner.registerI2C(0, i2c_accessor);                // bus_id 0..3
runner.setGPIOGroup(M5_Hal.Gpio);                   // 統合 gpio_number_t 空間

static const uint8_t init_table[] = { /* ... */ };
auto consumed = runner.run(data::ConstDataSpan{init_table, sizeof init_table});
auto chip_id  = runner.storedData(7);               // GpioRead / BusTransfer の結果
```

- **動的バス生成** (`BusCreate` / `BusRelease`): `Server::setBusCreateHandler` でアプリ提供のコールバックを登録する。Runner は `unregisterI2C/SPI/UART/I2S/PDM(bus_id)` で binding slot を null 化する (release 時)。同じ `(kind,bus_id)` への登録は single-shot で、I2S の TX-only / RX-only / TX+RX のような形状変更は release 後に再 create する。create callback 成功後に capability encode / store 確保が失敗した場合は、同じ callback の release を呼んで生成を補償する。release 自体も失敗した場合は、残存資源を隠さないため release error を返す
- **実行パスは `data::Source` 1 本**: `run(ConstDataSpan)` は内部で `MemorySource` を被せる薄い overload。`StreamSource` (UART 直結) やファイル再生も同じ実装で動く
- **dispatch 先は事前登録制**: `registerI2C/SPI/UART(bus_id, accessor&)` に加え `registerI2S(bus_id, i2s::Accessor&)` / `registerI2S(bus_id, i2s::TxAccessor&)` / `registerI2S(bus_id, i2s::RxAccessor&)`、`registerPDM(bus_id, pdm::RxAccessor&)`、および対応する unregister。未登録の bus slot / GPIOGroup を指す命令は `INVALID_STATE`
- **store スロット**: ラベル付き 8 枠 (`memory::TempBuffer` 所有)。`run` 開始時に全クリア。同一 `store_id` への再書き込みは上書き、9 個目の異なるラベルは `OUT_OF_RESOURCE`
- **エラー方針**: 最初に失敗した命令で停止しエラーを返す。`lastOffset()` がその命令の byte offset。応答化 (report) は呼び出し側が `writeResponse` で行う
- **実行は同期**: `DelayMs` を含む全命令が呼び出しスレッドをブロックする。長い delay 入りスクリプトは runner (remote server なら poll ループ) を専有する。remote server 側の実行時間の制限規約は [remote.md](remote.md) §server の実行モデルが定める
- **ストリーミング実行の前提**: 命令は Source が 1 回の `peek` で貸せるサイズであること (`StreamSource` なら scratch ≥ 最大命令長)。命令の続きが timeout 期間を丸ごと待っても届かない場合は `BUFFER_UNDERFLOW` で停止する (途中再開は不可。`StreamSource` の peek は不足分を timeout までブロックして待つため、バイト間ギャップ程度では失敗しない)

## 対称パイプライン (応答も bytecode)

read 結果の往復に専用フォーマットを持たない。device 側の `writeResponse(sink, status)` がスロットを `StoreData` 命令列 + `Report*` + 終端として書き出し、host 側は **同じ Runner** でそれを実行する — `StoreData` がスロットを埋め、`Report*` が `statusReported()` / `reportedStatus()` / `reportedOffset()` に記録される。

```
host                                device
BytecodeEncoder → script  ─frame→  BytecodeRunner::run (HAL dispatch)
BytecodeRunner::run       ←frame─  BytecodeRunner::writeResponse
  → storedData(id) / reportedStatus()
```

`data::Sink` を取るため、`MemorySink` (ローカル組み立て) にも `MuxSink` (mux チャネル直結) にも書ける。

## BytecodeEncoder

`data::Sink&` へ命令単位 (reserve → 構築 → commit) で書く。`MemorySink` で byte 配列を組み立て、`StreamSink` なら encode 即送信。append 系は `result_t<void>` を返し、Sink が命令全長を貸せない場合は `CLOSED` / `BUFFER_OVERFLOW`。

主なメソッド: `delayMs` / `configure(bus_id, <kind>AccessConfig)` / `transfer(bus_id, <kind>TransferDesc, tx, rx_len, store_id)` / `uartTransfer` / `gpioSetMode` / `gpioWriteHigh` / `gpioWriteLow` / `gpioRead` / `gpioPortRead(store_id, slot, port_index)` / `gpioPortWrite(slot, port_index, set_mask, clear_mask)` / `storeData` / `reportError` / `reportComplete` / `end`。

## 互換性と版管理

- 本フォーマット (M5HAL bytecode v1) の段は **`experimental`** ([../stability.md](../stability.md))。`stable` を宣言するまでは非互換変更があり得る
- `stable` 宣言後の拡張は原則として**新 opcode の追加**で行う (size 前置 + critical フラグにより旧 runner とも共存できる)。命令レイアウト自体の非互換変更が必要になった場合は **v2 として別フォーマット名**を与える
- 予約 opcode の値は将来の版でも再利用しない。`ReportError` は code を **i8** で運ぶ。範囲・freeze 契約は [errors.md](errors.md) §エラー対処 hint 表 を参照。
- `ReportError` / `ReportComplete` の payload は**前方互換的に拡張され得る** (例: 下層ドライバのネイティブエラーコード等の診断 detail を末尾に追加)。受信側は既知の prefix のみ読み、余剰バイトは無視すること (命令 size が境界を自己記述するため安全にスキップできる)

## 採用しない要素

| 要素 | 不採用理由 |
|---|---|
| 長さ前置なしの命令形式 | 未知 opcode でストリーム全体が解釈不能になり前方互換を持てない |
| 応答の Sink 直行ストリーミング | ローカル実行者が応答スクリプトの自前パースを強いられる。スロット + `storedData(id)` が簡潔 |
| Device 層 dispatch | v2 の dispatch 先は Accessor + TransferDesc。Device 抽象は HAL スコープ外 |
| Simple/Compound の 2 クラス命令 | 全命令が size 前置で自己記述なら不要。「無視されては困る」は critical フラグで表現 |

## 関連

- 実例: [`examples/v2/HowToUse/Bytecode`](../../examples/v2/HowToUse/Bytecode/) — `BytecodeEncoder` で組み立てた GPIO/I2C/SPI スクリプトをボタン操作で実行する sketch (M5Stack Core BASIC)
- remote 搬送: [remote.md](remote.md) (mux 制御チャネル上の Request/Response メッセージにスクリプトを載せる)
- Source/Sink 契約: [data_io.md](data_io.md)
- 検証: [../verification.md](../verification.md) (native gtest `test_bytecode` / posix UART ミニ remote 往復)
