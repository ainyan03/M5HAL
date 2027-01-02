# architecture — M5HAL v2 全体構造

> **読者**: 実装者・レビュー向け（設計仕様）。

M5HAL v2 API の全体構造と設計原則を示す。 個別の設計は [design/](design/) 配下を参照。

## 設計原則

- **組み込みファースト** — RTTI / 例外に依存しない
- **シンプル優先** — 状態機械や補助状態は必要最小限にとどめる
- **宣言と実装の分離** — ヘッダは宣言を中心に置き、 重い実装は `.inl` 等に分離する
- **同期 API を正本とする** — 非同期機構を追加する場合も同期契約を正本として維持する
- **テストで契約を担保する** — 抽象基底の契約はユニットテストで検証する
- **無駄を省く最適化は迷わず行う** — 不要なコピーや不要な状態を省けば、 実装は単純になり速度も上がる (§最適化の判断)
- **汎用性や単純さを犠牲にする最適化は、 要件を満たせないと実測で示せたときだけ** (§最適化の判断)
- **後始末と回復を利用者に書かせない** — 失敗の後は、 ライブラリが壊さない範囲で自動で戻し、 戻せない状態だけを
  エラーで知らせる。 利用者の呼び出しを増やす前に、 ライブラリの中で判断できないかを探す
- **検査と計算は前処理に寄せる** — 設定・登録・開始の時点で済むものは、 転送ごとの経路に置かない。
  転送ごとの経路には、 実行時にしか起きない失敗の検査だけを残す
- **メモリの置き場所は寿命で決める** — 短いスコープの中だけならスタック (大きいものは除く)、 スコープを跨ぐ一時領域は
  HAL の allocator、 永続するものは allocator の外 (メンバ・静的領域・初期化時の確保) に置く
- **IRAM は機能上必要なときだけ使う** — キャッシュ無効時に走る ISR など。 速度の改善だけを目的に配置しない
- **先行整備をしすぎない** — 実需が見えていない抽象は導入しない

## 最適化の判断

1. **無駄を省く** (不要なコピー・不要な状態) — 単純さと速さは両立する。 迷わず行う。
2. **汎用性や単純さを犠牲にして速くする** — 要件を満たせないことを実測で示せたときだけ行う。
   「その方が速いから」は理由にならない。
3. **どちらの場合も、 API の形に出る選択は理由をここか design/ に書く。** API の形に出た選択は、
   利用者のコードがそれに合わせて書かれるため、 あとから消せない。

例:

- `data::Source::peek` が借用 Span を返すのは **1**。 RAM / ROM に既にあるデータを無駄に複製せず、
  ストリームのデータも同じ型で扱える。 ただし借用の lifetime 規則は API の形に出るため **3** が要る
  ([design/data_io.md](design/data_io.md) §Source の契約)
- `PinBackup` の IO_MUX 配列 weak シンボル化は実装の内側に閉じる。 利用者のコードは変わらないので
  **3** は不要 — 明日ふつうの配列に戻しても誰も気づかない

## 層構成

依存は上から下への一方向を原則とする。

```text
hal           外界との入出力資源 (I2C, SPI, UART, GPIO 等) と
              実行環境設備 (time, mutex = runtime kind)                  → m5::hal::*
core          ハードウェア非依存の基盤 (error, span, chunk, source, sink)  → m5::core::*         (予約層、 現行リリース未実装)
variants      層を横断するメタ機構                                        → lhal::v2::variants::*
```

- `core` は他層へ依存しない
- `hal` は `core` に依存してよい
- 抽象基底レベルでの相互依存は避ける

> **runtime 設備は hal 層の 1 kind**: time / mutex は独立 namespace (`m5::runtime::*`) ではなく
> **`m5::hal::v2::runtime`** の HAL kind (variant flat 注入) として提供する
> ([design/runtime.md](design/runtime.md))。 `m5::*` 直下の独立 namespace は他公式ライブラリとの
> 名前先取り問題があり、 v0/v2 世代分離の外に出てしまうため採らない。
>
> **`core` は予約層**: 現行リリースでは `src/m5_hal/core/` ディレクトリは存在せず、 namespace
> `m5::core::*` の実体もまだ持たない。 span/chunk 等の hal-agnostic 共通型を分離する際の予約と
> して、 名前と依存方向だけを先取りで定義している。 cross-cutting な型 (`error_t` 等) は現行では
> `m5::hal::v2::error::*` に置く ([design/v0_v2_coexistence.md](design/v0_v2_coexistence.md))。

## HAL object 層

**既定の v2 caller 入口は `m5::hal::v2::M5_Hal` object** (`m5::hal::v2::Hal&` 型)。
`Hal` はローカルとリモートで共通の public facade で、sub-object (`Gpio` / `I2C` / `SPI` /
`UART` / `I2S` / `PDM` / `Services` / `Memory`) を束ねる。`Hal()` は独立した
`ResourceDomain` を作り、`Hal(domain)` は指定した domain の GPIO・サービス・メモリを共有する。
バス実体はプロセス共通の `GlobalBusRegistry` が所有する。配線等を表す 32 バイトの
`ResourceKey` を domain ごとに照合し、各 view は世代付きの 8 バイトのハンドルを返す。

`hal.begin()` はローカルに接続する。リモート接続を使う場合は `<M5HAL_v2_remote.hpp>` をインクルードし、
`remote::connect(hal, "uart:<path>")` / `remote::connect(hal, "tcp:<host>:<port>")` で指定した機器に接続する
（`Hal` 自体は型消去した `bus::IHalBinding` を所有し、リモート型へ依存しない）。どちらも機器の GPIO があれば slot 0 に登録する。
以降の `hal.I2C.acquire(cfg)` などの呼び方は共通である。複数機器を同時に扱う場合は
機器ごとに `Hal` を用意する。接続先を変更するには `end()` を完了してから再度接続する。
最後の束縛を閉じると、その domain の旧 bus handle は `CLOSED` になる。
詳細は [design/remote.md](design/remote.md) と [design/bus_accessor.md](design/bus_accessor.md) を参照。

取得済みBusは全kind共通の`capabilities()`で、現在のinstanceが実装するoperation、数値limit、
backend/session generationの固定長snapshotを返す。local/remoteのgeneric preflightはこのsnapshotを正本とする。
詳細は[design/bus_capabilities.md](design/bus_capabilities.md)。

`Hal` は copy / move ともに不可。ローカル singleton を移動させず、remote connection や proxy cache の
非自明な状態を複製・移送しないためである。関数へは `Hal&` で渡し、所有が必要なら
`std::unique_ptr<Hal>` を使う。

`hal/` コア層は board ID や board preset catalog を持たない。`Hal::begin()` は引数なしのマイコン資源・接続専用とし、ボード検出や表示・タッチ・バックライト等の外部周辺デバイス設定を持たない。`variant_id_t` は backend 実装を識別する型であり、board 識別子を同じ番号空間へ混在させない。

外付け IC ドライバ (`drivers/`) と製品配線・機種自動識別 (`boards/`) は、将来別ライブラリへ切り出し可能な opt-in の上位層として `hal/` の外に置く（配置の正本 = [reference/directory-layout.md](reference/directory-layout.md)）。依存方向は `boards/` → `drivers/` → `hal/`・`lhal_if/` の単方向とし、`hal/` コア層からの逆依存は設けない。

`boards/` の入口と寿命契約:

- **型による選択**: 自動識別の有無は実行時フラグではなく型で選ぶ。ボード不要なら `boards/` を include せず `Hal::begin()` のみ（ボードコード 0 B）、機種固定なら具象ボード型（例: `CoreS3`）、自動識別なら `AutoBoard<Candidates>` を使う。`AutoBoard` は型未選択時には単一候補でも必ず `probe()` を実行する。一度選択された型は同一ローカル `Hal` 個体での再 `begin()` 時に再 `probe()` せず再利用し（同一 `Hal` の `end()` → ローカル再 `begin()` は許容）、別 `Hal` 個体や外部接続は `UnsupportedBinding` で拒否する（詳細理由は `lastError()` で返す）。別の `Hal` へ付け替える場合は新しい `AutoBoard` を作る。
- **1 発入口と借用入口の分離**: 引数なし `board.begin()` は既定 `Hal`（`getDefaultHal()`）が未接続ならローカル接続を開始してそのまま進み、ローカル接続済みなら再利用、外部接続や終了途中 (`Ending`) なら拒否する。引数あり `board.begin(Hal&)` および候補ボードの `probe(Hal&)` は接続済みローカル `Hal` の借用専用であり、接続を作らず未接続・終了途中・外部接続を I/O 前に拒否する。束縛条件や `Hal` 不一致で拒否された `begin()` / `begin(Hal&)` は、稼働中ボードを終了せずそのまま維持する。
- **寿命と所有**: `board.end()` は自デバイスと自身が新規作成したバスのみ閉じ、`Hal` 自体は閉じない（`Hal::end()` は同一ドメインのアイドルバスをすべて閉じる — 共有ローカルドメインでは最後の `Hal` が離脱するときに閉じる — ため、`Hal` の寿命はアプリ側が持つ）。具象ボードで `end()` 時に他者使用中などで閉じられなかった所有バスは後続の `end()`・`begin()`・破棄時に再試行して閉じる（破棄時点でも閉じられないバスや、`end()` で具象ボードを破棄する `AutoBoard` の残存バスは `Hal::end()` または保持ハンドルの `close()` による回収が必要）。1 つの `Hal` で同時に生きている（`begin()` 済み・未 `end()`）ボードは 1 つまでとする（`end()` 後に別ボードを使うことは可）。ボードが作成したバスを利用者が借りた場合、借り手は `board.end()` 前に利用を終える。長く使うバスはアプリが先に開いて貸す。
- **probe の性質**: `probe(Hal&)` は原則として受動的な識別（存在確認と ID 読み取り）にとどめる。ハードウェア制約によりリセットや共有バス準備などの能動操作を伴う候補は、該当ボードヘッダにその前提を明記する。

`m5::hal::v2::<kind>::*` 配下の勝者バインドされた関数 (例: `gpio::getGPIO()`) はlocal connectionの
bootstrap seamとして内部利用するため、callerが直接呼ぶ必要はない (詳細は
[design/gpio.md](design/gpio.md) §caller 向けentry point)。

namespace-scope initializer や他ライブラリの global ctor から触る場合は `getM5_Hal()` を使う (`Hal&` を返す。 `M5_Hal` alias は eager-init のため lazy-safe ではない、 lazy-safe accessor は `getM5_Hal()` のみ)。

## namespace と配置

### namespace 帰属

- HAL の範疇は `m5::hal::*` 配下に置く (runtime 設備も `m5::hal::v2::runtime` の 1 kind)
- core (予約層) は `m5::*` 直下の別 namespace に置く
- cross-cuttingな型もAPI世代に属する間は`m5::hal::vN::*`配下に置く。現行`error_t`は
  `m5::hal::v2::error::*`で、世代非依存の`m5::hal::*`直下へはまだ置かない
- v2 の実体は `lhal::v2::*` に定義し、`m5::hal::v2::*` から公開する。variant 機構は `lhal::v2::variants::*` に置く
- ライブラリは global な短縮 namespace alias `m5hal` を定義しない。例や利用コードで使う場合は
  `namespace m5hal = m5::hal::v2;` のように caller 自身のスコープで定義する。取り消しにくい global 名を
  公式 API として予約せず、世代の既定切替は inline namespace の仕組みに委ねる

v0/v2共存による物理namespace (`m5::hal::v2::<kind>`等) とinline展開の詳細は
[design/v0_v2_coexistence.md](design/v0_v2_coexistence.md) §namespace 配置 を参照。

### ディレクトリ配置

物理配置は namespace に対応させる。配置、include 形式、主要ファイルの検索先は
[reference/directory-layout.md](reference/directory-layout.md) を正本とする。variant が公開する
provider symbolだけは、物理ファイルを`variants/`配下に置いたまま`m5::hal::v2::<kind>`へ公開する。
この例外の意味論と公開symbolは[design/variants.md](design/variants.md)
§offer 要件 (facade bus kind)を参照。

## 参照

- [design/bus_accessor.md](design/bus_accessor.md)
- [design/bus_capabilities.md](design/bus_capabilities.md)
- [design/runtime.md](design/runtime.md)
- [design/data_io.md](design/data_io.md)
- [design/transfer_desc.md](design/transfer_desc.md)
- [design/variants.md](design/variants.md)
- [design/gpio.md](design/gpio.md)
- [design/i2c.md](design/i2c.md)
- [reference/directory-layout.md](reference/directory-layout.md)
