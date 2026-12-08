# design/slave_queue — slave queueと非同期受付の共通契約

> **読者**: 実装者・レビュー向け（設計仕様）。

I2C/SPI slaveは、外部masterがいつ通信を開始するかをapplication taskから予測できない。
正準APIはcaller-owned queueへTX予定dataを事前投入し、既に受信されたRX dataを後から取り出す。
`beginAccess` / `endAccess`はslave engineの受付期間を表し、local queue I/Oの可否を表さない。

## 所有とstorage

`slave::SlaveQueue`はheap容量を暗黙確保しない。callerがbyte領域とframe descriptor配列を渡す。

```cpp
template<class Descriptor = slave::FrameDescriptor>
struct QueueStorage {
    data::DataSpan bytes;
    Descriptor* descriptors;
    size_t descriptor_count;
};

slave::StaticSlaveQueueStorage<TxBytes, RxBytes, TxFrames, RxFrames> storage;
```

一方向queueにつきproducer一つ、consumer一つのSPSC契約である。TXはapplicationがproducer、backendが
consumer。RXはbackendがproducer、applicationがconsumer。payload/descriptorを先に書き、releaseで
indexをpublishし、consumerがacquireで観測する。descriptor自体へatomicやvptrを入れない。

Accessor、queue、storage、event callbackの寿命はbackend producerより長くなければならない。
`endAccess`はproducerを停止・退去させてからcaller pointerをdetachする。期限内に停止できないbackendは
hard abortまたは明示errorを返し、caller storageへ後から触れてはならない。

## Byte / Frame mode

TXとRXはそれぞれ`QueueMode::Byte`または`QueueMode::Frame`へ固定する。未消費dataまたは有効reservationが
ある間はmode変更を`INVALID_STATE`で拒否する。暗黙mode選択や同一directionのbyte/frame混在は行わない。

byte API:

- `write(ConstDataSpan)`はenqueueしたbyte数を返す
- `read(DataSpan)`はdequeueしたbyte数を返す
- 空queueへのnon-zero read、満杯queueへのnon-zero writeは`WOULD_BLOCK`
- short successはerrorではない。未読RXを上書きしない

frame API:

- consumerは最大2 spanの`FrameView`を`peekFrame()`し、`popFrame()`で一体消費する
- producerは`reserveFrame` → payload書込み → `commitFrame`、または`writeFrame`を使う
- reservationはmove-only tokenで識別し、stale/wrong-owner/double commitを拒否する
- zero-length frameもdescriptor一個を消費する
- Access境界を越える未commit reservationは禁止。`endAccess`はcancel後もbackend終了とunlockを続行し、
  より強いcleanup errorがなければ`INVALID_STATE`を返す

## metadataとkind固有detail

共通`FrameMetadata`は`frame_id`、`wire_bytes`、`stored_bytes`、`dropped_bytes`、`FrameFlags`、
`error`、`segment_count`を持つ。payload offset/lengthとcounterは32-bitで、飽和またはbind時rejectにより
silent truncateしない。

protocol固有detailを共通descriptorへ埋め込まない。I2Cは別storageの`I2cFrameSegment`をcommon frameと
atomicにpublish/popし、START/repeated START/direction/offset/lengthを表す。detail capacityだけが不足した
場合もcommon frameを保持し、metadataでdetail欠落を観測可能にする。SPIは一つのCS区間を一つのcommon
frameとし、初期APIにSPI固有segment配列を持たない。

## overflow、underrun、status

RX容量不足では未読dataを上書きせず、新着の保存できないsuffixをdropする。TX不足はAccessConfigの
backend capabilityに従いfill/stretch/NACK等でwireを進めるが、存在しない実dataを消費済みにしない。
`QueueStatus`はdropped byte/frame、underrun回数、sticky eventを32-bit counterで保持する。
status clearはsnapshotを返し、queue dataを消去しない。queue dataの`clearTx/clearRx`はinactive時だけ許可する。

### queue容量を超えるstreaming

**queue容量は未読backlogの上限であって、一取引のbyte数の上限ではない。** 一取引あたりの転送量に
API上限は無く、byte領域は容量を超えた時点でringとしてwrapする (wrapは観測面に現れない)。容量超の
取引がbyte-perfectになる条件は方向ごとに異なり、**どちらも「間に合わなかったとき何が起きるか」が
backend capabilityで決まる**:

- **RX (受信)**: consumerが`read`/`popFrame`でdrainし続ける限り、容量の何倍の取引でも欠落しない。
  drainが追いつかない場合の扱いは`BusFeature::SlaveRxBackPressure`で分かれるが、
  **どちらも「消費を怠ってよい」という意味ではない**:
  - 申告するbackendは、次のwrite addressまたは取引途中でwireを保持し、backend内部には最大HW FIFO
    tailとその受信eventを保存できる固定reserveを残す。従ってSTOP境界で初めてdrainされる短いtailと
    通常の`endAccess`最終drainもdropしない。consumerが再びdrainするまでmaster側の取引はstretchされ、
    drain再開後はそのまま進行する。`endAccess(timeout)`の期限切れによる強制teardownはこの正常系保証の
    外であり、Busをbrokenにする。
  - 申告しないbackendは、取引の途中でもbacklog超過分をその場でdropする。
  いずれもsilent truncateはしない。**「容量超でもbyte-perfect」が成立するのは、consumerが
  drainを続けている限りにおいて**である。
- **TX (送信)**: 容量超が送れるかは**backendがTX queueをいつ解放するか**で決まる。取引中に
  「実際にwireへ出た」と確定できるbackendは、producerが`write`/`commitFrame`でrefillし続ける限り
  容量超を送れる。refillが間に合わない場合は`SlaveBusConfig::tx_underrun`に従い、
  `TxUnderrun::Stretch`を受理するbackendはwireを保持するので取引はbyte-perfectのまま延びる。
  `TxUnderrun::Fill`だけを受理するbackendは`tx_fill_byte`をwireへ送出しunderrun counterを上げる
  (**fill byteはwire上で実dataと区別できない**)。
  ESP-IDF I2C slaveのqueued backend (LL / BE) も、HW FIFO占有と取引境界の証拠から確定したbyteを
  caller queueへ返すため、容量超TXを提供する。LLは`Stretch`を選べるため、producerが
  `stretch_timeout_ms`以内にrefillする限りbyte-perfectである。timeout後はfillへfallbackする。
  LL / BEで`Fill`を選んだ場合はproducerのrefillがwireに間に合う保証はなく、間に合わなければ
  fill送出とunderrun計上になる。BEはclock stretchを持たないため`Stretch`を受理しない。

**未送出TXの残り方**: backendは「実際にwireへ出た」と証明できたTX byteだけをqueueからpopする。
証明手段がFIFO占有の観測しかないbackendでは、取引終端でshifterに残った可能性のある最後の1 byteを
未送出として保守的にqueueへ戻す (ESP-IDF I2C slaveのアルゴリズム正本 =
[`slave_tx_ledger.hpp`](../../src/m5_hal/variants/frameworks/espidf/hal/i2c/detail/slave_tx_ledger.hpp)
の`SlaveTxLedger` doc comment)。したがって**masterが全byteを受け取った直後でも、read取引1件につき
最大1 byteがqueueに残って見える**ことがある。これは欠落ではなく、次のreadでこのbyteから再送される。

consumer / producerのループ周期がそのまま律速になる。wireの1byteは100kHzで約90µs・400kHzで約23µs
なので、`delayMs(1)`刻みのpollingループは100kHzで約11byte・400kHzで約44byte進む間眠る — 64byte級の
queueでは1回の空振りで容量に達する。容量超streamingのループは、sleep無しのtight pollか
`ISlaveBus::waitForActivity`による起床で組む。

## event

callbackはfunction pointer + `void*`で登録し、ISRからuser callbackを直接呼ばない。backendはlevel eventを
publishし、task文脈の`dispatchEvents()`または`eventService()`が配送する。同一generation・同一pending bitは
ownerの`acknowledgeEvents()`まで再配送しない。acknowledgeはclear後にlevelを再確認し、競合更新を失わない。

主なeventはRX available、TX space、frame completed、overflow、underrun、bus brokenである。eventは通知で
あってqueue dataの所有権移動ではないため、consumerは配送後にqueueを再確認する。

## Access lifecycle

`beginAccess`はlock取得、OperationContext runtime初期化、backend `beginOperation`、外部受付開始を行う。
`endAccess`は新規受付をfenceし、進行中wire frameを期限内に完了またはabortし、backend `endOperation`、
lock解放を行う。Accessはnon-nestable。一つのAccessに任意個の外部master frameが到着し得る。

`beginOperation/endOperation`はAccessor-owned Contextを検査するnon-virtual入口で、providerの派生点は
`beginOperationBackend/endOperationBackend`である。Bus・Accessor・generation・live lock owner不一致は
`INVALID_STATE`。backend endの成否にかかわらず、worker/ISRがquiesceしてhookから戻った後にContext slotを失効する。

slaveの`endAccess()`は`SlaveBusConfig::end_wait`（既定1000 ms）を使い、`endAccess(bus::Wait)`で上書きできる。終了は開始区間とは独立した予算を持つ。終了hookにはconstの終了用
`bus::OperationRuntime`を別引数で渡し、Accessの開始時刻・予算を書き換えない。
slaveのAccessorも `bus::ScopedAccess` で利用できる。受付終了の成否を確認するには `finish()` を使う。
明示の `endAccess(bus::Wait)` に内部表現に収まらない値を渡した場合は `UNSUPPORTED` を返し、
受付は継続する。表現可能な待ちで再度終了できる。

TX preloadとinactive後のRX drainは許可するため、local `read/write`はAccess外でも使える。Config変更、callback
交換、queue clear、mode変更はinactiveかつ該当queueが安全な状態でだけ許可する。

backendが要求mode、frame境界、abort、lifetime fenceを正確に実装できない場合、近似せず
`UNSUPPORTED`を返す。silent fallbackでByteをFrameとして申告したり、複数wire frameを一つへ併合しない。

## 関連

- [bus_accessor.md](bus_accessor.md)
- [i2c_slave.md](i2c_slave.md)
- [spi.md](spi.md)
- [errors.md](errors.md)

## 受付開始の結果

I2C / SPI slave の引数なし `beginAccess()` は、別の受付期間が終わるまでロックが解放されないため、
一度だけロックを試行する。確保後の準備ではバックエンド固有の有限予算を使う。
`beginAccess(bus::Wait)` はロックと準備で同じ期限を共有する。明示のゼロもロックは即時試行となる。

| 状況 | `beginAccess()` | `beginAccess(bus::Wait)` |
|---|---|---|
| 他タスクがロックを保持 | 即 `BUSY` | 有限待ちが満了すると `TIMEOUT_ERROR` |
| 同じタスクが別の Accessor でロックを保持 | 即 `INVALID_STATE` | 即 `INVALID_STATE` |
| 同じ Accessor の二重開始 | `INVALID_STATE` | `INVALID_STATE` |
| mutex が初期化されていない | `INVALID_STATE` | `INVALID_STATE` |
| バスが閉じている | `CLOSED` | `CLOSED` |
| ロック取得後、バックエンド準備が期限切れ | `TIMEOUT_ERROR` | `TIMEOUT_ERROR` |

`bus::ScopedAccess{slave}` は引数なしの `beginAccess()` と同じ結果を返す。待ちを指定した
`bus::ScopedAccess{slave, wait}` は明示の overload を呼ぶ。

`endAccess()` は `SlaveBusConfig::end_wait`（既定1000 ms）を使い、
`endAccess(bus::Wait)` で上書きできる。ローカルキューの I/O 待ちは各 I/O 呼び出しで指定する。
