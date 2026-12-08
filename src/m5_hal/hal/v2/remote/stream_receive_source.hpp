// SPDX-License-Identifier: MIT
#ifndef M5_HAL_REMOTE_STREAM_RECEIVE_SOURCE_HPP_
#define M5_HAL_REMOTE_STREAM_RECEIVE_SOURCE_HPP_

#include "../assert.hpp"
#include "../data/block.hpp"

#include <algorithm>
#include <cstddef>

namespace m5::hal::v2::remote::detail {

// The mux receive queue can refill after it reports EOF. The request's
// declared length and explicit closure define this source's lifetime.
// The queue must outlive this wrapper, which is its sole consumer.
class StreamReceiveSource final : public data::Source {
public:
    StreamReceiveSource(data::BlockSource& source, size_t length) : _source{&source}, _remaining{length}
    {
    }

    result_t<data::ConstDataSpan> peek(size_t max_len) override
    {
        const size_t count = std::min(max_len, _remaining);
        if (count == 0) {
            return data::ConstDataSpan{};
        }
        return _source->peek(count);
    }

    result_t<void> advance(size_t count) override
    {
        // The SPI backend advances exactly what it peeked and staged. An
        // overshoot cannot reserve a skip against future Data frames.
        const size_t step = std::min({count, _remaining, _source->totalBuffered()});
        auto result       = _source->advance(step);
        if (result.has_value()) {
            _remaining -= step;
            _consumed += step;
        }
        return result;
    }

    bool eof() const override
    {
        return _remaining == 0;
    }

    bool closed() const override
    {
        return _closed || _remaining == 0;
    }

    // Graceful close retains buffered bytes. Cancellation drains only DMA
    // already submitted by excluding bytes still owned by the mux queue.
    void close(bool drain_buffered = true)
    {
        _remaining = drain_buffered ? std::min(_remaining, _source->totalBuffered()) : 0;
        _closed    = true;
    }

    size_t consumed() const
    {
        return _consumed;
    }

private:
    bool awaitsRefill() const override
    {
        return !closed();
    }

    data::BlockSource* _source;
    size_t _remaining;
    size_t _consumed = 0;
    bool _closed     = false;
};

}  // namespace m5::hal::v2::remote::detail

#endif  // M5_HAL_REMOTE_STREAM_RECEIVE_SOURCE_HPP_
