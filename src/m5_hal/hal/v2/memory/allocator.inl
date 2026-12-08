// SPDX-License-Identifier: MIT
#ifndef M5_HAL_HAL_V2_MEMORY_ALLOCATOR_INL_
#define M5_HAL_HAL_V2_MEMORY_ALLOCATOR_INL_

#include "allocator.hpp"
#include "../assert.hpp"

#include <algorithm>
#include <cstring>
#include <utility>

namespace m5 {
namespace hal {
M5HAL_INLINE_V2 namespace v2
{
    namespace memory {

    namespace {
    FallbackOps validateFallback(FallbackOps fallback)
    {
        M5HAL_ASSERT(fallback.valid(), "Allocator fallback requires a malloc/free pair");
        return fallback.valid() ? fallback : FallbackOps{};
    }
    }  // namespace

    Allocator::Allocator() : Allocator{FallbackOps{}}
    {
    }

    Allocator::Allocator(FallbackOps fallback) : _fallback{validateFallback(fallback)}
    {
    }

    void* Allocator::allocate(size_t size, usage_t usage)
    {
        if (usage == usage_t::Temp) {
            void* p = _temp_pool.allocate(size);
            if (p != nullptr) {
                return p;
            }
        }

        return mallocFallback(size, usage);
    }

    void* Allocator::reallocate(void* ptr, size_t preserve_size, size_t new_size, usage_t usage)
    {
        if (ptr == nullptr) {
            return allocate(new_size, usage);
        }
        if (new_size == 0) {
            deallocate(ptr);
            return nullptr;
        }

        // Dispatch on where `ptr` actually lives, not on `usage`: a
        // pool-owned pointer must never reach the fallback reallocator
        // (it is not a heap pointer). `usage` only decides where the
        // data moves to.
        if (_temp_pool.owns(ptr)) {
            if (usage == usage_t::Temp) {
                void* pool_ptr = _temp_pool.reallocate(ptr, preserve_size, new_size);
                if (pool_ptr != nullptr) {
                    return pool_ptr;
                }
            }
            // Move out of the pool: either the usage changed away from
            // temp, or the pool cannot satisfy `new_size`.
            void* next = allocate(new_size, usage);
            if (next == nullptr) {
                return nullptr;
            }
            // `preserve_size` is caller input; clamp the copy to the actual
            // block run so it cannot read past the old pool allocation.
            const size_t pool_capacity = _temp_pool.allocationSize(ptr);
            std::memcpy(next, ptr, std::min(std::min(preserve_size, new_size), pool_capacity));
            deallocate(ptr);
            return next;
        }

        return reallocFallback(ptr, preserve_size, new_size, usage);
    }

    void Allocator::deallocate(void* ptr)
    {
        if (_temp_pool.deallocate(ptr)) {
            _temp_release_count.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        // A pointer inside the pool that the pool refused (double free or
        // interior pointer) must not reach the fallback `free` — that
        // would corrupt the heap. Contract violation: crash in debug,
        // ignore in release.
        if (_temp_pool.owns(ptr)) {
            M5HAL_ASSERT(false, "Allocator::deallocate: invalid in-pool pointer (double free or interior pointer)");
            return;
        }

        freeFallback(ptr);
    }

    size_t Allocator::usedBlocks() const
    {
        return _temp_pool.usedBlocks();
    }

    size_t Allocator::freeTempBlocks() const
    {
        return _temp_pool.freeSingleBlocks();
    }

    bool Allocator::hasTempPool() const
    {
        return _temp_pool.hasStorage();
    }

    size_t Allocator::largestFreeRun() const
    {
        return _temp_pool.largestFreeRun();
    }

    size_t Allocator::tempReleaseCount() const
    {
        return _temp_release_count.load(std::memory_order_relaxed);
    }

    bool Allocator::isTempPoolAllocation(const void* ptr) const
    {
        return _temp_pool.allocationSize(ptr) != 0;
    }

    void* Allocator::mallocFallback(size_t size, usage_t usage)
    {
        if (size == 0) {
            return nullptr;
        }

        malloc_fn_t malloc_fn = _fallback.malloc_fn;
        if (malloc_fn != nullptr) {
            return malloc_fn(size, usage);
        }
#if defined(ESP_PLATFORM)
        if (usage == usage_t::Temp) {
            return detail::allocateEspidfTemp(size);
        }
#endif
        return std::malloc(size);
    }

    void* Allocator::reallocFallback(void* ptr, size_t preserve_size, size_t new_size, usage_t usage)
    {
        realloc_fn_t realloc_fn = _fallback.realloc_fn;
        if (realloc_fn != nullptr) {
            return realloc_fn(ptr, preserve_size, new_size, usage);
        }

        void* next = mallocFallback(new_size, usage);
        if (next == nullptr) {
            return nullptr;
        }
        std::memcpy(next, ptr, std::min(preserve_size, new_size));
        freeFallback(ptr);
        return next;
    }

    void Allocator::freeFallback(void* ptr)
    {
        if (ptr == nullptr) {
            return;
        }

        free_fn_t free_fn = _fallback.free_fn;
        if (free_fn != nullptr) {
            free_fn(ptr);
            return;
        }
        std::free(ptr);
    }

    TempBuffer::TempBuffer(Allocator& alloc, size_t size, usage_t usage)
        : _alloc(&alloc), _ptr(alloc.allocate(size, usage)), _size(_ptr != nullptr ? size : 0), _usage(usage)
    {
    }

    TempBuffer::~TempBuffer()
    {
        reset();
    }

    TempBuffer::TempBuffer(TempBuffer&& other) noexcept
        : _alloc(other._alloc), _ptr(other._ptr), _size(other._size), _usage(other._usage)
    {
        other._alloc = nullptr;
        other._ptr   = nullptr;
        other._size  = 0;
        other._usage = usage_t::Temp;
    }

    TempBuffer& TempBuffer::operator=(TempBuffer&& other) noexcept
    {
        if (this != &other) {
            reset();
            _alloc       = other._alloc;
            _ptr         = other._ptr;
            _size        = other._size;
            _usage       = other._usage;
            other._alloc = nullptr;
            other._ptr   = nullptr;
            other._size  = 0;
            other._usage = usage_t::Temp;
        }
        return *this;
    }

    bool TempBuffer::reallocate(size_t size)
    {
        if (_alloc == nullptr) {
            return size == 0;
        }
        void* ptr = _alloc->reallocate(_ptr, _size, size, _usage);
        if (ptr == nullptr && size != 0) {
            return false;
        }
        _ptr  = ptr;
        _size = size;
        return true;
    }

    void TempBuffer::reset()
    {
        if (_ptr != nullptr && _alloc != nullptr) {
            _alloc->deallocate(_ptr);
        }
        _alloc = nullptr;
        _ptr   = nullptr;
        _size  = 0;
        _usage = usage_t::Temp;
    }

    void* TempBuffer::release()
    {
        void* p = _ptr;
        _alloc  = nullptr;
        _ptr    = nullptr;
        _size   = 0;
        _usage  = usage_t::Temp;
        return p;
    }

    }  // namespace memory
}
}  // namespace hal
}  // namespace m5

#endif  // M5_HAL_HAL_V2_MEMORY_ALLOCATOR_INL_
