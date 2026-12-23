// Copyright 2026 Intelligent Robotics Lab
//
// This file is part of the project Easy Navigation (EasyNav in short)
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#include "QPMemory.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <new>

namespace easynav
{
namespace mpc
{

namespace
{

// What malloc aligns to, and the room before each block for its size.
constexpr std::size_t kAlignment = alignof(std::max_align_t);
constexpr std::size_t kLargest = SIZE_MAX / 4;

thread_local QPMemory * in_use = nullptr;

}  // namespace

QPMemory::Use::Use(QPMemory & memory)
: memory_(memory), before_(in_use)
{
  memory_.used_ = memory_.wanted_ = 0;
  if (kUsed) {
    in_use = &memory_;
  }
}

QPMemory::Use::~Use()
{
  in_use = before_;
  if (memory_.wanted_ > memory_.capacity_) {
    // Half as much again: a few more obstacles do not make it grow another time
    const std::size_t capacity = memory_.wanted_ + memory_.wanted_ / 2;
    memory_.memory_.reset(new (std::nothrow) std::byte[capacity]);
    memory_.capacity_ = memory_.memory_ ? capacity : 0;
  }
}

void * QPMemory::take(std::size_t size)
{
  if (size > kLargest) {
    return nullptr;
  }
  const std::size_t whole = kAlignment + (size + kAlignment - 1) / kAlignment * kAlignment;
  wanted_ = std::min(wanted_ + whole, kLargest);
  if (whole > capacity_ - used_) {
    return nullptr;
  }
  std::byte * block = memory_.get() + used_;
  used_ += whole;
  std::memcpy(block, &size, sizeof(size));
  return block + kAlignment;
}

bool QPMemory::owns(const void * block) const
{
  const auto * at = static_cast<const std::byte *>(block);
  return std::greater_equal<>()(at, memory_.get()) &&
         std::less<>()(at, memory_.get() + capacity_);
}

std::size_t QPMemory::size_of(const void * block)
{
  std::size_t size = 0;
  std::memcpy(&size, static_cast<const std::byte *>(block) - kAlignment, sizeof(size));
  return size;
}

}  // namespace mpc
}  // namespace easynav

#ifdef EASYNAV_MPC_QP_MEMORY
using easynav::mpc::in_use;

// What the linker puts in the place of malloc and the others in this library (--wrap), and only
// in it.
extern "C"
{
void * __real_malloc(std::size_t size);
void * __real_calloc(std::size_t count, std::size_t size);
void * __real_realloc(void * block, std::size_t size);
void __real_free(void * block);

#pragma GCC visibility push(hidden)

void * __wrap_malloc(std::size_t size)
{
  if (in_use != nullptr) {
    if (void * block = in_use->take(size)) {return block;}
  }
  return __real_malloc(size);
}

void * __wrap_calloc(std::size_t count, std::size_t size)
{
  if (in_use != nullptr && (size == 0 || count <= SIZE_MAX / size)) {
    if (void * block = in_use->take(count * size)) {
      return std::memset(block, 0, count * size);
    }
  }
  return __real_calloc(count, size);
}

void * __wrap_realloc(void * block, std::size_t size)
{
  if (in_use == nullptr || (block != nullptr && !in_use->owns(block))) {
    return __real_realloc(block, size);
  }
  void * moved = __wrap_malloc(size);
  if (moved != nullptr && block != nullptr) {
    std::memcpy(moved, block, std::min(size, in_use->size_of(block)));
  }
  return moved;
}

void __wrap_free(void * block)
{
  if (in_use != nullptr && in_use->owns(block)) {
    return;  // All at once, when the Use ends
  }
  __real_free(block);
}

#pragma GCC visibility pop
}  // extern "C"
#endif
