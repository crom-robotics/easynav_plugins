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


/// \file
/// \brief The memory OSQP works in while it solves, kept from one problem to the next.

#ifndef EASYNAV_MPC_CONTROLLER__QPMEMORY_HPP_
#define EASYNAV_MPC_CONTROLLER__QPMEMORY_HPP_

#include <cstddef>
#include <memory>

namespace easynav
{
namespace mpc
{

/// @brief A piece of memory that OSQP takes its blocks from, one after another.
///
/// OSQP makes and frees hundreds of blocks per problem and takes no allocator. So its static
/// library is linked with its malloc, calloc, realloc and free replaced (--wrap, CMakeLists.txt)
/// by functions that, in the thread and while a Use lives, take the blocks from here. What does
/// not fit comes from the heap, as without this, and the memory grows for the next problem.
class QPMemory
{
public:
#ifdef EASYNAV_MPC_QP_MEMORY
  static constexpr bool kUsed = true;
#else
  static constexpr bool kUsed = false;
#endif

  /// While it lives, OSQP (and whatever else of this library calls malloc, as Eigen does) takes
  /// its blocks in this thread from \p memory: only what is given back before it ends may be
  /// made meanwhile.
  class Use
  {
public:
    explicit Use(QPMemory & memory);
    ~Use();
    Use(const Use &) = delete;
    Use & operator=(const Use &) = delete;

private:
    QPMemory & memory_;
    QPMemory * before_;
  };

  /// A block of \p size bytes, or null if there is no room: it is counted all the same.
  void * take(std::size_t size);
  /// Whether \p block is from here, and how large it is then.
  [[nodiscard]] bool owns(const void * block) const;
  [[nodiscard]] static std::size_t size_of(const void * block);

private:
  std::unique_ptr<std::byte[]> memory_;
  std::size_t capacity_ {0};
  std::size_t used_ {0};    ///< Taken since the Use began.
  std::size_t wanted_ {0};  ///< Asked for since then, with what did not fit.
};

}  // namespace mpc
}  // namespace easynav

#endif  // EASYNAV_MPC_CONTROLLER__QPMEMORY_HPP_
