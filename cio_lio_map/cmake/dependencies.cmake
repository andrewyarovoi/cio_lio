# Copyright (c) 2026 Jacopo Cioni.
# SPDX-License-Identifier: Apache-2.0 AND MIT
#
# Licensed under the Apache License, Version 2.0 (the "License"); you may not use this file except in compliance
# with the License. You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software distributed under the License is distributed
# on an "AS IS" BASIS, WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the License for
# the specific language governing permissions and limitations under the License.
#
# This file is derived from RKO-LIO (https://github.com/PRBonn/rko_lio), distributed under the following
# license:
#
# MIT License
#
# Copyright (c) 2025 Meher V.R. Malladi.
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

include(FetchContent)

set(CIO_LIO_FETCHCONTENT_COMMON_FLAGS)
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.24")
  list(APPEND CIO_LIO_FETCHCONTENT_COMMON_FLAGS OVERRIDE_FIND_PACKAGE)
endif()
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.25")
  list(APPEND CIO_LIO_FETCHCONTENT_COMMON_FLAGS SYSTEM)
endif()
if(CMAKE_VERSION VERSION_GREATER_EQUAL "3.28")
  list(APPEND CIO_LIO_FETCHCONTENT_COMMON_FLAGS EXCLUDE_FROM_ALL)
endif()

include(${CMAKE_CURRENT_LIST_DIR}/mock_find_package.cmake)

set(CIO_LIO_MAP_USED_FETCH_CONTENT FALSE)

if(CIO_LIO_MAP_FETCH_CONTENT_DEPS)
  set(CIO_LIO_MAP_USED_FETCH_CONTENT TRUE)
  include(${CMAKE_CURRENT_LIST_DIR}/dependencies/eigen/eigen.cmake)
  include(${CMAKE_CURRENT_LIST_DIR}/dependencies/sophus/sophus.cmake)
  include(${CMAKE_CURRENT_LIST_DIR}/dependencies/tbb/tbb.cmake)
else()
  find_package(Eigen3 3.4 QUIET CONFIG)
  if(NOT Eigen3_FOUND)
    message(STATUS "cio_lio_map: system Eigen3 >= 3.4 not found; falling back to FetchContent.")
    set(CIO_LIO_MAP_USED_FETCH_CONTENT TRUE)
    include(${CMAKE_CURRENT_LIST_DIR}/dependencies/eigen/eigen.cmake)
  endif()

  find_package(Sophus QUIET CONFIG)
  if(NOT Sophus_FOUND)
    message(STATUS "cio_lio_map: system Sophus not found; falling back to FetchContent.")
    set(CIO_LIO_MAP_USED_FETCH_CONTENT TRUE)
    include(${CMAKE_CURRENT_LIST_DIR}/dependencies/sophus/sophus.cmake)
  endif()

  find_package(TBB QUIET CONFIG)
  if(NOT TBB_FOUND)
    message(STATUS "cio_lio_map: system TBB not found; falling back to FetchContent.")
    set(CIO_LIO_MAP_USED_FETCH_CONTENT TRUE)
    include(${CMAKE_CURRENT_LIST_DIR}/dependencies/tbb/tbb.cmake)
  endif()
endif()

if(CIO_LIO_MAP_BUILD_TESTS)
  find_package(Catch2 3 QUIET CONFIG)
  if(Catch2_FOUND)
    include(Catch)
  else()
    message(STATUS "cio_lio_map: system Catch2 v3 not found; falling back to FetchContent.")
    include(${CMAKE_CURRENT_LIST_DIR}/dependencies/catch2/catch2.cmake)
  endif()
endif()
