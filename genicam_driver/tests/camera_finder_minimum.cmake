# Copyright (c) 2026 Xia Chao
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#    * Neither the name of the copyright holder nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.

cmake_minimum_required(VERSION 3.16)

execute_process(
  COMMAND "${FINDER}" --ros-args -p output_format:=yaml -p minimum_devices:=4294967296
  RESULT_VARIABLE result
  OUTPUT_VARIABLE inventory
  ERROR_VARIABLE diagnostic)
if(NOT result STREQUAL "1" OR inventory STREQUAL "" OR
    NOT diagnostic MATCHES "Found [0-9]+ camera\\(s\\)[.] minimum_devices requires 4294967296")
  message(FATAL_ERROR "Finder did not report the unmet device threshold: ${result}\n${diagnostic}")
endif()

execute_process(
  COMMAND "${FINDER}" --ros-args -p output_format:=yaml -p minimum_devices:=-1
  RESULT_VARIABLE result
  OUTPUT_VARIABLE inventory
  ERROR_VARIABLE diagnostic)
if(NOT result STREQUAL "1" OR NOT inventory STREQUAL "" OR
    NOT diagnostic MATCHES "minimum_devices must be nonnegative")
  message(FATAL_ERROR "Finder accepted a negative threshold: ${result}\n${diagnostic}")
endif()

function(expect_fake_inventory minimum expected_status diagnostic_pattern)
  execute_process(
    COMMAND "${FINDER}" --ros-args -p transport:=Fake -p output_format:=yaml
      -p "minimum_devices:=${minimum}"
    RESULT_VARIABLE status
    OUTPUT_VARIABLE inventory
    ERROR_VARIABLE diagnostic)
  string(REGEX MATCHALL "\"id\":" inventory_ids "${inventory}")
  list(LENGTH inventory_ids device_count)
  if(NOT status STREQUAL expected_status OR NOT device_count EQUAL 1 OR
      NOT inventory MATCHES "\"id\": \"Fake_1\"" OR
      NOT diagnostic MATCHES "${diagnostic_pattern}")
    message(FATAL_ERROR "Unexpected fake inventory (exit ${status})\n${inventory}${diagnostic}")
  endif()
endfunction()

expect_fake_inventory(1 "0" "^$")
expect_fake_inventory(2 "1" "Found 1 camera\\(s\\)[.] minimum_devices requires 2")

execute_process(
  COMMAND "${FINDER}" --ros-args -p transport:=Fake -p minimum_devices:=1
  RESULT_VARIABLE status
  OUTPUT_VARIABLE output
  ERROR_VARIABLE diagnostic)
if(NOT status STREQUAL "0" OR NOT "${output}${diagnostic}" MATCHES "Fake_1")
  message(FATAL_ERROR "Finder did not list the fake camera in text (exit ${status})\n${output}${diagnostic}")
endif()
