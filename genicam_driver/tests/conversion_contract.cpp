// Copyright (c) 2026 Xia Chao
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the copyright holder nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#include <cstdint>
#include <initializer_list>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "genicam_driver/conversion_utils.h"

namespace
{
using Image = sensor_msgs::msg::Image;

bool check(const std::string& scenario, const std::string& encoding, uint32_t width,
           uint32_t height, uint32_t input_step, bool big_endian,
           std::initializer_list<uint8_t> bytes, uint32_t expected_step, bool expected_endian,
           std::initializer_list<uint8_t> expected, const std::string& expected_encoding = {})
{
    auto input = std::make_shared<Image>();
    input->width = width;
    input->height = height;
    input->step = input_step;
    input->is_bigendian = big_endian;
    input->data = bytes;
    Image::SharedPtr output;
    const auto& convert = genicam_driver::CONVERSIONS_DICTIONARY.at(encoding);
    const bool ok = convert(input, output);
    const bool valid    = ok && output->step == expected_step && output->width == width &&
                       output->height == height && output->is_bigendian == expected_endian &&
                       (expected_encoding.empty() || output->encoding == expected_encoding) &&
                       output->data == std::vector<uint8_t>(expected);
    std::cout << scenario << (valid ? " PASS" : " FAIL");
    if (ok)
    {
        std::cout << " step=" << output->step << " big_endian=" << +output->is_bigendian
                  << " data=";
        for (uint8_t byte : output->data)
            std::cout << ' ' << std::hex << static_cast<unsigned>(byte);
        std::cout << std::dec;
    }
    std::cout << '\n';
    return valid;
}
}  // namespace

int main()
{
    bool valid = true;
    valid &= check("big-endian Mono12", "Mono12", 1, 1, 2, true,
                   {0x00, 0xff}, 2, true, {0x0f, 0xf0});
    valid &= check("RGB12 with row padding", "RGB12", 1, 1, 8, false,
                   {0x23, 0x01, 0x56, 0x04, 0x89, 0x07, 0xa1, 0xb2}, 8, false,
                   {0x30, 0x12, 0x60, 0x45, 0x90, 0x78, 0xa1, 0xb2});
    valid &= check("big-endian RGB10 planar", "RGB10_Planar", 1, 1, 6, true,
                   {0x00, 0x01, 0x01, 0xa5, 0x03, 0xff}, 6, true,
                   {0x00, 0x40, 0x69, 0x40, 0xff, 0xc0});
    valid &= check("big-endian RGB12 planar", "RGB12_Planar", 2, 1, 12, true,
                   {0x01, 0x23, 0x04, 0x56, 0x07, 0x89, 0x0a, 0xbc, 0x0d, 0xef, 0x01, 0x11},
                   12, true,
                   {0x12, 0x30, 0x78, 0x90, 0xde, 0xf0, 0x45, 0x60, 0xab, 0xc0, 0x11, 0x10});
    valid &= check("little-endian RGB12 planar", "RGB12_Planar", 2, 1, 12, false,
                   {0x23, 0x01, 0x56, 0x04, 0x89, 0x07, 0xbc, 0x0a, 0xef, 0x0d, 0x11, 0x01},
                   12, false,
                   {0x30, 0x12, 0x90, 0x78, 0xf0, 0xde, 0x60, 0x45, 0xc0, 0xab, 0x10, 0x11});
    valid &= check("Mono10p row tails", "Mono10p", 5, 2, 7, false,
                   {1, 8, 48, 0, 1, 5, 0, 6, 28, 128, 64, 2, 10, 0}, 10, false,
                   {64, 0, 128, 0, 192, 0, 0, 1, 64, 1, 128, 1, 192, 1, 0, 2, 64, 2, 128, 2});
    valid &= check("RGB10p contiguous pixels", "RGB10p", 2, 1, 8, false,
                   {0x01, 0x54, 0xa5, 0xea, 0xff, 0x34, 0x8e, 0x04}, 12, false,
                   {0x40, 0x00, 0x40, 0x55, 0x80, 0xaa, 0xc0, 0xff, 0x00, 0x8d, 0xc0, 0x48},
                   "rgb16");
    valid &= check("BGR10p padded rows", "BGR10p", 1, 2, 5, false,
                   {0x03, 0x98, 0x08, 0x10, 0xff, 0x34, 0xe0, 0xc1, 0x2b, 0xff}, 6, false,
                   {0xc0, 0x00, 0x80, 0x89, 0x00, 0x40, 0x00, 0x0d, 0x00, 0x1e, 0x00, 0xaf},
                   "bgr16");
    valid &= check("RGBa10p alpha", "RGBa10p", 1, 1, 5, false,
                   {0x01, 0x54, 0xa5, 0xea, 0xff}, 8, false,
                   {0x40, 0x00, 0x40, 0x55, 0x80, 0xaa, 0xc0, 0xff}, "rgba16");
    valid &= check("BGRa10p alpha", "BGRa10p", 1, 1, 5, false,
                   {0x03, 0x98, 0x08, 0x50, 0xd3}, 8, false,
                   {0xc0, 0x00, 0x80, 0x89, 0x00, 0x40, 0x40, 0xd3}, "bgra16");
    valid &= check("RGB10p32 padded pixels", "RGB10p32", 2, 1, 8, false,
                   {0x01, 0x54, 0xa5, 0x2a, 0x34, 0xe0, 0xc1, 0x2b}, 12, false,
                   {0x40, 0x00, 0x40, 0x55, 0x80, 0xaa, 0x00, 0x0d, 0x00, 0x1e, 0x00, 0xaf},
                   "rgb16");
    valid &= check("Mono12p row tails", "Mono12p", 3, 2, 5, false,
                   {0x23, 0x61, 0x45, 0x89, 0x07, 0xbc, 0xfa, 0xde, 0x21, 0x03}, 6, false,
                   {0x30, 0x12, 0x60, 0x45, 0x90, 0x78, 0xc0, 0xab, 0xf0, 0xde, 0x10, 0x32});
    valid &= check("RGB12p row tails", "RGB12p", 1, 2, 5, false,
                   {0x23, 0x61, 0x45, 0x89, 0x07, 0xbc, 0xfa, 0xde, 0x21, 0x03}, 6, false,
                   {0x30, 0x12, 0x60, 0x45, 0x90, 0x78, 0xc0, 0xab, 0xf0, 0xde, 0x10, 0x32});
    valid &= check("Mono10Packed second sample", "Mono10Packed", 2, 1, 3, false,
                   {0x55, 0x31, 0xaa}, 4, false, {0x40, 0x55, 0xc0, 0xaa});
    return valid ? 0 : 1;
}
