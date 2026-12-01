// Copyright (c) 2024 Fraunhofer IOSB and contributors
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
//    * Neither the name of the Fraunhofer IOSB nor the names of its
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

#include "genicam_driver/conversion_utils.h"

#include <limits>

// ROS
#include <rclcpp/rclcpp.hpp>

namespace genicam_driver
{

//==================================================================================================
[[nodiscard]] bool renameImg(sensor_msgs::msg::Image::SharedPtr& in,
                             sensor_msgs::msg::Image::SharedPtr& out,
                             const std::string out_format)
{
    if (!in)
        return false;

    // make a shallow copy (in-place operation on input)
    out = in;

    out->encoding = out_format;

    return true;
}

//==================================================================================================
[[nodiscard]] bool shiftImg(sensor_msgs::msg::Image::SharedPtr& in,
                            sensor_msgs::msg::Image::SharedPtr& out,
                            const size_t n_digits, const std::string out_format)
{
    if (!in || n_digits >= 16 || in->height == 0 ||
        in->step > in->data.size() / in->height)
        return false;

    const auto channels = sensor_msgs::image_encodings::numChannels(out_format);
    const auto samples_per_row = static_cast<uint64_t>(in->width) * channels;
    if (samples_per_row * 2 > in->step)
        return false;

    out = in;
    const size_t low = out->is_bigendian ? 1 : 0;
    const size_t high = 1 - low;
    for (uint32_t y = 0; y < out->height; ++y)
    {
        auto* row = out->data.data() + static_cast<size_t>(y) * out->step;
        for (size_t x = 0; x < samples_per_row; ++x)
        {
            auto* sample = row + 2 * x;
            const uint32_t value = sample[low] | (static_cast<uint32_t>(sample[high]) << 8);
            const uint32_t shifted = value << n_digits;
            sample[low] = static_cast<uint8_t>(shifted);
            sample[high] = static_cast<uint8_t>(shifted >> 8);
        }
    }
    out->encoding = out_format;

    return true;
}

[[nodiscard]] bool interleaveImg(sensor_msgs::msg::Image::SharedPtr& in,
                                 sensor_msgs::msg::Image::SharedPtr& out,
                                 const size_t n_digits, const std::string out_format)
{
    if (!in)
        return false;

    if (!out)
    {
        out.reset(new sensor_msgs::msg::Image());
    }

    out->header       = in->header;
    out->height       = in->height;
    out->width        = in->width;
    out->is_bigendian = in->is_bigendian;
    out->step         = in->step;
    out->data.resize(in->data.size());

    const size_t n_bytes = in->data.size() / (3 * in->width * in->height);
    uint8_t* c0          = in->data.data();
    uint8_t* c1          = in->data.data() + (in->data.size() / 3);
    uint8_t* c2          = in->data.data() + (2 * in->data.size() / 3);
    uint8_t* o           = out->data.data();

    for (uint32_t h = 0; h < in->height; ++h)
    {
        for (uint32_t w = 0; w < in->width; ++w)
        {
            for (size_t i = 0; i < n_bytes; ++i)
            {
                o[i]               = c0[i];
                o[i + n_bytes]     = c1[i];
                o[i + 2 * n_bytes] = c2[i];
            }
            c0 += n_bytes;
            c1 += n_bytes;
            c2 += n_bytes;
            o += 3 * n_bytes;
        }
    }

    if (n_digits > 0)
        return shiftImg(out, out, n_digits, out_format);

    out->encoding = out_format;

    return true;
}

//==================================================================================================
[[nodiscard]] bool unpack10p32Img(sensor_msgs::msg::Image::SharedPtr& in,
                                  sensor_msgs::msg::Image::SharedPtr& out,
                                  const std::string out_format)
{
    if (!in)
        return false;

    if (!out)
        out.reset(new sensor_msgs::msg::Image());

    out->header       = in->header;
    out->height       = in->height;
    out->width        = in->width;
    out->is_bigendian = in->is_bigendian;
    out->step         = (3 * in->step) / 2;
    out->data.resize((3 * in->data.size()) / 2);

    // change pixel bit alignment from every 3*10+2 = 32 Bit = 4 Byte format LSB
    //  byte 3 | byte 2 | byte 1 | byte 0
    // 00CCCCCC CCCCBBBB BBBBBBAA AAAAAAAA
    // into 3*16 = 48 Bit = 6 Byte format
    //  bytes 5+4       | bytes 3+2       | bytes 1+0
    // CCCCCCCC CC000000 BBBBBBBB BB000000 AAAAAAAA AA000000

    uint8_t* from = in->data.data();
    uint16_t* to  = reinterpret_cast<uint16_t*>(out->data.data());
    // unpack a full RGB pixel per iteration
    for (size_t i = 0; i < in->data.size() / 4; ++i)
    {
        std::memcpy(to, from, 2);
        to[0] <<= 6;

        std::memcpy(&to[1], &from[1], 2);
        to[1] <<= 4;
        to[1] &= 0b1111111111000000;

        std::memcpy(&to[2], &from[2], 2);
        to[2] <<= 2;
        to[2] &= 0b1111111111000000;

        to += 3;
        from += 4;
    }

    out->encoding = out_format;

    return true;
}

[[nodiscard]] bool unpack10PackedImg(sensor_msgs::msg::Image::SharedPtr& in,
                                     sensor_msgs::msg::Image::SharedPtr& out,
                                     const std::string out_format)
{
    if (!in)
        return false;

    if (!out)
        out.reset(new sensor_msgs::msg::Image());

    out->header       = in->header;
    out->height       = in->height;
    out->width        = in->width;
    out->is_bigendian = in->is_bigendian;
    out->step         = (3 * in->step) / 2;
    out->data.resize((3 * in->data.size()) / 2);

    // change pixel bit alignment from every 3*10+2 = 32 Bit = 4 Byte format
    //  byte 3 | byte 2 | byte 1 | byte 0
    // AAAAAAAA BBBBBBBB CCCCCCCC 00CCBBAA
    // into 3*16 = 48 Bit = 6 Byte format
    //  bytes 5+4       | bytes 3+2       | bytes 1+0
    // CCCCCCCC CC000000 BBBBBBBB BB000000 AAAAAAAA AA000000

    // note that in this old style GigE format, byte 0 contains the lsb of C, B as well as A

    uint8_t* from = in->data.data();
    uint8_t* to   = out->data.data();
    // unpack a RGB pixel per iteration
    for (size_t i = 0; i < in->data.size() / 4; ++i)
    {
        to[0] = from[0] << 6;
        to[1] = from[3];
        to[2] = (from[0] & 0b00001100) << 4;
        to[3] = from[2];
        to[4] = (from[0] & 0b00110000) << 2;
        to[5] = from[1];

        to += 6;
        from += 4;
    }
    out->encoding = out_format;

    return true;
}

//==================================================================================================
namespace
{
bool unpackLsbRows(sensor_msgs::msg::Image::SharedPtr& in, sensor_msgs::msg::Image::SharedPtr& out,
                   const unsigned bits, const unsigned channels, const std::string& out_format)
{
    if (!in || in->width == 0 || in->height == 0 || in->step > in->data.size() / in->height)
        return false;

    const auto samples_per_row = static_cast<uint64_t>(in->width) * channels;
    const auto output_step = samples_per_row * 2;
    if ((samples_per_row * bits + 7) / 8 > in->step ||
        output_step > std::numeric_limits<uint32_t>::max() ||
        output_step > std::numeric_limits<size_t>::max() / in->height)
        return false;

    // Keep reading the original bytes if the caller requests in-place conversion.
    const auto input = in;
    if (!out || out == input)
        out = std::make_shared<sensor_msgs::msg::Image>();

    out->header = input->header;
    out->height = input->height;
    out->width = input->width;
    out->is_bigendian = false;
    out->step = static_cast<uint32_t>(output_step);
    out->encoding = out_format;
    out->data.resize(static_cast<size_t>(out->step) * out->height);

    const uint32_t mask = (1u << bits) - 1;
    for (uint32_t y = 0; y < input->height; ++y)
    {
        const auto* source = input->data.data() + static_cast<size_t>(y) * input->step;
        auto* target = out->data.data() + static_cast<size_t>(y) * out->step;
        for (size_t x = 0; x < samples_per_row; ++x)
        {
            const uint64_t bit = static_cast<uint64_t>(x) * bits;
            const auto* bytes = source + bit / 8;
            const uint32_t word = bytes[0] | (static_cast<uint32_t>(bytes[1]) << 8);
            const uint32_t sample = ((word >> (bit % 8)) & mask) << (16 - bits);
            target[2 * x] = static_cast<uint8_t>(sample);
            target[2 * x + 1] = static_cast<uint8_t>(sample >> 8);
        }
    }
    return true;
}
}  // namespace

[[nodiscard]] bool unpack10pImg(sensor_msgs::msg::Image::SharedPtr& in,
                                sensor_msgs::msg::Image::SharedPtr& out,
                                const std::string out_format)
{
    const auto channels = sensor_msgs::image_encodings::numChannels(out_format);
    return unpackLsbRows(in, out, 10, channels, out_format);
}

//==================================================================================================
[[nodiscard]] bool unpack10pMonoImg(sensor_msgs::msg::Image::SharedPtr& in,
                                    sensor_msgs::msg::Image::SharedPtr& out,
                                    const std::string out_format)
{
    return unpackLsbRows(in, out, 10, 1, out_format);
}

//==================================================================================================
[[nodiscard]] bool unpack10PackedMonoImg(sensor_msgs::msg::Image::SharedPtr& in,
                                         sensor_msgs::msg::Image::SharedPtr& out,
                                         const std::string out_format)
{
    if (!in)
        return false;

    if (!out)
        out.reset(new sensor_msgs::msg::Image);

    out->header       = in->header;
    out->height       = in->height;
    out->width        = in->width;
    out->is_bigendian = in->is_bigendian;
    out->step         = (4 * in->step) / 3;
    out->data.resize((4 * in->data.size()) / 3);

    // change pixel bit alignment from every 2*10+4 = 24 Bit = 3 Byte format
    //  byte 2 | byte 1 | byte 0
    // BBBBBBBB 00BB00AA AAAAAAAA
    // into 2*16 = 32 Bit = 4 Byte format
    //  bytes 3+2       | bytes 1+0
    // BBBBBBBB BB000000 AAAAAAAA AA000000

    // note that in this old style GigE format, byte 1 contains the lsb of B as well as A

    uint8_t* from = in->data.data();
    uint8_t* to   = out->data.data();
    // unpack 2 mono pixels per iteration
    for (size_t i = 0; i < in->data.size() / 3; ++i)
    {
        to[0] = from[1] << 6;
        to[1] = from[0];

        to[2] = (from[1] & 0b00110000) << 2;
        to[3] = from[2];

        to += 4;
        from += 3;
    }
    out->encoding = out_format;

    return true;
}

//==================================================================================================
[[nodiscard]] bool unpack12pImg(sensor_msgs::msg::Image::SharedPtr& in,
                                sensor_msgs::msg::Image::SharedPtr& out,
                                const std::string out_format)
{
    const auto channels = sensor_msgs::image_encodings::numChannels(out_format);
    return unpackLsbRows(in, out, 12, channels, out_format);
}

//==================================================================================================
[[nodiscard]] bool unpack12PackedImg(sensor_msgs::msg::Image::SharedPtr& in,
                                     sensor_msgs::msg::Image::SharedPtr& out,
                                     const std::string out_format)
{
    if (!in)
        return false;

    if (!out)
        out.reset(new sensor_msgs::msg::Image);

    out->header       = in->header;
    out->height       = in->height;
    out->width        = in->width;
    out->is_bigendian = in->is_bigendian;
    out->step         = (4 * in->step) / 3;
    out->data.resize((4 * in->data.size()) / 3);

    // change pixel bit alignment from every 2*12 = 24 Bit = 3 Byte format
    //  byte 2 | byte 1 | byte 0
    // BBBBBBBB BBBBAAAA AAAAAAAA
    // into 2*16 = 32 Bit = 4 Byte format
    //  bytes 3+2       | bytes 1+0
    // BBBBBBBB BBBB0000 AAAAAAAA AAAA0000

    // note that in this old style GigE format, byte 1 contains the lsb of B as well as A

    uint8_t* from = in->data.data();
    uint8_t* to   = out->data.data();
    // unpack 2 values per iteration
    for (size_t i = 0; i < in->data.size() / 3; ++i)
    {
        to[0] = from[1] << 4;
        to[1] = from[0];

        to[2] = from[1] & 0b11110000;
        to[3] = from[2];

        to += 4;
        from += 3;
    }
    out->encoding = out_format;

    return true;
}

//==================================================================================================
[[nodiscard]] bool unpack565pImg(sensor_msgs::msg::Image::SharedPtr& in,
                                 sensor_msgs::msg::Image::SharedPtr& out,
                                 const std::string out_format)
{
    if (!in)
        return false;

    if (!out)
        out.reset(new sensor_msgs::msg::Image);

    out->header       = in->header;
    out->height       = in->height;
    out->width        = in->width;
    out->is_bigendian = in->is_bigendian;
    out->step         = (3 * in->step) / 2;
    out->data.resize((3 * in->data.size()) / 2);

    // change pixel bit alignment from every 5+6+5 = 16 Bit = 2 Byte format LSB
    //  byte 1 | byte 0
    // CCCCCBBB BBBAAAAA
    // into 3*8 = 24 Bit = 3 Byte format
    //  byte 2 | byte 1 | byte 0
    // CCCCC000 BBBBBB00 AAAAA000

    uint8_t* from = in->data.data();
    uint8_t* to   = out->data.data();
    // unpack a whole RGB pixel per iteration
    for (size_t i = 0; i < in->data.size() / 2; ++i)
    {
        to[0] = from[0] << 3;

        to[1] = from[0] >> 3;
        to[1] |= (from[1] << 5);
        to[1] &= 0b11111100;

        to[2] = from[1] & 0b11111000;

        to += 3;
        from += 2;
    }
    out->encoding = out_format;

    return true;
}

}  // namespace genicam_driver
