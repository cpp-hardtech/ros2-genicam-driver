// Copyright (c) 2026 Xia Chao
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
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

#include <iostream>
#include <memory>
#include <string>

#include "genicam_driver/genicam_node_base.h"

namespace
{
class DiscoveryNode : public genicam_driver::GenicamNodeBase
{
  public:
    explicit DiscoveryNode(const rclcpp::NodeOptions& options) :
      GenicamNodeBase("camera_discovery_shutdown", options)
    {
        setupParameters();
    }

    using GenicamNodeBase::discoverAndOpenCameraDevice;

    bool hasCamera() const
    {
        return p_camera_ != nullptr;
    }
};

bool checkDiscovery(bool stop_node_context)
{
    auto context = std::make_shared<rclcpp::Context>();
    context->init(0, nullptr);

    arv_disable_interface("GigEVision");
    arv_disable_interface("USB3Vision");
    arv_enable_interface("Fake");
    rclcpp::NodeOptions options;
    options.context(context)
      .enable_rosout(false)
      .append_parameter_override("guid", std::string("Fake_1"));
    DiscoveryNode node(options);
    if (stop_node_context)
        context->shutdown("camera discovery test");

    const bool opened    = node.discoverAndOpenCameraDevice();
    const bool global_ok = rclcpp::ok();
    std::cout << std::boolalpha << "stopped=" << stop_node_context << " opened=" << opened
              << " has_camera=" << node.hasCamera() << " global_ok=" << global_ok << '\n';

    if (!stop_node_context)
        context->shutdown("camera discovery test complete");
    return global_ok && opened == !stop_node_context && node.hasCamera() == opened;
}
}  // namespace

int main()
{
    rclcpp::init(0, nullptr);
    const bool active_ok  = checkDiscovery(false);
    const bool stopped_ok = checkDiscovery(true);
    rclcpp::shutdown();
    return active_ok && stopped_ok ? 0 : 1;
}
