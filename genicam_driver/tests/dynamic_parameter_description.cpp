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

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

#include "genicam_driver/camera_driver.h"

namespace
{
constexpr std::int64_t initial_register_value = 3'000'000'000;
constexpr std::int64_t updated_register_value = 4'000'000'000;
constexpr std::int64_t maximum_register_value = 4'200'000'000;

class TestCameraDriver : public genicam_driver::CameraDriver
{
  public:
    explicit TestCameraDriver(const std::string& path) :
      CameraDriver("dynamic_parameter_description", rclcpp::NodeOptions().append_parameter_override(
                                                      "dynamic_parameters_yaml_url", path))
    {
        setupParameters();
        p_camera_ = arv_camera_new("Fake_1", nullptr);
        if (!p_camera_)
            throw std::runtime_error("Could not open the Aravis fake camera");
        p_device_ = arv_camera_get_device(p_camera_);
        if (!setFeatureValue("AcquisitionFramePeriod", std::int64_t{33333}))
            throw std::runtime_error("Could not set the fake camera frame period");
        if (!setFeatureValue("TestRegister", initial_register_value))
            throw std::runtime_error("Could not seed the fake camera test register");
        setupDynamicParameters();
    }

    double deviceFrameRate() const
    {
        double rate = 0.0;
        if (!getFeatureValue("AcquisitionFrameRate", rate))
            throw std::runtime_error("Could not read the fake camera frame rate");
        return rate;
    }

    std::int64_t deviceTestRegister() const
    {
        std::int64_t value = 0;
        if (!getFeatureValue("TestRegister", value))
            throw std::runtime_error("Could not read the fake camera test register");
        return value;
    }

    bool verifyVerboseUpdate()
    {
        const auto rejected = set_parameters_atomically(
          {rclcpp::Parameter("verbose", true),
           rclcpp::Parameter("PixelFormat", std::string("unsupported-format"))});

        const bool ros_verbose_after_rejection    = get_parameter("verbose").as_bool();
        const bool driver_verbose_after_rejection = is_verbose_enable_;
        std::cout << "Rejected batch successful=" << rejected.successful
                  << " ROS verbose=" << ros_verbose_after_rejection
                  << " driver verbose=" << driver_verbose_after_rejection << '\n';

        const auto accepted = set_parameter(rclcpp::Parameter("verbose", true));

        const bool ros_verbose_after_acceptance    = get_parameter("verbose").as_bool();
        const bool driver_verbose_after_acceptance = is_verbose_enable_;
        std::cout << "Verbose update successful=" << accepted.successful
                  << " ROS verbose=" << ros_verbose_after_acceptance
                  << " driver verbose=" << driver_verbose_after_acceptance << '\n';

        const auto reset = set_parameter(rclcpp::Parameter("verbose", false));
        return !rejected.successful && !ros_verbose_after_rejection &&
               !driver_verbose_after_rejection && accepted.successful &&
               ros_verbose_after_acceptance && driver_verbose_after_acceptance &&
               reset.successful && !get_parameter("verbose").as_bool() && !is_verbose_enable_;
    }

  private:
    bool setTechSpecificTlControlSettings() override
    {
        return true;
    }
    int discoverNumberOfStreams() override
    {
        return 1;
    }
    void tuneArvStream(ArvStream*) const override
    {
    }
    void postFrameProcessingCallback(uint) override
    {
    }
};
}  // namespace

int main(int argc, char** argv)
{
    if (argc != 2)
        return 1;

    rclcpp::init(0, nullptr);
    arv_disable_interface("GigEVision");
    arv_disable_interface("USB3Vision");
    arv_enable_interface("Fake");

    bool valid = false;
    try
    {
        TestCameraDriver driver(argv[1]);
        const auto width              = driver.get_parameter("Width").as_int();
        const auto height             = driver.get_parameter("Height").as_int();
        const auto width_description  = driver.describe_parameter("Width").description;
        const auto height_description = driver.describe_parameter("Height").description;
        std::cout << "Width=" << width << " description='" << width_description
                  << "' Height=" << height << " description='" << height_description << "'\n";
        const double device_rate    = driver.deviceFrameRate();
        const double parameter_rate = driver.get_parameter("AcquisitionFrameRate").as_double();
        std::cout << std::setprecision(16) << "Device frame rate=" << device_rate
                  << " ROS frame rate=" << parameter_rate << '\n';
        const auto device_register    = driver.deviceTestRegister();
        const auto parameter_register = driver.get_parameter("TestRegister").as_int();
        const auto register_range     = driver.describe_parameter("TestRegister").integer_range;
        std::cout << "Device TestRegister=" << device_register
                  << " ROS TestRegister=" << parameter_register << '\n';
        const auto update = driver.set_parameter(
          rclcpp::Parameter("TestRegister", updated_register_value));
        const auto updated_device_register = driver.deviceTestRegister();
        const auto updated_parameter       = driver.get_parameter("TestRegister").as_int();
        std::cout << "Update successful=" << update.successful
                  << " device TestRegister=" << updated_device_register
                  << " ROS TestRegister=" << updated_parameter << '\n';
        const auto rejected = driver.set_parameter(
          rclcpp::Parameter("TestRegister", maximum_register_value + 1));
        std::cout << "Out of range update successful=" << rejected.successful << '\n';
        const bool verbose_update_valid = driver.verifyVerboseUpdate();

        valid = width == 512 && height == 512 && width_description.empty() &&
                height_description == "Height of the captured image." &&
                parameter_rate == device_rate && device_register == initial_register_value &&
                parameter_register == initial_register_value && update.successful &&
                updated_device_register == updated_register_value &&
                updated_parameter == updated_register_value && register_range.size() == 1 &&
                register_range.front().from_value == 2'500'000'000 &&
                register_range.front().to_value == maximum_register_value &&
                !rejected.successful && driver.deviceTestRegister() == updated_register_value &&
                driver.get_parameter("TestRegister").as_int() == updated_register_value &&
                verbose_update_valid;
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
    }
    rclcpp::shutdown();
    return valid ? 0 : 1;
}
