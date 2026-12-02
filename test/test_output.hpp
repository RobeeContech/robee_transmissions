#pragma once

#include <chrono>
#include <filesystem>
#include <fstream>
#include <gtest/gtest.h>

// Keep a small execution receipt for every transmission test.
class TransmissionTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        const auto * info = ::testing::UnitTest::GetInstance()->current_test_info();
        const auto stamp = std::chrono::system_clock::now().time_since_epoch().count();
        const auto directory = std::filesystem::path(__FILE__).parent_path().parent_path() /
            "output" / "tests" /
            (std::string(info->test_suite_name()) + "_" + info->name() + "_" +
             std::to_string(stamp));
        if (std::filesystem::exists(directory)) {
            std::filesystem::remove_all(directory);
        }
        std::filesystem::create_directories(directory);
        log_.open(directory / "execution.log");
        log_ << "Started " << info->test_suite_name() << "." << info->name() << std::endl;
    }

    void TearDown() override
    {
        log_ << (HasFailure() ? "FAILED" : "PASSED") << std::endl;
    }

private:
    std::ofstream log_;
};
