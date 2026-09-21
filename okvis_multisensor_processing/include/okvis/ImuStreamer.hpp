/**
 * AERO-VIS: Asynchronous Event-based Real-time Onboard Visual-Inertial SLAM
 *
 * Copyright (c) 2015, Autonomous Systems Lab / ETH Zurich
 * Copyright (c) 2020, Smart Robotics Lab / Imperial College London
 * Copyright (c) 2025, Mobile Robotics Lab / Technical University of Munich 
 * and ETH Zurich
 *
 * SPDX-License-Identifier: BSD-3-Clause, see LICENESE file for details
 */

/**
 * @file ImuStreamer.hpp
 * @brief Header file for ImuStreamer class.
 * @author Yannick Burkhardt
 */

#pragma once

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <mutex>
#include <thread>

#include <okvis/ViSensorBase.hpp>
#include <okvis/Parameters.hpp>

namespace okvis{

struct ImuReading {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Time t;
    Eigen::Vector3d acc;
    Eigen::Vector3d gyr;
    bool longPulse;
};

class ImuStreamer : public ViSensorBase {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    OKVIS_DEFINE_EXCEPTION(Exception, std::runtime_error)

    ImuStreamer(const okvis::ImuParameters imuParams);
    ~ImuStreamer() {
        stopStreaming();
    }

    bool isStreaming() override {
        return streaming_;
    }

    bool startStreaming() override;
    bool stopStreaming() override;
    ImuReading& getFront();
    ImuReading& getBack();
    std::deque<ImuReading>::iterator getBeginIterator();
    std::deque<ImuReading>::iterator getEndIterator();
    std::deque<ImuReading>::iterator setBeginIterator(const std::deque<ImuReading>::iterator&);
    void popFront();
    bool isEmpty();
    void clearQueue();
    void pauseWritingToQueue();
    void continueWritingToQueue();

protected: // allows inheritance for unit testing
    void processing();

    #pragma pack(push, 1)  // prevent padding
    struct RawImuPacket {
        uint8_t longPulse;
        uint32_t t;
        int16_t g[3];
        int16_t a[3];
    };
    #pragma pack(pop)

    enum State { WAIT_HEADER, READ_PAYLOAD };
    State state_;

    static constexpr size_t kPayloadSize_ = sizeof(RawImuPacket);
    static constexpr int kInitCycles_ = 100;

    const double acc_range_scaling_{};
    const double gyr_range_scaling_{};
    const Eigen::Matrix3d M_a_inv_{Eigen::Matrix3d::Identity()};
    const Eigen::Matrix3d M_g_inv_{Eigen::Matrix3d::Identity()};

    bool use_imu_ = true;
    /// @brief Cleared by stopStreaming() and polled by the processing thread, so it has to be atomic.
    std::atomic<bool> streaming_{false};
    std::atomic<bool> paused_ = false;
    std::thread processingThread_;

    int fd_{-1};  ///< Serial port, -1 while closed.
    uint8_t buf_[kPayloadSize_];

    std::mutex mutex_;
    std::deque<ImuReading> imuQueue_;

    Eigen::Vector3d convertAcc(const int16_t[]);
    Eigen::Vector3d convertGyr(const int16_t[]);
};
} // namespace okvis