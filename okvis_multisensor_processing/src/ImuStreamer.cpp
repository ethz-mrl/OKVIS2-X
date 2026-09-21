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
 * @file ImuStreamer.cpp
 * @brief Source file for ImuStreamer class.
 * @author Yannick Burkhardt
 */

#include <okvis/ImuStreamer.hpp>
#include <okvis/Time.hpp>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <vector>
#include <fstream>
#include <sstream>
#include <string>
#include <math.h>
#include <glog/logging.h>

namespace okvis{

ImuStreamer::ImuStreamer(const okvis::ImuParameters imuParams)
    : acc_range_scaling_{imuParams.a_max / 32768.0}
    , gyr_range_scaling_{imuParams.g_max / 32768.0}
    {}

bool ImuStreamer::startStreaming() {
    const char* device = "/dev/ttyACM0";

    LOG(INFO) << "Waiting for " << device << " to become available...";

    fd_ = open(device, O_RDONLY | O_NOCTTY);
    while (fd_ == -1) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1)); // check every ms
        fd_ = open(device, O_RDONLY | O_NOCTTY);
    }

    LOG(INFO) << device << " is now available!";

    struct termios tty{};
    tcgetattr(fd_, &tty);
    
    // baud rate
    cfsetospeed(&tty, B921600);
    cfsetispeed(&tty, B921600);
    
    // 8N1, no flow control
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag |= CREAD | CLOCAL;
    
    // raw mode
    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL);
    tty.c_oflag &= ~OPOST;
    
    // Return as soon as a byte is there, but time out after 100 ms so that the processing thread
    // keeps re-checking streaming_ and stopStreaming() can join it even if the IMU goes quiet.
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 1;
    
    tcsetattr(fd_, TCSANOW, &tty);  

    streaming_ = true;
    processingThread_ = std::thread(&ImuStreamer::processing, this);
    
    return true;
}

bool ImuStreamer::stopStreaming() {
    // Stop the pipeline
    streaming_ = false;
    const bool wasStreaming = processingThread_.joinable();
    if (wasStreaming) {
        processingThread_.join();
    }
    if (fd_ != -1) {
        close(fd_);
        fd_ = -1;
    }
    return wasStreaming;
}

void ImuStreamer::processing() {
    uint8_t b;
    state_ = WAIT_HEADER;
    size_t idx = 0;
    uint32_t last_t = 0;
    int numCorrectCycles = 0;
    bool initialized = false;
    LOG(INFO) << "Initializing IMU communication.";
    
    while (streaming_) {
        const ssize_t numRead = read(fd_, &b, 1);
        if (numRead == 0) {
            continue;  // VTIME timeout, re-check streaming_
        }
        if (numRead < 0) {
            if (errno == EINTR || errno == EAGAIN) {
                continue;
            }
            LOG(ERROR) << "Failed to read from IMU: " << strerror(errno);
            break;
        }
        if (paused_) {
            continue;
        }
        switch (state_) {
        case WAIT_HEADER:
            // first seven bits have to match
            if ((b & 0xFE) == 0xA4) {
                buf_[0] = b;   // store header!
                idx = 1;
                state_ = READ_PAYLOAD;
            } else {
                // We should never have to skip bytes
                numCorrectCycles = 0;
            }

            break;
        case READ_PAYLOAD:
            if (idx < kPayloadSize_) {
                buf_[idx] = b;
                ++idx;
            } else {
                // Buffer overrun
                idx = 0;
                state_ = WAIT_HEADER;
            }
            if (idx == kPayloadSize_) {  // finished payload
                RawImuPacket imu;
                memcpy(&imu, buf_, kPayloadSize_);

                // Sanity check on timestamp
                if (imu.t <= last_t) {
                    state_ = WAIT_HEADER;
                    if (!initialized) {
                        last_t = 0;
                        idx = 0;
                        numCorrectCycles = 0;
                        state_ = WAIT_HEADER;
                        LOG(INFO) << "Failed to initialize IMU communication, retrying...";
                    } else {
                        LOG(ERROR) << "Timestamps not ascending: previous time " << last_t
                                                           << ", read time " << imu.t;
                    }
                    break;
                }
                last_t = imu.t;

                if (!initialized) {
                    ++numCorrectCycles;
                    if (numCorrectCycles >= kInitCycles_) {
                        initialized = true;
                        LOG(INFO) << "IMU communication initialized.";
                    }
                    idx = 0;
                    state_ = WAIT_HEADER;
                    break;  // We don't trust the bit sync yet
                }

                // write to queue
                std::unique_lock<std::mutex> lock(mutex_);
                imuQueue_.emplace_back(ImuReading{});
                imuQueue_.back().longPulse = imu.longPulse & 0x01;
                imuQueue_.back().t.fromNSec(static_cast<int64_t>(imu.t) * 1000L);
                imuQueue_.back().acc = convertAcc(imu.a);
                imuQueue_.back().gyr = convertGyr(imu.g);
                lock.unlock();

                idx = 0;
                state_ = WAIT_HEADER;
            }
            break;
        }
    }
}

Eigen::Vector3d ImuStreamer::convertAcc(const int16_t accRaw[]) {
    Eigen::Vector3d accScaled;
    accScaled << static_cast<double>(acc_range_scaling_ * accRaw[0]),
                 static_cast<double>(acc_range_scaling_ * accRaw[1]),
                 static_cast<double>(acc_range_scaling_ * accRaw[2]);

    // Scaling
    accScaled[2] = M_a_inv_(2, 0) * accScaled[0] + M_a_inv_(2, 1) * accScaled[1] + M_a_inv_(2, 2) * accScaled[2];
    accScaled[1] = M_a_inv_(1, 0) * accScaled[0] + M_a_inv_(1, 1) * accScaled[1];
    accScaled[0] = M_a_inv_(0, 0) * accScaled[0];

    return accScaled;
}

Eigen::Vector3d ImuStreamer::convertGyr(const int16_t gyrRaw[]) {
    Eigen::Vector3d gyrScaled;
    gyrScaled << static_cast<double>(gyr_range_scaling_ * gyrRaw[0]),
                 static_cast<double>(gyr_range_scaling_ * gyrRaw[1]),
                 static_cast<double>(gyr_range_scaling_ * gyrRaw[2]);

    // Scaling
    gyrScaled[2] = M_g_inv_(2, 0) * gyrScaled[0] + M_g_inv_(2, 1) * gyrScaled[1] + M_g_inv_(2, 2) * gyrScaled[2];
    gyrScaled[1] = M_g_inv_(1, 0) * gyrScaled[0] + M_g_inv_(1, 1) * gyrScaled[1];
    gyrScaled[0] = M_g_inv_(0, 0) * gyrScaled[0];

    return gyrScaled;
}

ImuReading& ImuStreamer::getFront() {
    std::lock_guard lock(mutex_);
    return imuQueue_.front();
}

ImuReading& ImuStreamer::getBack() {
    std::lock_guard lock(mutex_);
    return imuQueue_.back();
}

std::deque<ImuReading>::iterator ImuStreamer::getBeginIterator() {
    return imuQueue_.begin();
}

std::deque<ImuReading>::iterator ImuStreamer::getEndIterator() {
    return imuQueue_.end();
}

std::deque<ImuReading>::iterator ImuStreamer::setBeginIterator(const std::deque<ImuReading>::iterator& newBeginIterator) {
    std::lock_guard lock(mutex_);
    imuQueue_.erase(imuQueue_.begin(), newBeginIterator);
    return imuQueue_.begin();
}

void ImuStreamer::popFront() {
    std::lock_guard lock(mutex_);
    return imuQueue_.pop_front();
}

bool ImuStreamer::isEmpty() {
    std::lock_guard lock(mutex_);
    return imuQueue_.empty();
}

void ImuStreamer::clearQueue() {
    std::lock_guard lock(mutex_);
    imuQueue_.clear();
}

void ImuStreamer::pauseWritingToQueue() {
    paused_ = true;
}

void ImuStreamer::continueWritingToQueue(){
    paused_ = false;
}
} // namespace okvis