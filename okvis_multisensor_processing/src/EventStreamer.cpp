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
 * @file EventStreamer.cpp
 * @brief Source file for EventStreamer class.
 * @author Yannick Burkhardt
 */

#include <okvis/EventStreamer.hpp>

#include <stdlib.h>
#include <vector>
#include <sstream>
#include <map>
#include <algorithm>
#include <boost/filesystem.hpp>
#include <glog/logging.h>

#include <metavision/hal/facilities/i_ll_biases.h>
#include <metavision/hal/facilities/i_trigger_in.h>
#include <metavision/hal/facilities/i_erc_module.h>
#include <metavision/hal/facilities/i_roi.h>
#include <metavision/sdk/stream/synced_camera_streams_slicer.h>
#include <metavision/sdk/stream/synced_camera_system_builder.h>
#include <metavision/sdk/stream/synced_camera_system_factory.h>

#include <superevent/event_loaders.hpp>

#include <okvis/ViInterface.hpp>
#include <okvis/timing/Timer.hpp>

namespace okvis{

namespace {
/// @brief Extracts a timestamp and the gyroscope and accelerometer readings from one line of an IMU csv. Fields may be
/// separated by commas or by any amount of whitespace, and further columns (e.g. a magnetometer) are ignored.
/// @return False if the line does not hold a full measurement, e.g. because it is a header or comment line.
bool parseImuLine(std::string line, double& timestamp, Eigen::Vector3d& gyr, Eigen::Vector3d& acc) {
    std::replace(line.begin(), line.end(), ',', ' ');
    std::stringstream ss(line);
    return static_cast<bool>(ss >> timestamp >> gyr[0] >> gyr[1] >> gyr[2] >> acc[0] >> acc[1] >> acc[2]);
}
}  // namespace

EventStreamer::EventStreamer(const std::vector<std::string>& sources,
                             superevent::TSGenerator<superevent::SuperEventSettings::TSGenType>& tsGenRef,
                             bool useImu, const double eventReadingFreq,
                             const double cameraDelay, const std::string& recDir,
                             const ImuParameters imuParams, const SyncParams syncParams,
                             const EventStreamingParams eventStreamingParams)
    : syncParams_{syncParams}
    , eventStreamingParams_{eventStreamingParams}
    , kEventReadingFreq_{eventReadingFreq}
    , tsGenerator_{tsGenRef}
    , record_{recDir != ""}
    , useLiveImu_{useImu}
    , cameraDelayUs_{static_cast<int64_t>(cameraDelay * 1e6)}
    {
    OKVIS_ASSERT_TRUE(Exception, kEventReadingFreq_ > 0.,
        "Please set event_slicing_frequency to a positive value.");

    // avoid waiting for more IMU readings than necessary
    imuTemporalOverlap = 0.0;

    Metavision::SyncedCameraSystemBuilder builder;
    bool realCameraUsed = false;

    // Set evt3 decoder to unsafe for max performance
    setenv("MV_FLAGS_EVT3_UNSAFE_DECODER", "1", 1);

    // A recording carries timestamps relative to its own start; if the recorder wrote down the absolute time it
    // started at, the time surfaces can be reported on that absolute clock instead (see below).
    std::vector<std::string> rawPaths;
    std::string imuPath;
    for (const auto& src : sources) {
        char* p;
        std::strtol(src.c_str(), &p, 10);
        if (*p != 0) {
            // Did not parse the whole string as numbers -> filename
            if (useLiveImu_ && &src == &sources.back()) {
                // Last element must be path of IMU measurements; opened once the recordings' offsets are known
                useLiveImu_ = false;
                OKVIS_ASSERT_TRUE(Exception, (boost::filesystem::path(src).extension().string() != ".raw"),
                                  "Please provide IMU file path as last argument.")
                imuPath = src;
                continue;
            }
            builder.add_record_path(src);
            rawPaths.emplace_back(src);
        } else {
            // Serial number of event camera
            Metavision::SyncedCameraSystemFactory::LiveCameraParameters params;
            params.serial_number = src;
            builder.add_live_camera_parameters(params);
            realCameraUsed = true;
        }
        ++numCameras_;
    }

    // Report the time surfaces on the recording's absolute clock, so that they line up with the timestamps the rest of
    // the dataset (IMU readings, ground truth) uses.
    const std::optional<int64_t> tOffsetMicrosec = superevent::readRawTOffsetMicrosec(rawPaths);
    if (tOffsetMicrosec) {
        LOG(INFO) << "Event recording starts at " << tOffsetMicrosec.value()
                  << " us; reporting time surface timestamps on that clock.";
        tsGenerator_.setEpochOffsetsMicrosec(std::vector<int64_t>(numCameras_, tOffsetMicrosec.value()));
    }

    if (!imuPath.empty()) {
        openImuReadingFile(imuPath, tOffsetMicrosec);
    }

    if (record_) {
        OKVIS_ASSERT_TRUE(std::invalid_argument, realCameraUsed, "Recoding existing files does not make sense!")
        LOG(INFO) << "Recording to directory " << recDir;
        builder.set_record(true);
        builder.set_record_dir(recDir);

        if (useLiveImu_) {
            OKVIS_ASSERT_TRUE(Exception, syncParams.imuHalfPeriodSec > 0.0,
                "Please provide okvis::EventStreamer::SyncParams::imuHalfPeriodSec with a positive value.")
            OKVIS_ASSERT_TRUE(Exception, syncParams.triggerLongPulseThresholdUs > 0,
                "Please provide okvis::EventStreamer::SyncParams::triggerLongPulseThresholdUs with a positive value.")

            std::string imuRecordingPath = recDir + "/recording_imu.csv";

            imuRecordingFile_.open(imuRecordingPath.c_str(), std::ios_base::out);
            OKVIS_ASSERT_TRUE(Exception, imuRecordingFile_.good(), "couldn't create imu recording file at " << imuRecordingPath)
            imuRecordingFile_ << "timestamp(us), gx(rad/s), gy(rad/s), gz(rad/s), ax(m/s^2), ay(m/s^2), az(m/s^2)\n";

            // Set IMU callback to writing function
            setImuCallback(
                std::bind(&okvis::EventStreamer::writeImuDataCallback, this,
                            std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
        }
    } else {
        builder.set_record(false);
    }

    auto &&[master, slaves] = builder.build();
    LOG(INFO) << "Master camera serial: " << master.get_camera_configuration().serial_number;

    const std::optional<superevent::EventDownsampleParameters> downsample_params_opt = tsGenerator_.getDownsampleParameters();

    // Set biases, filters and activate external triggers
    if (realCameraUsed) {
        // Enable triggers for IMU sync
        master.get_facility<Metavision::I_TriggerIn>().enable(Metavision::I_TriggerIn::Channel::Main);

        // Biases
        master.get_facility<Metavision::I_LL_Biases>().set("bias_diff_on", eventStreamingParams_.biasDiffOn);
        master.get_facility<Metavision::I_LL_Biases>().set("bias_diff_off", eventStreamingParams_.biasDiffOff);

        // ERC filter
        if (eventStreamingParams_.maxEventRateERC > 0) {
            master.get_facility<Metavision::I_ErcModule>().set_cd_event_rate(eventStreamingParams_.maxEventRateERC);
            master.get_facility<Metavision::I_ErcModule>().enable(true);
        }

        // Spatial downsampling via ROI lines
        if (downsample_params_opt) {
            const auto downsample_params = downsample_params_opt.value();
            const int height = master.get_facility<Metavision::I_Geometry>().get_height();
            const int width  = master.get_facility<Metavision::I_Geometry>().get_width();
            std::vector<bool> roi_rows(height, false);
            for (int i = downsample_params.roi[0]; i < downsample_params.roi[2]; ++i) {
                roi_rows.at(i) = (i - downsample_params.roi[0] - downsample_params.shift())
                                    % downsample_params.divisor == 0;
            }
            std::vector<bool> roi_cols(width, false);
            for (int i = downsample_params.roi[1]; i < downsample_params.roi[3]; ++i) {
                roi_cols.at(i) = (i - downsample_params.roi[1] - downsample_params.shift())
                                    % downsample_params.divisor == 0;
            }
            master.get_facility<Metavision::I_ROI>().set_mode(Metavision::I_ROI::Mode::ROI);
            master.get_facility<Metavision::I_ROI>().set_lines(roi_cols, roi_rows);
            master.get_facility<Metavision::I_ROI>().enable(true);
        }

        for (auto &slave : slaves) {
            // Set biases
            slave.get_facility<Metavision::I_LL_Biases>().set("bias_diff_on", eventStreamingParams_.biasDiffOn);
            slave.get_facility<Metavision::I_LL_Biases>().set("bias_diff_off", eventStreamingParams_.biasDiffOff);

            // ERC filter
            if (eventStreamingParams_.maxEventRateERC > 0) {
                slave.get_facility<Metavision::I_ErcModule>().set_cd_event_rate(eventStreamingParams_.maxEventRateERC);
                slave.get_facility<Metavision::I_ErcModule>().enable(true);
            }

            // Spatial downsampling via ROI lines
            if (downsample_params_opt) {
                const auto downsample_params = downsample_params_opt.value();
                const int height = slave.get_facility<Metavision::I_Geometry>().get_height();
                const int width  = slave.get_facility<Metavision::I_Geometry>().get_width();
                std::vector<bool> roi_rows(height, false);
                for (int i = downsample_params.roi[0]; i < downsample_params.roi[2]; ++i) {
                    roi_rows.at(i) = (i - downsample_params.roi[0] - downsample_params.shift())
                                        % downsample_params.divisor == 0;
                }
                std::vector<bool> roi_cols(width, false);
                for (int i = downsample_params.roi[1]; i < downsample_params.roi[3]; ++i) {
                    roi_cols.at(i) = (i - downsample_params.roi[1] - downsample_params.shift())
                                        % downsample_params.divisor == 0;
                }
                slave.get_facility<Metavision::I_ROI>().set_mode(Metavision::I_ROI::Mode::ROI);
                slave.get_facility<Metavision::I_ROI>().set_lines(roi_cols, roi_rows);
                slave.get_facility<Metavision::I_ROI>().enable(true);
            }
        }
    } else if (downsample_params_opt && superevent::SuperEventSettings::kDownsamplingByDecimation) {
        // Print warning that data must already be grid sampled
        LOG(WARNING) << superevent::unmaskedDownsamplingWarning(downsample_params_opt.value());
    }

    // This limits the max. time to read events and max. amount of events to read at once
    const Metavision::timestamp kFramePeriodUs{static_cast<Metavision::timestamp>(std::round(1000000. / kEventReadingFreq_))};
    Metavision::Detail::ReslicingCondition slicing_condition = 
    Metavision::Detail::ReslicingCondition::make_mixed(kFramePeriodUs, kMaxEvents_);

    // Build slicer
    eventSlicer_ = Metavision::SyncedCameraStreamsSlicer{std::move(master), std::move(slaves), slicing_condition, kMaxQueueLen_};

    // Set up ImuStreamer
    imuStreamerPtr_ = std::make_unique<okvis::ImuStreamer>(imuParams);
}

EventStreamer::EventStreamer(superevent::TSGenerator<superevent::SuperEventSettings::TSGenType>& tsGenRef)
    : tsGenerator_{tsGenRef}
{
    LOG(WARNING) << "This constructor should only be used for testing.";
}

void EventStreamer::clearAllQueues() {
    if (imuStreamerPtr_) {
        imuStreamerPtr_->clearQueue();
    }
    std::lock_guard lock(mutex_);
    extTriggerDeque_.clear();
}

bool EventStreamer::triggersEmpty() {
    std::lock_guard lock(mutex_);
    return extTriggerDeque_.empty();
}

bool EventStreamer::frontTrigger(ExtTrigger& trigger) {
    std::lock_guard lock(mutex_);
    if (extTriggerDeque_.empty()) {
        return false;
    }
    trigger = extTriggerDeque_.front();
    return true;
}

void EventStreamer::popTrigger() {
    std::lock_guard lock(mutex_);
    if (!extTriggerDeque_.empty()) {
        extTriggerDeque_.pop_front();
    }
}

bool EventStreamer::startStreaming() {
    // Start thread
    streaming_ = true;
    retrievingThread_ = std::thread(&EventStreamer::retrieveEvents, this);

    if (useLiveImu_) {
        imuStreamerPtr_->startStreaming();

        // Clear queues
        clearAllQueues();

        LOG(INFO) << "Waiting for IMU to send data.";
        while (imuStreamerPtr_->isEmpty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        LOG(INFO) << "Connected to IMU.";

        LOG(INFO) << "Waiting for event cameras to send data.";
        while (triggersEmpty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        LOG(INFO) << "Connected to event cameras.";

        // Clear queues
        clearAllQueues();

        // Sync sensor by finding first long pulse
        // Wait for new data to arrive
        ExtTrigger trigger;
        while (!frontTrigger(trigger) || imuStreamerPtr_->isEmpty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        // Get initial estimate
        double mostRecentTriggerTimeSec = static_cast<double>(trigger.first) / 1e6;
        double initialGuessForclockOffsetSec_ = mostRecentTriggerTimeSec - imuStreamerPtr_->getFront().t.toSec();

        LOG(INFO) << "Synchronizing IMU sensor with cameras. Initial estimate of clock offset is " << initialGuessForclockOffsetSec_ << " s.";
        while (!imuInSync_) {
            while (frontTrigger(trigger)) {
                if (trigger.second) {
                    // Long pulse found
                    break;
                }
                popTrigger();
            }
            while (!imuStreamerPtr_->isEmpty()) {
                ImuReading imuReading = imuStreamerPtr_->getFront();
                if (imuReading.longPulse) {
                    break;
                }
                imuStreamerPtr_->popFront();
            }
            if (frontTrigger(trigger) && !imuStreamerPtr_->isEmpty()
                && trigger.second && imuStreamerPtr_->getFront().longPulse) {
                // Long pulses found in both streams
                double extTriggerTimeSec = static_cast<double>(trigger.first) * 1e-6;
                clockOffsetSec_ = extTriggerTimeSec - imuStreamerPtr_->getFront().t.toSec();
                if (std::abs(clockOffsetSec_ - initialGuessForclockOffsetSec_) > 0.5) {  // one long pulse per second
                    LOG(INFO) << "Found long pulses, but they seem to not match. IMU time: " << imuStreamerPtr_->getFront().t
                        << " s; External trigger time: " << extTriggerTimeSec
                        << " s; initial estimate " << initialGuessForclockOffsetSec_ << " s.";
                    // Pop earlier pulse
                    if (clockOffsetSec_ - initialGuessForclockOffsetSec_ > 0.0) {
                        LOG(INFO) << "Dropping IMU measurement to find matching long pulse received later.";
                        imuStreamerPtr_->popFront();
                    } else {
                        LOG(INFO) << "Dropping external trigger to find matching long pulse received later.";
                        popTrigger();
                    }
                } else {
                    imuInSync_ = true;
                    LOG(INFO) << "IMU synchronized with master cam. Clock offset is " << clockOffsetSec_ << " s.";
                }
            }
        }
    }

    // Wait for start time
    if (startTime_ > okvis::Time(0)) {
        LOG(INFO) << "Waiting to start processing data until " << startTime_;
        okvis::Time t(0);
        while (true) {
            int64_t latestEventTimeUs = tsGenerator_.freezeTsPreparation(false);
            if (latestEventTimeUs > 0) {
                t.fromNSec(latestEventTimeUs * 1000L);
                if (t > startTime_) {
                    break;
                }
                clearAllQueues();
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }

    // Wait for first IMU callback
    while (tImuCurrent_.toNSec() == 0L && (useLiveImu_ || imuReadingFile_.is_open())) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    return true;
}

bool EventStreamer::stopStreaming() {
    // Stop the pipeline
    streaming_ = false;
    if(imuStreamerPtr_) {
        imuStreamerPtr_->stopStreaming();
    }
    if(retrievingThread_.joinable()) {
        retrievingThread_.join();
    }
    return true;
}

void EventStreamer::retrieveEvents() {
    okvis::TimerSwitchable fullLoop("0 IMU+Event streaming");
    okvis::TimerSwitchable getSlice("0.1 get event slice");
    bool firstSlice = true;
    for (const auto &slice : eventSlicer_) {
        if (firstSlice) {
            // Drop first slice, might contain old measurements
            firstSlice = false;
            continue;
        }

        getSlice.stop();

        bool tooSlow = eventSlicer_.current_queue_len() > 1 && tCurrent_.toSec() > 0.0;

        // Process and add master trigger events
        okvis::TimerSwitchable imuUpdate("0.3 IMU stream");

        if (!useLiveImu_ && imuReadingFile_.is_open()) {
            // In case of recorded IMU file, add measurements until event time
            std::lock_guard lock(mutex_);
            okvis::TimerSwitchable imuUpdateFromFile("0.3.1 Update IMU from file");
            // the slice timestamps count from the start of the recording, the IMU file may be on an absolute clock
            int64_t tEndSliceUs = slice.master_events->empty() ? -1 : slice.master_events->back().t;
            for (const auto& slice_slave : slice.slave_events) {
                if (!slice_slave->empty()) {
                    tEndSliceUs = std::max(tEndSliceUs, slice_slave->back().t);
                }
            }
            imuCallbackFromFileUntilTimeUs(tEndSliceUs + eventToImuClockOffsetUs_);
            imuUpdateFromFile.stop();
        } else if (useLiveImu_) {
            okvis::TimerSwitchable imuBufferUpdate("0.3.1 Update IMU buffer");
            std::lock_guard lock(mutex_);

            if (imuInSync_) {
                // Process all previously received triggers
                while (!extTriggerDeque_.empty() && !imuStreamerPtr_->isEmpty()) {
                    imuCallbackForExtTrigger();
                }
            }

            for (const auto& trigger : *slice.master_triggers) {
                if (expectRisingFlank_) {  // rising flank is p=0 (polarity inversion in EVK4)
                    if (trigger.p != 0) {
                    LOG(WARNING) << "Missed rising flank trigger before " << trigger.t << " us (camera time).";
                    continue;
                    }
                    triggerStartTimeUs_ = trigger.t;
                    expectRisingFlank_ = false;
                } else {  // expecting falling flank trigger
                    if (trigger.p != 1) {
                        LOG(WARNING) << "Missed falling flank trigger before " << trigger.t << " us (camera time).";
                        triggerStartTimeUs_ = trigger.t;
                        continue;
                    }
                    const bool longPulseReceived_ = trigger.t - triggerStartTimeUs_ > syncParams_.triggerLongPulseThresholdUs;
                    expectRisingFlank_ = true;

                    ExtTrigger extTrigger = std::make_pair(triggerStartTimeUs_, longPulseReceived_);
                    extTriggerDeque_.emplace_back(extTrigger);
                    // Triggers in the queue must be processed first
                    while (imuInSync_ && !extTriggerDeque_.empty() && !imuStreamerPtr_->isEmpty()) {
                        imuCallbackForExtTrigger();
                    }
                }
            }
            imuBufferUpdate.stop();
        }
        imuUpdate.stop();

        // Check if we fail real-time (once started)
        if (tooSlow) {
            okvis::TimerSwitchable analysisTimer("0.1.0 Slicing speed analysis");
            // This is a problem, let's investigate
            if (slice.master_events->size() >= static_cast<size_t>(kMaxEvents_)
                || std::any_of(slice.slave_events.begin(), slice.slave_events.end(),
                        [] (const auto& ecp) {
                        return (ecp->size() >= static_cast<size_t>(kMaxEvents_)); }
                    )
                )
            {
                std::ostringstream oss;
                oss << "Dropping event slice to keep real-time. "
                    << "Likely reason: too many events are received at the same time.\n"
                    << "Events in master: " << slice.master_events->size() << "\n"
                    << "Events in slaves: ";
                for (const auto& ecp : slice.slave_events) {
                    oss << ecp->size() << " ";
                }
                LOG(WARNING) << oss.str();
            } else {
                LOG(ERROR) << "Dropping event slice, processing loop is too slow to keep up with real-time. "
                           << "Please consider reducing event_slicing_frequency!\n";
            }
            analysisTimer.stop();
            getSlice.start();
            continue;
        }

        // Add to ts_generator
        okvis::TimerSwitchable tsUpdate("0.2 Update TS buffer");
        if (!useLiveImu_ || imuInSync_) {
            if (tImuCurrent_.toNSec() > 0) {
                tsGenerator_.batchUpdate(slice.master_events, slice.slave_events, tImuCurrent_.toNSec() / 1000L + cameraDelayUs_);  // TOFIX, we don't want to wait for the IMU
            } else {
                tsGenerator_.batchUpdate(slice.master_events, slice.slave_events);
            }
            tsUpdate.stop();
        }

        if (!streaming_) {
            break;
        }

        fullLoop.stop();
        fullLoop.start();
        getSlice.start();
    }
    streaming_ = false;
    LOG(INFO) << "Event stream slicer exited.";
}

okvis::Time EventStreamer::processEventChunk() {
    okvis::Time t;

    if (!tsGenerator_.isBufferInitialized()) {
        // Buffer of TsGenerator has not been fully initialized. Waiting for more events.
        return okvis::Time{0};
    }

    // Freeze current time surface for inference
    okvis::TimerSwitchable freezeTsPrep("1.0.0 Freeze TS prep");
    if(!tsGenerator_.wasTsUpdated()) {
        LOG(WARNING) << "Waiting for time surface to be updated to avoid inference duplication.";
        while(!tsGenerator_.wasTsUpdated()) {
            if (!streaming_) {
                // Streaming stopped (end of the recording, or a shutdown request)
                return okvis::Time{0};
            }
            std::this_thread::sleep_for(std::chrono::microseconds(10));
        }
    }

    t.fromNSec(tsGenerator_.freezeTsPreparation(true) * 1000L);
    if (t <= tCurrent_ || t < tImuStart_) {
        tsGenerator_.freezeTsPreparation(false);
        return okvis::Time{0};
    }
    tCurrent_ = t;        
    freezeTsPrep.stop();

    okvis::TimerSwitchable blockT("1.0.1 block to get newer imu-meas.");
    if (useLiveImu_ || imuReadingFile_.is_open()) {
        // Block until newer IMU reading was added
        while (tImuCurrent_ < tCurrent_) {
            if (!streaming_) {
                // nothing will advance the IMU time any more
                tsGenerator_.freezeTsPreparation(false);
                return okvis::Time{0};
            }
            std::this_thread::sleep_for(std::chrono::microseconds(1));
        }
    }
    blockT.stop();

    // Add events to callback
    okvis::TimerSwitchable processEventChunk("1.0.2 adding event chunk to callback");
    for (auto& eventsCallback : eventsCallbacks_) {
        std::map<size_t, bool> eventFlags;
        for (size_t i = 0; i < numCameras_; ++i) {
            eventFlags[i] = true;
        }
        eventsCallback(t, eventFlags, {}, {});
    }
    processEventChunk.stop();
    
    return t;
}

bool EventStreamer::imuCallbackForExtTrigger() {
    // Add all fully available IMU readings to callback
    okvis::TimerSwitchable imuReadings("0.3.2 Add IMU readings");

    // Sanity check
    auto imuReadingOpt = getSyncedImuMeasurement();
    if (!imuReadingOpt) {
        // IMU might be desynced
        return false;
    }
    ImuReading imuReading = imuReadingOpt.value();

    // Add the imu measurement with related timestamp of external trigger to okvis
    if (tImuCurrent_.toNSec() == 0) {
        tImuStart_ = imuReading.t;
    }
    tImuCurrent_ = imuReading.t;
    for (auto &imuCallback : imuCallbacks_) {
        imuCallback(tImuCurrent_, imuReading.acc, imuReading.gyr);
    }

    imuReadings.stop();

    return true;
}

std::optional<ImuReading> EventStreamer::getSyncedImuMeasurement() {
    // Get external trigger
    assert(!extTriggerDeque_.empty());
    auto extTrigger = extTriggerDeque_.front();
    double extTriggerTimeSec = static_cast<double>(extTrigger.first) * 1e-6;

    // Get IMU reading
    assert(!imuStreamerPtr_->isEmpty());
    ImuReading imuReading = imuStreamerPtr_->getFront();

    // Check for long pulses (1 sec period) to be aligned
    if (imuReading.longPulse || extTrigger.second) {
        if (imuReading.longPulse && extTrigger.second) {
            clockOffsetSec_ = extTriggerTimeSec - imuReading.t.toSec();
            LOG(INFO) << "Long pulses in sync. Updated clock offset to " << clockOffsetSec_;
            imuReading.t.fromSec(extTriggerTimeSec);
        }
        else if (extTrigger.second) {
            if (extTriggerTimeSec - imuReading.t.toSec() < clockOffsetSec_) {
                LOG(WARNING) << "Missed IMU measurement with long pulse at time " << extTriggerTimeSec;
                extTriggerDeque_.pop_front();
                return std::nullopt;
            } else {
                imuStreamerPtr_->popFront();
                imuReading.t += okvis::Duration(clockOffsetSec_);
                LOG(WARNING) << "Missed external trigger at time " << imuReading.t.toSec();
                return imuReading;
            }
        } else {
            if (extTriggerTimeSec - imuReading.t.toSec() < clockOffsetSec_) {
                LOG(WARNING) << "Missed IMU measurement at time " << extTriggerTimeSec;
                extTriggerDeque_.pop_front();
                return std::nullopt;
            } else {
                LOG(WARNING) << "Missed external trigger with long pulse at time " << imuReading.t.toSec();
                imuStreamerPtr_->popFront();
                imuReading.t += okvis::Duration(clockOffsetSec_);
                return imuReading;
            }
        }
    } else {
        // No long pulse
        if (extTriggerTimeSec - imuReading.t.toSec() < clockOffsetSec_ - syncParams_.imuHalfPeriodSec) {
            LOG(WARNING) << "Missed IMU measurement at time " << extTriggerTimeSec;
            extTriggerDeque_.pop_front();
            return std::nullopt;
        } else if (extTriggerTimeSec - imuReading.t.toSec() > clockOffsetSec_ + syncParams_.imuHalfPeriodSec) {
            imuStreamerPtr_->popFront();
            imuReading.t += okvis::Duration(clockOffsetSec_);
            LOG(WARNING) << "Missed external trigger at time " << imuReading.t.toSec();
            return imuReading;
        }
    }

    // IMU in sync, adjust timestamp
    imuReading.t.fromSec(extTriggerTimeSec);
    imuStreamerPtr_->popFront();
    extTriggerDeque_.pop_front();
    return imuReading;
}

bool EventStreamer::writeImuDataCallback(const okvis::Time& t, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyr) {
    imuRecordingFile_ << t.toNSec() / 1000L << ","
                    << gyr[0] << "," << gyr[1] << "," << gyr[2] << ","
                    << acc[0] << "," << acc[1] << "," << acc[2] << "\n";
    return true;
}

void EventStreamer::openImuReadingFile(const std::string& path,
                                       const std::optional<int64_t>& recordingTOffsetMicrosec) {
    imuReadingFile_.open(path);
    if (!imuReadingFile_.is_open()) {
        OKVIS_THROW(Exception, "Could not open IMU file: " + path)
    }

    // Skip however many header or comment lines the file carries: the first line holding a full measurement is where
    // the data starts.
    std::string line;
    double firstTimestamp{0.0};
    Eigen::Vector3d gyr;
    Eigen::Vector3d acc;
    std::streampos firstDataPos = imuReadingFile_.tellg();
    bool haveData = false;
    while (std::getline(imuReadingFile_, line)) {
        if (parseImuLine(line, firstTimestamp, gyr, acc)) {
            haveData = true;
            break;
        }
        firstDataPos = imuReadingFile_.tellg();
    }
    OKVIS_ASSERT_TRUE(Exception, haveData,
                      "no IMU measurements found in " << path << "; expected lines of \"timestamp gx gy gz ax ay az\", "
                                                      << "separated by commas or whitespace")

    // Infer the timestamp unit from the magnitude, by comparing against the time the event recording started at. Any
    // other unit than the ones below would be unusual enough to warrant being explicit about it in the dataset.
    imuT2NsFactor_ = 1'000L;
    eventToImuClockOffsetUs_ = 0L;
    if (recordingTOffsetMicrosec && firstTimestamp > 0.0) {
        const std::map<int64_t, std::string> candidates{
            {1'000'000'000L, "seconds"}, {1'000'000L, "milliseconds"}, {1'000L, "microseconds"}, {1L, "nanoseconds"}};
        const long double referenceNs = static_cast<long double>(*recordingTOffsetMicrosec) * 1'000.0L;
        for (const auto& candidate : candidates) {
            const long double ratio = static_cast<long double>(firstTimestamp) * candidate.first / referenceNs;
            if (ratio < 2.0L && ratio > 0.5L) {
                imuT2NsFactor_ = candidate.first;
                // The readings are timestamped on the same absolute clock as the recording rather than relative to its
                // start, so the event timestamps have to be lifted onto that clock before comparing the two.
                eventToImuClockOffsetUs_ = *recordingTOffsetMicrosec;
                LOG(INFO) << "Inferred the IMU timestamps in " << path << " as absolute, in " << candidate.second
                          << ".";
                break;
            }
        }
    }
    if (eventToImuClockOffsetUs_ == 0L) {
        LOG(INFO) << "Assuming the IMU timestamps in " << path
                  << " are in microseconds, relative to the start of the event recording.";
    }

    okvis::Time startTimeImu;
    startTimeImu.fromNSec(static_cast<uint64_t>(imuFileTimestampToNs(firstTimestamp)));
    startTime_ = std::max(startTime_, startTimeImu);
    imuReadingFile_.seekg(firstDataPos);
}

void EventStreamer::imuCallbackFromFileUntilTimeUs(const int64_t maxTUs) {
    // This actually returns one measurement after the specified time (which is intended)
    std::string line;
    auto prevPos = imuReadingFile_.tellg();
    while (std::getline(imuReadingFile_, line)) {
        double timestamp{0.0};
        Eigen::Vector3d gyr;
        Eigen::Vector3d acc;
        if (!parseImuLine(line, timestamp, gyr, acc)) {
            continue; // malformed line, skip
        }
        const int64_t tNs = imuFileTimestampToNs(timestamp);

        if (tNs / 1'000L > maxTUs) {
            imuReadingFile_.seekg(prevPos);
            return;
        }

        // Write callbacks
        if (tImuCurrent_.toNSec() == 0) {
            tImuStart_.fromNSec(tNs);
        }
        tImuCurrent_.fromNSec(tNs);
        for (auto &imuCallback : imuCallbacks_) {
            imuCallback(tImuCurrent_, acc, gyr);
        }

        prevPos = imuReadingFile_.tellg();
    }
    if (imuReadingFile_.eof()) {
        streaming_ = false;
    }
}

} // namespace okvis