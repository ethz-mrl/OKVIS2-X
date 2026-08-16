#include <okvis/EventStreamer.hpp>

#include <stdlib.h>
#include <boost/filesystem.hpp>
#include <glog/logging.h>

#include <metavision/hal/facilities/i_ll_biases.h>
#include <metavision/hal/facilities/i_trigger_in.h>
#include <metavision/hal/facilities/i_erc_module.h>
#include <metavision/hal/facilities/i_roi.h>
#include <metavision/sdk/stream/synced_camera_streams_slicer.h>
#include <metavision/sdk/stream/synced_camera_system_builder.h>
#include <metavision/sdk/stream/synced_camera_system_factory.h>

#include <okvis/ViInterface.hpp>
#include <okvis/timing/Timer.hpp>

namespace okvis{

EventStreamer::EventStreamer(const std::vector<std::string>& args, 
                             superevent::TSGenerator<superevent::SuperEventSettings::TSGenType>& tsGenRef,
                             bool useImu, const double eventReadingFreq,
                             const double cameraDelay, const std::string& recDir,
                             const ImuParameters imuParams, const SyncParams syncParams,
                             const EventStreamingParams eventStreamingParams)
    : syncParams_{syncParams}
    , eventStreamingParams_{eventStreamingParams}
    , kEventReadingFreq_{eventReadingFreq}
    , tsGenerator_{tsGenRef}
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

    for (const auto& arg : args) {
        if (arg == "-r") {
            // Recording flag
            record_ = true;
            continue;
        }

        char* p;
        std::strtol(arg.c_str(), &p, 10);
        if (*p != 0) {
            // Did not parse the whole string as numbers -> filename
            if (useLiveImu_ && &arg == &args.back()) {
                // Last element must be path of IMU measurements
                useLiveImu_ = false;
                OKVIS_ASSERT_TRUE(Exception, (boost::filesystem::path(arg).extension().string() != ".raw"),
                                  "Please provide IMU file path as last argument.")
                imuReadingFile_.open(arg);
                if (!imuReadingFile_.is_open()) {
                    OKVIS_THROW(Exception, "Could not open IMU file: " + arg);
                }
                std::string line;
                // skip header line
                std::getline(imuReadingFile_, line);

                // get start time
                std::streampos startPos = imuReadingFile_.tellg();
                std::getline(imuReadingFile_, line);
                std::stringstream ss(line);
                std::string token;
                std::getline(ss, token, ',');
                startTime_.fromNSec(std::stoull(token) * 1000L);
                imuReadingFile_.seekg(startPos);
                continue;
            }
            builder.add_record_path(arg);
        } else {
            // Serial number of event camera
            Metavision::SyncedCameraSystemFactory::LiveCameraParameters params;
            params.serial_number = arg;
            builder.add_live_camera_parameters(params);
            realCameraUsed = true;
        }
        ++numCameras_;
    }

    if (record_) {
        OKVIS_ASSERT_TRUE(std::invalid_argument, realCameraUsed, "Recoding existing files does not make sense!")
        OKVIS_ASSERT_FALSE(std::invalid_argument, recDir=="", "Recoding directory must be set.")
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
        const std::optional<superevent::EventDownsampleParameters> downsample_params_opt = tsGenerator_.getDownsampleParameters();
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
    }

    // This controls limits the max. time to read events and max. amount of events to read at once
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
        while (extTriggerDeque_.empty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        LOG(INFO) << "Connected to event cameras.";

        // Clear queues
        clearAllQueues();

        // Sync sensor by finding first long pulse
        // Wait for new data to arrive
        while (extTriggerDeque_.empty() || imuStreamerPtr_->isEmpty()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }

        // Get initial estimate
        double mostRecentTriggerTimeSec = static_cast<double>(extTriggerDeque_.front().first) / 1e6;
        double initialGuessForclockOffsetSec_ = mostRecentTriggerTimeSec - imuStreamerPtr_->getFront().t.toSec();

        LOG(INFO) << "Synchronizing IMU sensor with cameras. Initial estimate of clock offset is " << initialGuessForclockOffsetSec_ << " s.";
        while (!imuInSync_) {
            while (!extTriggerDeque_.empty()) {
                if (extTriggerDeque_.front().second) {
                    // Long pulse found
                    break;
                }
                std::lock_guard lock(mutex_);
                extTriggerDeque_.pop_front();
            }
            while (!imuStreamerPtr_->isEmpty()) {
                ImuReading imuReading = imuStreamerPtr_->getFront();
                if (imuReading.longPulse) {
                    break;
                }
                imuStreamerPtr_->popFront();
            }
            if (!extTriggerDeque_.empty() && !imuStreamerPtr_->isEmpty()
                && extTriggerDeque_.front().second && imuStreamerPtr_->getFront().longPulse) {
                // Long pulses found in both streams
                double extTriggerTimeSec = static_cast<double>(extTriggerDeque_.front().first) * 1e-6;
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
                        std::lock_guard lock(mutex_);
                        extTriggerDeque_.pop_front();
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
            imuCallbackFromFileUntilTimeUs(slice.master_events->back().t);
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
                std::lock_guard lock(mutex_);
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
                std::lock_guard lock(mutex_);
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
            std::lock_guard lock(mutex_);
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

void EventStreamer::imuCallbackFromFileUntilTimeUs(const int64_t maxTUs) {
    // This actually returns one measurement after the specified time (which is intended)
    std::string line;
    auto prevPos = imuReadingFile_.tellg();
    while (std::getline(imuReadingFile_, line)) {
        std::stringstream ss(line);
        std::string token;

        // timestamp
        if (!std::getline(ss, token, ',')) {
            continue; // malformed line, skip
        }
        const int64_t tUs = std::stoull(token);

        if (tUs > maxTUs) {
            imuReadingFile_.seekg(prevPos);
            return;
        }

        // gx, gy, gz
        double gx, gy, gz;
        std::getline(ss, token, ','); gx = std::stod(token);
        std::getline(ss, token, ','); gy = std::stod(token);
        std::getline(ss, token, ','); gz = std::stod(token);
        auto gyr = Eigen::Vector3d(gx, gy, gz);

        // ax, ay, az
        double ax, ay, az;
        std::getline(ss, token, ','); ax = std::stod(token);
        std::getline(ss, token, ','); ay = std::stod(token);
        std::getline(ss, token, ','); az = std::stod(token);
        auto acc = Eigen::Vector3d(ax, ay, az);

        // Write callbacks
        if (tImuCurrent_.toNSec() == 0) {
            tImuStart_.fromNSec(tUs * 1000L);
        }
        tImuCurrent_.fromNSec(tUs * 1000L);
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