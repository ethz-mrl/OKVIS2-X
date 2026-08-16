#pragma once

#include <deque>
#include <fstream>
#include <mutex>
#include <optional>
#include <thread>

#include <metavision/sdk/stream/synced_camera_streams_slicer.h>

#include <okvis/Time.hpp>
#include <okvis/ViSensorBase.hpp>
#include <okvis/ImuStreamer.hpp>
#include <okvis/Parameters.hpp>

#include <superevent/ts_generator.hpp>

namespace okvis{

typedef std::pair<int64_t, bool> ExtTrigger;

template<typename DequePtrType>
bool isDequeEmpty(const std::deque<DequePtrType>& PtrDeque) {
    return PtrDeque.empty() ||
            std::all_of(PtrDeque.begin(), PtrDeque.end(),
                        [](const DequePtrType& dp) { return dp->empty() || dp->back().t == 0; });
}

template<typename DequePtrType>
int64_t getEndTime(const std::deque<DequePtrType>& PtrDeque) {
    for (auto it = PtrDeque.rbegin(); it != PtrDeque.rend(); ++it) {
        if (!(*it)->empty()) {
            return (*it)->ts.back();
        }
    }
    OKVIS_THROW_DBG(std::runtime_error, "Getting end time of Deque without any events should be avoided by calling isDequeEmpty() first.")
    return 0;
}

class EventStreamer : public ViSensorBase {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    OKVIS_DEFINE_EXCEPTION(Exception, std::runtime_error)

    struct EventStreamingParams{
        int biasDiffOn{0};
        int biasDiffOff{0};
        uint32_t maxEventRateERC{0}; 
    };

    struct SyncParams{
        double imuHalfPeriodSec{-1.0}; // half the duration of an IMU reading period (sec)
        int64_t triggerLongPulseThresholdUs{-1}; // longer pulse duration (us) is interpreted as long (sync) pulse
    };

    EventStreamer(const std::vector<std::string>& args,
                  superevent::TSGenerator<superevent::SuperEventSettings::TSGenType>& tsGenRef,
                  bool useImu, const double eventReadingFreq,
                  const double cameraDelay, const std::string& recDir = "",
                  const ImuParameters imuParams = {}, const SyncParams syncParams = {-1.0, -1},
                  const EventStreamingParams eventStreamingParams = {0, 0, 0});

    // No functionality, use only for testing!
    EventStreamer(superevent::TSGenerator<superevent::SuperEventSettings::TSGenType>& tsGenRef);
    ~EventStreamer() { stopStreaming(); }

    bool isStreaming() override { return streaming_; }
    bool startStreaming() override;
    bool stopStreaming() override;
    okvis::Time processEventChunk();

protected: // allows inheritance for unit testing
    const SyncParams syncParams_;
    const EventStreamingParams eventStreamingParams_;

    // These settings should stay fixed
    static constexpr size_t kMaxQueueLen_{2};  // 2 allows to detect when the loop is too slow
    inline static const Metavision::EventsSoA::size_type kMaxEvents_ = Metavision::EventsSoA::kReservationSize;  // can be set via environment variable OPENEB_MAX_RESERVATION_SIZE
    const double kEventReadingFreq_{-1.0};

    // Time surface generator
    superevent::TSGenerator<superevent::SuperEventSettings::TSGenType>& tsGenerator_;

    size_t numCameras_{0};
    bool streaming_{false};
    bool record_{false};
    bool useLiveImu_{false};
    int64_t cameraDelayUs_{0};  // Probably 0 or negative with event cameras
    std::fstream imuRecordingFile_;
    std::ifstream imuReadingFile_;
    okvis::Time startTime_{0};
    okvis::Time tCurrent_{0};
    okvis::Time tImuCurrent_{0};
    okvis::Time tImuStart_{0};
    std::thread retrievingThread_;
    std::mutex mutex_;
    Metavision::SyncedCameraStreamsSlicer eventSlicer_;
    std::deque<ExtTrigger> extTriggerDeque_;  // vector of trigger time in microseconds (rising flank) and if it was a long pulse
    std::unique_ptr<okvis::ImuStreamer> imuStreamerPtr_{nullptr};
    bool expectRisingFlank_{true};
    int64_t triggerStartTimeUs_{0};
    bool imuInSync_{false};
    double clockOffsetSec_{0.0};

    void clearAllQueues();
    void retrieveEvents();
    bool imuCallbackForExtTrigger();
    std::optional<ImuReading> getSyncedImuMeasurement();
    bool writeImuDataCallback(const okvis::Time&, const Eigen::Vector3d&, const Eigen::Vector3d&);
    void imuCallbackFromFileUntilTimeUs(const int64_t);
};

} // namespace okvis