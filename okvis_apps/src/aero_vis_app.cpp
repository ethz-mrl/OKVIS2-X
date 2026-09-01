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
 * @file aero_vis_app.cpp
 * @brief Asynchronous event processing in real-time
 * @author Yannick Burkhardt
 */

#include <iostream>
#include <fstream>
#include <functional>
#include <memory>

#include <signal.h>
#include <stdlib.h>
#include <execinfo.h>

#include <boost/filesystem.hpp>
#include <Eigen/Core>

#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wnon-virtual-dtor"
#pragma GCC diagnostic ignored "-Woverloaded-virtual"
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#pragma GCC diagnostic pop
#include <okvis/ViParametersReader.hpp>
#include <okvis/ThreadedSlam.hpp>
#include <okvis/RpgDatasetReader.hpp>
#include <okvis/TrajectoryOutput.hpp>
#include <okvis/ImuStreamer.hpp>
#include <okvis/EventStreamer.hpp>

static std::atomic_bool shtdown; ///< Shutdown requested?
OKVIS_DEFINE_EXCEPTION(Exception, std::runtime_error)

/// \brief Main
/// \param argc argc.
/// \param argv argv.
int main(int argc, char **argv)
{
  google::InitGoogleLogging(argv[0]);
  FLAGS_stderrthreshold = 0;  // INFO: 0, WARNING: 1, ERROR: 2, FATAL: 3
  FLAGS_colorlogtostderr = 1;

  // Create folder with current timestamp
  boost::filesystem::path executable(argv[0]);
  std::string execDir = executable.remove_filename().string();
  auto timestamp = std::chrono::system_clock::now();
  std::time_t now_tt = std::chrono::system_clock::to_time_t(timestamp);
  std::tm tm = *std::localtime(&now_tt);
  std::ostringstream oss;
  oss << std::put_time(&tm, "%Y-%m-%d_%H-%M-%S");
  boost::filesystem::path saveDir = execDir + "/../aero-vis_output/" + oss.str();
  if (!boost::filesystem::exists(saveDir)) {
    boost::filesystem::create_directories(saveDir);
  }
  std::string logPath = saveDir.string() + "/okvis2-log.txt";

  // Redirect output to log file
  LOG(INFO) << "Redirecting output to " << logPath;
  OKVIS_ASSERT_TRUE(Exception, freopen(logPath.c_str(), "wb,type=memory", stdout), "Redirecting stdout failed.");
  OKVIS_ASSERT_TRUE(Exception, freopen(logPath.c_str(), "wb,type=memory", stderr), "Redirecting stdout failed.");
  setvbuf(stderr, nullptr, _IONBF, 0);  // Do not buffer cerr

  // read configuration file
  std::string configFilename(argv[1]);

  okvis::ViParametersReader viParametersReader(configFilename);
  okvis::ViParameters parameters;
  viParametersReader.getParameters(parameters);

  // Parse command line args
  std::vector<std::string> dataSources;
  std::string eventRecDir = "";
  for (int i = 2; i < argc; ++i) {
    if (std::string(argv[i]) == "-r") {
      eventRecDir = saveDir.string() + "/recording";
      if (!boost::filesystem::exists(eventRecDir)) {
        boost::filesystem::create_directories(eventRecDir);
      }
      continue;
    }
    dataSources.emplace_back(argv[i]);
  }

  bool parsingFail = false;
  if(dataSources.size() == 1) {
    // arg must be okvis dir
    std::string dataDir = dataSources[0];
    if (boost::filesystem::is_directory(dataDir)) {
      dataSources[0] = dataDir + "/cam0/data.raw";
      dataSources.emplace_back(dataDir + "/cam1/data.raw");
      if (parameters.imu.use) {
        dataSources.emplace_back(dataDir + "/imu0/data.csv");
      }
    } else {
      LOG(ERROR) << "Directory does not exist: " << dataDir;
      parsingFail = true;
    }
  }
  for (const auto& src : dataSources) {
    char* p;
    std::strtol(src.c_str(), &p, 10);
    if (*p == 0) {
      LOG(INFO) << "Specified live camera as input with serial number " << src;
    }
    else {
      if (boost::filesystem::exists(src)) {
        LOG(INFO) << "Reading data from " << src;
      } else {
        LOG(ERROR) << "Data file does not exist: " << src;
        parsingFail = true;
      }
    }
  }
  if (parsingFail || dataSources.empty()) {
    LOG(ERROR) << "Usage: " << argv[0] << 
      " [config-okvis2.yaml] [2 camera serial numbers or input-directory or 2 event input files + imu file (optional)] [-r (optional to record live streaming)]";
    return EXIT_FAILURE;
  }

  if (parameters.output.display_matches) {
    LOG(WARNING) << "Visualizing time surfaces can drastically slow down SuperEvent! "
                 << "Please only use it for debugging.";
  }

  // also check DBoW2 vocabulary
  // Load SuperEvent dbow
  std::ifstream infile(execDir+"/se_fp32_small_voc.yml.gz");
  if(!infile.good()) {
    LOG(WARNING) << "SuperEvent DBoW2 vocaublary " << execDir
                << "/se_fp32_small_voc.yml.gz for SuperEvent with float descriptors not found.";
  }
  infile.close();

  infile.open(execDir+"/se_int8_small_voc.yml.gz");
  if(!infile.good()) {
    LOG(WARNING) << "SuperEvent DBoW2 vocaublary " << execDir
                << "/se_int8_small_voc.yml.gz for SuperEvent with int8 descriptors not found.";
  }

  okvis::ThreadedSlam estimator(parameters, execDir);
  estimator.setBlocking(false);

  // write logs
  std::string mode = "slam";
  if(!parameters.estimator.do_loop_closures) {
    mode = "vio";
  }
  if(parameters.camera.online_calibration.do_extrinsics) {
    mode = mode+"-calib";
  }

  okvis::TrajectoryOutput writer(saveDir.string() + "/okvis2-" + mode + "_trajectory.csv", false,
                                 parameters.output.display_topview);
  estimator.setOptimisedGraphCallback(
        std::bind(&okvis::TrajectoryOutput::processState, &writer,
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3,
                  std::placeholders::_4));
  estimator.setFinalTrajectoryCsvFile(saveDir.string() + "/okvis2-" + mode + "-final_trajectory.csv");
  estimator.setMapCsvFile(saveDir.string() + "/okvis2-" + mode + "-final_map.csv");
  std::ofstream freq_file(saveDir.string() + "/okvis2-" + mode + "-frequency.csv", std::ios::app);

  // Copy config file
  boost::filesystem::copy_file(configFilename, saveDir.string() + "/config.txt");

  // Settings for live streaming (put here to not clutter config and parsing unnecessarily)
  // Streaming parameters tuned for Prophesee EVK4
  okvis::EventStreamer::EventStreamingParams eventStreamingParams{
    50, // biasDiffOn
    50, // biasDiffOff
    35'000'000 // maxEventRateERC (Event Rate Controller drops events to avoid system delay;
                                // 35 MEV empirically found as limit)
  };

  // Settings for 800 Hz IMU with 10 us short pulse and 20 us long pulse
  okvis::EventStreamer::SyncParams syncParams{
    2 / 800.0, // imuHalfPeriodSec (half the duration of an IMU reading period (sec))
    15 // triggerLongPulseThresholdUs (longer pulse duration (us) is interpreted
                                    // as long (sync) pulse)
  };

  // Get event streamer
  auto& tsGenRef{estimator.getTsGeneratorRef()};
  okvis::EventStreamer eventStreamer{dataSources, tsGenRef, parameters.imu.use,
    parameters.camera.event_slicing_frequency, parameters.camera.image_delay, eventRecDir,
    parameters.imu, syncParams, eventStreamingParams};

  // connect reader to estimator
  eventStreamer.setImuCallback(
        std::bind(&okvis::ThreadedSlam::addImuMeasurement, &estimator,
                  std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
  eventStreamer.setEventsCallback(
    std::bind(&okvis::ThreadedSlam::addEvents, &estimator, std::placeholders::_1,
              std::placeholders::_2, std::placeholders::_3, std::placeholders::_4));

  // start
  okvis::Time startTime = okvis::Time::now();
  eventStreamer.startStreaming();
  int progress = 0;
  int c = 0;  // loop counter
  okvis::Time t;
  okvis::Time tPrev;  // for profiling
  bool started = false;
  LOG(INFO) << "Waiting for initialization...";

  // Clean exit on Ctrl+C
  shtdown = false;
  signal(SIGINT, [](int) { shtdown = true; });

  while (eventStreamer.isStreaming()) {
    tPrev = t > tPrev ? t : tPrev;  // Only update if t grew
    t = eventStreamer.processEventChunk();

    // Check if no events were read
    if (t == okvis::Time(0)) {
      if (started) {
        LOG(WARNING) << "Waiting for events to process after time " << tPrev << " s.";
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    } else {
      if (!started) {
        LOG(INFO) << "Starting to process events.";
        tPrev = t;
        started = true;
        startTime = okvis::Time::now();
      } else {
        freq_file << (1.0 / (t - tPrev).toSec()) << '\n';
      }
    }
    c++;

    okvis::TimerSwitchable processFrame("1 & 2 processing frame");
    estimator.processFrame();
    processFrame.stop();
    std::map<std::string, cv::Mat> images;
    estimator.display(images);
    for(const auto & image : images) {
      cv::imshow(image.first, image.second);
    }
    cv::Mat topView;
    writer.drawTopView(topView);
    if(!topView.empty()) {
      cv::imshow("OKVIS 2 Top View", topView);
    }
    if(!images.empty() || !topView.empty()) {
      char b = cv::waitKey(2);
      if (b == 's') {
        cv::imwrite(saveDir.string() + "saved.png", topView);
      }
    }

    // Handle ctrl+c
    if (shtdown) {
      LOG(INFO) << "Exiting on user request...";
      eventStreamer.stopStreaming();
    }

    // check if done
    if(!eventStreamer.isStreaming()) {
      estimator.stopThreading();
      LOG(INFO) << "Finished!" << std::endl;
      if(parameters.estimator.do_final_ba) {
        LOG(INFO) << "final full BA...";
        cv::Mat topView;
        estimator.doFinalBa();
        writer.drawTopView(topView);
        if (!topView.empty()) {
          cv::imshow("OKVIS 2 Top View Final", topView);
          cv::imwrite(saveDir.string() + "okvis2_final_ba.png", topView);
        }
        cv::waitKey(1000);
      }
      estimator.writeFinalTrajectoryCsv();
      if(parameters.estimator.do_final_ba) {
        estimator.saveMap();
      }
#ifndef DEACTIVATE_TIMERS
      LOG(INFO) << okvis::timing::Timing::print();
#endif
      LOG(INFO) <<"total processing time " << (okvis::Time::now() - startTime) << " s" << std::endl;
      LOG(INFO) <<"average processing frequency " << static_cast<double>(c) / (okvis::Time::now() - startTime).toSec()  << std::endl;
      break;
    }

    // display progress every 10 seconds
    int newProgress = int(t.toSec() / 10.) * 10;
#ifndef DEACTIVATE_TIMERS
    if (newProgress>progress) {
      LOG(INFO) << okvis::timing::Timing::print();
    }
#endif
    if (newProgress>progress) {
      progress = newProgress;
      LOG(INFO) << "Progress: " << progress << "s ";
    }
  }
  return EXIT_SUCCESS;
}
