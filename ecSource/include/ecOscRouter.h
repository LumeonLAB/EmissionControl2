/**
 * ecOscRouter.h
 *
 * Shared OSC routing utilities for GUI and headless EC2 paths.
 */

#ifndef ECOSCROUTER_H
#define ECOSCROUTER_H

#include <functional>
#include <string>
#include <vector>

namespace ec2 {

struct OscRouterMessage {
  std::string address;
  bool hasNumericArg = false;
  double numericArg = 0.0;
  bool hasStringArg = false;
  std::string stringArg;
};

struct OscRouterRangeBinding {
  std::string address;
  bool customRange = false;
  double oscMin = 0.0;
  double oscMax = 1.0;
  double targetMin = 0.0;
  double targetMax = 1.0;
  std::function<void(float)> setValue;
};

struct OscRouterContext {
  std::vector<OscRouterRangeBinding> parameterBindings;
  std::vector<OscRouterRangeBinding> modulationBindings;
  std::vector<OscRouterRangeBinding> lfoBindings;

  std::string morphTimeAddress;
  bool morphTimeCustomRange = false;
  double morphTimeOscMin = 0.0;
  double morphTimeOscMax = 1.0;
  double morphTimeTargetMin = 0.0;
  double morphTimeTargetMax = 1.0;
  std::function<void(float)> setMorphTime;

  std::string presetAddress;
  std::function<void(int)> recallPreset;

  std::string fileNameAddress;
  std::function<void(const std::string &)> setFileName;

  std::string outputFolderAddress;
  std::function<void(const std::string &)> setOutputFolder;

  std::string loadSoundFileAddress;
  std::function<void(const std::string &)> loadSoundFile;

  std::string clearSoundFilesAddress;
  std::function<void()> clearSoundFiles;

  std::string removeCurrentSoundFileAddress;
  std::function<void()> removeCurrentSoundFile;

  std::string recordAddress;
  std::function<void(bool)> setRecordEnabled;

  std::string transportAddress;
  std::function<void(bool)> setTransportEnabled;

  std::string audioDeviceAddress;
  std::function<void(const std::string &)> setAudioDevice;

  std::string playheadDirectionAddress;
  std::function<void(const std::string &)> setPlayheadDirection;
};

enum class OscRouterOutcome { NotHandled = 0, Handled = 1 };

OscRouterOutcome routeOscMessage(const OscRouterMessage &message, OscRouterContext &context);

}  // namespace ec2

#endif
