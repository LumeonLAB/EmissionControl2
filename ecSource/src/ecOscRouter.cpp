/**
 * ecOscRouter.cpp
 *
 * Shared OSC dispatch logic used by both GUI and headless entrypoints.
 */

#include "ecOscRouter.h"

#include <cmath>

namespace {

float applyRangeMapping(double value, const ec2::OscRouterRangeBinding &binding) {
  if (!binding.customRange) {
    return static_cast<float>(value);
  }

  const double denom = std::fabs(binding.oscMax - binding.oscMin);
  if (denom <= 1.0e-12) {
    return static_cast<float>(binding.targetMin);
  }

  const double normalized = (value - binding.oscMin) / denom;
  const double mapped = binding.targetMin + (normalized * std::fabs(binding.targetMax - binding.targetMin));
  return static_cast<float>(mapped);
}

bool routeBoundRangeValue(const ec2::OscRouterMessage &message,
                          const std::vector<ec2::OscRouterRangeBinding> &bindings) {
  if (!message.hasNumericArg) {
    return false;
  }

  for (const auto &binding : bindings) {
    if (binding.address.empty() || !binding.setValue || message.address != binding.address) {
      continue;
    }

    binding.setValue(applyRangeMapping(message.numericArg, binding));
    return true;
  }

  return false;
}

float applyMorphRangeMapping(double value, const ec2::OscRouterContext &context) {
  if (!context.morphTimeCustomRange) {
    return static_cast<float>(value);
  }

  const double denom = std::fabs(context.morphTimeOscMax - context.morphTimeOscMin);
  if (denom <= 1.0e-12) {
    return static_cast<float>(context.morphTimeTargetMin);
  }

  const double normalized = (value - context.morphTimeOscMin) / denom;
  const double mapped =
    context.morphTimeTargetMin + (normalized * std::fabs(context.morphTimeTargetMax - context.morphTimeTargetMin));
  return static_cast<float>(mapped);
}

}  // namespace

namespace ec2 {

OscRouterOutcome routeOscMessage(const OscRouterMessage &message, OscRouterContext &context) {
  if (message.address.empty()) {
    return OscRouterOutcome::NotHandled;
  }

  if (routeBoundRangeValue(message, context.parameterBindings)) {
    return OscRouterOutcome::Handled;
  }

  if (routeBoundRangeValue(message, context.modulationBindings)) {
    return OscRouterOutcome::Handled;
  }

  if (routeBoundRangeValue(message, context.lfoBindings)) {
    return OscRouterOutcome::Handled;
  }

  if (message.hasNumericArg && context.setMorphTime && !context.morphTimeAddress.empty() &&
      message.address == context.morphTimeAddress) {
    context.setMorphTime(applyMorphRangeMapping(message.numericArg, context));
    return OscRouterOutcome::Handled;
  }

  if (message.hasNumericArg && context.recallPreset && !context.presetAddress.empty() &&
      message.address == context.presetAddress) {
    context.recallPreset(static_cast<int>(message.numericArg));
    return OscRouterOutcome::Handled;
  }

  if (message.hasStringArg && context.setFileName && !context.fileNameAddress.empty() &&
      message.address == context.fileNameAddress) {
    context.setFileName(message.stringArg);
    return OscRouterOutcome::Handled;
  }

  if (message.hasStringArg && context.setOutputFolder && !context.outputFolderAddress.empty() &&
      message.address == context.outputFolderAddress) {
    context.setOutputFolder(message.stringArg);
    return OscRouterOutcome::Handled;
  }

  if (message.hasStringArg && context.loadSoundFile && !context.loadSoundFileAddress.empty() &&
      message.address == context.loadSoundFileAddress) {
    context.loadSoundFile(message.stringArg);
    return OscRouterOutcome::Handled;
  }

  if (message.hasNumericArg && context.clearSoundFiles && !context.clearSoundFilesAddress.empty() &&
      message.address == context.clearSoundFilesAddress && message.numericArg != 0.0) {
    context.clearSoundFiles();
    return OscRouterOutcome::Handled;
  }

  if (message.hasNumericArg && context.removeCurrentSoundFile &&
      !context.removeCurrentSoundFileAddress.empty() &&
      message.address == context.removeCurrentSoundFileAddress && message.numericArg != 0.0) {
    context.removeCurrentSoundFile();
    return OscRouterOutcome::Handled;
  }

  if (message.hasNumericArg && context.setRecordEnabled && !context.recordAddress.empty() &&
      message.address == context.recordAddress) {
    context.setRecordEnabled(message.numericArg != 0.0);
    return OscRouterOutcome::Handled;
  }

  if (message.hasNumericArg && context.setTransportEnabled && !context.transportAddress.empty() &&
      message.address == context.transportAddress) {
    context.setTransportEnabled(message.numericArg != 0.0);
    return OscRouterOutcome::Handled;
  }

  if (message.hasStringArg && context.setAudioDevice && !context.audioDeviceAddress.empty() &&
      message.address == context.audioDeviceAddress) {
    context.setAudioDevice(message.stringArg);
    return OscRouterOutcome::Handled;
  }

  if (message.hasStringArg && context.setPlayheadDirection && !context.playheadDirectionAddress.empty() &&
      message.address == context.playheadDirectionAddress) {
    context.setPlayheadDirection(message.stringArg);
    return OscRouterOutcome::Handled;
  }

  return OscRouterOutcome::NotHandled;
}

}  // namespace ec2
