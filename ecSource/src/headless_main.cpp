#include "const.h"
#include "ecOscRouter.h"
#include "utility.h"
#include "al/io/al_AudioIO.hpp"

#include <algorithm>
#include <atomic>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <process.h>
#include <winsock2.h>
#include <ws2tcpip.h>
using SocketHandle = SOCKET;
using SocketAddressLength = int;
static const SocketHandle kInvalidSocket = INVALID_SOCKET;
#else
#include <arpa/inet.h>
#include <errno.h>
#include <netdb.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>
using SocketHandle = int;
using SocketAddressLength = socklen_t;
static const SocketHandle kInvalidSocket = -1;
#endif

namespace {

constexpr std::size_t kMaxOscArgs = 32U;
constexpr std::uint16_t kRecordChannels = 2;
constexpr std::uint16_t kRecordBitsPerSample = 16;
constexpr std::uint32_t kRecordSampleRate = static_cast<std::uint32_t>(consts::SAMPLE_RATE);
constexpr std::uint32_t kRecordBlockAlign =
  static_cast<std::uint32_t>(kRecordChannels) * (static_cast<std::uint32_t>(kRecordBitsPerSample) / 8U);

struct HeadlessConfig {
  std::string oscHost = "127.0.0.1";
  int oscPort = 16447;
  std::string telemetryHost = "127.0.0.1";
  int telemetryPort = 16448;
  int telemetryIntervalMs = 50;
  std::string dataDir;
  std::string samplesDir;
  bool autostartAudio = false;
  bool noAudio = false;
};

struct UdpEndpoint {
  SocketHandle socketHandle = kInvalidSocket;
  sockaddr_storage address {};
  SocketAddressLength addressLength = 0;
  std::string label;
};

struct ParsedOscMessage {
  std::string address;
  std::vector<double> numericArgs;
  std::vector<std::string> stringArgs;
};

enum class PlayheadDirection : int {
  Forward = 0,
  Reverse = 1,
  RandomJump = 2,
};

struct RuntimeState {
  mutable std::mutex stateMutex;
  bool transportRunning = false;
  bool realtimeAudioEnabled = false;
  bool realtimeAudioInitFailed = false;
  bool telemetryErrorPrinted = false;
  float grainRateNorm = 0.0f;
  float grainDurationNorm = 0.0f;
  float asynchronicityNorm = 0.0f;
  float intermittencyNorm = 0.0f;
  float playbackRateNorm = 0.5f;
  float playheadNorm = 0.0f;
  float scanHeadNorm = 0.0f;
  float scanRangeNorm = 0.25f;
  float scanSpeedNorm = 0.0f;
  float amplitudeNorm = 1.0f;
  float transportPhase = 0.0f;
  PlayheadDirection playheadDirection = PlayheadDirection::Forward;
  float randomJumpOffset = 0.0f;
  std::uint32_t randomSeed = 0x1f123bb5U;
  float fallbackTonePhase = 0.0f;
  int soundFileFrames = consts::SAMPLE_RATE * 10;
  std::vector<std::string> loadedSoundFiles;
  std::vector<std::shared_ptr<util::buffer<float>>> loadedSoundBuffers;
  int selectedSoundFileIndex = 0;
  std::string currentAudioDevice = "default";
  float amplitudeDb = -6.0f;
  float amplitudeGain = std::pow(10.0f, amplitudeDb / 20.0f);
  bool recordingActive = false;
  std::string recordFileName = "take.wav";
  std::string recordOutputFolder;
  std::string resolvedOutputPath;
  std::uint64_t framesWritten = 0;
  std::ofstream recordFileHandle;
  std::string lastRecordError;
  double recordFrameAccumulator = 0.0;
  double recordPhase = 0.0;
  std::chrono::steady_clock::time_point lastUpdateAt;
  std::chrono::steady_clock::time_point nextTelemetryAt;
};

std::atomic<bool> gRunLoop(true);

void closeSocket(SocketHandle socketHandle) {
  if (socketHandle == kInvalidSocket) {
    return;
  }

#if defined(_WIN32)
  closesocket(socketHandle);
#else
  close(socketHandle);
#endif
}

std::uint64_t getProcessId() {
#if defined(_WIN32)
  return static_cast<std::uint64_t>(_getpid());
#else
  return static_cast<std::uint64_t>(getpid());
#endif
}

std::string trimString(const std::string &value);
std::string toLowerCopy(const std::string &value);

float clamp01(double value) {
  if (value < 0.0) {
    return 0.0f;
  }
  if (value > 1.0) {
    return 1.0f;
  }
  return static_cast<float>(value);
}

float clampAmplitudeDb(float dbValue) {
  constexpr float kMinDb = -180.0f;
  constexpr float kMaxDb = 48.0f;
  if (dbValue < kMinDb) {
    return kMinDb;
  }
  if (dbValue > kMaxDb) {
    return kMaxDb;
  }
  return dbValue;
}

float mapAmplitudeDbToTelemetryNorm(float dbValue) {
  constexpr float kDefaultMinDb = -60.0f;
  constexpr float kDefaultMaxDb = 24.0f;
  const float clamped = std::max(kDefaultMinDb, std::min(kDefaultMaxDb, dbValue));
  return clamp01((clamped - kDefaultMinDb) / (kDefaultMaxDb - kDefaultMinDb));
}

float dbToLinearGain(float dbValue) {
  return std::pow(10.0f, dbValue / 20.0f);
}

const char *playheadDirectionToToken(PlayheadDirection direction) {
  switch (direction) {
    case PlayheadDirection::Forward:
      return "forward";
    case PlayheadDirection::Reverse:
      return "reverse";
    case PlayheadDirection::RandomJump:
      return "random";
    default:
      return "forward";
  }
}

bool tryParsePlayheadDirection(const std::string &rawValue, PlayheadDirection &outDirection) {
  const std::string normalized = toLowerCopy(trimString(rawValue));
  if (normalized.empty()) {
    return false;
  }

  if (normalized == "forward" || normalized == "fwd" || normalized == "0") {
    outDirection = PlayheadDirection::Forward;
    return true;
  }

  if (normalized == "reverse" || normalized == "rev" || normalized == "1") {
    outDirection = PlayheadDirection::Reverse;
    return true;
  }

  if (normalized == "random" || normalized == "randomjump" || normalized == "random-jump" ||
      normalized == "random_jump" || normalized == "2") {
    outDirection = PlayheadDirection::RandomJump;
    return true;
  }

  return false;
}

float nextPseudoRandom01(std::uint32_t &state) {
  state = (state * 1664525U) + 1013904223U;
  return static_cast<float>((state >> 8U) & 0x00ffffffU) * (1.0f / 16777216.0f);
}

void stepTransportPhase(float &transportPhase, PlayheadDirection direction, float deltaCycles, float &randomJumpOffset,
                        std::uint32_t &randomSeed) {
  if (deltaCycles <= 0.0f) {
    return;
  }

  if (direction == PlayheadDirection::Reverse) {
    const float nextPhase = transportPhase - deltaCycles;
    transportPhase = std::fmod(nextPhase, 1.0f);
    if (transportPhase < 0.0f) {
      transportPhase += 1.0f;
    }
    return;
  }

  const float nextPhase = transportPhase + deltaCycles;
  const int wrapCount = nextPhase >= 1.0f ? static_cast<int>(std::floor(nextPhase)) : 0;
  transportPhase = nextPhase - static_cast<float>(wrapCount);
  if (transportPhase >= 1.0f) {
    transportPhase = std::fmod(transportPhase, 1.0f);
  }

  if (direction == PlayheadDirection::RandomJump && wrapCount > 0) {
    for (int wrapIndex = 0; wrapIndex < wrapCount; ++wrapIndex) {
      randomJumpOffset = nextPseudoRandom01(randomSeed);
    }
  }
}

float resolvePlaybackPhase(float transportPhase, PlayheadDirection direction, float randomJumpOffset) {
  if (direction != PlayheadDirection::RandomJump) {
    return transportPhase;
  }

  float phase = std::fmod(transportPhase + randomJumpOffset, 1.0f);
  if (phase < 0.0f) {
    phase += 1.0f;
  }
  return phase;
}

bool hasDecodedSoundBuffer(const RuntimeState &runtime) {
  for (const auto &buffer : runtime.loadedSoundBuffers) {
    if (buffer && buffer->frames > 1U && buffer->channels > 0 && buffer->size > 0U && buffer->data != nullptr) {
      return true;
    }
  }
  return false;
}

bool loadDecodedAudioBuffer(const std::string &filePath, std::shared_ptr<util::buffer<float>> &outBuffer,
                            int &outFrames, std::string &errorMessage) {
  outBuffer.reset();
  outFrames = 0;

  std::vector<std::shared_ptr<util::buffer<float>>> decodedBuffers;
  const bool loaded = util::load(filePath, decodedBuffers, consts::SAMPLE_RATE, true,
                                 consts::MAX_NUM_FLOATS_PER_AUDIO_FILE);
  if (!loaded || decodedBuffers.empty() || !decodedBuffers.back()) {
    errorMessage = "decode failed";
    return false;
  }

  const auto candidate = decodedBuffers.back();
  if (candidate->frames < 2U || candidate->channels < 1 || candidate->size == 0U || candidate->data == nullptr) {
    errorMessage = "decoded buffer was empty";
    return false;
  }

  outFrames = static_cast<int>(candidate->frames);
  outBuffer = candidate;
  return true;
}

float sampleDecodedBuffer(const util::buffer<float> &buffer, float framePosition, int channelIndex) {
  if (buffer.frames < 2U || buffer.channels < 1 || buffer.size == 0U || buffer.data == nullptr) {
    return 0.0f;
  }

  const float safeFrame = std::max(0.0f, std::min(framePosition, static_cast<float>(buffer.frames - 1U)));
  const int clampedChannel = std::max(0, std::min(channelIndex, buffer.channels - 1));
  const float interleavedIndex = (safeFrame * static_cast<float>(buffer.channels)) + static_cast<float>(clampedChannel);
  return buffer.getInterpolate(interleavedIndex);
}

void realtimeAudioCallback(al::AudioIOData &io) {
  RuntimeState &runtime = io.user<RuntimeState>();

  bool transportRunning = false;
  float scanHeadNorm = 0.0f;
  float scanRangeNorm = 0.25f;
  float scanSpeedNorm = 0.0f;
  float transportPhase = 0.0f;
  float amplitudeGain = 0.0f;
  PlayheadDirection playheadDirection = PlayheadDirection::Forward;
  float randomJumpOffset = 0.0f;
  std::uint32_t randomSeed = 0U;
  float fallbackTonePhase = 0.0f;
  std::shared_ptr<util::buffer<float>> activeBuffer;

  {
    std::lock_guard<std::mutex> lock(runtime.stateMutex);
    transportRunning = runtime.transportRunning;
    scanHeadNorm = clamp01(runtime.scanHeadNorm);
    scanRangeNorm = std::max(0.001f, clamp01(runtime.scanRangeNorm));
    scanSpeedNorm = clamp01(runtime.scanSpeedNorm);
    transportPhase = runtime.transportPhase;
    amplitudeGain = std::max(0.0f, runtime.amplitudeGain);
    playheadDirection = runtime.playheadDirection;
    randomJumpOffset = runtime.randomJumpOffset;
    randomSeed = runtime.randomSeed;
    fallbackTonePhase = runtime.fallbackTonePhase;

    if (runtime.selectedSoundFileIndex >= 0 &&
        runtime.selectedSoundFileIndex < static_cast<int>(runtime.loadedSoundBuffers.size())) {
      activeBuffer = runtime.loadedSoundBuffers[static_cast<std::size_t>(runtime.selectedSoundFileIndex)];
    } else if (!runtime.loadedSoundBuffers.empty()) {
      activeBuffer = runtime.loadedSoundBuffers.front();
    }
  }

  const float sampleRate = io.framesPerSecond() > 1.0f ? static_cast<float>(io.framesPerSecond())
                                                        : static_cast<float>(consts::SAMPLE_RATE);
  const float cyclesPerSecond = 0.08f + (scanSpeedNorm * 1.2f);
  const float phaseIncrement = cyclesPerSecond / sampleRate;
  const float fallbackToneFrequency = 220.0f + (scanSpeedNorm * 660.0f);
  const float fallbackTonePhaseIncrement = fallbackToneFrequency / sampleRate;
  float lastPlayhead = scanHeadNorm;
  const bool useBufferPlayback = activeBuffer && activeBuffer->frames > 1U;

  while (io()) {
    float sampleLeft = 0.0f;
    float sampleRight = 0.0f;

    if (transportRunning) {
      stepTransportPhase(transportPhase, playheadDirection, phaseIncrement, randomJumpOffset, randomSeed);
      const float playbackPhase = resolvePlaybackPhase(transportPhase, playheadDirection, randomJumpOffset);
      const float rawPlayhead = scanHeadNorm + (playbackPhase * scanRangeNorm);
      lastPlayhead = rawPlayhead - std::floor(rawPlayhead);

      if (useBufferPlayback) {
        const float framePosition = lastPlayhead * static_cast<float>(activeBuffer->frames - 1U);
        sampleLeft = sampleDecodedBuffer(*activeBuffer, framePosition, 0) * amplitudeGain;
        sampleRight =
          sampleDecodedBuffer(*activeBuffer, framePosition, activeBuffer->channels > 1 ? 1 : 0) * amplitudeGain;
      } else {
        // Keep output audible even when no sample file is currently decodable.
        fallbackTonePhase += fallbackTonePhaseIncrement;
        fallbackTonePhase = std::fmod(fallbackTonePhase, 1.0f);
        if (fallbackTonePhase < 0.0f) {
          fallbackTonePhase += 1.0f;
        }
        const float tone = std::sin(fallbackTonePhase * 6.283185307f) * (0.2f * amplitudeGain);
        sampleLeft = tone;
        sampleRight = tone;
      }
    }

    sampleLeft = std::max(-1.0f, std::min(1.0f, sampleLeft));
    sampleRight = std::max(-1.0f, std::min(1.0f, sampleRight));

    io.out(0) = sampleLeft;
    if (io.channelsOut() > 1) {
      io.out(1) = sampleRight;
      for (int channel = 2; channel < io.channelsOut(); ++channel) {
        io.out(channel) = (channel % 2 == 0) ? sampleLeft : sampleRight;
      }
    }
  }

  {
    std::lock_guard<std::mutex> lock(runtime.stateMutex);
    runtime.transportPhase = transportRunning ? transportPhase : 0.0f;
    runtime.playheadNorm = transportRunning ? clamp01(lastPlayhead) : scanHeadNorm;
    runtime.randomJumpOffset = randomJumpOffset;
    runtime.randomSeed = randomSeed;
    runtime.fallbackTonePhase = fallbackTonePhase;
    if (useBufferPlayback) {
      runtime.soundFileFrames = std::max(static_cast<int>(activeBuffer->frames), 2);
    }
  }
}

bool configureAudioDevice(al::AudioIO &audioIO, const std::string &requestedValue, std::string &resolvedDeviceName,
                          std::string &errorMessage) {
  const std::string requested = trimString(requestedValue);
  const std::string normalized = toLowerCopy(requested);

  if (requested.empty() || normalized == "default") {
    const al::AudioDevice defaultOutput = al::AudioDevice::defaultOutput();
    if (defaultOutput.valid()) {
      resolvedDeviceName = defaultOutput.name();
      audioIO.deviceOut(defaultOutput);
    } else {
      resolvedDeviceName = "default";
      audioIO.deviceOut(-1);
    }
    return true;
  }

  const al::AudioDevice requestedOutput(requested, al::AudioDevice::OUTPUT);
  if (!requestedOutput.valid()) {
    errorMessage = "audio device not found: " + requested;
    return false;
  }

  audioIO.deviceOut(requestedOutput);
  resolvedDeviceName = requestedOutput.name();
  return true;
}

bool reopenAudioStream(al::AudioIO &audioIO, const std::string &requestedValue, std::string &resolvedDeviceName,
                       std::string &errorMessage) {
  const bool wasRunning = audioIO.isRunning();
  if (audioIO.isRunning()) {
    audioIO.stop();
  }
  if (audioIO.isOpen()) {
    audioIO.close();
  }

  if (!configureAudioDevice(audioIO, requestedValue, resolvedDeviceName, errorMessage)) {
    return false;
  }

  if (!audioIO.open()) {
    errorMessage = "failed to open audio stream";
    return false;
  }

  if (wasRunning && !audioIO.start()) {
    errorMessage = "failed to restart audio stream";
    return false;
  }

  return true;
}

bool initRealtimeAudioOutput(RuntimeState &runtime, const HeadlessConfig &config, al::AudioIO &audioIO) {
  if (config.noAudio) {
    return false;
  }

  audioIO.initWithDefaults(realtimeAudioCallback, &runtime, true, false);
  audioIO.channelsIn(0);

  std::string deviceError;
  std::string resolvedDevice;
  if (!configureAudioDevice(audioIO, runtime.currentAudioDevice, resolvedDevice, deviceError)) {
    std::cerr << "[ec2_headless] " << deviceError << '\n';
    runtime.realtimeAudioInitFailed = true;
    return false;
  }

  if (!audioIO.open()) {
    std::cerr << "[ec2_headless] failed to open realtime audio output\n";
    runtime.realtimeAudioInitFailed = true;
    return false;
  }

  if (!audioIO.start()) {
    std::cerr << "[ec2_headless] failed to start realtime audio output\n";
    runtime.realtimeAudioInitFailed = true;
    audioIO.close();
    return false;
  }

  runtime.currentAudioDevice = resolvedDevice.empty() ? runtime.currentAudioDevice : resolvedDevice;
  runtime.realtimeAudioEnabled = true;
  runtime.realtimeAudioInitFailed = false;
  std::cout << "[ec2_headless] realtime audio output enabled device " << runtime.currentAudioDevice << '\n';
  return true;
}

void logParamUpdate(const std::string &label, float rawValue, float normalizedValue) {
  std::cout << "[ec2_headless] param " << label << " raw " << rawValue << " norm " << normalizedValue << '\n';
}

std::string trimString(const std::string &value) {
  const auto first = value.find_first_not_of(" \t\r\n");
  if (first == std::string::npos) {
    return {};
  }

  const auto last = value.find_last_not_of(" \t\r\n");
  return value.substr(first, last - first + 1U);
}

std::string toLowerCopy(const std::string &value) {
  std::string lower = value;
  std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char ch) {
    return static_cast<char>(std::tolower(ch));
  });
  return lower;
}

std::string normalizeRecordFileName(const std::string &value) {
  const std::string trimmed = trimString(value);
  if (trimmed.empty()) {
    return {};
  }

  std::filesystem::path candidatePath(trimmed);
  std::string fileName = trimString(candidatePath.filename().string());
  if (fileName.empty() || fileName == "." || fileName == "..") {
    return {};
  }

  for (char &ch : fileName) {
#if defined(_WIN32)
    if (ch == '<' || ch == '>' || ch == ':' || ch == '"' || ch == '/' || ch == '\\' || ch == '|' ||
        ch == '?' || ch == '*') {
      ch = '_';
      continue;
    }
#else
    if (ch == '/') {
      ch = '_';
      continue;
    }
#endif
    if (std::iscntrl(static_cast<unsigned char>(ch))) {
      ch = '_';
    }
  }

  fileName = trimString(fileName);
  if (fileName.empty()) {
    return {};
  }

  const std::string lower = toLowerCopy(fileName);
  if (lower.size() < 4U || lower.substr(lower.size() - 4U) != ".wav") {
    fileName += ".wav";
  }

  return fileName;
}

std::filesystem::path resolveRecordOutputFolder(const RuntimeState &runtime, const HeadlessConfig &config) {
  const std::string requested = trimString(runtime.recordOutputFolder);
  if (!requested.empty()) {
    return std::filesystem::path(requested);
  }
  if (!config.dataDir.empty()) {
    return std::filesystem::path(config.dataDir);
  }

  std::error_code currentPathError;
  const std::filesystem::path currentPath = std::filesystem::current_path(currentPathError);
  if (currentPathError) {
    return std::filesystem::path(".");
  }
  return currentPath;
}

int estimateSoundFileFramesFromPath(const std::filesystem::path &filePath, int fallbackFrames) {
  std::error_code sizeError;
  const std::uintmax_t fileSize = std::filesystem::file_size(filePath, sizeError);
  if (sizeError || fileSize <= 44U) {
    return fallbackFrames;
  }

  const std::uintmax_t pcmBytes = fileSize - 44U;
  const std::uintmax_t bytesPerFrame = static_cast<std::uintmax_t>(kRecordBlockAlign);
  if (bytesPerFrame == 0U) {
    return fallbackFrames;
  }

  const std::uintmax_t frameCount = pcmBytes / bytesPerFrame;
  if (frameCount < 2U) {
    return fallbackFrames;
  }

  const std::uintmax_t maxInt = static_cast<std::uintmax_t>(std::numeric_limits<int>::max());
  if (frameCount > maxInt) {
    return std::numeric_limits<int>::max();
  }

  return static_cast<int>(frameCount);
}

bool ensureRecordFolderAndResolvePath(const std::filesystem::path &folderPath, const std::string &fileName,
                                      std::filesystem::path &outPath, std::string &errorMessage) {
  std::error_code ioError;
  const bool folderExists = std::filesystem::exists(folderPath, ioError);
  if (ioError) {
    errorMessage = "outputFolder status check failed: " + ioError.message();
    return false;
  }

  if (!folderExists) {
    if (!std::filesystem::create_directories(folderPath, ioError) && ioError) {
      errorMessage = "outputFolder create failed: " + ioError.message();
      return false;
    }
  }

  if (!std::filesystem::is_directory(folderPath, ioError) || ioError) {
    errorMessage = "outputFolder is not a directory";
    return false;
  }

  std::filesystem::path candidate = folderPath / fileName;
  if (!std::filesystem::exists(candidate, ioError)) {
    if (ioError) {
      errorMessage = "output path check failed: " + ioError.message();
      return false;
    }
    outPath = candidate;
    return true;
  }
  if (ioError) {
    errorMessage = "output path check failed: " + ioError.message();
    return false;
  }

  const std::string stem = candidate.stem().string();
  const std::string extension = candidate.extension().string();
  for (int suffix = 1; suffix < 10000; ++suffix) {
    const std::filesystem::path nextCandidate =
      folderPath / (stem + "_" + std::to_string(suffix) + extension);
    if (!std::filesystem::exists(nextCandidate, ioError)) {
      if (ioError) {
        errorMessage = "collision resolution failed: " + ioError.message();
        return false;
      }
      outPath = nextCandidate;
      return true;
    }
    if (ioError) {
      errorMessage = "collision resolution failed: " + ioError.message();
      return false;
    }
  }

  errorMessage = "collision resolution exhausted (_1.._9999)";
  return false;
}

void writeUInt16LE(std::ofstream &stream, std::uint16_t value) {
  std::array<char, 2> bytes = {
    static_cast<char>(value & 0xffU),
    static_cast<char>((value >> 8U) & 0xffU),
  };
  stream.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
}

void writeUInt32LE(std::ofstream &stream, std::uint32_t value) {
  std::array<char, 4> bytes = {
    static_cast<char>(value & 0xffU),
    static_cast<char>((value >> 8U) & 0xffU),
    static_cast<char>((value >> 16U) & 0xffU),
    static_cast<char>((value >> 24U) & 0xffU),
  };
  stream.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
}

bool writeWavHeader(std::ofstream &stream, std::uint32_t dataBytes, std::string &errorMessage) {
  if (!stream.is_open()) {
    errorMessage = "record file handle was not open";
    return false;
  }

  stream.seekp(0, std::ios::beg);
  if (!stream.good()) {
    errorMessage = "failed to seek record file";
    return false;
  }

  const std::uint32_t byteRate = kRecordSampleRate * kRecordBlockAlign;
  const std::uint32_t riffSize = 36U + dataBytes;

  stream.write("RIFF", 4);
  writeUInt32LE(stream, riffSize);
  stream.write("WAVE", 4);
  stream.write("fmt ", 4);
  writeUInt32LE(stream, 16U);
  writeUInt16LE(stream, 1U);
  writeUInt16LE(stream, kRecordChannels);
  writeUInt32LE(stream, kRecordSampleRate);
  writeUInt32LE(stream, byteRate);
  writeUInt16LE(stream, static_cast<std::uint16_t>(kRecordBlockAlign));
  writeUInt16LE(stream, kRecordBitsPerSample);
  stream.write("data", 4);
  writeUInt32LE(stream, dataBytes);

  if (!stream.good()) {
    errorMessage = "failed to write WAV header";
    return false;
  }

  return true;
}

void setRecordError(RuntimeState &runtime, const std::string &message) {
  runtime.lastRecordError = message;
  std::cerr << "[ec2_headless] record error " << message << '\n';
}

bool stopRecording(RuntimeState &runtime, const char *reason) {
  if (!runtime.recordingActive) {
    std::cout << "[ec2_headless] record 0 ignored (not active)\n";
    return true;
  }

  const std::string completedPath = runtime.resolvedOutputPath;
  const std::uint64_t framesWritten = runtime.framesWritten;
  const std::uint64_t dataBytes64 = framesWritten * static_cast<std::uint64_t>(kRecordBlockAlign);
  const bool exceedsWavLimit = dataBytes64 > static_cast<std::uint64_t>(std::numeric_limits<std::uint32_t>::max());
  const std::uint32_t dataBytes = exceedsWavLimit
                                    ? std::numeric_limits<std::uint32_t>::max()
                                    : static_cast<std::uint32_t>(dataBytes64);

  std::string headerError;
  const bool headerWritten = writeWavHeader(runtime.recordFileHandle, dataBytes, headerError);
  runtime.recordFileHandle.flush();
  runtime.recordFileHandle.close();

  runtime.recordingActive = false;
  runtime.framesWritten = 0;
  runtime.recordFrameAccumulator = 0.0;
  runtime.recordPhase = 0.0;
  runtime.resolvedOutputPath.clear();

  if (!headerWritten) {
    setRecordError(runtime, headerError);
    return false;
  }
  if (exceedsWavLimit) {
    setRecordError(runtime, "recording exceeded WAV 4GB data limit; header size was clamped");
  }

  std::cout << "[ec2_headless] record 0 path " << completedPath << " frames " << framesWritten;
  if (reason != nullptr && reason[0] != '\0') {
    std::cout << " reason " << reason;
  }
  std::cout << '\n';
  return true;
}

bool startRecording(RuntimeState &runtime, const HeadlessConfig &config) {
  if (runtime.recordingActive) {
    std::cout << "[ec2_headless] record 1 ignored (already active) path " << runtime.resolvedOutputPath << '\n';
    return true;
  }

  runtime.lastRecordError.clear();

  const std::string normalizedFileName = normalizeRecordFileName(runtime.recordFileName);
  if (normalizedFileName.empty()) {
    setRecordError(runtime, "record start rejected: missing or invalid fileName");
    return false;
  }

  std::filesystem::path outputFolder = resolveRecordOutputFolder(runtime, config);
  std::error_code absoluteError;
  const std::filesystem::path absoluteFolder = std::filesystem::absolute(outputFolder, absoluteError);
  if (!absoluteError) {
    outputFolder = absoluteFolder;
  }

  std::filesystem::path resolvedPath;
  std::string resolveError;
  if (!ensureRecordFolderAndResolvePath(outputFolder, normalizedFileName, resolvedPath, resolveError)) {
    setRecordError(runtime, "record start rejected: " + resolveError);
    return false;
  }

  runtime.recordFileHandle = std::ofstream(resolvedPath, std::ios::binary | std::ios::out | std::ios::trunc);
  if (!runtime.recordFileHandle.is_open()) {
    setRecordError(runtime, "record start rejected: failed to open output file");
    return false;
  }

  std::string headerError;
  if (!writeWavHeader(runtime.recordFileHandle, 0U, headerError)) {
    runtime.recordFileHandle.close();
    setRecordError(runtime, "record start rejected: " + headerError);
    return false;
  }

  runtime.recordingActive = true;
  runtime.recordFileName = normalizedFileName;
  runtime.resolvedOutputPath = resolvedPath.string();
  runtime.framesWritten = 0;
  runtime.recordFrameAccumulator = 0.0;
  runtime.recordPhase = 0.0;

  std::cout << "[ec2_headless] record 1 path " << runtime.resolvedOutputPath << '\n';
  return true;
}

void writeRecordedAudio(RuntimeState &runtime, const HeadlessConfig &config, double elapsedSeconds) {
  if (!runtime.recordingActive || elapsedSeconds <= 0.0) {
    return;
  }
  if (!runtime.recordFileHandle.is_open()) {
    setRecordError(runtime, "record stream closed while recording");
    runtime.recordingActive = false;
    return;
  }

  const double framesExact =
    (elapsedSeconds * static_cast<double>(kRecordSampleRate)) + runtime.recordFrameAccumulator;
  if (framesExact <= 0.0) {
    return;
  }

  std::uint64_t framesToWrite = static_cast<std::uint64_t>(framesExact);
  runtime.recordFrameAccumulator = framesExact - static_cast<double>(framesToWrite);
  if (framesToWrite == 0U) {
    return;
  }

  constexpr double kTwoPi = 6.28318530717958647692;
  const double frequency = 220.0 + static_cast<double>(runtime.scanSpeedNorm) * 220.0 +
                           static_cast<double>(runtime.scanRangeNorm) * 110.0;
  const bool audible = runtime.transportRunning && !config.noAudio;
  const std::size_t maxFramesPerChunk = 2048;
  std::vector<std::int16_t> pcmBuffer(maxFramesPerChunk * static_cast<std::size_t>(kRecordChannels), 0);

  while (framesToWrite > 0U && runtime.recordingActive) {
    const std::size_t chunkFrames =
      static_cast<std::size_t>(std::min<std::uint64_t>(framesToWrite, maxFramesPerChunk));

    for (std::size_t frame = 0; frame < chunkFrames; ++frame) {
      double sample = 0.0;
      if (audible) {
        sample = std::sin(runtime.recordPhase) * static_cast<double>(runtime.amplitudeNorm) * 0.4;
        runtime.recordPhase += kTwoPi * frequency / static_cast<double>(kRecordSampleRate);
        if (runtime.recordPhase >= kTwoPi) {
          runtime.recordPhase = std::fmod(runtime.recordPhase, kTwoPi);
        }
      }

      sample = std::max(-1.0, std::min(1.0, sample));
      const auto pcm = static_cast<std::int16_t>(std::lrint(sample * 32767.0));
      const std::size_t base = frame * static_cast<std::size_t>(kRecordChannels);
      pcmBuffer[base] = pcm;
      pcmBuffer[base + 1U] = pcm;
    }

    runtime.recordFileHandle.write(
      reinterpret_cast<const char *>(pcmBuffer.data()),
      static_cast<std::streamsize>(chunkFrames * static_cast<std::size_t>(kRecordBlockAlign)));

    if (!runtime.recordFileHandle.good()) {
      runtime.recordFileHandle.close();
      runtime.recordingActive = false;
      setRecordError(runtime, "record write failure");
      return;
    }

    runtime.framesWritten += chunkFrames;
    framesToWrite -= chunkFrames;
  }
}

bool parsePort(const std::string &raw, int &outPort) {
  if (raw.empty()) {
    return false;
  }

  char *endPtr = nullptr;
  const long parsed = std::strtol(raw.c_str(), &endPtr, 10);
  if (endPtr == nullptr || *endPtr != '\0') {
    return false;
  }
  if (parsed < 1 || parsed > 65535) {
    return false;
  }

  outPort = static_cast<int>(parsed);
  return true;
}

bool parseBoundedInt(const std::string &raw, int minValue, int maxValue, int &outValue) {
  if (raw.empty()) {
    return false;
  }

  char *endPtr = nullptr;
  const long parsed = std::strtol(raw.c_str(), &endPtr, 10);
  if (endPtr == nullptr || *endPtr != '\0') {
    return false;
  }
  if (parsed < minValue || parsed > maxValue) {
    return false;
  }

  outValue = static_cast<int>(parsed);
  return true;
}

std::string formatHostPort(const std::string &host, int port) {
  std::ostringstream stream;
  stream << host << ":" << port;
  return stream.str();
}

void printUsage(const char *binaryName) {
  std::cout
    << "Usage: " << binaryName << " [options]\n"
    << "  --osc-host <host>\n"
    << "  --osc-port <port>\n"
    << "  --telemetry-host <host>\n"
    << "  --telemetry-port <port>\n"
    << "  --telemetry-interval-ms <20..5000>\n"
    << "  --data-dir <path>\n"
    << "  --samples-dir <path>\n"
    << "  --autostart-audio\n"
    << "  --no-audio\n";
}

bool parseArgs(int argc, char **argv, HeadlessConfig &config, std::string &errorMessage) {
  for (int index = 1; index < argc; ++index) {
    const std::string arg = argv[index];
    auto takeValue = [&](std::string &outValue) -> bool {
      if (index + 1 >= argc) {
        return false;
      }
      ++index;
      outValue = argv[index];
      return true;
    };

    if (arg == "--help" || arg == "-h") {
      printUsage(argv[0]);
      errorMessage = "help";
      return false;
    }
    if (arg == "--autostart-audio") {
      config.autostartAudio = true;
      continue;
    }
    if (arg == "--no-audio") {
      config.noAudio = true;
      continue;
    }

    std::string value;
    if (arg == "--osc-host") {
      if (!takeValue(value) || value.empty()) {
        errorMessage = "Missing value for --osc-host";
        return false;
      }
      config.oscHost = value;
      continue;
    }
    if (arg == "--osc-port") {
      if (!takeValue(value) || !parsePort(value, config.oscPort)) {
        errorMessage = "Invalid value for --osc-port";
        return false;
      }
      continue;
    }
    if (arg == "--telemetry-host") {
      if (!takeValue(value) || value.empty()) {
        errorMessage = "Missing value for --telemetry-host";
        return false;
      }
      config.telemetryHost = value;
      continue;
    }
    if (arg == "--telemetry-port") {
      if (!takeValue(value) || !parsePort(value, config.telemetryPort)) {
        errorMessage = "Invalid value for --telemetry-port";
        return false;
      }
      continue;
    }
    if (arg == "--telemetry-interval-ms") {
      if (!takeValue(value) || !parseBoundedInt(value, 20, 5000, config.telemetryIntervalMs)) {
        errorMessage = "Invalid value for --telemetry-interval-ms";
        return false;
      }
      continue;
    }
    if (arg == "--data-dir") {
      if (!takeValue(value)) {
        errorMessage = "Missing value for --data-dir";
        return false;
      }
      config.dataDir = value;
      continue;
    }
    if (arg == "--samples-dir") {
      if (!takeValue(value)) {
        errorMessage = "Missing value for --samples-dir";
        return false;
      }
      config.samplesDir = value;
      continue;
    }

    errorMessage = "Unknown argument: " + arg;
    return false;
  }

  return true;
}

void appendOscString(std::vector<std::uint8_t> &buffer, const std::string &value) {
  buffer.insert(buffer.end(), value.begin(), value.end());
  buffer.push_back('\0');
  while ((buffer.size() % 4) != 0) {
    buffer.push_back('\0');
  }
}

void appendOscInt32(std::vector<std::uint8_t> &buffer, std::int32_t value) {
  const std::uint32_t bits = static_cast<std::uint32_t>(value);
  buffer.push_back(static_cast<std::uint8_t>((bits >> 24U) & 0xffU));
  buffer.push_back(static_cast<std::uint8_t>((bits >> 16U) & 0xffU));
  buffer.push_back(static_cast<std::uint8_t>((bits >> 8U) & 0xffU));
  buffer.push_back(static_cast<std::uint8_t>(bits & 0xffU));
}

void appendOscFloat32(std::vector<std::uint8_t> &buffer, float value) {
  std::uint32_t bits = 0;
  std::memcpy(&bits, &value, sizeof(bits));
  buffer.push_back(static_cast<std::uint8_t>((bits >> 24U) & 0xffU));
  buffer.push_back(static_cast<std::uint8_t>((bits >> 16U) & 0xffU));
  buffer.push_back(static_cast<std::uint8_t>((bits >> 8U) & 0xffU));
  buffer.push_back(static_cast<std::uint8_t>(bits & 0xffU));
}

std::vector<std::string> buildHelloArgs(const HeadlessConfig &config) {
  const bool startupTransport = config.autostartAudio && !config.noAudio;

  std::vector<std::string> args;
  args.reserve(18);
  args.push_back(std::string("version=") + consts::VERSION_NUMBER);
  args.push_back(std::string("build=") + __DATE__ + " " + __TIME__);
  args.push_back(std::string("pid=") + std::to_string(getProcessId()));
  args.push_back(std::string("osc=") + formatHostPort(config.oscHost, config.oscPort));
  args.push_back(std::string("telemetry=") + formatHostPort(config.telemetryHost, config.telemetryPort));
  args.push_back(std::string("sampleRate=") + std::to_string(consts::SAMPLE_RATE));
  args.push_back(std::string("bufferSize=") + std::to_string(consts::BUFFER_SIZE));
  args.push_back(std::string("channelsOut=") + std::to_string(consts::MAX_AUDIO_OUTS));
  args.push_back(std::string("telemetryIntervalMs=") + std::to_string(config.telemetryIntervalMs));
  args.push_back(std::string("autostartAudio=") + (config.autostartAudio ? "1" : "0"));
  args.push_back(std::string("noAudio=") + (config.noAudio ? "1" : "0"));
  args.push_back(std::string("startupTransport=") + (startupTransport ? "1" : "0"));
  if (!config.dataDir.empty()) {
    args.push_back(std::string("dataDir=") + config.dataDir);
  }
  if (!config.samplesDir.empty()) {
    args.push_back(std::string("samplesDir=") + config.samplesDir);
  }
  return args;
}

std::vector<std::uint8_t> createHelloPacket(const HeadlessConfig &config) {
  const auto args = buildHelloArgs(config);

  std::vector<std::uint8_t> packet;
  packet.reserve(384);
  appendOscString(packet, "/ec2/hello");

  std::string typeTags = ",";
  typeTags.append(args.size(), 's');
  appendOscString(packet, typeTags);

  for (const auto &arg : args) {
    appendOscString(packet, arg);
  }

  return packet;
}

std::vector<int> buildActiveGrainIndices(const RuntimeState &runtime) {
  std::vector<int> indices;
  if (!runtime.transportRunning) {
    return indices;
  }

  const int frames = std::max(runtime.soundFileFrames, 2);
  const int grainCount = std::max(3, std::min(24, static_cast<int>(3 + runtime.amplitudeNorm * 12.0f)));
  const int center = static_cast<int>(runtime.playheadNorm * static_cast<float>(frames - 1));
  const int spread = std::max(8, static_cast<int>(runtime.scanRangeNorm * static_cast<float>(frames) * 0.03f));

  indices.reserve(static_cast<std::size_t>(grainCount));
  for (int index = 0; index < grainCount; ++index) {
    const float ratio = grainCount == 1
                          ? 0.0f
                          : (static_cast<float>(index) / static_cast<float>(grainCount - 1)) - 0.5f;
    int frameIndex = center + static_cast<int>(ratio * 2.0f * static_cast<float>(spread));
    while (frameIndex < 0) {
      frameIndex += frames;
    }
    while (frameIndex >= frames) {
      frameIndex -= frames;
    }
    indices.push_back(frameIndex);
  }

  return indices;
}

std::vector<std::uint8_t> createScanPacket(const RuntimeState &runtime) {
  const auto activeGrainIndices = buildActiveGrainIndices(runtime);

  std::vector<std::uint8_t> packet;
  packet.reserve(256 + activeGrainIndices.size() * 4U);
  appendOscString(packet, "/ec2/telemetry/scan");

  std::string typeTags = ",fffi";
  typeTags.append(activeGrainIndices.size(), 'i');
  appendOscString(packet, typeTags);

  appendOscFloat32(packet, clamp01(runtime.playheadNorm));
  appendOscFloat32(packet, clamp01(runtime.scanHeadNorm));
  appendOscFloat32(packet, clamp01(runtime.scanRangeNorm));
  appendOscInt32(packet, std::max(runtime.soundFileFrames, 2));

  for (int value : activeGrainIndices) {
    appendOscInt32(packet, value);
  }

  return packet;
}

bool readOscString(const std::uint8_t *buffer, std::size_t bufferSize, std::size_t &offset, std::string &out) {
  if (offset >= bufferSize) {
    return false;
  }

  std::size_t stringEnd = offset;
  while (stringEnd < bufferSize && buffer[stringEnd] != 0) {
    ++stringEnd;
  }
  if (stringEnd >= bufferSize) {
    return false;
  }

  out.assign(reinterpret_cast<const char *>(buffer + offset), stringEnd - offset);
  ++stringEnd;
  while ((stringEnd % 4U) != 0U) {
    if (stringEnd >= bufferSize) {
      return false;
    }
    ++stringEnd;
  }

  offset = stringEnd;
  return true;
}

bool readUInt32BE(const std::uint8_t *buffer, std::size_t bufferSize, std::size_t &offset, std::uint32_t &out) {
  if (offset + 4U > bufferSize) {
    return false;
  }

  out = (static_cast<std::uint32_t>(buffer[offset]) << 24U) |
        (static_cast<std::uint32_t>(buffer[offset + 1U]) << 16U) |
        (static_cast<std::uint32_t>(buffer[offset + 2U]) << 8U) |
        static_cast<std::uint32_t>(buffer[offset + 3U]);
  offset += 4U;
  return true;
}

bool readUInt64BE(const std::uint8_t *buffer, std::size_t bufferSize, std::size_t &offset, std::uint64_t &out) {
  if (offset + 8U > bufferSize) {
    return false;
  }

  out = (static_cast<std::uint64_t>(buffer[offset]) << 56U) |
        (static_cast<std::uint64_t>(buffer[offset + 1U]) << 48U) |
        (static_cast<std::uint64_t>(buffer[offset + 2U]) << 40U) |
        (static_cast<std::uint64_t>(buffer[offset + 3U]) << 32U) |
        (static_cast<std::uint64_t>(buffer[offset + 4U]) << 24U) |
        (static_cast<std::uint64_t>(buffer[offset + 5U]) << 16U) |
        (static_cast<std::uint64_t>(buffer[offset + 6U]) << 8U) |
        static_cast<std::uint64_t>(buffer[offset + 7U]);
  offset += 8U;
  return true;
}

bool readInt32BE(const std::uint8_t *buffer, std::size_t bufferSize, std::size_t &offset, std::int32_t &out) {
  std::uint32_t bits = 0;
  if (!readUInt32BE(buffer, bufferSize, offset, bits)) {
    return false;
  }
  out = static_cast<std::int32_t>(bits);
  return true;
}

bool readInt64BE(const std::uint8_t *buffer, std::size_t bufferSize, std::size_t &offset, std::int64_t &out) {
  std::uint64_t bits = 0;
  if (!readUInt64BE(buffer, bufferSize, offset, bits)) {
    return false;
  }
  out = static_cast<std::int64_t>(bits);
  return true;
}

bool readFloat32BE(const std::uint8_t *buffer, std::size_t bufferSize, std::size_t &offset, float &out) {
  std::uint32_t bits = 0;
  if (!readUInt32BE(buffer, bufferSize, offset, bits)) {
    return false;
  }
  std::memcpy(&out, &bits, sizeof(out));
  return true;
}

bool readFloat64BE(const std::uint8_t *buffer, std::size_t bufferSize, std::size_t &offset, double &out) {
  std::uint64_t bits = 0;
  if (!readUInt64BE(buffer, bufferSize, offset, bits)) {
    return false;
  }
  std::memcpy(&out, &bits, sizeof(out));
  return true;
}

bool parseOscMessage(const char *payload, int payloadSize, ParsedOscMessage &outMessage, std::string &errorMessage) {
  if (payload == nullptr || payloadSize <= 0) {
    errorMessage = "OSC payload was empty";
    return false;
  }

  const auto *buffer = reinterpret_cast<const std::uint8_t *>(payload);
  const std::size_t bufferSize = static_cast<std::size_t>(payloadSize);
  std::size_t offset = 0;

  std::string address;
  if (!readOscString(buffer, bufferSize, offset, address)) {
    errorMessage = "Failed to decode OSC address";
    return false;
  }

  std::string typeTags;
  if (!readOscString(buffer, bufferSize, offset, typeTags)) {
    errorMessage = "Failed to decode OSC typetags";
    return false;
  }
  if (typeTags.empty() || typeTags[0] != ',') {
    errorMessage = "OSC typetags were missing ',' prefix";
    return false;
  }

  outMessage.address = address;
  outMessage.numericArgs.clear();
  outMessage.stringArgs.clear();

  for (std::size_t index = 1; index < typeTags.size(); ++index) {
    const char tag = typeTags[index];
    switch (tag) {
      case 'i': {
        std::int32_t value = 0;
        if (!readInt32BE(buffer, bufferSize, offset, value)) {
          errorMessage = "Failed to decode OSC int32 argument";
          return false;
        }
        outMessage.numericArgs.push_back(static_cast<double>(value));
        break;
      }
      case 'f': {
        float value = 0.0f;
        if (!readFloat32BE(buffer, bufferSize, offset, value)) {
          errorMessage = "Failed to decode OSC float32 argument";
          return false;
        }
        if (std::isfinite(value)) {
          outMessage.numericArgs.push_back(static_cast<double>(value));
        }
        break;
      }
      case 'h': {
        std::int64_t value = 0;
        if (!readInt64BE(buffer, bufferSize, offset, value)) {
          errorMessage = "Failed to decode OSC int64 argument";
          return false;
        }
        outMessage.numericArgs.push_back(static_cast<double>(value));
        break;
      }
      case 'd': {
        double value = 0.0;
        if (!readFloat64BE(buffer, bufferSize, offset, value)) {
          errorMessage = "Failed to decode OSC float64 argument";
          return false;
        }
        if (std::isfinite(value)) {
          outMessage.numericArgs.push_back(value);
        }
        break;
      }
      case 'T':
        outMessage.numericArgs.push_back(1.0);
        break;
      case 'F':
        outMessage.numericArgs.push_back(0.0);
        break;
      case 's': {
        std::string value;
        if (!readOscString(buffer, bufferSize, offset, value)) {
          errorMessage = "Failed to decode OSC string argument";
          return false;
        }
        outMessage.stringArgs.push_back(value);
        break;
      }
      case 'N':
      case 'I':
        break;
      default:
        errorMessage = std::string("Unsupported OSC typetag: ") + tag;
        return false;
    }

    if ((outMessage.numericArgs.size() + outMessage.stringArgs.size()) >= kMaxOscArgs) {
      break;
    }
  }

  return true;
}

bool resolveUdpEndpoint(const std::string &host, int port, UdpEndpoint &outEndpoint, std::string &errorMessage) {
  outEndpoint.socketHandle = kInvalidSocket;
  outEndpoint.addressLength = 0;
  outEndpoint.label = formatHostPort(host, port);

  struct addrinfo hints;
  std::memset(&hints, 0, sizeof(hints));
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_DGRAM;
  hints.ai_protocol = IPPROTO_UDP;

  struct addrinfo *result = nullptr;
  const std::string portString = std::to_string(port);
  const int getAddrResult = getaddrinfo(host.c_str(), portString.c_str(), &hints, &result);
  if (getAddrResult != 0 || result == nullptr) {
    errorMessage = "Host resolution failed for " + outEndpoint.label;
    return false;
  }

  bool opened = false;
  for (struct addrinfo *cursor = result; cursor != nullptr; cursor = cursor->ai_next) {
    SocketHandle socketHandle = socket(cursor->ai_family, cursor->ai_socktype, cursor->ai_protocol);
    if (socketHandle == kInvalidSocket) {
      continue;
    }

    outEndpoint.socketHandle = socketHandle;
    std::memset(&outEndpoint.address, 0, sizeof(outEndpoint.address));
    std::memcpy(&outEndpoint.address, cursor->ai_addr, cursor->ai_addrlen);
    outEndpoint.addressLength = static_cast<SocketAddressLength>(cursor->ai_addrlen);
    opened = true;
    break;
  }

  freeaddrinfo(result);

  if (!opened) {
    errorMessage = "Failed to open UDP socket for " + outEndpoint.label;
    return false;
  }

  return true;
}

bool sendOscPacket(const UdpEndpoint &endpoint, const std::vector<std::uint8_t> &packet, const char *label,
                   std::string &errorMessage) {
  if (endpoint.socketHandle == kInvalidSocket || endpoint.addressLength <= 0) {
    errorMessage = std::string("Telemetry endpoint unavailable for ") + label;
    return false;
  }

  const int sentBytes = sendto(
    endpoint.socketHandle,
    reinterpret_cast<const char *>(packet.data()),
    static_cast<int>(packet.size()),
    0,
    reinterpret_cast<const sockaddr *>(&endpoint.address),
    endpoint.addressLength);

  if (sentBytes != static_cast<int>(packet.size())) {
    errorMessage = std::string("Failed to send ") + label + " to " + endpoint.label;
    return false;
  }

  return true;
}

bool sendHelloTelemetry(const HeadlessConfig &config, const UdpEndpoint &endpoint, std::string &errorMessage) {
  const auto packet = createHelloPacket(config);
  return sendOscPacket(endpoint, packet, "/ec2/hello", errorMessage);
}

bool sendScanTelemetry(const RuntimeState &runtime, const UdpEndpoint &endpoint, std::string &errorMessage) {
  std::vector<std::uint8_t> packet;
  {
    std::lock_guard<std::mutex> lock(runtime.stateMutex);
    packet = createScanPacket(runtime);
  }
  return sendOscPacket(endpoint, packet, "/ec2/telemetry/scan", errorMessage);
}

bool configureSocketTimeout(SocketHandle socketHandle) {
#if defined(_WIN32)
  const DWORD timeoutMs = 20;
  return setsockopt(
           socketHandle,
           SOL_SOCKET,
           SO_RCVTIMEO,
           reinterpret_cast<const char *>(&timeoutMs),
           sizeof(timeoutMs)) == 0;
#else
  struct timeval timeout;
  timeout.tv_sec = 0;
  timeout.tv_usec = 20000;
  return setsockopt(socketHandle, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0;
#endif
}

bool openOscReceiver(const HeadlessConfig &config, SocketHandle &outSocket, std::string &errorMessage) {
  outSocket = kInvalidSocket;

  struct addrinfo hints;
  std::memset(&hints, 0, sizeof(hints));
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_DGRAM;
  hints.ai_protocol = IPPROTO_UDP;

  struct addrinfo *result = nullptr;
  const std::string portString = std::to_string(config.oscPort);
  const int getAddrResult = getaddrinfo(config.oscHost.c_str(), portString.c_str(), &hints, &result);
  if (getAddrResult != 0 || result == nullptr) {
    errorMessage = "OSC bind host resolution failed for " + formatHostPort(config.oscHost, config.oscPort);
    return false;
  }

  bool opened = false;
  for (struct addrinfo *cursor = result; cursor != nullptr; cursor = cursor->ai_next) {
    SocketHandle socketHandle = socket(cursor->ai_family, cursor->ai_socktype, cursor->ai_protocol);
    if (socketHandle == kInvalidSocket) {
      continue;
    }

    const int bindResult = bind(socketHandle, cursor->ai_addr, static_cast<int>(cursor->ai_addrlen));
    if (bindResult == 0) {
      configureSocketTimeout(socketHandle);
      outSocket = socketHandle;
      opened = true;
      break;
    }

    closeSocket(socketHandle);
  }

  freeaddrinfo(result);

  if (!opened) {
    errorMessage = "Failed to bind OSC receiver on " + formatHostPort(config.oscHost, config.oscPort);
    return false;
  }

  return true;
}

bool shouldIgnoreRecvError() {
#if defined(_WIN32)
  const int code = WSAGetLastError();
  return code == WSAETIMEDOUT || code == WSAEWOULDBLOCK || code == WSAEINTR;
#else
  return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
#endif
}

void applyOscMessage(const ParsedOscMessage &message, RuntimeState &runtime, const HeadlessConfig &config,
                     al::AudioIO *audioIO) {
  if (message.address == "/fileName" && message.stringArgs.empty()) {
    setRecordError(runtime, "fileName update rejected: string payload missing");
    return;
  }

  if (message.address == "/outputFolder" && message.stringArgs.empty()) {
    setRecordError(runtime, "outputFolder update rejected: string payload missing");
    return;
  }

  if (message.address == "/playheadDirection" && message.stringArgs.empty()) {
    std::cout << "[ec2_headless] playheadDirection ignored (string payload missing)\n";
    return;
  }

  ec2::OscRouterMessage routerMessage;
  routerMessage.address = message.address;
  if (!message.numericArgs.empty()) {
    routerMessage.hasNumericArg = true;
    routerMessage.numericArg = message.numericArgs[0];
  }
  if (!message.stringArgs.empty()) {
    routerMessage.hasStringArg = true;
    routerMessage.stringArg = message.stringArgs[0];
  }

  ec2::OscRouterContext context;

  auto bindNormalizedParam = [&context, &runtime](const char *address, const char *label, double oscMin,
                                                  double oscMax, float &target,
                                                  bool mirrorPlayheadWhenStopped) {
    ec2::OscRouterRangeBinding binding;
    binding.address = address;
    binding.customRange = true;
    binding.oscMin = oscMin;
    binding.oscMax = oscMax;
    binding.targetMin = 0.0;
    binding.targetMax = 1.0;
    binding.setValue = [&target, label, mirrorPlayheadWhenStopped, &runtime](float value) {
      const float normalized = clamp01(value);
      {
        std::lock_guard<std::mutex> lock(runtime.stateMutex);
        target = normalized;
        if (mirrorPlayheadWhenStopped && !runtime.transportRunning) {
          runtime.playheadNorm = runtime.scanHeadNorm;
        }
      }
      logParamUpdate(label, value, normalized);
    };
    context.parameterBindings.push_back(binding);
  };

  // Default mapping matrix (8 core params) from pose-controller.
  bindNormalizedParam("/GrainRate", "GrainRate", 0.1, 100.0, runtime.grainRateNorm, false);
  bindNormalizedParam("/GrainDuration", "GrainDuration", 0.046, 1000.0, runtime.grainDurationNorm, false);
  bindNormalizedParam("/ScanSpeed", "ScanSpeed", -2.0, 2.0, runtime.scanSpeedNorm, false);
  bindNormalizedParam("/Asynchronicity", "Asynchronicity", 0.0, 1.0, runtime.asynchronicityNorm, false);
  bindNormalizedParam("/Intermittency", "Intermittency", 0.0, 1.0, runtime.intermittencyNorm, false);
  bindNormalizedParam("/PlaybackRate", "PlaybackRate", -2.0, 2.0, runtime.playbackRateNorm, false);
  bindNormalizedParam("/ScanBegin", "ScanBegin", 0.0, 1.0, runtime.scanHeadNorm, true);
  bindNormalizedParam("/ScanRange", "ScanRange", -1.0, 1.0, runtime.scanRangeNorm, false);

  ec2::OscRouterRangeBinding amplitudeBinding;
  amplitudeBinding.address = "/Amplitude";
  amplitudeBinding.setValue = [&runtime](float value) {
    // Accept both legacy normalized payloads (0..1) and EC2 dB payloads (-180..48).
    const bool normalizedPayload = value >= 0.0f && value <= 1.0f;
    const float mappedDb = normalizedPayload
                             ? (-60.0f + (value * (24.0f + 60.0f)))
                             : clampAmplitudeDb(value);
    const float mappedNorm = mapAmplitudeDbToTelemetryNorm(mappedDb);
    const float mappedGain = std::max(0.0f, std::min(8.0f, dbToLinearGain(mappedDb)));
    {
      std::lock_guard<std::mutex> lock(runtime.stateMutex);
      runtime.amplitudeDb = mappedDb;
      runtime.amplitudeNorm = mappedNorm;
      runtime.amplitudeGain = mappedGain;
    }
    logParamUpdate("Amplitude", mappedDb, mappedNorm);
  };
  context.parameterBindings.push_back(amplitudeBinding);

  ec2::OscRouterRangeBinding soundFileBinding;
  soundFileBinding.address = "/SoundFile";
  soundFileBinding.setValue = [&runtime](float value) {
    const int requestedIndex = std::max(1, static_cast<int>(std::llround(value)));
    std::string selectedPath;
    int selectedFrames = 0;
    int clampedIndex = 0;

    {
      std::lock_guard<std::mutex> lock(runtime.stateMutex);
      if (runtime.loadedSoundFiles.empty()) {
        std::cout << "[ec2_headless] soundFile " << requestedIndex << " ignored (no files loaded)\n";
        return;
      }

      clampedIndex = std::max(1, std::min(requestedIndex, static_cast<int>(runtime.loadedSoundFiles.size())));
      runtime.selectedSoundFileIndex = clampedIndex - 1;
      selectedPath = runtime.loadedSoundFiles[static_cast<std::size_t>(runtime.selectedSoundFileIndex)];

      if (runtime.selectedSoundFileIndex >= 0 &&
          runtime.selectedSoundFileIndex < static_cast<int>(runtime.loadedSoundBuffers.size())) {
        const auto selectedBuffer =
          runtime.loadedSoundBuffers[static_cast<std::size_t>(runtime.selectedSoundFileIndex)];
        if (selectedBuffer && selectedBuffer->frames > 1U) {
          runtime.soundFileFrames = static_cast<int>(selectedBuffer->frames);
        }
      }

      selectedFrames = runtime.soundFileFrames;
    }

    std::cout << "[ec2_headless] soundFile index " << clampedIndex
              << " path " << selectedPath
              << " frames " << selectedFrames << '\n';
  };
  context.parameterBindings.push_back(soundFileBinding);

  context.fileNameAddress = "/fileName";
  context.setFileName = [&runtime](const std::string &value) {
    const std::string normalizedName = normalizeRecordFileName(value);
    if (normalizedName.empty()) {
      setRecordError(runtime, "fileName update rejected: value was empty or invalid");
      return;
    }

    bool isRecording = false;
    {
      std::lock_guard<std::mutex> lock(runtime.stateMutex);
      runtime.recordFileName = normalizedName;
      isRecording = runtime.recordingActive;
    }

    std::cout << "[ec2_headless] record fileName " << normalizedName;
    if (isRecording) {
      std::cout << " (next take)";
    }
    std::cout << '\n';
  };

  context.outputFolderAddress = "/outputFolder";
  context.setOutputFolder = [&runtime](const std::string &value) {
    const std::string folder = trimString(value);
    if (folder.empty()) {
      {
        std::lock_guard<std::mutex> lock(runtime.stateMutex);
        runtime.recordOutputFolder.clear();
      }
      std::cout << "[ec2_headless] record outputFolder <default>\n";
      return;
    }

    std::filesystem::path folderPath(folder);
    std::error_code absoluteError;
    const std::filesystem::path absoluteFolder = std::filesystem::absolute(folderPath, absoluteError);
    const std::string nextFolder = absoluteError ? folderPath.string() : absoluteFolder.string();

    {
      std::lock_guard<std::mutex> lock(runtime.stateMutex);
      runtime.recordOutputFolder = nextFolder;
    }
    std::cout << "[ec2_headless] record outputFolder " << nextFolder << '\n';
  };

  context.loadSoundFileAddress = "/loadSoundFile";
  context.loadSoundFile = [&runtime](const std::string &value) {
    const std::string requestedPath = trimString(value);
    if (requestedPath.empty()) {
      std::cout << "[ec2_headless] loadSoundFile rejected (empty path)\n";
      return;
    }

    std::filesystem::path candidate(requestedPath);
    std::error_code absoluteError;
    const std::filesystem::path absolutePath = std::filesystem::absolute(candidate, absoluteError);
    if (!absoluteError) {
      candidate = absolutePath;
    }

    std::error_code statError;
    const bool exists = std::filesystem::exists(candidate, statError);
    const bool isFile = !statError && exists && std::filesystem::is_regular_file(candidate, statError);
    if (!exists || statError || !isFile) {
      std::cout << "[ec2_headless] loadSoundFile rejected path " << candidate.string() << '\n';
      return;
    }

    const std::string normalizedPath = candidate.string();
    int existingIndex = -1;
    bool existingBufferMissing = false;
    {
      std::lock_guard<std::mutex> lock(runtime.stateMutex);
      auto existing = std::find(runtime.loadedSoundFiles.begin(), runtime.loadedSoundFiles.end(), normalizedPath);
      if (existing != runtime.loadedSoundFiles.end()) {
        existingIndex = static_cast<int>(std::distance(runtime.loadedSoundFiles.begin(), existing));
        if (existingIndex >= 0 &&
            existingIndex < static_cast<int>(runtime.loadedSoundBuffers.size())) {
          existingBufferMissing = (runtime.loadedSoundBuffers[static_cast<std::size_t>(existingIndex)] == nullptr);
        } else {
          existingBufferMissing = true;
        }
      }
    }

    std::shared_ptr<util::buffer<float>> decodedBuffer;
    int decodedFrames = 0;
    if (existingIndex < 0 || existingBufferMissing) {
      std::string decodeError;
      if (!loadDecodedAudioBuffer(normalizedPath, decodedBuffer, decodedFrames, decodeError)) {
        std::cout << "[ec2_headless] loadSoundFile decode failed path " << normalizedPath
                  << " reason " << decodeError << '\n';
        return;
      }
    }

    int selectedIndex = 0;
    int selectedFrames = 0;
    {
      std::lock_guard<std::mutex> lock(runtime.stateMutex);
      if (existingIndex >= 0) {
        selectedIndex = existingIndex;
        if (existingBufferMissing &&
            selectedIndex < static_cast<int>(runtime.loadedSoundBuffers.size())) {
          runtime.loadedSoundBuffers[static_cast<std::size_t>(selectedIndex)] = decodedBuffer;
        }
      } else {
        runtime.loadedSoundFiles.push_back(normalizedPath);
        runtime.loadedSoundBuffers.push_back(decodedBuffer);
        selectedIndex = static_cast<int>(runtime.loadedSoundFiles.size()) - 1;
      }

      runtime.selectedSoundFileIndex = selectedIndex;

      if (selectedIndex >= 0 && selectedIndex < static_cast<int>(runtime.loadedSoundBuffers.size())) {
        const auto selectedBuffer = runtime.loadedSoundBuffers[static_cast<std::size_t>(selectedIndex)];
        if (selectedBuffer && selectedBuffer->frames > 1U) {
          runtime.soundFileFrames = static_cast<int>(selectedBuffer->frames);
        } else if (decodedFrames > 1) {
          runtime.soundFileFrames = decodedFrames;
        }
      }

      selectedFrames = runtime.soundFileFrames;
    }

    std::cout << "[ec2_headless] loadSoundFile path " << normalizedPath
              << " index " << (selectedIndex + 1)
              << " frames " << selectedFrames << '\n';
  };

  context.recordAddress = "/record";
  context.setRecordEnabled = [&runtime, &config](bool enabled) {
    std::lock_guard<std::mutex> lock(runtime.stateMutex);
    if (enabled) {
      startRecording(runtime, config);
      return;
    }
    stopRecording(runtime, "osc");
  };

  context.transportAddress = "/transport";
  context.setTransportEnabled = [&runtime, &config](bool enabled) {
    std::lock_guard<std::mutex> lock(runtime.stateMutex);
    if (config.noAudio) {
      if (enabled) {
        std::cout << "[ec2_headless] ignored /transport 1 because --no-audio is active\n";
      }
      runtime.transportRunning = false;
      runtime.transportPhase = 0.0f;
      runtime.randomJumpOffset = 0.0f;
      runtime.playheadNorm = clamp01(runtime.scanHeadNorm);
      return;
    }

    if (runtime.transportRunning != enabled) {
      std::cout << "[ec2_headless] transport " << (enabled ? "1" : "0") << '\n';
    }
    runtime.transportRunning = enabled;
    if (!enabled) {
      runtime.transportPhase = 0.0f;
      runtime.randomJumpOffset = 0.0f;
      runtime.playheadNorm = clamp01(runtime.scanHeadNorm);
    } else if (runtime.playheadDirection == PlayheadDirection::RandomJump) {
      runtime.randomJumpOffset = nextPseudoRandom01(runtime.randomSeed);
    }
  };

  context.audioDeviceAddress = "/audioDevice";
  context.setAudioDevice = [&runtime, audioIO](const std::string &value) {
    if (audioIO == nullptr) {
      std::cout << "[ec2_headless] audioDevice ignored (realtime output unavailable)\n";
      return;
    }

    std::string resolvedDevice;
    std::string deviceError;
    if (!reopenAudioStream(*audioIO, value, resolvedDevice, deviceError)) {
      std::cout << "[ec2_headless] audioDevice rejected " << trimString(value)
                << " reason " << deviceError << '\n';
      return;
    }

    {
      std::lock_guard<std::mutex> lock(runtime.stateMutex);
      runtime.currentAudioDevice = resolvedDevice.empty() ? trimString(value) : resolvedDevice;
    }
    std::cout << "[ec2_headless] audioDevice set " << runtime.currentAudioDevice << '\n';
  };

  context.playheadDirectionAddress = "/playheadDirection";
  context.setPlayheadDirection = [&runtime](const std::string &value) {
    PlayheadDirection nextDirection = PlayheadDirection::Forward;
    if (!tryParsePlayheadDirection(value, nextDirection)) {
      std::cout << "[ec2_headless] playheadDirection ignored " << trimString(value)
                << " (expected forward|reverse|random)\n";
      return;
    }

    {
      std::lock_guard<std::mutex> lock(runtime.stateMutex);
      runtime.playheadDirection = nextDirection;
      if (nextDirection == PlayheadDirection::RandomJump) {
        runtime.randomJumpOffset = nextPseudoRandom01(runtime.randomSeed);
      } else {
        runtime.randomJumpOffset = 0.0f;
      }
    }
    std::cout << "[ec2_headless] playheadDirection " << playheadDirectionToToken(nextDirection) << '\n';
  };

  ec2::routeOscMessage(routerMessage, context);
}

void updateRuntimeState(RuntimeState &runtime, const HeadlessConfig &config, double elapsedSeconds) {
  if (elapsedSeconds <= 0.0) {
    return;
  }

  if (!runtime.transportRunning || config.noAudio) {
    runtime.playheadNorm = clamp01(runtime.scanHeadNorm);
    return;
  }

  const float scanRange = std::max(0.001f, runtime.scanRangeNorm);
  const float cyclesPerSecond = 0.08f + (runtime.scanSpeedNorm * 1.2f);
  stepTransportPhase(runtime.transportPhase,
                     runtime.playheadDirection,
                     static_cast<float>(elapsedSeconds) * cyclesPerSecond,
                     runtime.randomJumpOffset,
                     runtime.randomSeed);
  const float playbackPhase =
    resolvePlaybackPhase(runtime.transportPhase, runtime.playheadDirection, runtime.randomJumpOffset);
  const float rawPlayhead = runtime.scanHeadNorm + (playbackPhase * scanRange);
  runtime.playheadNorm = rawPlayhead - std::floor(rawPlayhead);
}

void runMainLoop(SocketHandle receiverSocket, const UdpEndpoint &telemetryEndpoint, const HeadlessConfig &config) {
  RuntimeState runtime;
  runtime.transportRunning = config.autostartAudio && !config.noAudio;
  runtime.playheadNorm = 0.0f;
  runtime.scanHeadNorm = 0.0f;
  runtime.scanRangeNorm = 0.25f;
  runtime.scanSpeedNorm = 0.0f;
  runtime.amplitudeNorm = mapAmplitudeDbToTelemetryNorm(runtime.amplitudeDb);
  runtime.transportPhase = 0.0f;
  runtime.playheadDirection = PlayheadDirection::Forward;
  runtime.randomJumpOffset = 0.0f;
  runtime.randomSeed =
    static_cast<std::uint32_t>(std::chrono::steady_clock::now().time_since_epoch().count() & 0xffffffffULL);
  if (runtime.randomSeed == 0U) {
    runtime.randomSeed = 0x1f123bb5U;
  }
  runtime.soundFileFrames = std::max(consts::SAMPLE_RATE * 10, 2);
  runtime.lastUpdateAt = std::chrono::steady_clock::now();
  runtime.nextTelemetryAt = runtime.lastUpdateAt;

  if (!config.samplesDir.empty()) {
    const std::filesystem::path sampleCandidate =
      std::filesystem::path(config.samplesDir) / std::filesystem::path("440sine48k.wav");
    std::error_code sampleError;
    if (std::filesystem::exists(sampleCandidate, sampleError) && !sampleError &&
        std::filesystem::is_regular_file(sampleCandidate, sampleError)) {
      std::shared_ptr<util::buffer<float>> decodedBuffer;
      int decodedFrames = 0;
      std::string decodeError;
      const bool decoded = loadDecodedAudioBuffer(sampleCandidate.string(), decodedBuffer, decodedFrames, decodeError);

      runtime.loadedSoundFiles.push_back(sampleCandidate.string());
      runtime.loadedSoundBuffers.push_back(decoded ? decodedBuffer : nullptr);
      runtime.selectedSoundFileIndex = 0;
      runtime.soundFileFrames = decoded
                                  ? std::max(decodedFrames, 2)
                                  : estimateSoundFileFramesFromPath(sampleCandidate, runtime.soundFileFrames);
      std::cout << "[ec2_headless] soundFile index 1 path " << sampleCandidate.string()
                << " frames " << runtime.soundFileFrames << " (startup default)";
      if (!decoded && !decodeError.empty()) {
        std::cout << " decodeError " << decodeError;
      }
      std::cout << '\n';
    }
  }

  if (!hasDecodedSoundBuffer(runtime)) {
    std::cout << "[ec2_headless] no decoded sound source available; sine fallback will be used when transport is on\n";
  }

  al::AudioIO realtimeAudioIO;
  if (initRealtimeAudioOutput(runtime, config, realtimeAudioIO)) {
    runtime.realtimeAudioEnabled = true;
  } else if (config.noAudio) {
    std::cout << "[ec2_headless] audio disabled by --no-audio\n";
  } else {
    std::cout << "[ec2_headless] realtime audio unavailable; telemetry-only fallback active\n";
  }

  if (runtime.transportRunning) {
    std::cout << "[ec2_headless] transport 1 (autostart)\n";
  }

  std::array<char, 4096> buffer {};
  while (gRunLoop.load()) {
    const auto now = std::chrono::steady_clock::now();
    const double elapsedSeconds =
      std::chrono::duration<double>(now - runtime.lastUpdateAt).count();
    runtime.lastUpdateAt = now;

    if (!runtime.realtimeAudioEnabled) {
      updateRuntimeState(runtime, config, elapsedSeconds);
    }
    writeRecordedAudio(runtime, config, elapsedSeconds);

    if (now >= runtime.nextTelemetryAt) {
      std::string sendError;
      if (!sendScanTelemetry(runtime, telemetryEndpoint, sendError)) {
        if (!runtime.telemetryErrorPrinted) {
          std::cerr << "[ec2_headless] " << sendError << '\n';
          runtime.telemetryErrorPrinted = true;
        }
      } else {
        runtime.telemetryErrorPrinted = false;
      }
      runtime.nextTelemetryAt = now + std::chrono::milliseconds(config.telemetryIntervalMs);
    }

    const int received = recv(receiverSocket, buffer.data(), static_cast<int>(buffer.size()), 0);
    if (received > 0) {
      ParsedOscMessage message;
      std::string parseError;
      if (parseOscMessage(buffer.data(), received, message, parseError)) {
        applyOscMessage(message, runtime, config, runtime.realtimeAudioEnabled ? &realtimeAudioIO : nullptr);
      }
      continue;
    }

    if (received == 0 || shouldIgnoreRecvError()) {
      continue;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }

  if (runtime.recordingActive) {
    stopRecording(runtime, "shutdown");
  }

  if (runtime.realtimeAudioEnabled) {
    if (realtimeAudioIO.isRunning()) {
      realtimeAudioIO.stop();
    }
    if (realtimeAudioIO.isOpen()) {
      realtimeAudioIO.close();
    }
  }
}

void onSignal(int) {
  gRunLoop.store(false);
}

void printStartupSummary(const HeadlessConfig &config) {
  std::cout << "[ec2_headless] version " << consts::VERSION_NUMBER << '\n';
  std::cout << "[ec2_headless] pid " << getProcessId() << '\n';
  std::cout << "[ec2_headless] osc " << formatHostPort(config.oscHost, config.oscPort) << '\n';
  std::cout << "[ec2_headless] telemetry " << formatHostPort(config.telemetryHost, config.telemetryPort) << '\n';
  std::cout << "[ec2_headless] telemetryIntervalMs " << config.telemetryIntervalMs << '\n';
  std::cout << "[ec2_headless] dataDir " << (config.dataDir.empty() ? "<default>" : config.dataDir) << '\n';
  std::cout << "[ec2_headless] samplesDir " << (config.samplesDir.empty() ? "<default>" : config.samplesDir) << '\n';
  std::cout << "[ec2_headless] autostartAudio " << (config.autostartAudio ? "1" : "0") << '\n';
  std::cout << "[ec2_headless] noAudio " << (config.noAudio ? "1" : "0") << '\n';
}

}  // namespace

int main(int argc, char **argv) {
#if defined(_WIN32)
  WSADATA wsaData;
  const int startupResult = WSAStartup(MAKEWORD(2, 2), &wsaData);
  if (startupResult != 0) {
    std::cerr << "[ec2_headless] WSAStartup failed: " << startupResult << '\n';
    return 1;
  }
#endif

  std::cout.setf(std::ios::unitbuf);
  std::cerr.setf(std::ios::unitbuf);

  HeadlessConfig config;
  std::string parseError;
  if (!parseArgs(argc, argv, config, parseError)) {
    if (parseError != "help") {
      std::cerr << "[ec2_headless] " << parseError << '\n';
      printUsage(argv[0]);
    }
#if defined(_WIN32)
    WSACleanup();
#endif
    return parseError == "help" ? 0 : 1;
  }

  if (config.noAudio && config.autostartAudio) {
    std::cout << "[ec2_headless] --no-audio overrides --autostart-audio\n";
  }

  printStartupSummary(config);

  SocketHandle oscReceiver = kInvalidSocket;
  std::string oscError;
  if (!openOscReceiver(config, oscReceiver, oscError)) {
    std::cerr << "[ec2_headless] " << oscError << '\n';
#if defined(_WIN32)
    WSACleanup();
#endif
    return 1;
  }

  UdpEndpoint telemetryEndpoint;
  std::string telemetryError;
  if (!resolveUdpEndpoint(config.telemetryHost, config.telemetryPort, telemetryEndpoint, telemetryError)) {
    std::cerr << "[ec2_headless] " << telemetryError << '\n';
    closeSocket(oscReceiver);
#if defined(_WIN32)
    WSACleanup();
#endif
    return 1;
  }

  std::string helloError;
  if (!sendHelloTelemetry(config, telemetryEndpoint, helloError)) {
    std::cerr << "[ec2_headless] " << helloError << '\n';
    closeSocket(telemetryEndpoint.socketHandle);
    closeSocket(oscReceiver);
#if defined(_WIN32)
    WSACleanup();
#endif
    return 1;
  }

  std::cout << "[ec2_headless] sent /ec2/hello to " << telemetryEndpoint.label << '\n';
  std::cout << "[ec2_headless] sending /ec2/telemetry/scan every " << config.telemetryIntervalMs << "ms\n";

  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  runMainLoop(oscReceiver, telemetryEndpoint, config);

  closeSocket(telemetryEndpoint.socketHandle);
  closeSocket(oscReceiver);
#if defined(_WIN32)
  WSACleanup();
#endif
  return 0;
}
