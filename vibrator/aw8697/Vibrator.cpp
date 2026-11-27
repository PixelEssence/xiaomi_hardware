// SPDX-License-Identifier: Apache-2.0
#include "Vibrator.h"
#include "PrimitiveSynth.h"
#include <dirent.h>
#include <fcntl.h>
#include <linux/input.h>
#include <log/log.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

namespace aidl::android::hardware::vibrator {
namespace {
struct EffectMapping {
    Effect effect;
    int ramId;
    float base;  // strength at Android's default MEDIUM intensity
};
// Waveforms are chosen by output, not sample energy: the LRA is narrow band,
// so RAM 5 (mostly ~325 Hz, HyperOS key-down) reaches only ~0.3 of RAM 0
// (~170 Hz). CLICK and HEAVY_CLICK use RAM 0 at full strength. THUD uses RAM 1,
// two pulses ~9 ms apart that land as one heavy knock; on the phone it measured
// close to RAM 0 and above RAM 3/6. DOUBLE_CLICK prefers packaged effect_1.bin
// (HyperOS feedbackNegativeLight).
constexpr std::array<EffectMapping, 7> kEffects{{
        {Effect::CLICK, 0, 1},
        {Effect::DOUBLE_CLICK, 0, 1},
        {Effect::TICK, 2, 0.8f},
        {Effect::THUD, 1, 1},
        {Effect::POP, 4, 1},
        {Effect::HEAVY_CLICK, 0, 1},
        {Effect::TEXTURE_TICK, 5, 1},
}};
// Android's intensity setting scales the per-effect base. MEDIUM must stay
// below STRONG or the "high" intensity setting has no audible effect.
constexpr float kLightFactor = 0.6f;
constexpr float kMediumFactor = 0.8f;
constexpr float kStrongFactor = 1.6f;
// Launcher and SystemUI taps arrive as PRIMITIVE_CLICK at scale 0.70 (keyboard
// 0.62). HyperOS plays taps at full strength, so 0.70 maps to 1.0; smaller
// scales such as slider ticks keep their proportions.
constexpr float kCompositionGain = 1 / 0.7f;
// AAC/RichTap prebaked IDs used by the OPlus HAL. Apps built against the
// RichTap SDK can request these through VibrationEffect.createPrebaked(); map
// them onto the closest native effect instead of rejecting the request.
constexpr std::array<Effect, 7> kVendorEffects{{
        static_cast<Effect>(0x1001),
        static_cast<Effect>(0x3001),
        static_cast<Effect>(0x3002),
        static_cast<Effect>(0x3004),
        static_cast<Effect>(0x3009),
        static_cast<Effect>(0x300a),
        static_cast<Effect>(0x300b),
}};
Effect normalizeVendorEffect(Effect effect) {
    switch (static_cast<int32_t>(effect)) {
        case 0x1001: return Effect::DOUBLE_CLICK;
        case 0x3001: return Effect::THUD;
        case 0x3002: return Effect::HEAVY_CLICK;
        case 0x3004: return Effect::POP;
        case 0x3009: return Effect::CLICK;
        case 0x300a: return Effect::TICK;
        case 0x300b: return Effect::TEXTURE_TICK;
        default: return effect;
    }
}
// Map an Android strength onto a per-effect base. Returns 0 for an invalid
// strength so callers can reject it before touching the hardware.
float strengthScale(EffectStrength strength, float base) {
    switch (strength) {
        case EffectStrength::LIGHT:
            return base * kLightFactor;
        case EffectStrength::MEDIUM:
            return base * kMediumFactor;
        case EffectStrength::STRONG:
            return std::min(1.0f, base * kStrongFactor);
        default:
            return 0;
    }
}
// The stock driver maps 0..0x3fff to gain 30, then (value-0x3fff)/128,
// with 0x7fff selecting gain 128. Invert that encoding rather than passing
// a linear Android amplitude, which collapses all values <= 0.5 to gain 30.
int encodeAmplitude(float amplitude) {
    int gain = std::clamp(static_cast<int>(std::lround(amplitude * 128)), 30, 128);
    return gain == 128 ? 32767 : 16383 + gain * 128;
}
ndk::ScopedAStatus unsupported() {
    return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
}
ndk::ScopedAStatus invalid() {
    return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
}
ndk::ScopedAStatus failed() {
    return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_STATE);
}
}  // namespace
Vibrator::Vibrator() {
    DIR* dir = opendir("/dev/input");
    if (!dir) return;
    while (auto* ent = readdir(dir)) {
        if (strncmp(ent->d_name, "event", 5)) continue;
        std::string path = std::string("/dev/input/") + ent->d_name;
        int fd = open(path.c_str(), O_RDWR | O_CLOEXEC);
        if (fd < 0) continue;
        char name[80]{};
        if (ioctl(fd, EVIOCGNAME(sizeof(name)), name) >= 0 && !strcmp(name, "aw8697_haptic")) {
            mFd = fd;
            break;
        }
        close(fd);
    }
    closedir(dir);
    if (mFd < 0) return;
    // The kernel publishes a positive period only after RAM programming has
    // completed. Do not register a working vibrator when firmware or its
    // metadata is unavailable. The direct-gain extension remains optional.
    bool ramReady = false;
    for (int attempt = 0; attempt < 100; ++attempt) {
        int metadataFd = open("/sys/devices/platform/soc/a8c000.i2c/i2c-2/2-005a/custom_wave",
                              O_RDONLY | O_CLOEXEC);
        if (metadataFd >= 0) {
            char info[256]{};
            const ssize_t n = TEMP_FAILURE_RETRY(read(metadataFd, info, sizeof(info) - 1));
            close(metadataFd);
            unsigned int period = 0;
            const char* field = n > 0 ? strstr(info, "period_size=") : nullptr;
            if (field && sscanf(field, "period_size=%u;", &period) == 1 && period > 0) {
                mDirectRamGain = strstr(info, "ram_gain_abi=1;") != nullptr;
                unsigned int maximum = 0;
                const char* maxField = strstr(info, "max_size=");
                if (strstr(info, "abi_version=2;") && strstr(info, "playback_active=") &&
                    strstr(info, "custom_wave_id=193;") && maxField &&
                    sscanf(maxField, "max_size=%u;", &maximum) == 1 &&
                    maximum >= 4096 && period > 1 && period <= 2048) {
                    mWavePeriod = period;
                }
                ramReady = true;
                break;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!ramReady) {
        ALOGE("AW8697 RAM firmware readiness could not be confirmed");
        close(mFd);
        mFd = -1;
        return;
    }
    // Query the legacy three-short ABI without starting the motor.
    for (int id = 0; id < kRamEffectCount; ++id) {
        if (!upload(id, 0, 1, &mDurations[id]) || mDurations[id] <= 0 || mDurations[id] > 1000 ||
            !stopLocked()) {
            close(mFd);
            mFd = -1;
            return;
        }
    }
    mGainFd = open("/sys/devices/platform/soc/a8c000.i2c/i2c-2/2-005a/gain", O_WRONLY | O_CLOEXEC);
    // Read the cached boot measurement; reading "f0" starts calibration and
    // would interrupt playback. The stock ABI reports tenths of a hertz.
    if (FILE* f = fopen("/sys/devices/platform/soc/a8c000.i2c/i2c-2/2-005a/f0_value", "re")) {
        unsigned int tenths = 0;
        if (fscanf(f, "%u", &tenths) == 1 && tenths >= 1000 && tenths <= 3000)
            mResonantFrequency = tenths / 10.0f;
        fclose(f);
    }
    if (mWavePeriod) {
        mWaveFd = open("/sys/devices/platform/soc/a8c000.i2c/i2c-2/2-005a/custom_wave",
                       O_WRONLY | O_CLOEXEC);
        mWaveStatusFd = open("/sys/devices/platform/soc/a8c000.i2c/i2c-2/2-005a/custom_wave",
                             O_RDONLY | O_CLOEXEC);
        if (mWaveFd >= 0 && mWaveStatusFd >= 0) {
            for (size_t i = 0; i < mEffectStreams.size(); ++i) {
                const auto* stream = get_effect_stream_exact(static_cast<uint32_t>(kEffects[i].effect));
                if (streamDuration(stream)) mEffectStreams[i] = stream;
            }
            // Stock slices play undamped: their ~20-30 ms ring-down is most of
            // what a tap feels like, and clipping it read as no feedback.
            for (size_t i = 1; i < mPrimitiveStreams.size(); ++i) {
                const auto* stream = get_effect_stream_exact((1u << 15) | i);
                if (streamDuration(stream)) mPrimitiveStreams[i] = stream;
            }
            // Packaged files take priority over synthesized envelopes.
            using alioth::haptics::Shape;
            constexpr std::pair<CompositePrimitive, Shape> kSynth[] = {
                    {CompositePrimitive::SPIN, Shape::kSpin},
                    {CompositePrimitive::QUICK_RISE, Shape::kQuickRise},
                    {CompositePrimitive::SLOW_RISE, Shape::kSlowRise},
                    {CompositePrimitive::QUICK_FALL, Shape::kQuickFall},
            };
            for (const auto& [primitive, shape] : kSynth) {
                const auto index = static_cast<size_t>(primitive);
                if (mPrimitiveStreams[index]) continue;
                auto& samples = mOwnedSamples[index];
                samples = alioth::haptics::synthesize(shape, mResonantFrequency);
                mOwnedStreams[index] = std::make_unique<effect_stream>(
                        (1u << 15) | index, samples.size(), 24000, samples.data());
                if (streamDuration(mOwnedStreams[index].get()))
                    mPrimitiveStreams[index] = mOwnedStreams[index].get();
            }
        }
    }
    buildSupportedEffects();
    mWorker = std::thread(&Vibrator::run, this);
}
Vibrator::~Vibrator() {
    {
        std::lock_guard lock(mMutex);
        mExit = true;
        ++mGeneration;
        mCv.notify_all();
    }
    if (mWorker.joinable()) mWorker.join();
    if (mFd >= 0) {
        stopLocked();
        close(mFd);
    }
    if (mGainFd >= 0) close(mGainFd);
    if (mWaveFd >= 0) close(mWaveFd);
    if (mWaveStatusFd >= 0) close(mWaveStatusFd);
}
// Bound finite streams to ten seconds. Refills never exceed available ring space.
int Vibrator::streamDuration(const effect_stream* stream) const {
    // Packaged and synthesized streams are playable only through the custom
    // wave ABI; do not advertise them when either sysfs handle is unavailable.
    if (!mWavePeriod || mWaveFd < 0 || mWaveStatusFd < 0 || !stream || !stream->data ||
        stream->play_rate_hz != 24000 || stream->length == 0 || stream->length > 240000)
        return 0;
    // One trailing zero is added only to signal EOF for period-aligned payloads.
    const unsigned int length = stream->length + (stream->length % mWavePeriod == 0);
    return (length + 23) / 24; // Nominal duration; completion follows hardware state.
}
int Vibrator::waveActive() {
    char info[256]{};
    if (lseek(mWaveStatusFd, 0, SEEK_SET) < 0) return -1;
    if (TEMP_FAILURE_RETRY(read(mWaveStatusFd, info, sizeof(info) - 1)) <= 0) return -1;
    const char* field = strstr(info, "playback_active=");
    int active = -1;
    if (field) sscanf(field, "playback_active=%d;", &active);
    return active;
}
bool Vibrator::writeWave(const effect_stream& stream, float scale, size_t* offset) {
    // This worker is the sole producer. The consumer can only increase free space.
    char info[256]{};
    if (lseek(mWaveStatusFd, 0, SEEK_SET) < 0 ||
        TEMP_FAILURE_RETRY(read(mWaveStatusFd, info, sizeof(info) - 1)) <= 0) return false;
    unsigned int available = 0;
    const char* field = strstr(info, "free_size=");
    if (!field || sscanf(field, "free_size=%u;", &available) != 1) return false;
    const size_t total = stream.length + (stream.length % mWavePeriod == 0);
    if (*offset >= total) return *offset == total;
    // A short or unaligned write signals EOF, so intermediate writes are aligned.
    const size_t chunkLimit = (4095 / mWavePeriod) * mWavePeriod;
    size_t count = std::min(total - *offset, chunkLimit);
    if (count > available) count = (available / mWavePeriod) * mWavePeriod;
    if (!count) return true;
    std::vector<int8_t> samples(count, 0);
    for (size_t i = 0; i < count && *offset + i < stream.length; ++i)
        samples[i] = static_cast<int8_t>(std::lround(stream.data[*offset + i] * scale));
    if (lseek(mWaveFd, 0, SEEK_SET) < 0 ||
        TEMP_FAILURE_RETRY(write(mWaveFd, samples.data(), count)) !=
                static_cast<ssize_t>(count)) return false;
    *offset += count;
    return true;
}
bool Vibrator::setGain(float amplitude) {
    if (mGainFd < 0) return event(FF_GAIN, encodeAmplitude(amplitude));
    // Unlike FF_GAIN, this ABI has no minimum-gain plateau and updates the
    // driver's saved gain, which RAM startup/battery compensation reuses.
    char value[16];
    int count = snprintf(value, sizeof(value), "%d",
                         std::clamp(static_cast<int>(std::lround(amplitude * 128)), 1, 128));
    if (lseek(mGainFd, 0, SEEK_SET) < 0) return false;
    return TEMP_FAILURE_RETRY(write(mGainFd, value, count)) == count;
}
bool Vibrator::event(unsigned short code, int value) {
    input_event e{};
    e.type = EV_FF;
    e.code = code;
    e.value = value;
    return TEMP_FAILURE_RETRY(write(mFd, &e, sizeof(e))) == sizeof(e);
}
bool Vibrator::stopLocked() {
    if (mEffect < 0) return true;
    bool stopped = event(mEffect, 0);
    if (ioctl(mFd, EVIOCRMFF, mEffect) < 0) return false;
    mEffect = -1;
    return stopped;
}
bool Vibrator::upload(int id, int duration, float scale, int* actual) {
    ff_effect e{};
    e.id = -1;
    int16_t data[4] = {static_cast<int16_t>(id), 0, 0, 0};
    const bool directGain = mDirectRamGain && !actual && id >= 0 && id < kRamEffectCount;
    if (directGain)
        data[3] = 0x4700 | std::clamp(static_cast<int>(std::lround(scale * 128)), 0, 128);
    if (id >= 0) {
        e.type = FF_PERIODIC;
        e.u.periodic.waveform = FF_CUSTOM;
        e.u.periodic.magnitude = static_cast<int16_t>(encodeAmplitude(scale));
        // Legacy ABI counts bytes, despite the generic FF API's sample count.
        e.u.periodic.custom_len = (directGain ? 4 : 3) * sizeof(int16_t);
        e.u.periodic.custom_data = data;
    } else {
        e.type = FF_CONSTANT;
        e.u.constant.level = static_cast<int16_t>(encodeAmplitude(scale));
        e.replay.length = duration;
    }
    if (ioctl(mFd, EVIOCSFF, &e) < 0) return false;
    mEffect = e.id;
    if (actual) *actual = id >= 0 ? data[1] * 1000 + data[2] : duration;
    return true;
}
ndk::ScopedAStatus Vibrator::start(std::vector<Step> steps, std::shared_ptr<IVibratorCallback> cb) {
    std::unique_lock lock(mMutex);
    if (!ready()) return failed();
    ++mGeneration;
    mPending = false;
    auto previousCallback = std::move(mCallback);
    mCv.notify_all();
    const bool stopped = stopLocked();
    mActiveConstant = false;
    if (stopped) {
        mSteps = std::move(steps);
        mCallback = std::move(cb);
        mPending = true;
        mCv.notify_all();
    }
    // A completion callback reports termination, including cancellation. Never
    // call back while holding the mutex: clients may reenter this service.
    lock.unlock();
    if (previousCallback) previousCallback->onComplete();
    return stopped ? ndk::ScopedAStatus::ok() : failed();
}

void Vibrator::run() {
    std::unique_lock lock(mMutex);
    while (!mExit) {
        mCv.wait(lock, [&] { return mExit || mPending; });
        if (mExit) break;
        auto steps = std::move(mSteps);
        auto generation = mGeneration;
        mPending = false;
        auto wait = [&](int ms) {
            return !mCv.wait_for(lock, std::chrono::milliseconds(ms),
                                 [&] { return mExit || generation != mGeneration; });
        };
        for (auto s : steps) {
            size_t waveOffset = 0;
            if (s.delay > 0 && !wait(s.delay)) {
                break;
            }
            if (s.scale > 0 && s.duration > 0) {
                mActiveConstant = s.effect < 0;
                if (!upload(s.stream ? 193 : s.effect, s.duration, s.stream ? 1 : s.scale, nullptr) ||
                    (s.stream && !writeWave(*s.stream, s.scale, &waveOffset)) ||
                    !setGain(s.effect < 0 ? mAmplitude : 1.0f) || !event(mEffect, 1)) {
                    ALOGE("AW8697 effect playback failed: %s", strerror(errno));
                    stopLocked();
                    break;
                }
            }
            if (s.stream && s.scale > 0) {
                const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(s.duration + 2000);
                const size_t total = s.stream->length +
                        (s.stream->length % mWavePeriod == 0);
                bool failed = false;
                while (std::chrono::steady_clock::now() < deadline) {
                    const int active = waveActive();
                    if (active < 0 || (!active && waveOffset < total)) {
                        failed = true;
                        break;
                    }
                    if (waveOffset == total && !active) break;
                    if (waveOffset < total && !writeWave(*s.stream, s.scale, &waveOffset)) {
                        failed = true;
                        break;
                    }
                    if (!wait(2)) break;
                }
                if (mExit || generation != mGeneration) break;
                failed |= waveOffset < total || waveActive() != 0;
                if (failed) {
                    ALOGE("AW8697 RTP refill, completion or status failure");
                    stopLocked();
                    break;
                }
            } else if (!wait(s.duration)) {
                break;
            }
            if (!stopLocked()) {
                ALOGE("AW8697 stop failed");
                break;
            }
        }
        if (generation == mGeneration) {
            mActiveConstant = false;
            // onComplete has no success result. Notify after an asynchronous
            // failure as well, so Android need not wait for its timeout.
            auto callback = std::move(mCallback);
            if (!mExit && callback) {
                lock.unlock();
                callback->onComplete();
                lock.lock();
            }
        }
    }
}
ndk::ScopedAStatus Vibrator::getCapabilities(int32_t* out) {
    *out = CAP_ON_CALLBACK | CAP_PERFORM_CALLBACK;
    if (mGainFd >= 0) *out |= CAP_AMPLITUDE_CONTROL;
    *out |= CAP_COMPOSE_EFFECTS;
    if (mResonantFrequency > 0) {
        *out |= CAP_GET_RESONANT_FREQUENCY;
        // The envelope model in PrimitiveSynth fits the stock drive-compensation
        // table with a second-order actuator at the shared kActuatorQ.
        *out |= CAP_GET_Q_FACTOR;
    }
    return ndk::ScopedAStatus::ok();
}
ndk::ScopedAStatus Vibrator::off() {
    std::unique_lock lock(mMutex);
    ++mGeneration;
    mPending = false;
    auto callback = std::move(mCallback);
    mCv.notify_all();
    const bool stopped = stopLocked();
    mActiveConstant = false;
    mAmplitude = 1;
    lock.unlock();
    if (callback) callback->onComplete();
    return stopped ? ndk::ScopedAStatus::ok() : failed();
}

ndk::ScopedAStatus Vibrator::on(int32_t ms, const std::shared_ptr<IVibratorCallback>& cb) {
    if (ms <= 0) return invalid();
    // Linux input replay.length is 16-bit; do not truncate long Android requests.
    std::vector<Step> steps;
    while (ms > 0) {
        int duration = std::min(ms, 65535);
        steps.push_back({-1, duration, 1, 0});
        ms -= duration;
    }
    return start(std::move(steps), cb);
}
ndk::ScopedAStatus Vibrator::playStream(const effect_stream* stream, float scale,
                                        const std::shared_ptr<IVibratorCallback>& cb,
                                        int32_t* out) {
    if (!stream || !std::isfinite(scale) || scale <= 0) return unsupported();
    const int duration = streamDuration(stream);
    if (!duration) return unsupported();
    // int8 samples are scaled here; keep the factor in range so a future caller
    // cannot overflow the sample conversion.
    auto status = start({{193, duration, std::min(scale, 1.0f), 0, stream}}, cb);
    if (status.isOk()) *out = duration;
    return status;
}
ndk::ScopedAStatus Vibrator::perform(Effect e, EffectStrength strength,
                                     const std::shared_ptr<IVibratorCallback>& cb, int32_t* out) {
    *out = 0;
    if (strength != EffectStrength::LIGHT && strength != EffectStrength::MEDIUM &&
        strength != EffectStrength::STRONG)
        return unsupported();
    // Values above TEXTURE_TICK are not standard effects. Prefer a waveform
    // installed for that exact ID (/vendor/etc/vibrator/effect_<id>.bin or
    // /odm/etc/vibrator/effect_<id>.bin), then fall back to the closest
    // native effect for the RichTap IDs the OPlus HAL knows about. Unknown
    // IDs are rejected before any hardware access.
    if (static_cast<int32_t>(e) > static_cast<int32_t>(Effect::TEXTURE_TICK)) {
        const auto* stream = get_effect_stream_exact(static_cast<uint32_t>(e));
        if (streamDuration(stream))
            return playStream(stream, strengthScale(strength, 1.0f), cb, out);
        e = normalizeVendorEffect(e);
        if (static_cast<int32_t>(e) > static_cast<int32_t>(Effect::TEXTURE_TICK))
            return unsupported();
    }
    const Effect effect = e;
    const auto mapping =
            std::find_if(kEffects.begin(), kEffects.end(),
                         [effect](const EffectMapping& entry) { return entry.effect == effect; });
    if (mapping == kEffects.end()) {
        // Standard effects outside the tuned table (for example ringtone
        // patterns) can be supplied as /vendor/etc/vibrator/effect_<id>.bin.
        const auto* stream = get_effect_stream_exact(static_cast<uint32_t>(e));
        return playStream(stream, strengthScale(strength, 1.0f), cb, out);
    }
    const int id = mapping->ramId;
    const float scale = strengthScale(strength, mapping->base);
    const auto* stream = mEffectStreams[std::distance(kEffects.begin(), mapping)];
    if (stream) return playStream(stream, scale, cb, out);
    // Alioth packages HyperOS feedbackNegativeLight as effect_1.bin, used above.
    // Without it: stock RAM 1 packs two pulses about 9 ms apart, which reads
    // as one tap, so compose two CLICK waveforms with distinct onsets.
    if (effect == Effect::DOUBLE_CLICK) {
        constexpr int kDoubleClickGapMs = 80;
        auto status = start({{id, mDurations[id], scale, 0},
                             {id, mDurations[id], scale, kDoubleClickGapMs}},
                            cb);
        if (status.isOk()) *out = 2 * mDurations[id] + kDoubleClickGapMs;
        return status;
    }
    auto status = start({{id, mDurations[id], scale, 0}}, cb);
    if (status.isOk()) *out = mDurations[id];
    return status;
}
ndk::ScopedAStatus Vibrator::getSupportedEffects(std::vector<Effect>* out) {
    // Built once in the constructor; copying keeps concurrent callers safe.
    *out = mSupportedEffects;
    return ndk::ScopedAStatus::ok();
}
void Vibrator::buildSupportedEffects() {
    mSupportedEffects.clear();
    // Every tuned effect has a RAM fallback; streams only change the output.
    for (const auto& mapping : kEffects) mSupportedEffects.push_back(mapping.effect);
    // RichTap IDs are playable when they translate to a native effect or have
    // an exact packaged waveform.
    for (const Effect effect : kVendorEffects) {
        if (normalizeVendorEffect(effect) != effect ||
            streamDuration(get_effect_stream_exact(static_cast<uint32_t>(effect))))
            mSupportedEffects.push_back(effect);
    }
    // Standard effects outside the table are advertised only with a waveform.
    for (int32_t id = static_cast<int32_t>(Effect::RINGTONE_1);
         id < static_cast<int32_t>(Effect::TEXTURE_TICK); ++id) {
        if (streamDuration(get_effect_stream_exact(static_cast<uint32_t>(id))))
            mSupportedEffects.push_back(static_cast<Effect>(id));
    }
}
ndk::ScopedAStatus Vibrator::setAmplitude(float amplitude) {
    if (!std::isfinite(amplitude) || amplitude <= 0 || amplitude > 1) return invalid();
    std::lock_guard lock(mMutex);
    if (mGainFd < 0) return unsupported();
    // setAmplitude applies only to on(), including a future on(). Changing
    // sysfs gain during a predefined effect would corrupt its strength.
    if (mActiveConstant && !setGain(amplitude)) return failed();
    mAmplitude = amplitude;
    return ndk::ScopedAStatus::ok();
}
// LOW_TICK uses the stock light tick as a compatibility fallback.
// An exact LOW_TICK file takes precedence; this does not synthesize a new frequency.
namespace {
int primitiveRam(CompositePrimitive primitive) {
    switch (primitive) {
        case CompositePrimitive::CLICK: return 0;
        case CompositePrimitive::LIGHT_TICK:
        case CompositePrimitive::LOW_TICK: return 2;
        case CompositePrimitive::THUD: return 1;
        default: return -1;
    }
}
}
ndk::ScopedAStatus Vibrator::getCompositionDelayMax(int32_t* out) {
    *out = 1000;
    return ndk::ScopedAStatus::ok();
}
ndk::ScopedAStatus Vibrator::getCompositionSizeMax(int32_t* out) {
    *out = 256;
    return ndk::ScopedAStatus::ok();
}
ndk::ScopedAStatus Vibrator::getSupportedPrimitives(std::vector<CompositePrimitive>* out) {
    out->clear();
    out->push_back(CompositePrimitive::NOOP);
    for (size_t i = 1; i < mPrimitiveStreams.size(); ++i) {
        auto primitive = static_cast<CompositePrimitive>(i);
        if (mPrimitiveStreams[i] || primitiveRam(primitive) >= 0) out->push_back(primitive);
    }
    return ndk::ScopedAStatus::ok();
}
ndk::ScopedAStatus Vibrator::getPrimitiveDuration(CompositePrimitive primitive, int32_t* out) {
    *out = 0;
    const int id = static_cast<int>(primitive);
    if (id < 0 || id >= static_cast<int>(mPrimitiveStreams.size())) return unsupported();
    if (primitive == CompositePrimitive::NOOP) return ndk::ScopedAStatus::ok();
    const auto* stream = mPrimitiveStreams[id];
    if (!stream && primitive == CompositePrimitive::LOW_TICK)
        stream = mPrimitiveStreams[static_cast<int>(CompositePrimitive::LIGHT_TICK)];
    if (stream) *out = streamDuration(stream);
    else if (const int ram = primitiveRam(primitive); ram >= 0) *out = mDurations[ram];
    else return unsupported();
    return ndk::ScopedAStatus::ok();
}
ndk::ScopedAStatus Vibrator::compose(const std::vector<CompositeEffect>& composite,
                                     const std::shared_ptr<IVibratorCallback>& callback) {
    if (composite.empty() || composite.size() > 256) return invalid();
    std::vector<Step> steps;
    for (const auto& effect : composite) {
        if (effect.delayMs < 0 || effect.delayMs > 1000 || !std::isfinite(effect.scale) ||
            effect.scale < 0 || effect.scale > 1) return invalid();
        int duration;
        auto status = getPrimitiveDuration(effect.primitive, &duration);
        if (!status.isOk()) return status;
        const auto* stream = mPrimitiveStreams[static_cast<int>(effect.primitive)];
        if (!stream && effect.primitive == CompositePrimitive::LOW_TICK)
            stream = mPrimitiveStreams[static_cast<int>(CompositePrimitive::LIGHT_TICK)];
        steps.push_back({stream ? 193 : primitiveRam(effect.primitive), duration,
                         std::min(1.0f, effect.scale * kCompositionGain), effect.delayMs, stream});
    }
    return start(std::move(steps), callback);
}
ndk::ScopedAStatus Vibrator::setExternalControl(bool) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::getSupportedAlwaysOnEffects(std::vector<Effect>*) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::alwaysOnEnable(int32_t, Effect, EffectStrength) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::alwaysOnDisable(int32_t) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::getResonantFrequency(float* out) {
    if (mResonantFrequency <= 0) return unsupported();
    *out = mResonantFrequency;
    return ndk::ScopedAStatus::ok();
}
ndk::ScopedAStatus Vibrator::getQFactor(float* out) {
    if (mResonantFrequency <= 0) return unsupported();
    // No AW8697/LRA datasheet Q is available; this is fitted to the stock
    // vibratorfeature drive-compensation table and shared with PrimitiveSynth.
    *out = alioth::haptics::kActuatorQ;
    return ndk::ScopedAStatus::ok();
}
ndk::ScopedAStatus Vibrator::getFrequencyResolution(float*) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::getFrequencyMinimum(float*) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::getBandwidthAmplitudeMap(std::vector<float>*) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::getPwlePrimitiveDurationMax(int32_t*) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::getPwleCompositionSizeMax(int32_t*) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::getSupportedBraking(std::vector<Braking>*) {
    return unsupported();
}
ndk::ScopedAStatus Vibrator::composePwle(const std::vector<PrimitivePwle>&,
                                         const std::shared_ptr<IVibratorCallback>&) {
    return unsupported();
}
}  // namespace aidl::android::hardware::vibrator
