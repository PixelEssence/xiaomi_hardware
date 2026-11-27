/*
 * Copyright (c) 2020, The Linux Foundation. All rights reserved.
 * Copyright (C) 2022-2023 The LineageOS Project
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above
 *       copyright notice, this list of conditions and the following
 *       disclaimer in the documentation and/or other materials provided
 *       with the distribution.
 *     * Neither the name of The Linux Foundation nor the names of its
 *       contributors may be used to endorse or promote products derived
 *       from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED "AS IS" AND ANY EXPRESS OR IMPLIED
 * WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NON-INFRINGEMENT
 * ARE DISCLAIMED.  IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS
 * BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR
 * BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE
 * OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN
 * IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 * Changes from Qualcomm Innovation Center are provided under the following license:
 * Copyright (c) 2022-2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#define LOG_TAG "libqtivibratoreffect.xiaomi"

#include <aidl/android/hardware/vibrator/Effect.h>
#include <android-base/logging.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <mutex>
#include <string>
#include <system_error>

#include "effect.h"

using aidl::android::hardware::vibrator::Effect;

namespace {

const uint32_t kDefaultPlayRateHz = 24000;
const uint16_t kPrimitiveMask = (1 << 15);
// Primitive streams are encoded as kPrimitiveMask | CompositePrimitive. Only
// IDs below this bound are primitives; a vendor effect that happens to set bit
// 15 must still be looked up as effect_<id>.bin.
constexpr uint32_t kPrimitiveCount = 9;

// All caches below are guarded by sEffectMutex. Returned effect_stream
// pointers refer to node-based containers, so they stay valid across rehashes.
std::recursive_mutex sEffectMutex;
std::unordered_map<uint32_t, effect_stream> sEffectStreams;
std::unordered_map<uint32_t, effect_stream> sExactStreams;
std::unordered_map<uint32_t, std::vector<int8_t>> sEffectFifoData;
std::unordered_map<uint32_t, std::vector<int8_t>> sExactFifoData;
// Avoid retrying the same missing vendor waveform on every perform() call.
std::unordered_set<uint32_t> sMissingStreams;

// Caller must hold sEffectMutex; all waveform caches are guarded by it.
std::unique_ptr<effect_stream> readEffectStreamFromFile(uint32_t uniqueEffectId) {
    const uint32_t primitive = uniqueEffectId & kPrimitiveMask;
    const bool isPrimitive = primitive != 0 &&
            (uniqueEffectId & ~kPrimitiveMask) < kPrimitiveCount;
    const uint32_t effectId = isPrimitive ? (uniqueEffectId & ~kPrimitiveMask) : uniqueEffectId;
    // A previous lookup (exact or not) may already have read this file. Reuse
    // the bytes instead of rescanning both directories and reading it again.
    if (auto it = sExactFifoData.find(uniqueEffectId); it != sExactFifoData.end()) {
        return std::make_unique<effect_stream>(effectId, it->second.size(), kDefaultPlayRateHz,
                                               it->second.data());
    }
    const std::string name =
            (isPrimitive ? "primitive_effect_" : "effect_") + std::to_string(effectId) + ".bin";
    // Vendor effects normally live on /vendor, but /odm is the natural place
    // for device-specific RichTap waveforms (the OPlus HAL reads them there).
    constexpr const char* kDirectories[] = {"/vendor/etc/vibrator", "/odm/etc/vibrator"};
    std::filesystem::path filePath;
    std::ifstream data;
    std::error_code error;
    for (const char* directory : kDirectories) {
        filePath = std::filesystem::path(directory) / name;
        // Refuse directories, FIFOs and devices. Opening a FIFO could block the
        // HAL forever, and a non-regular file is never a valid waveform.
        if (!std::filesystem::is_regular_file(filePath, error) || error) {
            error.clear();
            continue;
        }
        data.clear();
        data.open(filePath.c_str(), std::ios::in | std::ios::binary);
        if (data.is_open()) break;
    }
    if (!data.is_open()) {
        // Packaged waveforms are optional: the HAL falls back to RAM effects.
        LOG(VERBOSE) << "No " << name << " under /vendor/etc/vibrator or "
                     << "/odm/etc/vibrator for effect " << uniqueEffectId;
        return nullptr;
    }

    LOG(VERBOSE) << "Reading fifo data for effect " << uniqueEffectId << " from " << filePath;

    // Bound the allocation, reject a single stray byte, and require the whole
    // file to be read so a truncated or concurrently replaced file is ignored.
    const auto fileSize = std::filesystem::file_size(filePath, error);
    if (error || fileSize < 2 || fileSize > 240000) return nullptr;
    const auto streamSize = static_cast<std::streamsize>(fileSize);
    std::vector<int8_t> fifoData(static_cast<size_t>(fileSize));
    if (!data.read(reinterpret_cast<char*>(fifoData.data()), streamSize) ||
        data.gcount() != streamSize)
        return nullptr;

    auto result = sExactFifoData.try_emplace(uniqueEffectId, std::move(fifoData));

    return std::make_unique<effect_stream>(effectId, result.first->second.size(), kDefaultPlayRateHz,
                                           result.first->second.data());
}

std::unique_ptr<effect_stream> duplicateEffect(const effect_stream* effectStream,
                                               uint32_t newEffectId) {
    if (!effectStream || !effectStream->data || effectStream->length == 0 ||
        effectStream->length > 60000)
        return nullptr;
    const std::uint32_t newEffectLength = effectStream->length * 4;
    std::vector<int8_t> fifoData(newEffectLength);

    std::copy(effectStream->data, effectStream->data + effectStream->length, fifoData.begin());
    std::copy(effectStream->data, effectStream->data + effectStream->length,
              fifoData.begin() + newEffectLength - effectStream->length);

    auto result = sEffectFifoData.try_emplace(newEffectId, std::move(fifoData));

    return std::make_unique<effect_stream>(newEffectId, result.first->second.size(),
                                           kDefaultPlayRateHz, result.first->second.data());
}

}  // namespace

// Exact lookup is used for capability discovery. Never turn a missing primitive
// into CLICK while claiming that the requested primitive exists.
const struct effect_stream* get_effect_stream_exact(uint32_t effectId) {
    std::lock_guard lock(sEffectMutex);
    auto it = sExactStreams.find(effectId);
    if (it != sExactStreams.end()) return &it->second;
    if (sMissingStreams.count(effectId)) return nullptr;
    auto stream = readEffectStreamFromFile(effectId);
    if (!stream) {
        sMissingStreams.insert(effectId);
        return nullptr;
    }
    return &sExactStreams.emplace(effectId, *stream).first->second;
}

const struct effect_stream* get_effect_stream(uint32_t effectId) {
    std::lock_guard lock(sEffectMutex);
    auto it = sEffectStreams.find(effectId);
    if (it != sEffectStreams.end()) return &it->second;
    // Remember misses so compose() does not rescan the filesystem for a
    // primitive this device does not package on every call.
    if (!sMissingStreams.count(effectId)) {
        std::unique_ptr<effect_stream> newEffectStream = readEffectStreamFromFile(effectId);
        if (newEffectStream) {
            auto result = sEffectStreams.emplace(effectId, *newEffectStream);
            return &result.first->second;
        }
        sMissingStreams.insert(effectId);
    }
    if (effectId == (uint32_t)Effect::DOUBLE_CLICK) {
        LOG(VERBOSE) << "Could not get double click effect, duplicating click effect";
        auto newEffectStream = duplicateEffect(get_effect_stream((uint32_t)Effect::CLICK),
                                               (uint32_t)Effect::DOUBLE_CLICK);
        if (newEffectStream) {
            auto result = sEffectStreams.emplace(effectId, *newEffectStream);
            return &result.first->second;
        }
    } else if (effectId != (uint32_t)Effect::CLICK) {
        LOG(VERBOSE) << "Could not get effect " << effectId << ", falling back to click effect";
        return get_effect_stream((uint32_t)Effect::CLICK);
    }
    return nullptr;
}
