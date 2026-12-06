#include "target_preset_manager.h"
#include <algorithm>
#include <cctype>

namespace {

struct KnownSummit {
    const char *grid;
    const char *name;
};

const KnownSummit REGIONAL_SUMMITS[] = {
    {"CM87vu", "DIABLO"},
    {"CM97be", "UMUNHUM"},
    {"CM97bb", "LOMA P"},
    {"CM88no", "ST HELN"},
    {"CM87uv", "TAMALPAIS"},
    {"DM04ms", "FRAZIER"},
    {"DM13dr", "SADDLEBK"}
};

#pragma pack(push, 1)
struct LegacyTargetPreset {
    char     grid[7];
    char     label[MAX_TARGET_LABEL_LEN];
    uint16_t useCount;
    uint32_t lastUsedTime;
};
#pragma pack(pop)

} // namespace

TargetPresetManager::TargetPresetManager()
    : maxTargets_(DEFAULT_MAX_TARGET_PRESETS),
      cfgStore_(TARGET_CFG_NAMESPACE),
      listStore_(TARGET_LOG_NAMESPACE, TARGET_LOG_KEY_COUNT, 't') {}

void TargetPresetManager::begin() {
    loadFromNvs();
}

size_t TargetPresetManager::clampMaxTargets(size_t val) {
    if (val < MIN_TARGET_PRESETS) return MIN_TARGET_PRESETS;
    if (val > ABS_MAX_TARGET_PRESETS) return ABS_MAX_TARGET_PRESETS;
    return val;
}

bool TargetPresetManager::isValidGrid(const char *grid) {
    if (!grid) return false;
    size_t len = std::strlen(grid);
    if (len < 6 || len >= MAX_TARGET_GRID_LEN || (len % 2 != 0)) {
        return false;
    }

    size_t pairs = len / 2;
    for (size_t p = 0; p < pairs; ++p) {
        unsigned char c0 = static_cast<unsigned char>(grid[p * 2]);
        unsigned char c1 = static_cast<unsigned char>(grid[p * 2 + 1]);
        if (p == 0) {
            char f0 = static_cast<char>(std::toupper(c0));
            char f1 = static_cast<char>(std::toupper(c1));
            if (f0 < 'A' || f0 > 'R' || f1 < 'A' || f1 > 'R') return false;
        } else if (p % 2 == 1) {
            if (c0 < '0' || c0 > '9' || c1 < '0' || c1 > '9') return false;
        } else {
            char s0 = static_cast<char>(std::toupper(c0));
            char s1 = static_cast<char>(std::toupper(c1));
            if (s0 < 'A' || s0 > 'X' || s1 < 'A' || s1 > 'X') return false;
        }
    }
    return true;
}

bool TargetPresetManager::isValidGrid6(const char *grid) {
    return grid && std::strlen(grid) == 6 && isValidGrid(grid);
}

bool TargetPresetManager::normalizeGrid(const char *in, char *out, size_t outSize) {
    if (!out || !isValidGrid(in)) {
        return false;
    }
    size_t len = std::strlen(in);
    if (outSize <= len) {
        return false;
    }
    for (size_t p = 0; p < len / 2; ++p) {
        unsigned char c0 = static_cast<unsigned char>(in[p * 2]);
        unsigned char c1 = static_cast<unsigned char>(in[p * 2 + 1]);
        if (p == 0) {
            out[0] = static_cast<char>(std::toupper(c0));
            out[1] = static_cast<char>(std::toupper(c1));
        } else if (p % 2 == 1) {
            out[p * 2] = static_cast<char>(c0);
            out[p * 2 + 1] = static_cast<char>(c1);
        } else {
            out[p * 2] = static_cast<char>(std::tolower(c0));
            out[p * 2 + 1] = static_cast<char>(std::tolower(c1));
        }
    }
    out[len] = '\0';
    return true;
}

const char* TargetPresetManager::lookupRegionalSummit(const char *grid) {
    char norm[MAX_TARGET_GRID_LEN];
    if (!normalizeGrid(grid, norm, sizeof(norm))) {
        return nullptr;
    }
    for (size_t i = 0; i < sizeof(REGIONAL_SUMMITS) / sizeof(REGIONAL_SUMMITS[0]); ++i) {
        if (std::strcmp(norm, REGIONAL_SUMMITS[i].grid) == 0) {
            return REGIONAL_SUMMITS[i].name;
        }
    }
    return nullptr;
}

int TargetPresetManager::findIndexByGrid(const char *grid) const {
    char norm[MAX_TARGET_GRID_LEN];
    if (!normalizeGrid(grid, norm, sizeof(norm))) {
        return -1;
    }
    for (size_t i = 0; i < presets_.size(); ++i) {
        if (std::strcmp(presets_[i].grid, norm) == 0) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

const TargetPreset* TargetPresetManager::findByGrid(const char *grid) const {
    int idx = findIndexByGrid(grid);
    if (idx < 0) return nullptr;
    return &presets_[static_cast<size_t>(idx)];
}

const TargetPreset* TargetPresetManager::getPreset(size_t index) const {
    if (index >= presets_.size()) return nullptr;
    return &presets_[index];
}

int TargetPresetManager::findGuiIndexByAddedIndex(size_t addedIndex) const {
    if (addedIndex >= presets_.size()) return -1;
    for (size_t i = 0; i < nvsSlots_.size() && i < presets_.size(); ++i) {
        if (nvsSlots_[i] == addedIndex) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

int TargetPresetManager::findAddedIndexByGrid(const char *grid) const {
    int guiIdx = findIndexByGrid(grid);
    if (guiIdx < 0 || static_cast<size_t>(guiIdx) >= nvsSlots_.size()) {
        return -1;
    }
    return static_cast<int>(nvsSlots_[static_cast<size_t>(guiIdx)]);
}

const TargetPreset* TargetPresetManager::getPresetByAddedOrder(size_t addedIndex) const {
    int guiIdx = findGuiIndexByAddedIndex(addedIndex);
    if (guiIdx < 0) return nullptr;
    return &presets_[static_cast<size_t>(guiIdx)];
}

void TargetPresetManager::sortPresets() {
    if (presets_.size() <= 1) return;
    if (nvsSlots_.size() != presets_.size()) {
        nvsSlots_.resize(presets_.size());
        for (size_t i = 0; i < presets_.size(); ++i) {
            nvsSlots_[i] = i;
        }
    }

    std::vector<size_t> order(presets_.size());
    for (size_t i = 0; i < order.size(); ++i) {
        order[i] = i;
    }
    std::stable_sort(order.begin(), order.end(),
        [this](size_t ia, size_t ib) {
            const TargetPreset &a = presets_[ia];
            const TargetPreset &b = presets_[ib];
            if (a.useCount != b.useCount) {
                return a.useCount > b.useCount;
            }
            return a.lastUsedTime > b.lastUsedTime;
        });

    std::vector<TargetPreset> sortedPresets;
    std::vector<size_t> sortedSlots;
    sortedPresets.reserve(presets_.size());
    sortedSlots.reserve(nvsSlots_.size());
    for (size_t idx : order) {
        sortedPresets.push_back(presets_[idx]);
        sortedSlots.push_back(nvsSlots_[idx]);
    }
    presets_.swap(sortedPresets);
    nvsSlots_.swap(sortedSlots);
}

bool TargetPresetManager::addOrUpdatePreset(const char *grid, const char *label, uint32_t nowSec) {
    char norm[MAX_TARGET_GRID_LEN];
    if (!normalizeGrid(grid, norm, sizeof(norm))) {
        return false;
    }

    if (maxTargets_ == 0) {
        maxTargets_ = DEFAULT_MAX_TARGET_PRESETS;
    }

    int existingIdx = findIndexByGrid(norm);
    if (existingIdx >= 0) {
        size_t idx = static_cast<size_t>(existingIdx);
        TargetPreset updated = presets_[idx];
        if (nowSec > 0) {
            updated.lastUsedTime = nowSec;
        }
        if (label && label[0] != '\0') {
            updated.setLabel(label);
        }
        if (idx < nvsSlots_.size() && !listStore_.putSlot(nvsSlots_[idx], updated)) {
            return false;
        }
        presets_[idx] = updated;
        sortPresets();
        return true;
    }

    const char *effectiveLabel = "";
    if (label && label[0] != '\0') {
        effectiveLabel = label;
    } else {
        const char *summit = lookupRegionalSummit(norm);
        if (summit) {
            effectiveLabel = summit;
        }
    }

    TargetPreset preset(norm, effectiveLabel, 0, nowSec);

    if (presets_.size() < maxTargets_) {
        size_t newSlot = presets_.size();
        if (!listStore_.putSlotAndCount(newSlot, preset, newSlot + 1)) {
            return false;
        }
        presets_.push_back(preset);
        nvsSlots_.push_back(newSlot);
        sortPresets();
        return true;
    }

    // Evict least-used / oldest entry (at the back of the sorted vector)
    bool needsTruncateSave = (presets_.size() > maxTargets_);
    while (presets_.size() > maxTargets_) {
        presets_.pop_back();
        if (!nvsSlots_.empty()) nvsSlots_.pop_back();
    }

    if (needsTruncateSave) {
        presets_.pop_back();
        if (!nvsSlots_.empty()) nvsSlots_.pop_back();
        size_t nextSlot = presets_.size();
        for (size_t s : nvsSlots_) {
            if (s >= nextSlot) nextSlot = s + 1;
        }
        presets_.push_back(preset);
        nvsSlots_.push_back(nextSlot);
        sortPresets();
        saveToNvs();
        return true;
    }

    size_t evictedSlot = nvsSlots_.empty() ? (presets_.size() - 1) : nvsSlots_.back();
    size_t lastSlot = presets_.size() - 1;
    presets_.pop_back();
    if (!nvsSlots_.empty()) nvsSlots_.pop_back();

    // Shift surviving presets after evictedSlot down by 1 in NVS to preserve order added
    for (size_t s = evictedSlot + 1; s <= lastSlot; ++s) {
        for (size_t i = 0; i < nvsSlots_.size(); ++i) {
            if (nvsSlots_[i] == s) {
                listStore_.putSlot(s - 1, presets_[i]);
                nvsSlots_[i] = s - 1;
                break;
            }
        }
    }
    if (!listStore_.putSlot(lastSlot, preset)) {
        return false;
    }
    presets_.push_back(preset);
    nvsSlots_.push_back(lastSlot);
    sortPresets();
    return true;
}

bool TargetPresetManager::recordUse(size_t index, uint32_t nowSec) {
    if (index >= presets_.size()) {
        return false;
    }
    TargetPreset updated = presets_[index];
    if (updated.useCount < UINT16_MAX) {
        updated.useCount++;
    }
    if (nowSec > 0) {
        updated.lastUsedTime = nowSec;
    }
    if (index < nvsSlots_.size()) {
        listStore_.putSlot(nvsSlots_[index], updated);
    }
    presets_[index] = updated;
    sortPresets();
    return true;
}

bool TargetPresetManager::recordUseByAddedOrder(size_t addedIndex, uint32_t nowSec) {
    int guiIdx = findGuiIndexByAddedIndex(addedIndex);
    if (guiIdx < 0) return false;
    return recordUse(static_cast<size_t>(guiIdx), nowSec);
}

bool TargetPresetManager::removePreset(size_t index) {
    if (index >= presets_.size()) {
        return false;
    }
    size_t freedSlot = (index < nvsSlots_.size()) ? nvsSlots_[index] : index;
    size_t lastSlot = presets_.size() - 1;

    // Shift presets after freedSlot down by 1 in NVS to preserve static order added
    for (size_t s = freedSlot + 1; s <= lastSlot; ++s) {
        for (size_t i = 0; i < nvsSlots_.size(); ++i) {
            if (i != index && nvsSlots_[i] == s) {
                listStore_.putSlot(s - 1, presets_[i]);
                nvsSlots_[i] = s - 1;
                break;
            }
        }
    }
    listStore_.removeSlotAndCount(lastSlot, lastSlot);

    presets_.erase(presets_.begin() + static_cast<std::ptrdiff_t>(index));
    if (index < nvsSlots_.size()) {
        nvsSlots_.erase(nvsSlots_.begin() + static_cast<std::ptrdiff_t>(index));
    }
    return true;
}

bool TargetPresetManager::removePresetByAddedOrder(size_t addedIndex) {
    int guiIdx = findGuiIndexByAddedIndex(addedIndex);
    if (guiIdx < 0) return false;
    return removePreset(static_cast<size_t>(guiIdx));
}

bool TargetPresetManager::removePresetByGrid(const char *grid) {
    int idx = findIndexByGrid(grid);
    if (idx < 0) {
        return false;
    }
    return removePreset(static_cast<size_t>(idx));
}

void TargetPresetManager::resetCounts() {
    if (presets_.empty()) {
        return;
    }
    if (nvsSlots_.size() == presets_.size()) {
        std::vector<size_t> order(presets_.size());
        for (size_t i = 0; i < order.size(); ++i) {
            order[i] = i;
        }
        std::stable_sort(order.begin(), order.end(),
            [this](size_t a, size_t b) { return nvsSlots_[a] < nvsSlots_[b]; });

        std::vector<TargetPreset> orderedPresets;
        orderedPresets.reserve(presets_.size());
        for (size_t slot = 0; slot < order.size(); ++slot) {
            orderedPresets.push_back(presets_[order[slot]]);
            nvsSlots_[slot] = slot;
        }
        presets_.swap(orderedPresets);
    } else {
        nvsSlots_.resize(presets_.size());
        for (size_t i = 0; i < presets_.size(); ++i) {
            nvsSlots_[i] = i;
        }
    }
    for (auto &preset : presets_) {
        preset.useCount = 0;
        preset.lastUsedTime = 0;
    }
    listStore_.save(presets_);
}

void TargetPresetManager::clearAll() {
    presets_.clear();
    nvsSlots_.clear();
    listStore_.clear();
}

void TargetPresetManager::setMaxTargets(size_t maxTargets, bool persist) {
    maxTargets_ = clampMaxTargets(maxTargets);

    bool truncated = false;
    if (presets_.size() > maxTargets_) {
        presets_.resize(maxTargets_);
        truncated = true;
    }

    if (persist) {
        cfgStore_.putUShort(TARGET_CFG_KEY_MAX_TARGETS, static_cast<uint16_t>(maxTargets_));
    }

    if (truncated) {
        saveToNvs();
    }
}

void TargetPresetManager::loadFromNvs() {
    uint16_t storedMax = cfgStore_.getUShort(TARGET_CFG_KEY_MAX_TARGETS, DEFAULT_MAX_TARGET_PRESETS);
    maxTargets_ = clampMaxTargets(storedMax);

    uint16_t rawCount = static_cast<uint16_t>(listStore_.getCount());
    size_t count = (rawCount > maxTargets_) ? maxTargets_ : rawCount;

    presets_.clear();
    presets_.reserve(count);
    bool needsSave = false;
    for (size_t i = 0; i < count; ++i) {
        uint8_t rawBuf[sizeof(TargetPreset)];
        size_t bytesRead = 0;
        if (!listStore_.getRawSlot(i, rawBuf, sizeof(rawBuf), bytesRead)) {
            break;
        }
        TargetPreset p;
        if (bytesRead == sizeof(TargetPreset)) {
            std::memcpy(&p, rawBuf, sizeof(TargetPreset));
        } else if (bytesRead == sizeof(LegacyTargetPreset)) {
            LegacyTargetPreset legacy;
            std::memcpy(&legacy, rawBuf, sizeof(LegacyTargetPreset));
            legacy.grid[sizeof(legacy.grid) - 1] = '\0';
            legacy.label[sizeof(legacy.label) - 1] = '\0';
            p = TargetPreset(legacy.grid, legacy.label, legacy.useCount, legacy.lastUsedTime);
            needsSave = true;
        } else {
            break;
        }
        p.grid[sizeof(p.grid) - 1] = '\0';
        p.label[sizeof(p.label) - 1] = '\0';
        char norm[MAX_TARGET_GRID_LEN];
        if (!normalizeGrid(p.grid, norm, sizeof(norm))) {
            needsSave = true;
            continue;
        }
        p.setGrid(norm);
        presets_.push_back(p);
    }

    nvsSlots_.resize(presets_.size());
    for (size_t i = 0; i < presets_.size(); ++i) {
        nvsSlots_[i] = i;
    }
    sortPresets();
    if (needsSave) {
        saveToNvs();
    }
}

void TargetPresetManager::saveToNvs() {
    if (nvsSlots_.size() != presets_.size()) {
        nvsSlots_.resize(presets_.size());
        for (size_t i = 0; i < presets_.size(); ++i) {
            nvsSlots_[i] = i;
        }
        listStore_.save(presets_);
        return;
    }

    // Persist in static order added (ascending nvsSlots_) and re-pack slot indices 0..N-1
    std::vector<size_t> order(presets_.size());
    for (size_t i = 0; i < order.size(); ++i) {
        order[i] = i;
    }
    std::stable_sort(order.begin(), order.end(),
        [this](size_t a, size_t b) { return nvsSlots_[a] < nvsSlots_[b]; });

    std::vector<TargetPreset> orderedPresets;
    orderedPresets.reserve(presets_.size());
    for (size_t slot = 0; slot < order.size(); ++slot) {
        size_t guiIdx = order[slot];
        orderedPresets.push_back(presets_[guiIdx]);
        nvsSlots_[guiIdx] = slot;
    }
    listStore_.save(orderedPresets);
}

#if !defined(ARDUINO)
void TargetPresetManager::resetHostStorage() {
    NvsConfig::resetHostStorage(TARGET_CFG_NAMESPACE);
    NvsListStore<TargetPreset>::resetHostStorage(TARGET_LOG_NAMESPACE);
}

size_t TargetPresetManager::getHostStorageCount() const {
    return listStore_.getHostCount();
}

size_t TargetPresetManager::getHostStorageMaxTargets() const {
    return cfgStore_.getUShort(TARGET_CFG_KEY_MAX_TARGETS, DEFAULT_MAX_TARGET_PRESETS);
}
#endif
