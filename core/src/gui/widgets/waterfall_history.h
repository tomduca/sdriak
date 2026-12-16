#pragma once

#include <algorithm>
#include <memory>
#include <new>
#include <vector>

namespace ImGui {
    // Newest-first FFT history. The caller serializes access, including writes
    // through append() and overwriteNewest(). Pixel rows use the same slots.
    class WaterfallHistory {
    public:
        // Colour range a row was first drawn with. Reprojection (zoom, pan)
        // keeps it, so a row's colours stay as they were drawn.
        struct Levels {
            float min = -70.0f;
            float max = 0.0f;
        };

        void resize(int height) {
            if (height == capacity()) { return; }
            std::vector<std::unique_ptr<float[]>> resized(height);
            std::vector<Levels> resizedLevels(height);
            const int retained = std::min(count, height);
            for (int age = 0; age < retained; ++age) {
                resized[age] = std::move(rows[slot(age)]);
                resizedLevels[age] = rowLevels[slot(age)];
            }
            rows.swap(resized);
            rowLevels.swap(resizedLevels);
            newest = 0;
            count = retained;
        }

        void clear() { count = 0; }

        void releaseRows() {
            clear();
            for (auto& row : rows) { row.reset(); }
        }

        int size() const { return count; }
        int slot(int age) const { return (newest + age) % capacity(); }
        const float* row(int age) const { return rows[slot(age)].get(); }
        const float* latest() const { return count ? row(0) : nullptr; }
        const Levels& levels(int age) const { return rowLevels[slot(age)]; }
        void setNewestLevels(Levels l) { if (count) { rowLevels[newest] = l; } }

        float* append(int bins) {
            const int next = (newest + capacity() - 1) % capacity();
            auto& row = rows[next];
            if (!row) {
                row.reset(new (std::nothrow) float[bins]);
                if (!row) { return nullptr; }
            }
            newest = next;
            count = std::min(count + 1, capacity());
            return row.get();
        }

        float* overwriteNewest(int bins) {
            return count ? rows[newest].get() : append(bins);
        }

    private:
        int capacity() const { return static_cast<int>(rows.size()); }

        std::vector<std::unique_ptr<float[]>> rows{1};
        std::vector<Levels> rowLevels{1};
        int newest = 0;
        int count = 0;
    };
}
