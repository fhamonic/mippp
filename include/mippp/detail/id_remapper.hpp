#pragma once

#include <algorithm>
#include <concepts>
#include <cstddef>
#include <numeric>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace mippp {
namespace detail {

// The handles of one kind of entity, columns or rows, of a backend that
// deletes entities natively and compacts the survivors in order. A handle id
// is the native index until a removal leaves a gap below the last index; from
// then on two tables translate, and a removed id is handed out again by
// issue_one(), the last removed first.
template <typename Entity, std::integral Index>
class id_remapper {
    // handle id -> native index: one entry per id ever issued, removed ones
    // included, which is what id_bound() reports
    std::vector<Index> _native_of;
    // native index -> handle id
    std::vector<Index> _handle_of;
    std::vector<Index> _free;
    bool _remapped = false;

public:
    [[nodiscard]] bool remapped() const noexcept { return _remapped; }
    [[nodiscard]] Index native(const Entity e) const noexcept {
        if(!_remapped) return e.id();
        return _native_of[e.uid()];
    }
    [[nodiscard]] Entity handle(const Index native_index) const noexcept {
        if(!_remapped) return Entity(native_index);
        return Entity(_handle_of[static_cast<std::size_t>(native_index)]);
    }
    // null while handle ids are native indices
    [[nodiscard]] const Index * native_table() const noexcept {
        return _remapped ? _native_of.data() : nullptr;
    }
    // native() as it is now: a removal moves native indices, so a snapshot
    // that resolves through native() after one reads another entity's value
    [[nodiscard]] auto frozen() const {
        std::optional<std::vector<Index>> table;
        if(_remapped) table = _native_of;
        return [table = std::move(table)](const Entity e) -> Index {
            if(!table) return e.id();
            return (*table)[e.uid()];
        };
    }
    // handle() as it is now, for the same reason
    [[nodiscard]] auto frozen_handles() const {
        std::optional<std::vector<Index>> table;
        if(_remapped) table = _handle_of;
        return [table = std::move(table)](const Index native_index) -> Entity {
            if(!table) return Entity(native_index);
            return Entity((*table)[static_cast<std::size_t>(native_index)]);
        };
    }
    // Once ids are remapped a table sized by the native count would drop the
    // handles above it.
    [[nodiscard]] std::size_t id_bound(
        const std::size_t num_native) const noexcept {
        return _remapped ? _native_of.size() : num_native;
    }
    // Walks native indices, which are dense: walking handle ids would read
    // the stale entries of removed handles.
    [[nodiscard]] std::vector<Entity> live(const std::size_t num_native) const {
        std::vector<Entity> entities;
        entities.reserve(num_native);
        for(std::size_t i = 0; i < num_native; ++i)
            entities.emplace_back(handle(static_cast<Index>(i)));
        // a lambda, not &Entity::id: GCC's -O3 inlining of the member-pointer
        // projection trips -Warray-bounds
        if(_remapped)
            std::ranges::sort(entities, {},
                              [](const Entity e) { return e.id(); });
        return entities;
    }

    // Both issuers run after the native addition succeeded: issued before,
    // a throwing addition would leave a handle that names no entity.
    // The entity just appended at `native_index`.
    Entity issue_one(const Index native_index) {
        if(!_remapped) return Entity(native_index);
        Index id;
        if(_free.empty()) {
            id = static_cast<Index>(_native_of.size());
            _native_of.push_back(native_index);
        } else {
            id = _free.back();
            _free.pop_back();
            _native_of[static_cast<std::size_t>(id)] = native_index;
        }
        _handle_of.push_back(id);
        return Entity(id);
    }
    // The `count` entities just appended after `num_native` others. Returns
    // the first id. The ids are contiguous, since an entity_range is an iota
    // from its first handle, so none comes from the free list; while ids are
    // native indices, those of a removed tail come back here.
    std::size_t issue_range(const std::size_t num_native,
                            const std::size_t count) {
        if(!_remapped) return num_native;
        const std::size_t first = _native_of.size();
        for(std::size_t i = 0; i < count; ++i) {
            _native_of.push_back(static_cast<Index>(num_native + i));
            _handle_of.push_back(static_cast<Index>(first + i));
        }
        return first;
    }

    // `removed`: the sorted, distinct native indices about to be deleted out
    // of `num_native`. Called before the native deletion, so that renumber()
    // allocates nothing once the solver has deleted.
    void reserve_removal(const std::span<const Index> removed,
                         const std::size_t num_native) {
        if(removed.empty()) return;
        if(!_remapped) {
            if(_tail_only(removed, num_native)) return;
            _native_of.reserve(num_native);
            _handle_of.reserve(num_native);
        }
        if(_free.capacity() - _free.size() < removed.size())
            _free.reserve(
                std::max(2 * _free.capacity(), _free.size() + removed.size()));
    }
    // After the solver deleted `removed` (sorted, distinct) out of
    // `num_native` entities and compacted the others in order.
    void renumber(const std::span<const Index> removed,
                  const std::size_t num_native) {
        if(removed.empty()) return;
        if(!_remapped) {
            if(_tail_only(removed, num_native)) return;
            _native_of.resize(num_native);
            _handle_of.resize(num_native);
            std::iota(_native_of.begin(), _native_of.end(), Index{0});
            std::iota(_handle_of.begin(), _handle_of.end(), Index{0});
            _remapped = true;
        }
        // A survivor moves down by the number of removed entities below it,
        // never up, so an ascending pass reads each slot before overwriting
        // it: a descending one would read overwritten handles.
        std::size_t below = 0;
        for(std::size_t old_index = 0; old_index < num_native; ++old_index) {
            const Index id = _handle_of[old_index];
            if(below < removed.size() &&
               old_index == static_cast<std::size_t>(removed[below])) {
                _free.push_back(id);
                ++below;
                continue;
            }
            const std::size_t new_index = old_index - below;
            _handle_of[new_index] = id;
            _native_of[static_cast<std::size_t>(id)] =
                static_cast<Index>(new_index);
        }
        _handle_of.resize(num_native - removed.size());
    }

private:
    // Deleting only the last entities leaves every surviving index in place:
    // the identity holds, and the next additions reissue the removed ids.
    static bool _tail_only(const std::span<const Index> removed,
                           const std::size_t num_native) noexcept {
        return static_cast<std::size_t>(removed.front()) >=
               num_native - removed.size();
    }
};

}  // namespace detail
}  // namespace mippp
