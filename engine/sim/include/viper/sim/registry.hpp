// Persistent registry (DR-01), from the Phase 0b registry spike.
//
// Things that exist in the war (airframes, people, units, sites, stocks,
// flights) are records with a PersistentId from a per-world counter. Each
// record type has its own table: dense storage in insertion order plus an
// in-house id index (no unordered containers in sim state, DR-02).
//
// Record types are plain structs with a name, a schema version and a field
// list (fields.hpp):
//
//   struct Stock {
//       static constexpr std::string_view kRecordName = "Stock";
//       static constexpr std::uint32_t kVersion = 1;
//       PersistentId site;
//       std::uint32_t item = 0;
//       std::int64_t count = 0;
//       template <typename Self, typename V>
//       static void fields(Self& s, V&& v) { v("site", s.site); v("item", s.item); ... }
//   };
//
// Counts move only through transactions: begin(), edit() any number of
// records in any tables, then commit() or rollback(). Inserts happen outside
// transactions. Hot per-tick writes (fuel burn) may use direct().
#pragma once

#include <viper/core/binary_io.hpp>
#include <viper/core/hash.hpp>
#include <viper/sim/fields.hpp>
#include <viper/sim/id_index.hpp>
#include <viper/sim/ids.hpp>

#include <cassert>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

namespace viper::sim {

template <typename T>
concept Record = std::is_copy_constructible_v<T> && std::is_default_constructible_v<T> &&
                 HasFields<T> && requires {
                     { T::kRecordName } -> std::convertible_to<std::string_view>;
                     { T::kVersion } -> std::convertible_to<std::uint32_t>;
                 };

class TableBase {
public:
    TableBase() = default;
    TableBase(const TableBase&) = delete;
    TableBase& operator=(const TableBase&) = delete;
    TableBase(TableBase&&) = delete;
    TableBase& operator=(TableBase&&) = delete;
    virtual ~TableBase() = default;

    [[nodiscard]] virtual std::string_view name() const = 0;
    [[nodiscard]] virtual std::uint32_t version() const = 0;
    [[nodiscard]] virtual std::size_t size() const = 0;
    virtual void hash_into(core::StateHasher& h) const = 0;
    virtual void write(core::ByteWriter& w) const = 0;
    [[nodiscard]] virtual bool read(core::ByteReader& r, std::string& error) = 0;
    virtual void commit() = 0;
    virtual void rollback() = 0;
    virtual void clear() = 0;
};

template <Record T>
class RecordTable final : public TableBase {
public:
    [[nodiscard]] std::string_view name() const override { return T::kRecordName; }
    [[nodiscard]] std::uint32_t version() const override { return T::kVersion; }
    [[nodiscard]] std::size_t size() const override { return rows_.size(); }

    void insert(PersistentId id, const T& rec) {
        assert(id.valid() && find_row(id) == IdIndex::kNone && "duplicate PersistentId");
        ids_.push_back(id);
        rows_.push_back(rec);
        index_.insert(id.value, static_cast<std::uint32_t>(ids_.size() - 1), ids_.size() - 1,
                      key_at());
    }

    [[nodiscard]] const T* get(PersistentId id) const {
        const std::uint32_t row = find_row(id);
        return row == IdIndex::kNone ? nullptr : &rows_[row];
    }

    [[nodiscard]] T* direct(PersistentId id) {
        const std::uint32_t row = find_row(id);
        return row == IdIndex::kNone ? nullptr : &rows_[row];
    }

    // Inside a transaction: record the old value, then hand out the row.
    [[nodiscard]] T* edit(PersistentId id) {
        const std::uint32_t row = find_row(id);
        if (row == IdIndex::kNone) {
            return nullptr;
        }
        undo_.emplace_back(row, rows_[row]);
        return &rows_[row];
    }

    // fn(PersistentId, const T&) in insertion order.
    template <typename Fn>
    void each(Fn&& fn) const {
        for (std::size_t i = 0; i < rows_.size(); ++i) {
            fn(ids_[i], rows_[i]);
        }
    }

    // fn(PersistentId, T&) in insertion order (outside transactions).
    template <typename Fn>
    void each_mut(Fn&& fn) {
        for (std::size_t i = 0; i < rows_.size(); ++i) {
            fn(ids_[i], rows_[i]);
        }
    }

    void hash_into(core::StateHasher& h) const override {
        h.add(T::kRecordName);
        h.add(static_cast<std::uint64_t>(rows_.size()));
        for (std::size_t i = 0; i < rows_.size(); ++i) {
            h.add(ids_[i].value);
            hash_fields(h, rows_[i]);
        }
    }

    void write(core::ByteWriter& w) const override {
        w.put(static_cast<std::uint64_t>(rows_.size()));
        for (std::size_t i = 0; i < rows_.size(); ++i) {
            w.put(ids_[i].value);
            write_fields(w, rows_[i]);
        }
    }

    [[nodiscard]] bool read(core::ByteReader& r, std::string& error) override {
        clear();
        const auto n = r.get<std::uint64_t>();
        if (!r.ok() || n > r.remaining() / 8U) {
            error = std::string{T::kRecordName} + ": bad record count";
            return false;
        }
        for (std::uint64_t i = 0; i < n && r.ok(); ++i) {
            const PersistentId id{r.get<std::uint64_t>()};
            T rec{};
            read_fields(r, rec);
            if (!r.ok()) {
                break;
            }
            if (!id.valid() || find_row(id) != IdIndex::kNone) {
                error = std::string{T::kRecordName} + ": bad or duplicate PersistentId";
                return false;
            }
            insert(id, rec);
        }
        if (!r.ok()) {
            error = std::string{T::kRecordName} + ": truncated";
            return false;
        }
        return true;
    }

    void commit() override { undo_.clear(); }

    void rollback() override {
        for (auto it = undo_.rbegin(); it != undo_.rend(); ++it) {
            rows_[it->first] = it->second;
        }
        undo_.clear();
    }

    void clear() override {
        ids_.clear();
        rows_.clear();
        undo_.clear();
        index_.clear();
    }

private:
    auto key_at() const {
        return [this](std::uint32_t row) { return ids_[row].value; };
    }
    [[nodiscard]] std::uint32_t find_row(PersistentId id) const {
        return index_.find(id.value, key_at());
    }

    std::vector<PersistentId> ids_;
    std::vector<T> rows_;
    std::vector<std::pair<std::uint32_t, T>> undo_;
    IdIndex index_;
};

class Registry {
public:
    template <Record T>
    void register_record() {
        assert(find_table<T>() == nullptr && "record type registered twice");
        tables_.push_back({&kTypeKey<T>, std::make_unique<RecordTable<T>>()});
    }

    [[nodiscard]] PersistentId allocate_id() noexcept { return PersistentId{next_id_++}; }

    template <Record T>
    PersistentId insert(const T& rec) {
        assert(!in_transaction_ && "insert records outside transactions");
        const PersistentId id = allocate_id();
        table<T>().insert(id, rec);
        return id;
    }

    template <Record T>
    [[nodiscard]] const T* get(PersistentId id) const {
        return table<T>().get(id);
    }

    // Unlogged write access for hot per-tick updates (fuel burn, hours).
    template <Record T>
    [[nodiscard]] T* direct(PersistentId id) {
        assert(!in_transaction_);
        return table<T>().direct(id);
    }

    void begin() noexcept {
        assert(!in_transaction_);
        in_transaction_ = true;
    }

    template <Record T>
    [[nodiscard]] T* edit(PersistentId id) {
        assert(in_transaction_);
        return table<T>().edit(id);
    }

    void commit() {
        assert(in_transaction_);
        for (auto& t : tables_) {
            t.table->commit();
        }
        in_transaction_ = false;
        ++commits_;
    }

    void rollback() {
        assert(in_transaction_);
        for (auto& t : tables_) {
            t.table->rollback();
        }
        in_transaction_ = false;
        ++rollbacks_;
    }

    template <Record T>
    [[nodiscard]] RecordTable<T>& table() {
        auto* t = find_table<T>();
        assert(t != nullptr && "record type not registered");
        return *t;
    }

    template <Record T>
    [[nodiscard]] const RecordTable<T>& table() const {
        const auto* t = find_table<T>();
        assert(t != nullptr && "record type not registered");
        return *t;
    }

    [[nodiscard]] std::size_t table_count() const noexcept { return tables_.size(); }
    [[nodiscard]] TableBase& table_at(std::size_t i) { return *tables_[i].table; }
    [[nodiscard]] const TableBase& table_at(std::size_t i) const { return *tables_[i].table; }

    [[nodiscard]] std::uint64_t next_id() const noexcept { return next_id_; }
    void set_next_id(std::uint64_t v) noexcept { next_id_ = v; }
    [[nodiscard]] std::uint64_t commits() const noexcept { return commits_; }
    [[nodiscard]] std::uint64_t rollbacks() const noexcept { return rollbacks_; }

    void hash_into(core::StateHasher& h) const {
        h.add(next_id_);
        for (const auto& t : tables_) {
            t.table->hash_into(h);
        }
    }

    void clear() {
        for (auto& t : tables_) {
            t.table->clear();
        }
        next_id_ = 1;
        in_transaction_ = false;
    }

private:
    template <typename T>
    static constexpr char kTypeKey = 0;  // its address identifies T

    struct Entry {
        const char* key;
        std::unique_ptr<TableBase> table;
    };

    template <Record T>
    RecordTable<T>* find_table() const {
        for (const auto& t : tables_) {
            if (t.key == &kTypeKey<T>) {
                return static_cast<RecordTable<T>*>(t.table.get());
            }
        }
        return nullptr;
    }

    std::vector<Entry> tables_;  // registration order
    std::uint64_t next_id_ = 1;
    bool in_transaction_ = false;
    std::uint64_t commits_ = 0;
    std::uint64_t rollbacks_ = 0;
};

}  // namespace viper::sim
