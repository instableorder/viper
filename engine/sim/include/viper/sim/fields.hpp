// Field lists: the one description of a saved type (DR-08).
//
// Every saved component and registry record lists its fields once:
//
//   struct Position {
//       ...
//       Vec3 ecef;
//       template <typename Self, typename Visitor>
//       static void fields(Self& self, Visitor&& v) { v("ecef", self.ecef); }
//   };
//
// The same list drives the state hash, the snapshot writer and the snapshot
// reader, so they cannot disagree, and struct padding never reaches a hash or
// a file. Supported field types: integers, enums, bool, float, double, Vec3,
// Quat, the unit types, PersistentId, SimId, core::Pcg32 and std::array of
// those. An ECS Entity handle is rejected at compile time: handles are
// transient (DR-01); store a SimId instead.
#pragma once

#include <viper/core/binary_io.hpp>
#include <viper/core/hash.hpp>
#include <viper/core/pcg.hpp>
#include <viper/sim/ids.hpp>
#include <viper/sim/units.hpp>
#include <viper/sim/vec.hpp>

#include <array>
#include <cstddef>
#include <string_view>
#include <type_traits>

namespace viper::sim {

struct Entity;  // ecs.hpp

namespace detail {

template <typename T>
struct IsStdArray : std::false_type {};
template <typename T, std::size_t N>
struct IsStdArray<std::array<T, N>> : std::true_type {};

template <typename T>
struct IsQuantity : std::false_type {};
template <typename Tag>
struct IsQuantity<Quantity<Tag>> : std::true_type {};

template <typename T>
inline constexpr bool kAlwaysFalse = false;

// A visitor that accepts anything; used only to check that fields() exists.
struct FieldProbe {
    template <typename F>
    void operator()(std::string_view /*name*/, F& /*field*/) const noexcept {}
};

}  // namespace detail

template <typename T>
void hash_field(core::StateHasher& h, const T& v) {
    if constexpr (std::is_same_v<T, Entity>) {
        static_assert(detail::kAlwaysFalse<T>,
                      "ECS Entity handles are transient (DR-01): store a SimId instead");
    } else if constexpr (std::is_same_v<T, bool>) {
        h.add(static_cast<std::uint8_t>(v ? 1U : 0U));
    } else if constexpr (std::is_enum_v<T>) {
        h.add(static_cast<std::underlying_type_t<T>>(v));
    } else if constexpr (std::is_integral_v<T> || std::is_floating_point_v<T>) {
        h.add(v);
    } else if constexpr (std::is_same_v<T, Vec3>) {
        h.add(v.x);
        h.add(v.y);
        h.add(v.z);
    } else if constexpr (std::is_same_v<T, Quat>) {
        h.add(v.w);
        h.add(v.x);
        h.add(v.y);
        h.add(v.z);
    } else if constexpr (detail::IsQuantity<T>::value) {
        h.add(v.si());
    } else if constexpr (std::is_same_v<T, PersistentId> || std::is_same_v<T, SimId>) {
        h.add(v.value);
    } else if constexpr (std::is_same_v<T, core::Pcg32>) {
        h.add(v.state());
        h.add(v.increment());
    } else if constexpr (detail::IsStdArray<T>::value) {
        for (const auto& e : v) {
            hash_field(h, e);
        }
    } else {
        static_assert(detail::kAlwaysFalse<T>, "unsupported field type in fields()");
    }
}

template <typename T>
void write_field(core::ByteWriter& w, const T& v) {
    if constexpr (std::is_same_v<T, Entity>) {
        static_assert(detail::kAlwaysFalse<T>,
                      "ECS Entity handles are transient (DR-01): store a SimId instead");
    } else if constexpr (std::is_same_v<T, bool>) {
        w.put(v);
    } else if constexpr (std::is_enum_v<T>) {
        w.put(static_cast<std::underlying_type_t<T>>(v));
    } else if constexpr (std::is_integral_v<T> || std::is_floating_point_v<T>) {
        w.put(v);
    } else if constexpr (std::is_same_v<T, Vec3>) {
        w.put(v.x);
        w.put(v.y);
        w.put(v.z);
    } else if constexpr (std::is_same_v<T, Quat>) {
        w.put(v.w);
        w.put(v.x);
        w.put(v.y);
        w.put(v.z);
    } else if constexpr (detail::IsQuantity<T>::value) {
        w.put(v.si());
    } else if constexpr (std::is_same_v<T, PersistentId> || std::is_same_v<T, SimId>) {
        w.put(v.value);
    } else if constexpr (std::is_same_v<T, core::Pcg32>) {
        w.put(v.state());
        w.put(v.increment());
    } else if constexpr (detail::IsStdArray<T>::value) {
        for (const auto& e : v) {
            write_field(w, e);
        }
    } else {
        static_assert(detail::kAlwaysFalse<T>, "unsupported field type in fields()");
    }
}

template <typename T>
void read_field(core::ByteReader& r, T& v) {
    if constexpr (std::is_same_v<T, Entity>) {
        static_assert(detail::kAlwaysFalse<T>,
                      "ECS Entity handles are transient (DR-01): store a SimId instead");
    } else if constexpr (std::is_same_v<T, bool>) {
        v = r.get<bool>();
    } else if constexpr (std::is_enum_v<T>) {
        v = static_cast<T>(r.get<std::underlying_type_t<T>>());
    } else if constexpr (std::is_integral_v<T> || std::is_floating_point_v<T>) {
        v = r.get<T>();
    } else if constexpr (std::is_same_v<T, Vec3>) {
        v.x = r.get<double>();
        v.y = r.get<double>();
        v.z = r.get<double>();
    } else if constexpr (std::is_same_v<T, Quat>) {
        v.w = r.get<double>();
        v.x = r.get<double>();
        v.y = r.get<double>();
        v.z = r.get<double>();
    } else if constexpr (detail::IsQuantity<T>::value) {
        v = T{r.get<double>()};
    } else if constexpr (std::is_same_v<T, PersistentId> || std::is_same_v<T, SimId>) {
        v.value = r.get<std::uint64_t>();
    } else if constexpr (std::is_same_v<T, core::Pcg32>) {
        const auto state = r.get<std::uint64_t>();
        const auto inc = r.get<std::uint64_t>();
        v = core::Pcg32::from_state(state, inc);
    } else if constexpr (detail::IsStdArray<T>::value) {
        for (auto& e : v) {
            read_field(r, e);
        }
    } else {
        static_assert(detail::kAlwaysFalse<T>, "unsupported field type in fields()");
    }
}

struct HashFields {
    core::StateHasher& h;
    template <typename F>
    void operator()(std::string_view /*name*/, const F& f) const {
        hash_field(h, f);
    }
};

struct WriteFields {
    core::ByteWriter& w;
    template <typename F>
    void operator()(std::string_view /*name*/, const F& f) const {
        write_field(w, f);
    }
};

struct ReadFields {
    core::ByteReader& r;
    template <typename F>
    void operator()(std::string_view /*name*/, F& f) const {
        read_field(r, f);
    }
};

// A type with a field list usable for hashing and saving.
template <typename T>
concept HasFields = requires(T& t, const T& ct, detail::FieldProbe p) {
    T::fields(t, p);
    T::fields(ct, p);
};

template <HasFields T>
void hash_fields(core::StateHasher& h, const T& v) {
    T::fields(v, HashFields{h});
}

template <HasFields T>
void write_fields(core::ByteWriter& w, const T& v) {
    T::fields(v, WriteFields{w});
}

template <HasFields T>
void read_fields(core::ByteReader& r, T& v) {
    T::fields(v, ReadFields{r});
}

}  // namespace viper::sim
