#include <viper/sim/sun.hpp>

#include <format>

namespace viper::sim {

std::string utc_text(double days) {
    constexpr long long kDaySeconds = 86400;
    const long long seconds = std::llround(days * 86400.0) + kDaySeconds / 2;  // J2000.0 is at noon
    const long long second = (seconds % kDaySeconds + kDaySeconds) % kDaySeconds;
    const long long day = (seconds - second) / kDaySeconds;
    // civil_from_days (H. Hinnant): z counts days from 0000-03-01.
    const long long z = day + 730425;
    const long long era = (z >= 0 ? z : z - 146096) / 146097;
    const long long doe = z - era * 146097;
    const long long yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
    const long long doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    const long long mp = (5 * doy + 2) / 153;
    const long long d = doy - (153 * mp + 2) / 5 + 1;
    const long long m = mp < 10 ? mp + 3 : mp - 9;
    const long long y = yoe + era * 400 + (m <= 2 ? 1 : 0);
    return std::format("{:04}-{:02}-{:02}T{:02}:{:02}:{:02}Z", y, m, d, second / 3600,
                       second / 60 % 60, second % 60);
}

}  // namespace viper::sim
