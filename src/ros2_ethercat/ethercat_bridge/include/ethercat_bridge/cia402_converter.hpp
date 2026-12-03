
#ifndef CIA402_CONVERTER_HPP
#define CIA402_CONVERTER_HPP

#include <cstdint>
#include <array>
#include <cmath>
#include <stdexcept>

namespace ethercat_bridge
{

struct RxPdoCsp
{
    uint16_t control_word;
    int32_t target_position;
    int8_t operation_mode;
};

// Converts a ROS joint angle in radians into
// the drive's configured position command units.

inline int32_t radians_to_position(
    double radians,
    double command_units_per_revolution)
{
    if (!std::isfinite(radians) ||
        !std::isfinite(command_units_per_revolution) ||
        command_units_per_revolution <= 0.0)
    {
        throw std::invalid_argument("Invalid position scaling");
    }

    const double position =
        radians * command_units_per_revolution /
        (2.0 * M_PI);

    if (position > INT32_MAX || position < INT32_MIN)
        throw std::out_of_range("Target position exceeds int32");

    return static_cast<int32_t>(std::llround(position));
}

// Serialize our three selected objects in little-endian order.
// This is a test payload layout, not yet a verified complete
// EL7-EC default PDO mapping.

inline std::array<uint8_t, 7> serialize_csp(const RxPdoCsp& pdo)
{
    const uint32_t position =
        static_cast<uint32_t>(pdo.target_position);

    return {{
        static_cast<uint8_t>(pdo.control_word & 0xFF),
        static_cast<uint8_t>((pdo.control_word >> 8) & 0xFF),

        static_cast<uint8_t>(position & 0xFF),
        static_cast<uint8_t>((position >> 8) & 0xFF),
        static_cast<uint8_t>((position >> 16) & 0xFF),
        static_cast<uint8_t>((position >> 24) & 0xFF),

        static_cast<uint8_t>(pdo.operation_mode)
    }};
}

} // namespace ethercat_bridge

#endif
