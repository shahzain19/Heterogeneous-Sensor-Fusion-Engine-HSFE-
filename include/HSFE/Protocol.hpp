#pragma once

#include <cstdint>

namespace hsfe {

enum class SensorType : uint32_t {
    RADAR = 0,
    EOIR = 1
};

#pragma pack(push, 1)
struct SensorPacket {
    SensorType sensor_type;
    double timestamp;
    double data[3]; // Radar: [R, Az, El], EOIR: [Az, El, unused]
};

struct TrackPacket {
    double x, y, z;
    double vx, vy, vz;
    double pos_variance;
};
#pragma pack(pop)

} // namespace hsfe
