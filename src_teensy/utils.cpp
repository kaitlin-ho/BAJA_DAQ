// #include "utils.h"
// const float GRAVITY = 9.80665;

// std::tuple<float, float, float, float, float, float> calculate_center_scale(float a_x_min, float a_x_max, float a_y_min, float a_y_max, float a_z_min, float a_z_max) {
//     float c_x = (a_x_min + a_x_max) / 2.0;
//     float Q_x = 2*GRAVITY / (a_x_max - a_x_min);
//     float c_y = (a_y_min + a_y_max) / 2.0;
//     float Q_y = 2*GRAVITY / (a_y_max - a_y_min);
//     float c_z = (a_z_min + a_z_max) / 2.0;
//     float Q_z = 2*GRAVITY / (a_z_max - a_z_min);

//     return std::make_tuple(c_x, Q_x, c_y, Q_y, c_z, Q_z);
// }

// float calibrate_acceleration(float a_raw, float c, float Q) {
//     return (a_raw - c) * Q;
// }
