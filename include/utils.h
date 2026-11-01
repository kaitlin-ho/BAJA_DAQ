#include <tuple>

std::tuple<float, float, float, float, float, float> calculate_center_scale(float a_x_min, float a_x_max, float a_y_min, float a_y_max, float a_z_min, float a_z_max);


float calibrate_acceleration(float a_raw, float c, float Q);
