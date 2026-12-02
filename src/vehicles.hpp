/*
 * vehicle classes
*/

#pragma once

struct VehicleSpec {
    double len;
    double width;
    double b_max;
    double wheelbase;
    double max_steer;
    double max_lat_acc;
};
constexpr VehicleSpec car{5, 1.9, 9, 2.8, 0.55, 4};
constexpr VehicleSpec suv{5.3, 2.0, 8, 3.0, 0.5, 3.5};
constexpr VehicleSpec motorcycle{2.2, 0.8, 8, 1.5, 0.6, 4};
constexpr VehicleSpec truck{22, 2.5, 5, 5.5, 0.5, 2.5};
