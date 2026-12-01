/*
 * vehicle classes
*/

#pragma once

struct VehicleSpec {
    double len;
    double b_max;
};

constexpr VehicleSpec car{5, 9};
constexpr VehicleSpec suv{5.3, 8};
constexpr VehicleSpec motorcycle{2.2, 8};
constexpr VehicleSpec truck{22, 5};
