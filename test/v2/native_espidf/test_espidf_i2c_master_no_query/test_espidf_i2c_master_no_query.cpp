// SPDX-License-Identifier: MIT
// Compile the same master contract against a driver without the optional query.
#define M5HAL_TEST_ESPIDF_I2C_MASTER_TWO_HP
#define M5HAL_TEST_ESPIDF_I2C_MASTER_NO_QUERY
#include "../test_espidf_i2c_master/test_espidf_i2c_master.cpp"
