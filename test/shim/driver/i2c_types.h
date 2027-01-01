/** @file
 *  @brief Host-test shim for <driver/i2c_types.h> (V2.8.51).
 *
 *  Opaque handle types only: pm_sensor.h and noise_sensor.h (reached through
 *  transmission.h) name them in prototypes, and no host test calls the I2C
 *  driver. See test/shim/README.md.
 */
#pragma once

typedef struct i2c_master_bus_t *i2c_master_bus_handle_t;
typedef struct i2c_master_dev_t *i2c_master_dev_handle_t;
