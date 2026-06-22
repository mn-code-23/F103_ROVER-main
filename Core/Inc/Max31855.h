#ifndef INC_MAX31855_H_
#define INC_MAX31855_H_

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

#define MAX31855_FAULT_NONE       0x00U
#define MAX31855_FAULT_OPEN       0x01U
#define MAX31855_FAULT_SHORT_GND  0x02U
#define MAX31855_FAULT_SHORT_VCC  0x04U
#define MAX31855_FAULT_ALL        0x07U

#define MAX31855_SPI_TIMEOUT_MS   100U

typedef struct {
    bool valid;
    float thermocouple_c;
    float internal_c;
    uint32_t raw;
    uint8_t fault;
    uint32_t last_update_ms;
} Max31855Data_t;

bool max31855_begin(void);
double max31855_readInternal(void);
double max31855_readCelsius(void);
double max31855_readFahrenheit(void);
uint8_t max31855_readError(void);
void max31855_setFaultChecks(uint8_t faults);
uint32_t max31855_spiRead32(void);
void max31855_readData(Max31855Data_t *data);

#endif /* INC_MAX31855_H_ */
