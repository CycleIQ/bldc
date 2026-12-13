/* Host-test stand-in for VESC conf_general.h: the custom EEPROM API only. */
#ifndef CYCLEIQ_FAKE_CONF_GENERAL_H
#define CYCLEIQ_FAKE_CONF_GENERAL_H

#include <stdbool.h>
#include <stddef.h> /* NULL; the real header gets it via datatypes.h */
#include <stdint.h>

/* Same layout as VESC datatypes.h. */
typedef union {
  uint32_t as_u32;
  int32_t as_i32;
  float as_float;
} eeprom_var;

bool conf_general_read_eeprom_var_custom(eeprom_var *v, int address);
bool conf_general_store_eeprom_var_custom(eeprom_var *v, int address);

#endif
