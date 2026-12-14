/**
 * @file Config.h
 * @brief Per-board settings you must edit before flashing each node.
 */
#ifndef USER_CONFIG_H
#define USER_CONFIG_H

// Node ID -- must be unique on your layout and come from an ID range you own.
// Get a free range at https://registry.openlcb.org/uniqueidranges
// Give every board you build a different last byte.
#define NODE_ADDRESS 0x02,0x01,0x0D,0x12,0x20,0x01   // LCC Dual Crossing Gates

// 1 = wipe EEPROM back to factory defaults on EVERY boot; 0 = normal.
// Flash a brand-new board once with 1, then re-flash with 0, otherwise all
// event IDs and settings made in JMRI are lost at every power-up.
#define RESET_TO_FACTORY_DEFAULTS 0

#endif // USER_CONFIG_H
