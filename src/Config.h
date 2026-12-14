#ifndef USER_CONFIG_H
#define USER_CONFIG_H

//************ USER DEFINITIONS ************************************

// Node ID --- this must come from a range controlled by the user.
// See: http://registry.openlcb.org/uniqueidranges
// To set a new NODEID, edit the line below.
#define NODE_ADDRESS 0x02,0x01,0x0D,0x12,0x20,0x01   // LCC Dual Crossing Gates

// Set to 1 to Force Reset to Factory Defaults, else 0.
// Must be done at least once for each new board.
#define RESET_TO_FACTORY_DEFAULTS 0

#endif //USER_CONFIG_H