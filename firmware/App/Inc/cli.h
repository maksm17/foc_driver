#ifndef CLI_H
#define CLI_H

#include "status.h"

mod_status_t cli_init(void);
void cli_poll(void); // call every loop, never blocks

#endif // CLI_H
