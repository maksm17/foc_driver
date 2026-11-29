#ifndef APP_MAIN_H
#define APP_MAIN_H

void app_init(void); // called once, after MX_..._Init()
void app_loop(void); // called in the main loop, never blocks for long

#endif // APP_MAIN_H