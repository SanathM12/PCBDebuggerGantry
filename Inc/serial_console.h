#ifndef SERIAL_CONSOLE_H
#define SERIAL_CONSOLE_H

void serial_console_poll(void);
/* Report a joystick button press with the current position for the host. */
void serial_console_report_button(void);

#endif

