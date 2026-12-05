#include "board.h"
#include "joystick.h"
#include "serial_console.h"

int main(void)
{
    board_init();
    board_serial_write("READY GANTRY 2\r\n");
    for (;;)
    {
        joystick_poll();
        serial_console_poll();
    }
}
