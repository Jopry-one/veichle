#include "zf_common_headfile.h"
#pragma section all "cpu0_dsram"
int core0_main(void)
{
    clock_init();
    debug_init();

    Initialize();
    cpu_wait_event_ready();

    while(TRUE)
    {
        Menu_HandleKey(Key_GetNum());
        Menu_Draw();
        system_delay_ms(20);
    }
}
#pragma section all restore
