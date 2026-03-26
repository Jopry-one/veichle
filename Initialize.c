#include "Initialize.h"


void Initialize(void)
{
                 Key_Init();
                 icm20602_init();
                 IMU_qlp();
                 ips200_init(IPS200_TYPE_SPI);
                 Init_uart();ble6a20_init();
                 Balance_Init();
                 small_driver_uart_init();
                 Menu_Init();


                 pit_ms_init(CCU60_CH0, 5);
                 pit_ms_init(CCU61_CH0, 1);
                 pit_ms_init(CCU60_CH1, 1);
                 pit_ms_init(CCU61_CH1, 5);

                 FLASH_read();
}



