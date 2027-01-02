#include "at32f435_437.h"          /* AT32F435/437 设备头文件 */
#include "at32f435_437_clock.h"     /* 系统时钟配置函数 */
#include "MyDriver.h"



int main(void)
{
    /* 先把系统时钟从复位默认的 HICK 8MHz 切到 288MHz（HEXT 8MHz 经 PLL 倍频） */
    system_clock_config();

    MyDriver_Init();//初始化MyDriver


  while(1)
  {
    MyDriver_Loop();//循环执行MyDriver_Loop函数
    
    
  }
}
