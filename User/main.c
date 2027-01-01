#include "at32f435_437.h"          /* AT32F435/437 设备头文件 */
#include "at32f435_437_clock.h"     /* 系统时钟配置函数 */
#include "MyDriver.h"



int main(void)
{
    MyDriver_Init();//初始化MyDriver


  while(1)
  {
    MyDriver_Loop();//循环执行MyDriver_Loop函数
    
    
  }
}
