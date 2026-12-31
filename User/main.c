#include "at32f435_437.h"          /* AT32F435/437 设备头文件 */
#include "at32f435_437_clock.h"     /* 系统时钟配置函数 */
#include "Drv_ledSign.h"



int main(void)
{
	Drv_ledSign_Init();                    /* 初始化 PC14 为推挽输出，默认熄灭 */
	Drv_ledSign_ON();                      /* 点亮指示灯，验证电平配置正确 */
	//Drv_ledSign_OFF();
  while(1)
  {
    Drv_LedSign_Blink(100);
    
  }
}
