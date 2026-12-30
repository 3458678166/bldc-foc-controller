#include "at32f435_437.h"          /* AT32F435/437 设备头文件 */
#include "at32f435_437_clock.h"     /* 系统时钟配置函数 */




int main(void)
{

  while(1)
  {

    

//    loop_cnt++;
//    if(loop_cnt >= 100)               /* 每100次循环(数据帧5行)打印一次CPU占用率 */
//    {
//      loop_cnt = 0;
//      printf("cpu=%d%% task0=%d%%\r\n",
//             (int)(cpu_usage_get_total() * 100),      /* 总占用率×100转百分比 */
//             (int)(cpu_usage_get_task(0) * 100));     /* 任务0(角度读取)占用率 */
//    }
         /* 无任务: 睡眠等待中断, 供CPU占用率统计 */
  }
}
