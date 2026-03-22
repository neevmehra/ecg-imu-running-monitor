#include <stdint.h>
#include "app/heart_monitor_app.h"
#include "../inc/LaunchPad.h"
#include "../inc/PLL.h"
#include "../inc/SysTick.h"
#include "../inc/UART.h"

int main(void) {
  PLL_Init(Bus80MHz);
  SysTick_Init();
  LaunchPad_Init();
  UART_Init();

  HeartMonitorApp_Init();
  HeartMonitorApp_Run();

  while (1) {
  }
}
