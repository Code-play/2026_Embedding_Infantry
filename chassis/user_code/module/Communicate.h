#ifndef COMMUNICATe_H
#define COMMUNICATe_H

#include "cmsis_os.h"
#include "main.h"
#include "Remote_control.h"
#include "Can_receive.h"
#include "Referee.h"
#include "Config.h"
#include "ws2812.h"
#include "Uart_receive.h"

class Communicate
{
public:
    void init();

    void run();
};


extern Can_receive can_receive;
extern Communicate communicate;
extern Uart_receive uart_receive;
#endif
