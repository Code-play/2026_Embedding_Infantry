#ifndef COMMUNICATe_H
#define COMMUNICATe_H

#include "cmsis_os.h"
#include "main.h"
#include "Can_receive.h"
#include "Referee.h"
#include "ws2812.h"
#include "DT7.h"
#include "VT13_rc_ctrl.h"
#include "Board.h"

//#define UART_REFEREE USART10

//#define UART_BOARD UART7
//#define UART_VT13 USART1

class Communicate
{
public:
    void init();

    void run();
};

extern Can_receive can_receive;
extern Communicate communicate;
extern Board board;
extern DT7 dt7;
extern VT13_receive vt13;
#endif
