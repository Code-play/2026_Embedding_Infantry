#ifndef COMMUNICATe_H
#define COMMUNICATe_H

#include "cmsis_os.h"
#include "main.h"
#include "Can_receive.h"
#include "Referee.h"
#include "ws2812.h"
#include "VT13.h"
#include "Board.h"
#include "usart.h"

//#define UART_REFEREE USART10

//#define UART_BOARD UART7
//#define UART_VT13 USART1

class Communicate
{
public:
    void init();

    void run();
};
#endif

extern VT13 vt13;
extern Board board;
extern Can_receive can_receive;
extern Communicate communicate;
