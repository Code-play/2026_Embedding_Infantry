#ifndef COMMUNICAT_H
#define COMMUNICAT_H

#include "cmsis_os.h"
#include "main.h"
#include "VT13.h"
#include "Can_receive.h"
#include "Board.h"
#include "Vision.h"
#include "gimbal.h"

class Communicate
{
public:
    void init();

    void run();

    
};



extern VT13 vt13;
class Board;
extern Board board;
extern Vision vision;
extern Communicate communicate;
extern Can_receive can_receive;

#endif

