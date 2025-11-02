#ifndef COMMUNICAT_H
#define COMMUNICAT_H

#include "cmsis_os.h"
#include "main.h"
#include "VT13.h"
#include "Can_receive.h"
#include "Board.h"
#include "Vision.h"

class Communicate
{
public:
    void init();

    void run();

    
};


extern VT13 vt13;
extern Can_receive can_receive;
extern Board board;
extern Vision vision;
extern Communicate communicate;

#endif

