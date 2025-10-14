#ifndef USER_LIB_H
#define USER_LIB_H



#include "struct_typedef.h"


extern fp32 loop_fp32_constrain(fp32 Input, fp32 minValue, fp32 maxValue);


#define rad_format(Ang) loop_fp32_constrain((Ang), -PI, PI)

#endif
