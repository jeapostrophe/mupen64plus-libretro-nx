/******************************************************************************\
* Project:  Instruction Mnemonics for Vector Unit Computational Divides        *
* Authors:  Iconoclast                                                         *
* Release:  2015.11.29                                                         *
* License:  CC0 Public Domain Dedication                                       *
*                                                                              *
* To the extent possible under law, the author(s) have dedicated all copyright *
* and related and neighboring rights to this software to the public domain     *
* worldwide. This software is distributed without any warranty.                *
*                                                                              *
* You should have received a copy of the CC0 Public Domain Dedication along    *
* with this software.                                                          *
* If not, see <http://creativecommons.org/publicdomain/zero/1.0/>.             *
\******************************************************************************/

#ifndef _DIVIDE_H_
#define _DIVIDE_H_

#include "vu.h"

VECTOR_EXTERN
    VRCP   (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VRCPL  (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VRCPH  (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VMOV   (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VRSQ   (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VRSQL  (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VRSQH  (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VNOP   (SELF_ v16 vs, v16 vt);

#endif
