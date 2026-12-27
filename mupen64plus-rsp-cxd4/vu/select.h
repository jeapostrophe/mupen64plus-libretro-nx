/******************************************************************************\
* Project:  Instruction Mnemonics for Vector Unit Computational Test Selects   *
* Authors:  Iconoclast                                                         *
* Release:  2015.01.18                                                         *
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

#ifndef _SELECT_H_
#define _SELECT_H_

#include "vu.h"

VECTOR_EXTERN
    VLT    (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VEQ    (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VNE    (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VGE    (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VCL    (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VCH    (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VCR    (SELF_ v16 vs, v16 vt);
VECTOR_EXTERN
    VMRG   (SELF_ v16 vs, v16 vt);

#endif
