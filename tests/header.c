// SPDX-License-Identifier: Apache-2.0
#include "usdbrep.h"
_Static_assert(sizeof(DbVec3)==24,"vector ABI");
_Static_assert(sizeof(DbTessellation)==40,"tessellation ABI");
_Static_assert(sizeof(DbStatus)==4,"status ABI");
_Static_assert(offsetof(DbVec3,z)==16,"field ABI");
void dbrep_header_c_compatibility(void) { (void)dbrep_abi_version(); }
