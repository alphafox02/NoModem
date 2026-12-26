// SPDX-License-Identifier: AGPL-3.0-or-later
#include "Configuration.h"
#include "IntegrityProtect.h"
ConfigurationTable gConfig(":memory:");
extern "C" uint32_t peer_f9(uint8_t *key,uint32_t fresh,int dir,uint8_t *message,int bits)
{
    return AlgorithmF9(key,0,fresh,dir,message,bits);
}

extern "C" uint32_t peer_next(uint8_t *key,uint32_t fresh,int dir,uint8_t *message,int bits)
{
    return AlgorithmF9(key,1,fresh,dir,message,bits);
}

extern "C" uint32_t peer_count(uint8_t *key,uint32_t fresh,int dir,uint8_t *message,int bits,unsigned count)
{
    return AlgorithmF9(key,count,fresh,dir,message,bits);
}
